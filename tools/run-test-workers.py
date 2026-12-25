"""Run registered C++ tests in isolated processes, longest estimated first."""
import argparse
import concurrent.futures
import ctypes
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time


SUMMARY = re.compile(r'^1 tests, (\d+) checks, (\d+) failed$', re.MULTILINE)
ASAN_STARTUP_AV = re.compile(
    r'AddressSanitizer: access-violation on unknown address 0x0+ \(pc 0x0+ [^\r\n]*\bT-1\)',
    re.IGNORECASE,
)


def windows_usage(process):
    from ctypes import wintypes
    class Counters(ctypes.Structure):
        _fields_ = [('cb', wintypes.DWORD), ('faults', wintypes.DWORD)] + [
            (name, ctypes.c_size_t) for name in ('peak', 'working', 'peak_paged', 'paged',
                                               'peak_nonpaged', 'nonpaged', 'pagefile', 'peak_pagefile')]
    handle = wintypes.HANDLE(int(process._handle))
    times = [wintypes.FILETIME() for _ in range(4)]
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    cpu = None
    if kernel.GetProcessTimes(handle, *(ctypes.byref(t) for t in times)):
        cpu = sum((t.dwHighDateTime << 32) + t.dwLowDateTime for t in times[2:]) / 1e7
    counters = Counters()
    counters.cb = ctypes.sizeof(counters)
    peak = None
    if ctypes.WinDLL('psapi').GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb):
        peak = counters.peak
    return cpu, peak


def run_attempt(exe, root, name, work):
    work.mkdir()
    # Distinguish an ASan runtime initialization failure from a test that
    # entered its body and failed before its first assertion.
    env = dict(os.environ, TEMP=str(work), TMP=str(work), SSV_TEST_PROGRESS='1')
    log = work / 'output.log'
    start = time.perf_counter()
    with log.open('wb') as output:
        process = subprocess.Popen([str(exe), str(root), '--exact', name],
                                   cwd=work, env=env, stdout=output, stderr=subprocess.STDOUT)
        cpu = None
        peak = None
        if os.name == 'nt':
            while process.poll() is None:
                _, memory = windows_usage(process)
                if memory is not None:
                    peak = max(peak or 0, memory)
                try:
                    process.wait(timeout=0.1)
                except subprocess.TimeoutExpired:
                    pass
            cpu, memory = windows_usage(process)
            if memory is not None:
                peak = max(peak or 0, memory)
        code = process.wait()
    elapsed = time.perf_counter() - start
    matches = SUMMARY.findall(log.read_text(encoding='utf-8', errors='replace'))
    checks, failed = map(int, matches[0]) if len(matches) == 1 else (0, 1)
    if code != 0 or checks == 0:
        failed = max(1, failed)
    return dict(name=name, seconds=elapsed, cpu_seconds=cpu,
                cpu_percent=(100 * cpu / elapsed if cpu is not None and elapsed else None),
                peak_working_set_bytes=peak, checks=checks,
                failed=failed, exit_code=code, log=str(log))


def is_asan_startup_failure(result, name):
    if not result['failed'] or result['exit_code'] == 0 or result['checks'] != 0:
        return False
    output = Path(result['log']).read_text(encoding='utf-8', errors='replace')
    return (f'START {name}' not in output.splitlines()
            and ASAN_STARTUP_AV.search(output) is not None
            and 'SUMMARY: AddressSanitizer: access-violation (<unknown module>)' in output)


def run_test(exe, root, name, directory, asan=False):
    work = directory / name
    result = run_attempt(exe, root, name, work)
    if asan and is_asan_startup_failure(result, name):
        # Retry exactly once, only when ASan failed before the test started.
        # Never retry assertion failures, in-test sanitizer errors, or ordinary
        # crashes. Keep the original result and log for CI diagnostics.
        print(f'RETRY {name}: ASan startup access violation before test entry', flush=True)
        result['output'] = Path(result['log']).read_text(encoding='utf-8', errors='replace')
        print(result['output'], flush=True)
        first = result
        result = run_attempt(exe, root, name, work / 'startup-retry')
        result['startup_retries'] = 1
        result['first_attempt'] = first
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('exe', type=Path)
    parser.add_argument('root', type=Path)
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--filter', default='')
    parser.add_argument('--asan', action='store_true')
    parser.add_argument('--history', required=True, type=Path)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error('workers must be positive')
    exe, root = args.exe.resolve(), args.root.resolve()
    names = subprocess.check_output([str(exe), '--list'], text=True).splitlines()
    if len(set(names)) != len(names) or any(not re.fullmatch(r'\w+', n) for n in names):
        raise RuntimeError('invalid or duplicate test registry')
    names = [name for name in names if args.filter in name]
    if not names:
        return 2
    args.history.parent.mkdir(parents=True, exist_ok=True)
    try:
        history = json.loads(args.history.read_text()) if args.history.exists() else {}
    except (OSError, ValueError):
        print('Timing history unavailable; using registry order', flush=True)
        history = {}
    # A cold run starts with the measured baseline estimates; each successful
    # run replaces them with actual timings for this machine/configuration.
    try:
        seed = json.loads(Path(__file__).with_name('test-timing-seed.json').read_text())
    except (OSError, ValueError):
        seed = {}
    names.sort(key=lambda name: history.get(name, {}).get('seconds', seed.get(name, 0)), reverse=True)
    directory = Path(tempfile.mkdtemp(prefix=exe.stem + '-', dir=args.history.parent)).resolve()
    results = []
    start = time.perf_counter()
    print(f'{len(names)} tests, {args.workers} workers; logs: {directory}', flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        def execute(name):
            print(f'START {name}', flush=True)
            return run_test(exe, root, name, directory, args.asan)

        pending = {pool.submit(execute, name): name for name in names}
        for future in concurrent.futures.as_completed(pending):
            name = pending[future]
            try:
                result = future.result()
            except Exception as error:
                print(f'FAILED {name}: {error}', flush=True)
                result = dict(name=name, seconds=0, checks=0, failed=1, exit_code=-1)
            results.append(result)
            print(f"[{len(results)}/{len(names)}] {name}: {result['seconds']:.2f}s, "
                  f"{result['checks']} checks, {result['failed']} failed", flush=True)
            if result['failed'] and 'log' in result:
                print(Path(result['log']).read_text(encoding='utf-8', errors='replace'), flush=True)
    report = dict(seconds=time.perf_counter() - start, workers=args.workers, tests=results)
    (directory / 'results.json').write_text(json.dumps(report, indent=2))
    history.update({r['name']: r for r in results if not r['failed']})
    temporary = args.history.with_suffix('.tmp')
    temporary.write_text(json.dumps(history, indent=2))
    temporary.replace(args.history)
    failed = sum(r['failed'] for r in results)
    print(f"{len(results)} tests, {sum(r['checks'] for r in results)} checks, {failed} failed "
          f"({report['seconds']:.2f}s)", flush=True)
    return int(bool(failed))


if __name__ == '__main__':
    raise SystemExit(main())
