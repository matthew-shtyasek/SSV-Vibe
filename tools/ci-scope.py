"""Conservative CI selection. Unknown or shared inputs require both suites."""
import os
import json
from pathlib import Path
import re
import subprocess
import urllib.parse
import urllib.request


def git(*args):
    return subprocess.check_output(['git', *args], text=True).strip()


def select(paths):
    suites = set()
    for path in paths:
        if path == 'Orbitersdk/Space Shuttle Vessel/tests/rms_math_tests.cpp':
            suites.add('math')
        elif path.startswith('Orbitersdk/Space Shuttle Vessel/tests/harness/'):
            suites.add('harness')
        elif path in {'AGENTS.md', 'BUILDING.md', 'ROADMAP_RU.md', 'DEV_BUILD.md', 'DEV_BUILD_RU.md', 'README.md', 'tools/flight-report.py'}:
            continue
        else:
            return 'all'
    return 'all' if len(suites) > 1 else next(iter(suites), 'none')


def validated_base():
    """Use a successful ancestor, not a possibly cancelled previous push."""
    branch = os.environ['GITHUB_REF'].removeprefix('refs/heads/')
    query = urllib.parse.urlencode(dict(branch=branch, status='success', event='push', per_page=30))
    url = f"{os.environ['GITHUB_API_URL']}/repos/{os.environ['GITHUB_REPOSITORY']}/actions/workflows/build.yml/runs?{query}"
    try:
        request = urllib.request.Request(url, headers={'Authorization': f"Bearer {os.environ['GH_TOKEN']}", 'Accept': 'application/vnd.github+json'})
        with urllib.request.urlopen(request, timeout=20) as response:
            runs = json.load(response)['workflow_runs']
        for run in runs:
            sha = run['head_sha']
            if subprocess.run(['git', 'merge-base', '--is-ancestor', sha, 'HEAD']).returncode == 0:
                return sha
    except (OSError, KeyError, ValueError):
        pass
    return ''


def api_get(path):
    url = f"{os.environ['GITHUB_API_URL']}/repos/{os.environ['GITHUB_REPOSITORY']}/{path}"
    request = urllib.request.Request(url, headers={'Authorization': f"Bearer {os.environ['GH_TOKEN']}", 'Accept': 'application/vnd.github+json'})
    with urllib.request.urlopen(request, timeout=20) as response:
        return json.load(response)


def verified_run(sha):
    """Only reuse a successful same-SHA workflow with both required jobs and an immutable artifact."""
    try:
        query = urllib.parse.urlencode(dict(head_sha=sha, status='success', per_page=20))
        runs = api_get(f'actions/workflows/build.yml/runs?{query}')['workflow_runs']
        for run in runs:
            if run['head_sha'] != sha or run['event'] not in {'push', 'workflow_dispatch'} or run['conclusion'] != 'success':
                continue
            run_id = run['id']
            jobs = api_get(f'actions/runs/{run_id}/jobs?per_page=100')['jobs']
            successful = {job['name'] for job in jobs if job['conclusion'] == 'success'}
            if not {'build', 'asan'} <= successful:
                continue
            artifacts = api_get(f'actions/runs/{run_id}/artifacts?per_page=100')['artifacts']
            if any(a['name'] == f'verified-modules-v1-{sha}' and not a['expired'] for a in artifacts):
                return str(run_id)
    except (OSError, KeyError, ValueError):
        pass
    return ''


def main():
    ref = os.environ['GITHUB_REF']
    event = os.environ['GITHUB_EVENT_NAME']
    version = ref.removeprefix('refs/tags/') if ref.startswith('refs/tags/') else os.environ.get('RELEASE_TAG', '')
    release = bool(version)
    if release:
        if not re.fullmatch(r'v[0-9][A-Za-z0-9.\-]*', version):
            raise RuntimeError('invalid release tag')
        if git('rev-parse', f'refs/tags/{version}^{{commit}}') != git('rev-parse', 'HEAD'):
            raise RuntimeError('release tag does not identify this checkout')
    base = validated_base() if event == 'push' and not release else ''
    if release or event == 'workflow_dispatch' or not base or not base.strip('0'):
        suite = 'all'
    else:
        try:
            # Include old paths for renames and deletions as well.
            suite = select(git('diff', '--name-only', '--no-renames', base, 'HEAD').splitlines())
        except subprocess.CalledProcessError:
            suite = 'all'
    full = suite == 'all'
    commit = git('rev-parse', 'HEAD')
    reuse = verified_run(commit) if release and os.environ.get('FORCE_FULL') != 'true' else ''
    with Path(os.environ['GITHUB_OUTPUT']).open('a', encoding='utf-8') as output:
        for name, value in {'suite': suite, 'full': str(full).lower(),
                            'release': str(release).lower(), 'version': version, 'reuse': reuse,
                            'commit': commit}.items():
            print(f'{name}={value}', file=output)


if __name__ == '__main__':
    main()
