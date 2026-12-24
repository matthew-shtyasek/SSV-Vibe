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
    with Path(os.environ['GITHUB_OUTPUT']).open('a', encoding='utf-8') as output:
        for name, value in {'suite': suite, 'full': str(full).lower(),
                            'release': str(release).lower(), 'version': version}.items():
            print(f'{name}={value}', file=output)


if __name__ == '__main__':
    main()
