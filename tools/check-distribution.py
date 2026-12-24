"""Verify mandatory public documentation and interactive-checklist assets in a stage or ZIP."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

ROOT = Path(__file__).resolve().parent.parent


def required_paths(root):
    manifest = json.loads((root / 'tools/distribution-content.json').read_text(encoding='utf-8'))
    paths = manifest['documentation'] + manifest['checklist_resources']
    if len(paths) != len(set(paths)) or not manifest['documentation'] or not manifest['checklist_resources']:
        raise ValueError('Invalid distribution content manifest')
    managed = ('Doc/SSV/', 'Textures/SSV/ChecklistMFD/')
    actual = {file.relative_to(root).as_posix() for folder in managed
              for file in (root / folder).rglob('*') if file.is_file()}
    unexpected = actual - set(paths)
    if unexpected:
        raise ValueError(f'Unlisted distribution resources: {sorted(unexpected)}')
    return paths


def verify(destination, root=ROOT):
    paths = required_paths(root)
    expected = {}
    for path in paths:
        source = root / path
        if not source.is_file():
            raise ValueError(f'Missing source file: {path}')
        expected[path] = hashlib.sha256(source.read_bytes()).digest()
    if destination.is_dir():
        for path, digest in expected.items():
            file = destination / path
            if not file.is_file() or hashlib.sha256(file.read_bytes()).digest() != digest:
                raise ValueError(f'Missing or changed distribution file: {path}')
    else:
        with zipfile.ZipFile(destination) as archive:
            entries = archive.namelist()
            unexpected = {path for path in entries if path.startswith(('Doc/SSV/', 'Textures/SSV/ChecklistMFD/'))
                          and not path.endswith('/')} - set(paths)
            if unexpected:
                raise ValueError(f'Unlisted archive resources: {sorted(unexpected)}')
            for path, digest in expected.items():
                if entries.count(path) != 1 or hashlib.sha256(archive.read(path)).digest() != digest:
                    raise ValueError(f'Missing, duplicate or changed archive file: {path}')
    return len(paths)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    try:
        count = verify(args.destination)
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as error:
        print(f'Distribution verification failed: {error}', file=sys.stderr)
        return 1
    print(f'Verified {count} mandatory documentation and checklist resource files')
    return 0


if __name__ == '__main__':
    sys.exit(main())
