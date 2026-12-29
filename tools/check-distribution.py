"""Verify mandatory public documentation and interactive-checklist assets in a stage or ZIP."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

ROOT = Path(__file__).resolve().parent.parent


def fdf_assets(root):
    layout_path = root / 'Config/SSV/FDF/layout.json'
    if not layout_path.is_file():
        return {}, {}
    layout = json.loads(layout_path.read_text(encoding='utf-8'))
    static = ['Config/SSV/FDF/layout.json', 'Config/SSV/FDF/clearance.json', 'Meshes/SSV/FDF/clamp.msh', 'Meshes/SSV/FDF/area_outline.msh',
              'Textures/SSV/FDF/blank.dds', 'Textures/SSV/FDF/labels_blank.dds', 'Textures/SSV/FDF/fabric.dds',
              'Sound/_CustomVesselsSounds/SSV/FDF_page.wav', 'Sound/_CustomVesselsSounds/SSV/FDF_clip.wav']
    for fmt in ('small','large'):
        static += [f'Meshes/SSV/FDF/{variant}_{fmt}.msh' for variant in ('open','closed','leaf','bookmark','tether')]
    for container in layout['containers']:
        static += [f'Meshes/SSV/FDF/{container["id"]}.msh', f'Textures/SSV/FDF/{container["id"]}.dds']
    expected_static = {path: hashlib.sha256((root / path).read_bytes()).digest() for path in static}
    expected_pages = {}
    with zipfile.ZipFile(root / 'tools/fdf-pages.zip') as archive:
        names = archive.namelist()
        if len(names) != len(set(names)):
            raise ValueError('Duplicate physical FDF archive entries')
        missions = {path.stem for path in (root / 'Doc/SSV/Checklists').glob('*.xls')}
        required = set()
        for mission in missions:
            manifest = f'{mission}/runtime.json'
            required.add(manifest)
            data = json.loads(archive.read(manifest))
            if data['schema'] != 1 or data['mission'] != mission or not data['books']:
                raise ValueError(f'Invalid physical FDF catalogue {mission}')
            books = {book['id']: book for book in data['books']}
            if len(books) != len(data['books']):
                raise ValueError(f'Duplicate physical FDF books in {mission}')
            for book in data['books']:
                required.add(f'{mission}/{book["spine"]}')
                if not 1 <= len(book['tabs']) <= 4 or len({tab['label'] for tab in book['tabs']}) != len(book['tabs']) or len({tab['page'] for tab in book['tabs']}) != len(book['tabs']) or any(not 1 <= tab['page'] < len(book['pages']) for tab in book['tabs']):
                    raise ValueError(f'Invalid divider references in {mission}')
                for page in book['pages']:
                    required.add(f'{mission}/{page["asset"]}')
                    for link in page['links']:
                        target = link['destination']
                        if target['book'] not in books or not 1 <= target['page'] < len(books[target['book']]['pages']):
                            raise ValueError(f'Unresolved physical FDF link in {mission}')
        if set(names) != required:
            raise ValueError('Physical FDF archive contents do not match its catalogues')
        for path in sorted(required):
            content = archive.read(path)
            if path.endswith('.dds') and (content[:4] != b'DDS ' or content[84:88] != b'DXT1' or len(content) != 524416):
                raise ValueError(f'Invalid physical FDF texture {path}')
            expected_pages['Textures/SSV/FDF/' + path] = hashlib.sha256(content).digest()
    return expected_static, expected_pages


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
    static, pages = fdf_assets(root)
    expected.update(static)
    if destination.resolve() != root.resolve():
        expected.update(pages)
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
    return len(expected)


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
