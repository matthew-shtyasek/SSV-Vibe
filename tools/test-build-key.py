"""Conservative content key for a successful test executable build."""
import hashlib
import json
from pathlib import Path
import sys


def key(paths, headers_only=False):
    digest = hashlib.sha256()
    extensions = {'.h', '.hpp', '.hxx', '.inl', '.inc'}
    if not headers_only:
        extensions.update({'.c', '.cpp', '.cxx', '.rsp', '.bat'})
    for path in map(Path, paths):
        files = sorted(p for p in path.rglob('*') if p.is_file() and p.suffix.lower() in extensions) if path.is_dir() else [path]
        for file in files:
            digest.update(str(file.resolve()).encode('utf-8') + b'\0')
            digest.update(hashlib.sha256(file.read_bytes()).digest())
    return digest.hexdigest()


def plan(directory, inputs, clean):
    directory = Path(directory)
    shared = key(inputs, headers_only=True)
    manifest = directory / 'objects.json'
    previous = json.loads(manifest.read_text()) if manifest.exists() and not clean else {}
    # Never trust old metadata after a partly failed compile or link.
    manifest.unlink(missing_ok=True)
    current = {}
    for group in ('sources', 'own'):
        response = directory / f'harness_{group}.rsp'
        dirty = []
        for line in response.read_text().splitlines():
            source = Path(line.strip('"'))
            obj = directory / 'harness' / (source.stem + '.obj')
            if obj.name.lower() in current:
                raise RuntimeError(f'duplicate object name: {obj.name}')
            identity = hashlib.sha256((shared + group + key([source])).encode()).hexdigest()
            current[obj.name.lower()] = identity
            if not obj.exists() or previous.get(obj.name.lower()) != identity:
                dirty.append(line)
        (directory / f'harness_{group}_dirty.rsp').write_text('\n'.join(dirty), encoding='ascii')
    (directory / 'objects-pending.json').write_text(json.dumps(current))


def toolchain(signature):
    signature = Path(signature)
    digest = hashlib.sha256(signature.read_bytes())
    for line in signature.read_text().splitlines():
        name, sep, value = line.partition('=')
        if not sep or name.upper() not in {'INCLUDE', 'LIB', 'LIBPATH'}:
            continue
        for directory in value.split(';'):
            if not directory or not Path(directory).is_dir():
                continue
            for file in sorted(Path(directory).rglob('*')):
                if file.suffix.lower() not in {'.h', '.hpp', '.inl', '.lib', '.winmd'} or not file.is_file():
                    continue
                stat = file.stat()
                digest.update(f'{file.resolve()}\0{stat.st_size}\0{stat.st_mtime_ns}\n'.encode())
    return digest.hexdigest()


if __name__ == '__main__':
    if sys.argv[1] == '--plan':
        plan(sys.argv[2], sys.argv[4:], sys.argv[3] == 'True')
    elif sys.argv[1] == '--toolchain':
        print(toolchain(sys.argv[2]))
    else:
        print(key(sys.argv[1:]))
