"""Create and verify the modules of a clean, fully tested CI build."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


CONFIGURATION = 'windows-2022;x86;Release;v143;WindowsSDK=10.0;normal+asan;clean;v1'
MODULES = ('OV', 'ET', 'SRB', 'LCC', 'LC39', 'MLP', 'CT', 'DragChute', 'XenonLights',
           'Centaur', 'IUS_SRM1', 'IUS_SRM2', 'OBSS', 'SLC6', 'HST')
PLUGINS = ('Keyboard', 'MDU')


def required_modules(root):
    modules = [f'SSV_{name}.dll' for name in MODULES
               if name != 'HST' or (root / 'Orbitersdk/Space Shuttle Vessel/HST/SSV_HST_2017.vcxproj').is_file()]
    for name in PLUGINS:
        if ((root / f'Orbitersdk/Space Shuttle Vessel/{name}/SSV_{name}_2017.vcxproj').is_file() or
                (root / f'Orbitersdk/Space Shuttle Vessel/External{name}/SSV_{name}_2017.vcxproj').is_file() or
                (root / f'Modules/Plugin/SSV_{name}.dll').is_file()):
            modules.append(f'Plugin/SSV_{name}.dll')
    return modules


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def create(root, artifact, sha):
    artifact.mkdir(parents=True, exist_ok=True)
    files = {}
    for name in required_modules(root):
        target = artifact / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / 'Modules' / name, target)
        files[name] = digest(target)
    (artifact / 'manifest.json').write_text(json.dumps(dict(sha=sha, configuration=CONFIGURATION,
                                                             modules=files), indent=2))


def restore(root, artifact, sha):
    manifest = json.loads((artifact / 'manifest.json').read_text())
    if manifest['sha'] != sha or manifest['configuration'] != CONFIGURATION:
        raise RuntimeError('verified build SHA or configuration differs')
    names = required_modules(root)
    if set(manifest['modules']) != set(names):
        raise RuntimeError('verified module list differs')
    if any(digest(artifact / name) != manifest['modules'][name] for name in names):
        raise RuntimeError('verified module checksum differs')
    for name in names:
        dest = root / 'Modules' / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(artifact / name, dest)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['create', 'restore'])
    parser.add_argument('artifact', type=Path)
    parser.add_argument('sha')
    args = parser.parse_args()
    (create if args.action == 'create' else restore)(Path.cwd(), args.artifact, args.sha)
