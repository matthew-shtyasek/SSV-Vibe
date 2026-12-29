"""Checks that the data files of SSV agree with each other and with the code, without starting Orbiter.

 1. meshres_*.h (group indices of the meshes in the code) against the mesh files: number of groups, and the name of the group of every index.
    A wrong index means a switch, a light or a talkback that moves or lights another part, or nothing.
 2. meshes referenced by meshres headers or the meshres MSBuild project (including before header generation): the vertex and triangle counts agree with the file, the triangles use existing vertices, there are no NaN values,
    and the textures that the meshes name exist in Textures.
 3. the scenarios: the blocks BEGIN_ and END_ are balanced, and a running APU has a speed that a running APU can have (the limits of the controller are
    read from APUModel.h; the code takes another value with a warning in Orbiter.log, and a state saved with an impossible speed tripped the controller).

Usage: python tools/check-data.py          (exit code 1 if there are errors; warnings do not change it)
"""
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
SRC = os.path.join(ROOT, 'Orbitersdk', 'Space Shuttle Vessel')
MESHES = os.path.join(ROOT, 'Meshes')
TEXTURES = os.path.join(ROOT, 'Textures')
SCENARIOS = os.path.join(ROOT, 'Scenarios')

errors = []
warnings = []
stats = {'headers': 0, 'groups': 0, 'meshes': 0, 'scenarios': 0}


def index_files(folder, ext):
    found = {}
    for dp, dn, fn in os.walk(folder):
        for f in fn:
            if f.lower().endswith(ext):
                found.setdefault(f.lower(), os.path.join(dp, f))
    return found


def parse_mesh(path):
    """Returns (list of groups, list of texture names). Group: dict(label, nv, nt, vertices, triangles)."""
    with open(path, encoding='latin-1') as f:
        lines = f.read().split('\n')
    groups = []
    textures = []
    i = 0
    cur = None
    in_textures = 0
    while i < len(lines):
        l = lines[i].strip()
        if l.startswith('LABEL'):
            cur = {'label': l.split(None, 1)[1].strip() if len(l.split(None, 1)) > 1 else ''}
            groups.append(cur)
        elif l.startswith('GEOM') and cur is not None:
            parts = l.split()
            nv = int(parts[1])
            nt = int(parts[2])
            cur['nv'] = nv
            cur['nt'] = nt
            cur['v'] = lines[i + 1:i + 1 + nv]
            cur['t'] = lines[i + 1 + nv:i + 1 + nv + nt]
            i += nv + nt
        elif l.startswith('TEXTURES'):
            in_textures = int(l.split()[1])
        elif in_textures > 0 and l:
            textures.append(l)
            in_textures -= 1
        i += 1
    return groups, textures


def check_meshres(textures_index, mesh_index):
    checked = set()
    for dp, dn, fn in os.walk(SRC):
        for f in fn:
            if not (f.lower().startswith('meshres') and f.lower().endswith('.h')):
                continue
            path = os.path.join(dp, f)
            text = open(path, encoding='latin-1').read()
            m = re.search(r'Input file:\s*(\S+\.msh)', text)
            n = re.search(r'NUMGRP_\w+\s*=\s*(\d+)', text)
            if not m or not n:
                continue
            meshname = m.group(1).lower()
            expected = {}
            for g in re.finditer(r'GRP_(\w+?)\s*=\s*(\d+);\s*//(.*)', text):
                expected[int(g.group(2))] = g.group(3).strip()
            if meshname not in mesh_index:
                warnings.append('%s: the mesh %s was not found' % (f, meshname))
                continue
            meshpath = mesh_index[meshname]
            stats['headers'] += 1
            stats['groups'] += len(expected)
            groups, textures = parse_mesh(meshpath)
            numgrp = int(n.group(1))
            if len(groups) != numgrp:
                errors.append('%s: NUMGRP is %d but %s has %d groups' % (f, numgrp, os.path.basename(meshpath), len(groups)))
            for idx, label in expected.items():
                if idx >= len(groups):
                    errors.append('%s: the group %d (%s) does not exist in %s' % (f, idx, label, os.path.basename(meshpath)))
                elif groups[idx]['label'] != label:
                    errors.append('%s: the group %d is "%s" in the header and "%s" in %s' % (f, idx, label, groups[idx]['label'], os.path.basename(meshpath)))
            # the groups of the mesh that the header does not name are only informative
            key = os.path.normcase(os.path.abspath(meshpath))
            if key not in checked:
                checked.add(key)
                stats['meshes'] += 1
                check_mesh(meshpath, groups, textures, textures_index)
    return checked


def check_mesh_project(project, textures_index, checked):
    """Check declared mesh inputs even on a clean checkout before meshres generation."""
    for item in ET.parse(project).findall('.//{*}CustomBuild'):
        source = item.attrib.get('Include', '')
        if not source.lower().endswith('.msh'):
            continue
        meshpath = os.path.abspath(os.path.join(os.path.dirname(project), source.replace('\\', os.sep)))
        key = os.path.normcase(meshpath)
        if key in checked:
            continue
        if not os.path.isfile(meshpath):
            errors.append('%s: mesh input %s was not found' % (os.path.basename(project), source))
            continue
        checked.add(key)
        stats['meshes'] += 1
        groups, textures = parse_mesh(meshpath)
        check_mesh(meshpath, groups, textures, textures_index)


def check_fdf_page_holes(filename, groups):
    """Check both physical paper formats after Blender export, in paper coordinates."""
    width, height = (.1524,.2032) if '_small' in filename else (.2159,.2794)
    for group in groups:
        label = group['label'].split('.')[0]
        if label not in ('visible_procedure_leaf','title_cover','turning_leaf_small','turning_leaf_large','turning_leaf_reverse_small','turning_leaf_reverse_large'):
            continue
        vertices = [tuple(float(line.split()[j]) for j in (0,2)) for line in group['v']]
        triangles = [tuple(vertices[int(j)] for j in line.split()[:3]) for line in group['t']]
        def covered(x,y):
            for a,b,c in triangles:
                den = (b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
                if abs(den) < 1e-14:
                    continue
                u = ((b[1]-c[1])*(x-c[0])+(c[0]-b[0])*(y-c[1]))/den
                v = ((c[1]-a[1])*(x-c[0])+(a[0]-c[0])*(y-c[1]))/den
                if min(u,v,1-u-v) >= -1e-8:
                    return True
            return False
        for y in (-height*.354,0,height*.354):
            if covered(-width/2+.011,y):
                errors.append(f'{filename}: missing punched hole in {label}')
        # A stale small-format hole inside a large-format procedure is exactly
        # the physical-acceptance defect. The entire text margin must be solid.
        if '_large' in filename:
            for y in (-.072,0,.072):
                if not covered(-.1524/2+.011,y):
                    errors.append(f'{filename}: misplaced small-format hole in {label}')


def check_mesh(path, groups, textures, textures_index):
    name = os.path.basename(path)
    for g in groups:
        if 'nv' not in g:
            continue
        if len(g['v']) != g['nv'] or len(g['t']) != g['nt']:
            errors.append('%s: the group %s has a vertex or triangle count that does not agree with the file' % (name, g['label']))
            continue
        for line in g['v']:
            for tok in line.split()[:8]:
                try:
                    v = float(tok)
                except ValueError:
                    errors.append('%s: the group %s has a vertex that is not a number' % (name, g['label']))
                    break
                if math.isnan(v) or math.isinf(v):
                    errors.append('%s: the group %s has a NaN vertex' % (name, g['label']))
                    break
        for line in g['t']:
            try:
                idx = [int(x) for x in line.split()[:3]]
            except ValueError:
                errors.append('%s: the group %s has a bad triangle' % (name, g['label']))
                break
            if len(idx) != 3 or min(idx) < 0 or max(idx) >= g['nv']:
                errors.append('%s: the group %s has a triangle with a vertex that does not exist' % (name, g['label']))
                break
    for t in textures:
        t = re.sub(r'(\.\w+)\s+[A-Za-z]+\s*$', r'\1', t)# the flags after the name (D: a dynamic texture of Orbiter) are not a part of the file name
        base = os.path.basename(t.replace('\\', '/')).lower()
        if base not in textures_index:
            warnings.append('%s: the texture %s was not found in Textures' % (name, t))


def apu_speed_limits():
    """Underspeed and overspeed limits [%] of the controller of the APU, from the model of the code."""
    text = open(os.path.join(SRC, 'OV', 'APUModel.h'), encoding='latin-1').read()
    under = re.search(r'UNDERSPEED_PCT\s*=\s*([0-9.]+)', text)
    over = re.search(r'OVERSPEED_PCT\s*=\s*([0-9.]+)', text)
    if not under or not over:
        errors.append('OV/APUModel.h: UNDERSPEED_PCT or OVERSPEED_PCT was not found')
        return None
    return float(under.group(1)), float(over.group(1))


def check_scenarios():
    limits = apu_speed_limits()
    for dp, dn, fn in os.walk(SCENARIOS):
        for f in fn:
            if not f.lower().endswith('.scn'):
                continue
            path = os.path.join(dp, f)
            stats['scenarios'] += 1
            stack = []
            apu = None
            for n, line in enumerate(open(path, encoding='latin-1').read().split('\n'), 1):
                l = line.strip()
                if limits:
                    m = re.match(r'@SUBSYSTEM (APU\d)$', l)
                    if m:
                        apu = {'name': m.group(1), 'state': None}
                    elif l.startswith('@ENDSUBSYSTEM'):
                        apu = None
                    elif apu is not None:
                        ms = re.match(r'State\s+(\d+)', l)
                        if ms:
                            apu['state'] = int(ms.group(1))
                        mv = re.match(r'Speed\s+([-0-9.eE+]+)', l)
                        if mv and apu['state'] in (1, 2) and not (limits[0] <= float(mv.group(1)) <= limits[1]):
                            errors.append('%s:%d: %s runs at the speed %s%% (limits of the controller %g to %g%%)' % (os.path.relpath(path, ROOT), n, apu['name'], mv.group(1), limits[0], limits[1]))
                if l.startswith('BEGIN_'):
                    stack.append(l[6:].split()[0] if l[6:].split() else '')
                elif l.startswith('END_'):
                    name = l[4:].split()[0] if l[4:].split() else ''
                    if not stack or stack[-1] != name:
                        errors.append('%s:%d: END_%s without BEGIN_%s' % (os.path.relpath(path, ROOT), n, name, name))
                        stack = []
                        break
                    stack.pop()
            if stack:
                errors.append('%s: BEGIN_%s is not closed' % (os.path.relpath(path, ROOT), stack[-1]))


def check_cabin_lighting():
    """The table of the panels of the cabin lighting (made from the materials of the panel meshes) must agree with the meshes."""
    import importlib.util
    path = os.path.join(ROOT, 'tools', 'gen-cabin-lighting-data.py')
    if not os.path.exists(path):
        return
    spec = importlib.util.spec_from_file_location('gen_cabin_lighting_data', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    target = os.path.join(ROOT, 'Orbitersdk', 'Space Shuttle Vessel', 'OV', 'CabinLightingData.h')
    have = open(target, 'rb').read().decode('latin-1').replace(chr(13) + chr(10), chr(10)) if os.path.exists(target) else ''
    if have != mod.render(mod.build(ROOT)):
        errors.append('OV/CabinLightingData.h does not agree with the panel meshes: run tools/gen-cabin-lighting-data.py')


def main():
    textures_index = index_files(TEXTURES, '.dds')
    textures_index.update(index_files(TEXTURES, '.bmp'))
    textures_index.update(index_files(TEXTURES, '.tga'))
    mesh_index = index_files(MESHES, '.msh')
    checked = check_meshres(textures_index, mesh_index)
    check_mesh_project(os.path.join(SRC, "utils", "meshres", "meshres.vcxproj"), textures_index, checked)
    for filename in sorted(os.listdir(os.path.join(MESHES, 'SSV', 'FDF'))):
        path = os.path.join(MESHES, 'SSV', 'FDF', filename)
        if filename.endswith('.msh'):
            groups, textures = parse_mesh(path)
            check_mesh(path, groups, textures, textures_index)
            stats['meshes'] += 1
            if filename.startswith(('open_', 'closed_', 'leaf_')):
                labels = {group['label'].split('.')[0] for group in groups}
                required = {'visible_procedure_leaf'} if filename.startswith('open_') else {'title_cover'} if filename.startswith('closed_') else set()
                if not required.issubset(labels) or (filename.startswith('leaf_') and len(groups) != 2):
                    errors.append(filename + ': missing physical page geometry')
                if filename.startswith(('open_', 'closed_')) and not all(groups[14+i]['label'].startswith('divider_') for i in range(4)):
                    errors.append(filename + ': divider group indices changed')
                check_fdf_page_holes(filename, groups)
    check_scenarios()
    check_cabin_lighting()
    for w in warnings:
        print('warning: ' + w)
    for e in errors:
        print('ERROR: ' + e)
    print('checked: %(headers)d headers of meshes (%(groups)d group names), %(meshes)d meshes, %(scenarios)d scenarios' % stats)
    print('%d error(s), %d warning(s)' % (len(errors), len(warnings)))
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
