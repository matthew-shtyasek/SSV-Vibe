"""Shared Blender geometry and cabin import helpers for physical FDF 2.0.

The original fixed-mount FDF generator has been retired.
"""
from pathlib import Path
import bpy
from mathutils import Vector, Matrix

ROOT = Path(__file__).resolve().parent.parent


def material(name, color, metallic=0, roughness=.85):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (*color, 1)
    bsdf.inputs['Roughness'].default_value = roughness
    bsdf.inputs['Metallic'].default_value = metallic
    return mat


def orbiter(v):
    return Vector((v[0], v[2], v[1]))


def frame(center, normal, up=(0, 1, 0)):
    n = Vector(normal).normalized()
    u = (Vector(up) - n * n.dot(Vector(up))).normalized()
    r = n.cross(u).normalized()
    return Matrix((orbiter(r), orbiter(u), orbiter(n))).transposed(), orbiter(center)


def box(name, pos, dimensions, mat, bevel=.0006):
    bpy.ops.mesh.primitive_cube_add(size=1, location=pos)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    mod = obj.modifiers.new('Rounded edges', 'BEVEL')
    mod.width = min(bevel, min(dimensions) * .45)
    mod.segments = 2
    obj.modifiers.new('Weighted normals', 'WEIGHTED_NORMAL')
    obj.data.materials.append(mat)
    return obj


def image_material(path, cache):
    if path not in cache:
        m = material(path.stem, (.65,.65,.65))
        if path.exists():
            try:
                image = bpy.data.images.load(str(path),check_existing=True)
                node = m.node_tree.nodes.new('ShaderNodeTexImage')
                node.image = image
                shader = m.node_tree.nodes.get('Principled BSDF')
                m.node_tree.links.new(node.outputs['Color'],shader.inputs['Base Color'])
                m.node_tree.links.new(node.outputs['Color'],shader.inputs['Emission Color'])
                shader.inputs['Emission Strength'].default_value = .35
            except RuntimeError:
                pass
        cache[path] = m
    return cache[path]


def import_cabin(path,cache,window_only=False):
    lines = path.read_text(encoding='latin-1').splitlines()
    texture_index = next(i for i,line in enumerate(lines) if line.startswith('TEXTURES '))
    count = int(lines[texture_index].split()[1])
    textures = [ROOT / 'Textures' / line.replace('\\','/') for line in lines[texture_index+1:texture_index+1+count]]
    i = 0
    name = ''
    texture = 0
    while i < texture_index:
        line = lines[i].split()
        i += 1
        if not line:
            continue
        if line[0] == 'LABEL':
            name = ' '.join(line[1:])
        elif line[0] == 'TEXTURE':
            texture = int(line[1])
        elif line[0] == 'GEOM':
            nv,nt = map(int,line[1:3])
            if window_only and name != 'WINDOWS':
                i += nv+nt
                continue
            raw = [list(map(float,row.split()[:8])) for row in lines[i:i+nv]]
            faces = [tuple(reversed(list(map(int,row.split()[:3])))) for row in lines[i+nv:i+nv+nt]]
            i += nv+nt
            if not window_only and (not raw or max(p[2] for p in raw)<8):
                continue # local-coordinate panel variants are rendered with their installed base geometry only
            if window_only:
                raw = [[p[0],p[1]+1.41,p[2]+2.42,*p[3:]] for p in raw]
                # glass omitted from render to allow inspection of the inner surface
                continue
            mesh = bpy.data.meshes.new(name)
            mesh.from_pydata([orbiter(p[:3]) for p in raw],[],faces)
            mesh.update()
            uv = mesh.uv_layers.new(name='UV')
            for loop in mesh.loops:
                p = raw[loop.vertex_index]
                if len(p)>=8:
                    uv.data[loop.index].uv=(p[6],1-p[7])
            obj = bpy.data.objects.new(path.stem+'_'+name,mesh)
            bpy.context.collection.objects.link(obj)
            if 0 < texture <= len(textures):
                mesh.materials.append(image_material(textures[texture-1],cache))
            else:
                mesh.materials.append(image_material(Path('cabin-grey'),cache))


def aim(obj,target):
    obj.rotation_euler = (Vector(target)-obj.location).to_track_quat('-Z','Y').to_euler()
