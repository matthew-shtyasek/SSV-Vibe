"""Generate physical FDF cockpit meshes from Blender and the slot layout.

Run with Blender -b --python tools/gen-fdf-vc.py. Source placement coordinates
are in Config/SSV/FDF/layout.json (Orbiter VC coordinates). Outputs are original
Blender-modeled meshes with independent page, moving leaf and mounting hardware.
"""
import json
import math
import os
from pathlib import Path
import bpy
from mathutils import Vector, Matrix

ROOT = Path(__file__).resolve().parent.parent
LAYOUT = json.loads((ROOT / 'Config/SSV/FDF/layout.json').read_text())
OUT = ROOT / 'Meshes/SSV/FDF'
PREVIEW = ROOT / 'build/fdf-models'
SIZES = {'small': (.1524, .2032), 'large': (.2159, .2794)}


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


def surface(name, width, height, z, mat, uv_width=1, uv_height=1, curved=False):
    # One low-poly visible sheet, slightly curved near its binding edge.
    cols, rows = 8, 8
    vertices, uv, faces = [], [], []
    for r in range(rows):
        v = r / (rows - 1)
        for c in range(cols):
            u = c / (cols - 1)
            bow = .00055 * v ** 4 if curved else 0
            vertices.append(((u - .5) * width, (v - .5) * height, z + bow))
            uv.append((u * uv_width, 1 - (1 - v) * uv_height))
    for r in range(rows - 1):
        for c in range(cols - 1):
            a = r * cols + c
            faces.append((a, a + 1, a + cols + 1, a + cols))
    if curved:
        faces += [tuple(reversed(face)) for face in faces]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    layer = mesh.uv_layers.new(name='Print')
    for loop in mesh.loops:
        layer.data[loop.index].uv = uv[loop.vertex_index]
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    mesh.materials.append(mat)
    return obj


def ring(name, x, y, z, mat):
    bpy.ops.mesh.primitive_torus_add(major_segments=24, minor_segments=8,
                                    location=(x,y,z), rotation=(0,math.pi/2,0),
                                    major_radius=.0055, minor_radius=.0008)
    obj = bpy.context.object
    obj.name = name
    obj.data.materials.append(mat)
    for face in obj.data.polygons:
        face.use_smooth = True
    return obj


def cord(name, points, mat):
    curve = bpy.data.curves.new(name, 'CURVE')
    curve.dimensions = '3D'
    curve.bevel_depth = .00135
    curve.bevel_resolution = 2
    spline = curve.splines.new('BEZIER')
    spline.bezier_points.add(len(points)-1)
    for p, xyz in zip(spline.bezier_points, points):
        p.co = xyz
        p.handle_left_type = p.handle_right_type = 'AUTO'
    obj = bpy.data.objects.new(name, curve)
    bpy.context.collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj


def move(objects, basis, origin):
    transform = basis.to_4x4()
    transform.translation = origin
    for obj in objects:
        obj.matrix_world = transform @ obj.matrix_world


def export_mesh(path, objects, textures):
    deps = bpy.context.evaluated_depsgraph_get()
    mats, groups = [], []
    for obj in objects:
        evaluated = obj.evaluated_get(deps)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        mat = obj.data.materials[0]
        if mat not in mats:
            mats.append(mat)
        tex = obj.get('fdf_texture', 0)
        uv_layer = mesh.uv_layers.get('Print')
        verts, indices, tris = [], {}, []
        for triangle in mesh.loop_triangles:
            tri = []
            for li in reversed(triangle.loops):
                vertex = mesh.vertices[mesh.loops[li].vertex_index]
                p = evaluated.matrix_world @ vertex.co
                n = (evaluated.matrix_world.to_3x3() @ mesh.corner_normals[li].vector).normalized()
                uv = uv_layer.data[li].uv if uv_layer else (0,1)
                row = tuple(round(v,7) for v in (p.x,p.z,p.y,n.x,n.z,n.y,uv[0],1-uv[1]))
                if row not in indices:
                    indices[row] = len(verts)
                    verts.append(row)
                tri.append(indices[row])
            tris.append(tri)
        groups.append((obj.name, mats.index(mat)+1, tex, verts, tris))
        evaluated.to_mesh_clear()
    lines = ['MSHX1', f'GROUPS {len(groups)}']
    for name, mi, ti, verts, tris in groups:
        lines += [f'LABEL {name}', f'MATERIAL {mi}', f'TEXTURE {ti}', f'GEOM {len(verts)} {len(tris)}']
        lines += [' '.join(f'{v:.7f}' for v in row) for row in verts]
        lines += [' '.join(str(i) for i in tri) for tri in tris]
    lines += [f'MATERIALS {len(mats)}'] + [m.name for m in mats]
    for mat in mats:
        rgb = ' '.join(f'{v:.5f}' for v in mat.diffuse_color[:3])
        lines += [f'MATERIAL {mat.name}', f'{rgb} 1', f'{rgb} 1', '0.04 0.04 0.04 1 32', '0.1 0.1 0.1 1']
    lines += [f'TEXTURES {len(textures)}'] + textures
    path.write_text('\n'.join(lines)+'\n', encoding='ascii')


def book(slot, size, mats):
    card,paper,side,metal,tab,printmat = mats
    width,height = SIZES[size]
    uv_width = .75 if size == 'small' else 791/1024
    objects = [box('back_card',(0,0,.001),(width,height,.002),card),
               box('paper_block',(0,0,.005),(width-.002,height-.002,.006),paper)]
    # These are fixed group indices 2 and 3 for the page and animated leaf.
    base = surface('page_base',width-.002,height-.002,.0083,printmat,uv_width)
    leaf = surface('page_leaf',width-.002,height-.002,.0087,printmat,uv_width,curved=True)
    base['fdf_texture'], leaf['fdf_texture'] = 1,2
    objects += [base,leaf]
    for i in range(1,5):
        objects.append(box(f'page_edge_{i}',(0,0,.002+i*.0012),(width-.0018,height-.0018,.00009),side,.00002))
    for i in range(5):
        objects.append(box(f'tab_{i}',(width/2-.002,height/2-.024-i*.030,.003+i*.0006),(.0127,.0254,.0005),tab,.0001))
    for i,x in enumerate((-.30*width,0,.30*width)):
        objects.append(ring(f'ring_{i}',x,height/2-.006,.007,metal))
    basis, origin = frame(slot['center'],slot['normal'])
    max_height = SIZES[slot['format']][1]
    origin += basis @ Vector((0,(max_height-height)/2,0))
    move(objects,basis,origin)
    return objects


def clamp(slot,mats):
    velcro,gold,dark = mats
    h = SIZES[slot['format']][1]
    objects = [box('velcro_pad',(0,h/2,.0005),(.056,.026,.004),velcro),
               box('clip_body',(0,h/2-.009,.006),(.046,.026,.006),gold),
               box('clip_jaw',(0,h/2-.017,.009),(.043,.008,.003),gold)]
    objects.append(cord('safety_tether',((.025,h/2,.008),(.050,h/2+.033,.012),(.073,h/2+.04,.003)),dark))
    objects.append(box('tether_pad',(.073,h/2+.04,.001),(.024,.024,.004),velcro))
    basis,origin = frame(slot['center'],slot['normal'])
    move(objects,basis,origin)
    return objects


def storage(container,index,mats):
    card,printmat,fabric,edge = mats
    count = container['count']
    width,height,spacing = (LAYOUT['spine'][k] for k in ('width','height','spacing'))
    # From the observer, the long book spine runs along the seat.
    position = list(container['center'])
    position[0] += (index-(count-1)/2)*spacing
    position[1] += .025
    objects = [box('stowed_document',(0,0,-.013),(width,height,.026),card)]
    label = surface('spine_label',width-.004,height-.002,.0005,printmat,1,.3125)
    label['fdf_texture'] = 1
    objects.append(label)
    basis,origin = frame(position,(0,1,0),(1,0,0))
    move(objects,basis,origin)
    return objects


def bags(container,mats):
    fabric,edge = mats
    count = container['count']
    length = LAYOUT['spine']['width']+.03
    width = count*LAYOUT['spine']['spacing']+.018
    objects = [box('bag_base',(0,0,-.034),(length,width,.038),fabric,.004),
               box('bag_lip_left',(0,-width/2+.003,-.008),(length,.006,.035),fabric,.002),
               box('bag_lip_right',(0,width/2-.003,-.008),(length,.006,.035),fabric,.002),
               box('bag_seam',(0,-width/2+.001,.005),(length,.004,.003),edge,.001),
               box('bag_side_a',(-length/2+.003,0,-.008),(.006,width,.035),fabric,.002),
               box('bag_side_b',(length/2-.003,0,-.008),(.006,width,.035),fabric,.002)]
    basis,origin = frame(container['center'],(0,1,0),(1,0,0))
    move(objects,basis,origin)
    return objects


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


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    PREVIEW.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    card=material('White_card',(.83,.82,.77))
    paper=material('Paper_block',(.91,.9,.86))
    edge=material('Paper_edge',(.71,.70,.65))
    metal=material('Ring_metal',(.45,.44,.41),.8,.26)
    tab=material('Tab_stock',(.34,.48,.30))
    printmat=material('Printed_page',(.95,.94,.89))
    gold=material('Book_clip',(.57,.40,.09),.65,.3)
    velcro=material('Blue_velcro',(.18,.32,.40))
    dark=material('Tether',(.09,.08,.07))
    fabric=material('Nomex_bag',(.48,.45,.36))
    placeholder=[r'SSV\FDF\blank.dds',r'SSV\FDF\turn.dds']
    visible_print=[]
    sample_root=ROOT/'build/fdf-runtime-pages/STS-31'
    sample_manifest=sample_root/'runtime.json'
    samples=json.loads(sample_manifest.read_text())['books'] if sample_manifest.exists() else []
    for slot in LAYOUT['mounts']:
        objects=clamp(slot,(velcro,gold,dark))
        export_mesh(OUT/f"clip_{slot['id']}.msh",objects,[])
        for size in ('small','large') if slot['format']=='large' else ('small',):
            objects=book(slot,size,(card,paper,edge,metal,tab,printmat))
            export_mesh(OUT/f"book_{slot['id']}_{size}.msh",objects,placeholder)
            if size != slot['format']:
                for obj in objects:
                    obj.hide_render=True
                    obj.hide_set(True)
            else:
                choices=[entry for entry in samples if entry['format']==size]
                if choices:
                    chosen=choices[len(visible_print)//2 % len(choices)]
                    visible_print.extend((obj,sample_root/chosen['pages'][2]['asset']) for obj in objects[2:4])
    bag_objects=[]
    for container in LAYOUT['containers']:
        bag_objects.extend(bags(container,(fabric,edge)))
        for index in range(container['count']):
            objects=storage(container,index,(card,printmat,fabric,edge))
            export_mesh(OUT/f"store_{container['id']}_{index}.msh",objects,placeholder[:1])
            if len(bag_objects)//6*3-3+index < len(samples):
                sample=samples[len(bag_objects)//6*3-3+index]
                visible_print.append((objects[1],sample_root/sample['spine']))
            else:
                for obj in objects: obj.hide_render=True
    export_mesh(OUT/'containers.msh',bag_objects,[])

    # Preview the real modeled virtual cockpit, not an empty mathematical scene.
    cache={}
    for name in ('VC','panelF7','panelF6','panelF8','panelF2','panelF3','panelF4','panelF9','panelC2','panelC3',
                 'panelO1','panelO2','panelO3','panelL1','panelL2','panelR1','panelR2','panelA12A1','panelA12A2',
                 'panelA2','panelA1L','panelA1R','panelA1U','panelA7U','panelA8A1','panelA8A2','panelA8A3','panelA4'):
        import_cabin(ROOT/'Meshes/SSV/OV'/f'{name}.msh',cache)
    for obj,path in visible_print:
        obj.data.materials[0]=image_material(path,cache)
    scene=bpy.context.scene
    scene.render.engine='CYCLES'
    scene.cycles.device='CPU'
    scene.cycles.samples=12
    scene.cycles.use_denoising=True
    scene.render.resolution_x=1440
    scene.render.resolution_y=1000
    scene.render.resolution_percentage=100
    scene.world=bpy.data.worlds.new('Cabin lighting')
    scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.55
    scene.view_settings.view_transform='Standard'
    for pos in ((0,3.06,14.18),(0,3.25,12.85)):
        bpy.ops.object.light_add(type='AREA',location=orbiter(pos))
        light=bpy.context.object
        light.data.energy=15
        light.data.size=.7
        aim(light,orbiter((0,2.4,pos[2])))
    bpy.ops.object.camera_add()
    camera=bpy.context.object
    scene.camera=camera
    camera.data.lens=18
    camera.data.clip_start=.015
    views=[('CDR',(-.671,2.629,14.10),(-.30,2.66,15.10)),
           ('PLT',(.671,2.629,14.10),(.30,2.66,15.10)),
           ('CDR_OUTER',(-.671,2.629,14.10),(-1.147,2.607,14.618)),
           ('PLT_OUTER',(.671,2.629,14.10),(1.147,2.607,14.618)),
           ('STBD',(.60,2.95,13.0),(1.2,2.57,13.36)),
           ('AFT',(0,2.95,13.20),(0,3.08,12.15)),
           ('AFT_STBD',(.45,2.95,12.95),(1.028,2.77,12.68)),
           ('RMS',(-.40,3.15,12.7),(-.40,2.98,12.1)),
           ('CDR_STORE',(-.67,2.629,14.10),(-.44,1.92,14.15)),
           ('PLT_STORE',(.67,2.629,14.10),(.89,1.92,14.15))]
    for name,pos,target in views:
        if os.environ.get('FDF_PREVIEW') and name != os.environ['FDF_PREVIEW']:
            continue
        camera.location=orbiter(pos)
        aim(camera,orbiter(target))
        scene.render.filepath=str(PREVIEW/f'vc-{name}.png')
        bpy.ops.render.render(write_still=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(PREVIEW/'physical-fdf-vc.blend'))


if __name__=='__main__':
    main()
