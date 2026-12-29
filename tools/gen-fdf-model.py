"""Blender prototype of the small-format FDF, outside the virtual cockpit.

Run with Blender in background mode after gen-fdf-pages.py has rendered
STS-31 with --preview. This script uses documented book dimensions. The
three-ring arrangement and material thicknesses are engineering estimates,
pending inspection of a flown physical specimen. This is a geometry and
export prototype, not a historically verified cockpit placement.

blender -b -t 4 --python tools/gen-fdf-model.py
"""

import json
import math
from pathlib import Path

import bpy
from mathutils import Vector


ROOT = Path(__file__).resolve().parent.parent
PAGES = ROOT / 'build/fdf-pages/STS-31'
OUT = ROOT / 'build/fdf-models'
WIDTH = 0.1524
HEIGHT = 0.2032
COVER = 0.0007  # [E] unpacked card stock
LEAF = 0.00018  # [E] thickness of one physical leaf
RING_RADIUS = 0.009  # [E] until an original binder is measured
RING_WIRE = 0.0011
RING_POSITIONS = [-0.071, 0.0, 0.071]  # [E]


def material(name, color, roughness=.8, metallic=0.0, texture=None):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (*color, 1)
    bsdf.inputs['Roughness'].default_value = roughness
    bsdf.inputs['Metallic'].default_value = metallic
    if texture is not None:
        image = mat.node_tree.nodes.new('ShaderNodeTexImage')
        image.image = bpy.data.images.load(str(texture), check_existing=True)
        image.image.pack()
        mat.node_tree.links.new(image.outputs['Color'], bsdf.inputs['Base Color'])
    return mat


def assign(obj, mat, collection):
    obj.data.materials.append(mat)
    for existing in list(obj.users_collection):
        existing.objects.unlink(obj)
    collection.objects.link(obj)
    return obj


def plate(name, x, z, width, height, depth, mat, collection, bevel=.0003):
    bpy.ops.mesh.primitive_cube_add(size=1, location=(x, 0, z))
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = (width, height, depth)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    modifier = obj.modifiers.new('Soft card edges', 'BEVEL')
    modifier.width = min(bevel, depth * .4)
    modifier.segments = 3
    obj.modifiers.new('Weighted normals', 'WEIGHTED_NORMAL')
    return assign(obj, mat, collection)


def page_surface(name, center_x, z, side, mat, collection):
    """A subtle curved visible leaf; UVs follow the printed image area."""
    vertices = []
    uvs = []
    faces = []
    width = WIDTH - .008
    height = HEIGHT - .003
    columns, rows = 12, 9
    for j in range(rows):
        v = j / (rows - 1)
        y = (v - .5) * height
        for i in range(columns):
            u = i / (columns - 1)
            x = center_x + (u - .5) * width
            edge = (1 - u) if side > 0 else u
            bow = .0015 * edge ** 4 + .00006 * math.sin(v * math.tau) * (1 - edge)
            vertices.append((x, y, z + bow))
            uvs.append((u, v))
    for j in range(rows - 1):
        for i in range(columns - 1):
            a = j * columns + i
            faces.append((a, a + 1, a + columns + 1, a + columns))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    uv = mesh.uv_layers.new(name='Print')
    for polygon in mesh.polygons:
        polygon.use_smooth = True
        for loop_index in polygon.loop_indices:
            uv.data[loop_index].uv = uvs[mesh.loops[loop_index].vertex_index]
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj


def paper_block(name, x, z, thickness, mat, edge_mat, collection):
    """Use a few layered meshes for the edge, independent of leaf count."""
    plate(name, x, z + thickness / 2, WIDTH - .009, HEIGHT - .003, thickness, mat, collection)
    for layer in range(1, 7):
        layer_z = z + thickness * layer / 7
        edge = plate(f'{name}_edge_{layer}', x, layer_z, WIDTH - .0088, HEIGHT - .0028,
                     min(.00006, thickness / 15), edge_mat, collection, bevel=.00001)
        edge.location.y += .00012 * math.sin(layer * 1.8)


def rings(center_x, z, mat, collection):
    for index, y in enumerate(RING_POSITIONS):
        bpy.ops.mesh.primitive_torus_add(major_segments=40, minor_segments=10,
                                         location=(center_x, y, z), rotation=(math.pi / 2, 0, 0),
                                         major_radius=RING_RADIUS, minor_radius=RING_WIRE)
        obj = bpy.context.object
        obj.name = f'Binder_ring_{index + 1}'
        for polygon in obj.data.polygons:
            polygon.use_smooth = True
        assign(obj, mat, collection)


def tabs(center_x, z, mat, collection):
    # 1 × 0.5-inch major-tab shape from USA005466, §20.6.1.
    # [E] arrangement for generated summary sections, not a copied flight book.
    for index in range(5):
        obj = plate(f'Tab_{index + 1}', center_x + WIDTH / 2 - .003, z + index * .00012,
                    .0127, .0254, .00035, mat, collection)
        obj.location.y = HEIGHT / 2 - .027 - .032 * index


def draw_book(collection, is_open, page_count, mats):
    card, paper, edge, metal, tab, cover_print, contents, procedure = mats
    total = max(4, math.ceil((page_count - 1) / 2)) * LEAF
    gap = .005
    right = (WIDTH + gap) / 2
    if is_open:
        left = -right
        left_thickness = max(LEAF, total * .18)
        right_thickness = max(LEAF, total - left_thickness)
        for x, depth, side, texture, label in ((left, left_thickness, -1, contents, 'Left'),
                                               (right, right_thickness, 1, procedure, 'Right')):
            plate(f'{label}_back_card', x, COVER / 2, WIDTH, HEIGHT, COVER, card, collection)
            paper_block(f'{label}_pages', x, COVER, depth, paper, edge, collection)
            page_surface(f'{label}_page_print', x, COVER + depth + .00012, side, texture, collection)
        tabs(right, COVER + right_thickness * .35, tab, collection)
        rings(0, .003, metal, collection)
    else:
        plate('Back_card', right, COVER / 2, WIDTH, HEIGHT, COVER, card, collection)
        paper_block('Closed_pages', right, COVER, total, paper, edge, collection)
        tabs(right, COVER + total * .32, tab, collection)
        plate('Front_card', right, COVER + total + COVER / 2, WIDTH, HEIGHT, COVER, card, collection)
        page_surface('Front_cover_print', right, total + 2 * COVER + .00012, 1, cover_print, collection)
        rings(gap / 2, (total + 2 * COVER) / 2, metal, collection)


def export_mesh(collection, path):
    """Export evaluated Blender triangle groups in local Orbiter coordinates.

    Blender Z-up to Orbiter Y-up swaps two axes; reverse triangle winding.
    Textured print groups use the padded DDS UV region, other groups have no
    texture. The mesh remains independent of cockpit placement and animation.
    """
    depsgraph = bpy.context.evaluated_depsgraph_get()
    groups = []
    materials = []
    texture_names = []
    for obj in collection.objects:
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        mat = obj.data.materials[0]
        if mat not in materials:
            materials.append(mat)
        texture_index = 0
        textured = 'Print' in mesh.uv_layers
        if textured:
            texture = {'Cover_print': 'ASC/0000.dds', 'Contents_print': 'ASC/0001.dds',
                       'Procedure_print': 'ASC/0002.dds'}[mat.name]
            if texture not in texture_names:
                texture_names.append(texture)
            texture_index = texture_names.index(texture) + 1
        verts = []
        vertex_indices = {}
        triangles = []
        for triangle in mesh.loop_triangles:
            indices = []
            for loop_index in reversed(triangle.loops):
                vertex = mesh.vertices[mesh.loops[loop_index].vertex_index]
                position = evaluated.matrix_world @ vertex.co
                normal = evaluated.matrix_world.to_3x3() @ mesh.corner_normals[loop_index].vector
                normal.normalize()
                if textured:
                    uv = mesh.uv_layers['Print'].data[loop_index].uv
                    u, v = uv.x * .75, 1 - uv.y
                else:
                    u = v = 0
                values = tuple(round(value, 7) for value in (position.x, position.z, position.y,
                                                               normal.x, normal.z, normal.y, u, v))
                if values not in vertex_indices:
                    vertex_indices[values] = len(verts)
                    verts.append(values)
                indices.append(vertex_indices[values])
            triangles.append(indices)
        groups.append((obj.name, materials.index(mat) + 1, texture_index, verts, triangles))
        evaluated.to_mesh_clear()
    lines = ['MSHX1', f'GROUPS {len(groups)}']
    for name, material_index, texture_index, vertices, triangles in groups:
        lines += [f'LABEL {name}', f'MATERIAL {material_index}', f'TEXTURE {texture_index}',
                  f'GEOM {len(vertices)} {len(triangles)}']
        lines += [' '.join(f'{value:.7f}' for value in vertex) for vertex in vertices]
        lines += [' '.join(str(index) for index in triangle) for triangle in triangles]
    lines += [f'MATERIALS {len(materials)}'] + [mat.name for mat in materials]
    for mat in materials:
        rgb = ' '.join(f'{value:.4f}' for value in mat.diffuse_color[:3])
        lines += [f'MATERIAL {mat.name}', f'{rgb} 1', f'{rgb} 1', '0.1 0.1 0.1 1 16', '0.01 0.01 0.01 1']
    lines += [f'TEXTURES {len(texture_names)}'] + [f'SSV\\FDF\\STS-31\\{name.replace("/", chr(92))}' for name in texture_names]
    path.write_text('\n'.join(lines) + '\n', encoding='ascii')


def aim(obj, point):
    obj.rotation_euler = (Vector(point) - obj.location).to_track_quat('-Z', 'Y').to_euler()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((PAGES / 'manifest.json').read_text(encoding='utf-8'))
    ascent = next(book for book in manifest['books'] if book['id'] == 'ASC')
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    closed = bpy.data.collections.new('FDF closed')
    opened = bpy.data.collections.new('FDF open')
    scene.collection.children.link(closed)
    scene.collection.children.link(opened)
    mats = (
        material('Card_stock', (.88, .86, .79)), material('Paper', (.91, .9, .84)),
        material('Page_edges', (.74, .72, .66)), material('Binder_metal', (.48, .48, .46), .24, .83),
        material('Tabs', (.22, .36, .18)),
        material('Cover_print', (1, 1, 1), texture=PAGES / 'ASC/0000.png'),
        material('Contents_print', (1, 1, 1), texture=PAGES / 'ASC/0001.png'),
        material('Procedure_print', (1, 1, 1), texture=PAGES / 'ASC/0002.png'),
    )
    draw_book(closed, False, len(ascent['pages']), mats)
    draw_book(opened, True, len(ascent['pages']), mats)
    export_mesh(closed, OUT / 'small-closed.msh')
    export_mesh(opened, OUT / 'small-open.msh')
    for obj in closed.objects:
        obj.location.x += .20
    for obj in opened.objects:
        obj.location.x -= .10

    bpy.ops.mesh.primitive_plane_add(size=2, location=(0, 0, -.012))
    floor = bpy.context.object
    floor.data.materials.append(material('Backdrop', (.15, .16, .17), .85))
    bpy.ops.object.camera_add(location=(.17, -.46, .71))
    scene.camera = bpy.context.object
    scene.camera.data.type = 'ORTHO'
    scene.camera.data.ortho_scale = .77
    aim(scene.camera, (.05, 0, 0))
    for name, location, energy, size in (('Key', (-.35, -.2, .55), 7, .45),
                                         ('Fill', (.45, .2, .4), 3, .38)):
        bpy.ops.object.light_add(type='AREA', location=location)
        light = bpy.context.object
        light.name = name
        light.data.energy = energy
        light.data.shape = 'DISK'
        light.data.size = size
        aim(light, (0, 0, 0))
    scene.world = bpy.data.worlds.new('Studio')
    scene.world.use_nodes = True
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value = .12
    scene.view_settings.view_transform = 'Standard'
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 32
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1400
    scene.render.resolution_y = 1000
    scene.render.resolution_percentage = 100
    scene.render.filepath = str(OUT / 'small-book-prototype.png')
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / 'small-book-prototype.blend'))
    bpy.ops.render.render(write_still=True)
    scene.camera.location = (-.03, -.29, .45)
    scene.camera.data.ortho_scale = .36
    aim(scene.camera, (-.10, 0, 0))
    scene.render.filepath = str(OUT / 'small-book-open-closeup.png')
    bpy.ops.render.render(write_still=True)
    scene.camera.location = (.38, -.19, .29)
    scene.camera.data.ortho_scale = .27
    aim(scene.camera, (.279, 0, 0))
    scene.render.filepath = str(OUT / 'small-book-cover-closeup.png')
    bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    main()
