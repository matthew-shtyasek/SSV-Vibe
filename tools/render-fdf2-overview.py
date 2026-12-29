"""Additional wide, round-trip MSH views for the FDF2 approval prototype.

blender -b build/fdf2/STS31-FDF2.blend --python tools/render-fdf2-overview.py
The duplicate exemplar is used solely to illustrate simultaneous placements.
"""
import importlib.util
import math
import sys
from pathlib import Path
import bpy
from mathutils import Matrix

spec=importlib.util.spec_from_file_location('prototype',Path(__file__).with_name('gen-fdf2-model.py'))
prototype=importlib.util.module_from_spec(spec);spec.loader.exec_module(prototype)
vc=prototype.vc
scene=bpy.context.scene
camera=scene.camera
materials={m.name:m for m in bpy.data.materials}
objects=[]


def place(center,normal):
    books=prototype.import_msh('open',materials)
    clips=prototype.import_msh('clamp',materials)
    prototype.transform(clips,Matrix.Identity(3),(0,prototype.H/2-.004,.001))
    basis,origin=vc.frame(center,normal)
    prototype.transform(books+clips,basis,origin)
    objects.extend(books+clips)


def render(name,pos,target,lens):
    camera.location=vc.orbiter(pos)
    vc.aim(camera,vc.orbiter(target))
    camera.data.lens=lens
    scene.render.filepath=str(prototype.OUT/(name+'.png'))
    bpy.ops.render.render(write_still=True)


if 'studio' not in sys.argv:
    place((-.442,2.64955,15.005),(.2554,-.6658,-.7011))
    place((.442,2.64955,15.005),(-.2554,-.6658,-.7011))
    place((-1.14748,2.60710,14.61804),(.566725,-.594378,-.570559))
    place((1.14748,2.60710,14.61804),(-.566725,-.594378,-.570559))
    render('11-cabin-documents',(0,2.60,13.64),(0,2.35,14.95),15)
    prototype.hide(objects)
    render('12-cabin-clear',(0,2.60,13.64),(0,2.35,14.95),15)
    place((1.052,2.845,13.34),(-1,0,0))
    render('09-CRT4-wide',(.60,2.95,13.0),(1.2,2.57,13.36),18)
    prototype.hide(objects)
else:
    scene=bpy.data.scenes.new('C4A cabinet detail');bpy.context.window.scene=scene
    scene.render.engine='CYCLES';scene.cycles.samples=12;scene.cycles.use_denoising=True
    scene.render.resolution_x=1440;scene.render.resolution_y=1080;scene.render.resolution_percentage=100
    scene.world=bpy.data.worlds.new('Cabinet detail');scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.26
    scene.view_settings.view_transform='Standard';scene.view_settings.exposure=-.45
    bag=prototype.import_msh('pocket',materials)
    book=prototype.import_msh('closed',materials)
    prototype.transform(book,Matrix.Rotation(-math.pi/2,3,'Z'),(0,.15,.045))
    bpy.ops.object.camera_add(location=(.23,-.27,.79));camera=bpy.context.object;scene.camera=camera;camera.data.lens=45
    vc.aim(camera,(0,.055,.04))
    for pos,power in (((-.3,.2,.4),4),((.3,.1,.25),2),((0,-.35,.2),1.5)):
        bpy.ops.object.light_add(type='AREA',location=pos);o=bpy.context.object;o.data.energy=power;o.data.size=.4;vc.aim(o,(0,0,0))
    scene.render.filepath=str(prototype.OUT/'05-stored.png');bpy.ops.render.render(write_still=True)
    prototype.hide(book);scene.render.filepath=str(prototype.OUT/'06-empty-pocket.png');bpy.ops.render.render(write_still=True)
