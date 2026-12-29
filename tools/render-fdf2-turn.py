"""Standalone Blender page-turn study; no Orbiter integration at this stage."""
import importlib.util
import json
import math
from pathlib import Path
import bpy

spec=importlib.util.spec_from_file_location('prototype',Path(__file__).with_name('gen-fdf2-model.py'))
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
materials={m.name:m for m in bpy.data.materials}
if 'orb' not in materials:
    material=p.mat('orb',(.91,.90,.85),.87,0,'orb')
    for node in material.node_tree.nodes:
        if node.type=='TEX_IMAGE':
            node.image=bpy.data.images.load(str(p.PAGES/'orb.dds'),check_existing=True)
            node.image.pack()
    materials['orb']=material
scene=bpy.data.scenes.new('ORB OPS - page turn study')
bpy.context.window.scene=scene
scene.render.engine='CYCLES';scene.cycles.device='CPU';scene.cycles.samples=12;scene.cycles.use_denoising=True
scene.render.resolution_x=1440;scene.render.resolution_y=1080;scene.render.resolution_percentage=100
scene.world=bpy.data.worlds.new('Paper study');scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.28
scene.view_settings.view_transform='Standard';scene.view_settings.exposure=-.85
base=p.import_msh('open',materials)
source=p.sheet('turning_leaf',.0036,materials['orb'],bend=.0008)
reverse=p.sheet('turning_leaf_blank_reverse',.00343,materials['paper'],bend=.0008)
counts=p.export('turn_leaf',[source,reverse])
bpy.data.objects.remove(source,do_unlink=True)
bpy.data.objects.remove(reverse,do_unlink=True)
leaves=p.import_msh('turn_leaf',materials)
audit=json.loads((p.OUT/'export-audit.json').read_text());audit['turn_leaf']=counts
(p.OUT/'export-audit.json').write_text(json.dumps(audit,indent=2))

# Each key applies a continuous bend to the entire punched sheet. The hinge
# margin remains on its own axis; distal paper leads slightly as it turns.
hinge_x=-p.W/2+.002;hinge_z=.0017
for leaf in leaves:
    basis=leaf.shape_key_add(name='Basis');keys=[]
    for frame,fraction in ((10,.25),(20,.5),(30,.75),(40,1.0)):
        key=leaf.shape_key_add(name=f'Leaf at {fraction:.0%}')
        for i,point in enumerate(basis.data):
            v=point.co;dx=v.x-hinge_x;dz=v.z-hinge_z
            theta=math.pi*fraction+.30*math.sin(math.pi*fraction)*max(0,dx/p.W)
            key.data[i].co=(hinge_x+dx*math.cos(theta)-dz*math.sin(theta),v.y,hinge_z+dx*math.sin(theta)+dz*math.cos(theta))
        keys.append((frame,key))
    for frame in (1,10,20,30,40):
        for time,key in keys:
            key.value=float(time==frame);key.keyframe_insert(data_path='value',frame=frame)
scene.frame_start=1;scene.frame_end=40;scene.render.fps=24
bpy.ops.object.camera_add(location=(.02,-.40,.48));camera=bpy.context.object;scene.camera=camera;camera.data.lens=48
p.vc.aim(camera,(-.04,0,.03))
for pos,power,size in (((-.3,.2,.4),5,.35),((.3,.1,.25),3,.25),((0,-.35,.2),2,.25)):
    bpy.ops.object.light_add(type='AREA',location=pos);o=bpy.context.object;o.data.energy=power;o.data.size=size;p.vc.aim(o,(-.04,0,0))
for frame,name in ((20,'14-page-turn'),(40,'15-open-spread')):
    scene.frame_set(frame);scene.render.filepath=str(p.OUT/(name+'.png'));bpy.ops.render.render(write_still=True)
scene.frame_set(20)
bpy.ops.wm.save_as_mainfile(filepath=str(p.OUT/'STS31-FDF2-page-turn.blend'))
