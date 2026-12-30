"""Render round-tripped production MSH/DDS in the actual SSV cockpit geometry."""
import importlib.util
import json
import math
import sys
from pathlib import Path
import bpy
from mathutils import Matrix, Vector

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('prototype',Path(__file__).with_name('gen-fdf2-model.py'))
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
vc=p.vc;p.MESHES=ROOT/'Meshes/SSV/FDF'
REV21='fdf21' in sys.argv
REV22='fdf22' in sys.argv
ASSETS=ROOT/('build/fdf21-runtime/STS-31' if REV21 or REV22 else 'build/fdf2-runtime/STS-31')
OUT=ROOT/('build/fdf22-game-views' if REV22 else 'build/fdf21-game-views' if REV21 else 'build/fdf2-game-views');OUT.mkdir(parents=True,exist_ok=True)
LAYOUT=json.loads((ROOT/'Config/SSV/FDF/layout.json').read_text())
EDITIONS={b['id']:b for b in json.loads((ASSETS/'runtime.json').read_text())['books']}


def imported(name,page=None,labels=None):
    lines=(p.MESHES/f'{name}.msh').read_text().splitlines();i=2;mapping={}
    material_start=next(i for i,s in enumerate(lines) if s.startswith('MATERIALS '));count=int(lines[material_start].split()[1])
    names=lines[material_start+1:material_start+1+count]
    texture_start=next(i for i,s in enumerate(lines) if s.startswith('TEXTURES '));texture_names=lines[texture_start+1:]
    mat_texture={}
    while i<material_start:
        mi=int(lines[i+1].split()[1]);ti=int(lines[i+2].split()[1]);nv,nt=map(int,lines[i+3].split()[1:]);i+=4+nv+nt
        if ti:mat_texture[mi]=ti
    for j,key in enumerate(names,1):
        material_line=material_start+1+count+(j-1)*5
        color=tuple(map(float,lines[material_line+1].split()[:3]))
        m=vc.material(key,color,.4 if key in ('metal','clip') else 0,.38 if key in ('metal','clip') else .87)
        mapping[key]=m
        ti=mat_texture.get(j,0)
        if ti:
            path=page if ti==1 and page else labels if ti==2 and labels else ROOT/'Textures'/texture_names[ti-1].replace('\\','/')
            node=m.node_tree.nodes.new('ShaderNodeTexImage');node.image=bpy.data.images.load(str(path),check_existing=True)
            m.node_tree.links.new(node.outputs['Color'],m.node_tree.nodes['Principled BSDF'].inputs['Base Color'])
            m.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.12
    return p.import_msh(name,mapping)


def game_book(id, opened, frame, page=2):
    b=EDITIONS[id];fmt=b['format'];n=len(b['pages']);depth=min(2.4,max(.85,.75+n*.025))
    model=imported(('open_' if opened else 'closed_')+fmt,ASSETS/b['pages'][page if opened else 0]['asset'],ASSETS/b['spine'])
    for o in model:o.matrix_world=Matrix.Diagonal((1,1,depth,1))@o.matrix_world
    basis,origin=frame;p.transform(model,basis,origin)
    return model,depth


def clamp_on(frame,fmt,depth):
    objs=imported('clamp');height=.2032 if fmt=='small' else .2794
    p.transform(objs,Matrix.Identity(3),(0,height/2-.004,.001+.0025*(depth-1)))
    p.transform(objs,*frame);return objs


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True);cache={}
    for name in ('VC','panelF7','panelF6','panelF8','panelF2','panelF3','panelF4','panelF9','panelC2','panelC3',
                 'panelO1','panelO2','panelO3','panelL1','panelL2','panelR1','panelR2','panelA12A1','panelA12A2','panelA2',
                 'panelA1L','panelA1R','panelA1U','panelA7U','panelA8A1','panelA8A2','panelA8A3','panelA4'):
        path=ROOT/'Meshes/SSV/OV'/f'{name}.msh'
        if path.exists():vc.import_cabin(path,cache)
    scene=bpy.context.scene;scene.render.engine='CYCLES';scene.cycles.samples=10;scene.cycles.use_denoising=True
    scene.render.resolution_x=1440;scene.render.resolution_y=1000;scene.render.resolution_percentage=100
    scene.world=bpy.data.worlds.new('Cabin lighting');scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.55;scene.view_settings.view_transform='Standard'
    for pos in ((0,3.05,14.18),(0,3.25,12.85)):
        bpy.ops.object.light_add(type='AREA',location=vc.orbiter(pos));light=bpy.context.object;light.data.energy=18;light.data.size=.8;vc.aim(light,vc.orbiter((0,2.4,pos[2])))
    bpy.ops.object.camera_add();camera=bpy.context.object;scene.camera=camera;camera.data.clip_start=.015
    def render(name,pos,target,lens):
        camera.location=vc.orbiter(pos);vc.aim(camera,vc.orbiter(target));camera.data.lens=lens
        scene.render.filepath=str(OUT/(name+'.png'));bpy.ops.render.render(write_still=True)
    if REV22:
        eyes={'CDR':(-.671257,2.629396,14.1),'PLT':(.671257,2.629396,14.1),'MS2':(0,2.629396,13.25),'STBD':(.6,2.95,13.0),'AFT':(0,2.95,13.2)}
        for r in LAYOUT['readers']:
            if r['id'] not in eyes:continue
            ident='ASC' if r['id'] in ('CDR','MS2') else 'ORB'
            center=Vector(r['center']);normal=Vector(r['normal']).normalized()
            center+=normal*(.045 if EDITIONS[ident]['format']=='small' else r['largeNormalOffset'])
            objects,_=game_book(ident,True,vc.frame(center,normal))
            render('kneeboard-'+r['id'],eyes[r['id']],center,30)
            if r['id']=='CDR':render('CDR-look-forward',eyes[r['id']],(-.67,2.629,15.0),30)
            p.hide(objects)
        return
    holder_frames=[]
    for c in LAYOUT['containers']:
        f=vc.frame(c['center'],c['normal']);holder_frames.append(f);p.transform(imported(c['id']),*f)
    # Actual default storage allocation and dimensional scaling, as in runtime.
    used=[0]*len(holder_frames);stored={}
    for b in EDITIONS.values():
        i=next(i for i,c in enumerate(LAYOUT['containers']) if c['format']==b['format'] and used[i]<c['count'])
        c=LAYOUT['containers'][i];slot=used[i];used[i]+=1
        frame,origin=holder_frames[i];w=.1524 if b['format']=='small' else .2159;h=.2921 if c['format']=='small' else .2413
        position=origin+frame@Vector((0,h/2-w/2+.030+(c['count']-1-slot)*.014,.018+slot*.018))
        rotated=frame@Matrix.Rotation(-math.pi/2,3,'Z')
        stored[b['id']]=game_book(b['id'],False,(rotated,position))[0]
    render('storage-CDR',(-.71,2.25,14.08),(-.28,1.77,14.04),25)
    if REV21:
        # Render the actual lifted position of the approved stored ASC book.
        c=LAYOUT['containers'][0]; frame,_=holder_frames[0]
        for obj in stored['ASC']: obj.location+=frame@Vector((0,.055,0))
        render('storage-hover-CDR',(-.71,2.25,14.08),(-.28,1.77,14.04),30)
    render('storage-PLT',(.68,2.25,14.08),(.944,1.77,14.04),25)
    if 'storage-only' in __import__('sys').argv: return
    mounts={m['id']:m for m in LAYOUT['mounts']}
    placed=[]
    def place(edition,surface,dy=-.017):
        p.hide(stored[edition]);m=mounts[surface];frame,origin=vc.frame(m['center'],m['normal']);origin+=frame@Vector((0,dy,0))
        f=(frame,origin);objects,depth=game_book(edition,True,f);placed.extend(objects+clamp_on(f,EDITIONS[edition]['format'],depth))
    place('ORB','FWD_CDR_GLASS');place('ASC','FWD_CENTER_CDR');place('POST','FWD_CENTER_PLT');place('DOP','FWD_PLT_GLASS')
    render('front', (0,2.6,13.64),(0,2.35,14.95),15)
    render('CDR-glass',(-.671,2.629,14.10),(-1.147,2.607,14.618),30)
    if REV21:
        p.hide(placed);placed.clear()
        place('ENT','FWD_CENTER')
        mount=mounts['FWD_CENTER']; f=vc.frame(mount['center'],mount['normal']);
        placed.extend(imported('tether_small'));p.transform(placed[-3:],f[0],f[1]+f[0]@Vector((0,-.017,0)))
        render('central', (0,2.6,14.04),(0,2.536,15.034),25)
        return
    p.hide(placed);placed.clear()
    place('ASC','STBD_CRT4');render('starboard',(.6,2.95,13),(1.2,2.57,13.36),18)
    p.hide(placed);placed.clear()
    place('POST','AFT_RMS_WINDOW');place('ENT','AFT_PLT_WINDOW');place('ORB','AFT_STBD')
    render('aft',(0,2.95,13.2),(0,3.08,12.15),18)
    render('aft-starboard',(.45,2.95,12.95),(1.028,2.77,12.68),24)
    p.hide(placed);placed.clear()
    for objects in stored.values():p.hide(objects,False)
    render('clear-front',(0,2.6,13.64),(0,2.35,14.95),15)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'game-msh-review.blend'))


if __name__=='__main__':main()
