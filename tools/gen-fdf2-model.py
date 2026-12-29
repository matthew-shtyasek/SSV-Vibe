"""Visual approval prototype: STS-31 ORB OPS, textile pocket, removable clamp.

Run with Blender 5.3 after gen-fdf2-pages.py. All prototype outputs are in
build/fdf2; no installed or production mesh or catalog is modified.
"""
import importlib.util
import json
import math
import random
from pathlib import Path
import bpy
from mathutils import Vector, Matrix

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/fdf2'
PAGES = OUT / 'pages'
MESHES = OUT / 'msh'
W, H = .1524, .2032  # [E] visual exemplar, period 6 x 8 inch format
HOLES = [(-W/2+.011,y) for y in (-.072,0,.072)]
RADIUS = .0028
THICKNESS = .0046  # 13 procedural leaves plus card dividers and covers
TEXTURES = ['cover','contents','orb','sys','eps','labels','fabric','pocket_label']
TEXTURE_PREFIX = 'FDF2'
spec=importlib.util.spec_from_file_location('previous',Path(__file__).with_name('gen-fdf-vc.py'))
vc=importlib.util.module_from_spec(spec);spec.loader.exec_module(vc)


def mat(name, rgb, rough=.78, metallic=0, texture=None):
    m=vc.material(name,rgb,metallic,rough)
    m['texture']=texture or ''
    if texture:
        img=bpy.data.images.load(str(PAGES/(texture+'.png')),check_existing=True)
        img.pack()
        node=m.node_tree.nodes.new('ShaderNodeTexImage');node.image=img
        m.node_tree.links.new(node.outputs['Color'],m.node_tree.nodes['Principled BSDF'].inputs['Base Color'])
        m.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.12
    return m


def mesh(name, verts, faces, material, uv=None, smooth=False):
    data=bpy.data.meshes.new(name);data.from_pydata(verts,[],faces);data.update()
    obj=bpy.data.objects.new(name,data);bpy.context.collection.objects.link(obj)
    data.materials.append(material)
    layer=data.uv_layers.new(name='Print')
    for polygon in data.polygons:
        polygon.use_smooth=smooth
        for loop in polygon.loop_indices:
            v=data.vertices[data.loops[loop].vertex_index].co
            layer.data[loop].uv=uv(v) if uv else (.5,.5)
    return obj


def apply_modifier(obj, modifier):
    bpy.context.view_layer.objects.active=obj
    bpy.ops.object.modifier_apply(modifier=modifier.name)


def punch(obj, depth):
    # Each production format sets HOLES before constructing its leaves.
    for x,y in HOLES:
        bpy.ops.mesh.primitive_cylinder_add(vertices=24,radius=RADIUS,depth=depth,location=(x,y,.004))
        cutter=bpy.context.object
        mod=obj.modifiers.new('Round punched hole','BOOLEAN');mod.operation='DIFFERENCE';mod.object=cutter
        apply_modifier(obj,mod)
        bpy.data.objects.remove(cutter,do_unlink=True)


def card(name,z,thickness,material,printed=False,holes=True,wiggle=0):
    # 12 samples per rounded corner, with small empirical edge variation.
    radius=.0017
    outline=[]
    for cx,cy,a in ((W/2-radius,H/2-radius,0),(-W/2+radius,H/2-radius,90),(-W/2+radius,-H/2+radius,180),(W/2-radius,-H/2+radius,270)):
        for j in range(9):
            t=math.radians(a+j*90/8)
            dx=wiggle*math.sin(11*t+z*960)
            outline.append((cx+(radius+dx)*math.cos(t),cy+(radius+dx)*math.sin(t)))
    n=len(outline)
    verts=[(x,y,z+side*thickness/2) for side in (-1,1) for x,y in outline]
    faces=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    obj=mesh(name,verts,faces,material,lambda v:(v.x/W+.5,v.y/H+.5))
    if holes:punch(obj,.06)
    if printed:
        for p in obj.data.polygons:
            p.use_smooth=False
    return obj


def sheet(name,z,material,bend=.0011):
    # A true, perforated sheet with a gently raised binding margin.
    cols,rows=30,24
    verts=[]
    for j in range(rows):
        v=j/(rows-1)
        for i in range(cols):
            u=i/(cols-1)
            verts.append(((u-.5)*W,(v-.5)*H,z+bend*math.exp(-((u-.09)/.16)**2)+.00013*math.sin(v*math.tau)*u))
    faces=[(j*cols+i,j*cols+i+1,(j+1)*cols+i+1,(j+1)*cols+i) for j in range(rows-1) for i in range(cols-1)]
    obj=mesh(name,verts,faces,material,lambda v:(v.x/W+.5,v.y/H+.5),True)
    thickness=obj.modifiers.new('Paper thickness','SOLIDIFY');thickness.thickness=.00016
    apply_modifier(obj,thickness);punch(obj,.06)
    return obj


def tube(name,points,radius,material,closed=False,res=1):
    curve=bpy.data.curves.new(name,'CURVE');curve.dimensions='3D';curve.resolution_u=12
    curve.bevel_depth=radius;curve.bevel_resolution=res
    s=curve.splines.new('POLY');s.points.add(len(points)-1)
    for p,co in zip(s.points,points):p.co=(*co,1)
    s.use_cyclic_u=closed
    o=bpy.data.objects.new(name,curve);bpy.context.collection.objects.link(o);o.data.materials.append(material)
    return o


def ring_set(mats):
    objs=[]
    for i,(_,y) in enumerate(HOLES):
        # Split hinged loop: visible seam, hinge sleeve, latch rather than a torus.
        center=(-W/2+.002,y,.0017)
        for part,(start,stop) in enumerate(((8,176),(184,352))):
            points=[(center[0]+.010*math.cos(math.radians(t)),y,center[2]+.0085*math.sin(math.radians(t))) for t in range(start,stop+1,4)]
            objs.append(tube(f'ring_{i+1}_half_{part+1}',points,.00085,mats['metal'],res=3))
        objs.append(tube(f'ring_{i+1}_hinge',[(center[0]-.010,y-.0018,center[2]),(center[0]-.010,y+.0018,center[2])],.00125,mats['metal'],res=3))
    return objs


def tab_objects(mats):
    objs=[]
    for i,label in enumerate(('CONT','ORB','SYS','EPS')):
        y=H/2-.022-i*.038;z=.0008+i*.00042
        x0=W/2-.004;x1=W/2+.0127;dy=.0127
        vs=[(x0,y-dy,z),(x1-.002,y-dy,z),(x1,y-dy+.002,z),(x1,y+dy-.002,z),(x1-.002,y+dy,z),(x0,y+dy,z)]
        o=mesh(f'divider_{label}',vs,[tuple(range(6))],mats['labels'],lambda v:((i+1-(v.y-(y-dy))/(2*dy))/4, .50+(v.x-x0)/(x1-x0)*.32))
        solid=o.modifiers.new('Card stock','SOLIDIFY');solid.thickness=.00032
        objs.append(o)
    return objs


def book(mats,opened=False):
    objs=[card('rear_card',-.002,.00065,mats['back'])]
    # Individually modeled leaves, deliberate slight edge variation. Thickness
    # is calculated from this edition's sample count, not a generic solid block.
    for i in range(13):
        z=-.00155+i*.00029
        objs.append(card(f'paper_leaf_{i+1:02}',z,.00019,mats['paper' if i%4 else 'paper_alt'],wiggle=.00010))
    objs.extend(tab_objects(mats))
    if opened:
        objs.append(card('folded_front_cover',-.00285,.00075,mats['back']))
        objs.append(sheet('visible_procedure_leaf',.00225,mats['sys']))
    else:
        objs.append(card('title_cover',.00255,.00078,mats['cover'],printed=True))
        x0,x1=-W/2+.015,-W/2+.039
        y0,y1=-H/2+.008,H/2-.008
        objs.append(mesh('storage_title',[(x0,y0,.00306),(x1,y0,.00306),(x1,y1,.00306),(x0,y1,.00306)],
                         [(0,1,2,3)],mats['labels'],lambda v:((v.y-y0)/(y1-y0),1-(v.x-x0)/(x1-x0)*.15)))
    objs.extend(ring_set(mats))
    return objs


def cloth_panel(name,width,height,material,side='front'):
    # Contoured fabric with corner seams and a shallow drape on the soft front.
    nx,ny=24,22;verts=[]
    for j in range(ny):
        v=j/(ny-1);y=(v-.5)*height
        for i in range(nx):
            u=i/(nx-1);x=(u-.5)*width
            z=.065+.006*math.sin(math.pi*u)*math.sin(math.pi*v)+.0023*math.sin(5*math.pi*u)*v**5
            verts.append((x,y,z))
    faces=[(j*nx+i,j*nx+i+1,(j+1)*nx+i+1,(j+1)*nx+i) for j in range(ny-1) for i in range(nx-1)]
    o=mesh(name,verts,faces,material,lambda v:(v.x/width+.5,v.y/height+.5),True)
    s=o.modifiers.new('Nomex thickness','SOLIDIFY');s.thickness=.0011
    return o


def panel_polygon(name,verts,material,uv):
    o=mesh(name,verts,[tuple(range(len(verts)))],material,uv)
    s=o.modifiers.new('Fabric backing','SOLIDIFY');s.thickness=.0015
    return o


def pocket(mats,w=.2921,h=.2413,identifier='C4A'):
    # C4A (not the MS seat bag) is permanently mounted, with an upright
    # rectangular opening: SFOM fig. 3.2-2, 11.5 x 9.5 x 3 in.
    # Surface finish and exact fasteners are [E].
    depth=.0762
    objs=[vc.box('fixed_backboard',(0,0,.004),(w,h,.008),mats['back'],.002)]
    front=cloth_panel('structured_front_wall',w-.006,h-.008,mats['fabric']);objs.append(front)
    for sign in (-1,1):
        x=sign*(w/2-.003)
        objs.append(panel_polygon(f'full_height_side_{sign}',[(x,-h/2,.008),(x,-h/2,.068),(x,h/2,.068),(x,h/2,.008)],mats['fabric'],lambda v:(v.z/depth,v.y/h+.5)))
        objs.append(tube(f'bound_vertical_edge_{sign}',[(x,-h/2,.069),(x,h/2,.069)],.0023,mats['thread'],res=2))
        objs.append(tube(f'opening_side_lip_{sign}',[(x,h/2,.008),(x,h/2,.071)],.0025,mats['thread'],res=2))
    objs.append(panel_polygon('closed_locker_bottom',[(-w/2,-h/2,.008),(-w/2,-h/2,.068),(w/2,-h/2,.068),(w/2,-h/2,.008)],mats['back'],lambda v:(v.x/w+.5,v.z/depth)))
    objs.append(tube('upper_front_lip',[(-w/2,h/2,.070),(w/2,h/2,.070)],.0027,mats['thread'],res=3))
    objs.append(tube('upper_rear_lip',[(-w/2,h/2,.008),(w/2,h/2,.008)],.0025,mats['thread'],res=2))
    for i in range(int((w-.022)/.005)):
        x=-w/2+.011+i*.005
        objs.append(tube(f'edge_stitch_{i}',[(x,h/2-.007,.071),(x+.0029,h/2-.007,.071)],.0004,mats['thread'],res=1))
    for x in (-w*.37,w*.37):
        objs.append(vc.box('mount_flange',(x,-.055,-.002),(.030,.100,.014),mats['metal'],.0015))
        for y in (-.09,-.02):
            bpy.ops.mesh.primitive_uv_sphere_add(segments=16,ring_count=8,radius=.004,location=(x,y,.013));s=bpy.context.object;s.name='mount_fastener';s.scale.z=.35;s.data.materials.append(mats['metal']);objs.append(s)
    objs.append(mesh(identifier+'_identification',[(-.037,-.046,.075),(.037,-.046,.075),(.037,-.013,.075),(-.037,-.013,.075)],[(0,1,2,3)],mats['pocket_label'],lambda v:(v.x/.074+.5,(v.y+.046)/.033)))
    return objs


def clamp(mats):
    # SFOM fig. 3.2-5 book clamp: broad curved spring strip rather than the
    # separate binder clip shown in the same historical photograph.
    objs=[];width=.051
    def profile(name,section,material):
        verts=[(x,y,z) for x in (-width/2,width/2) for y,z in section];n=len(section)
        faces=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
        o=mesh(name,verts,faces,material);bev=o.modifiers.new('Formed sheet edges','BEVEL');bev.width=.00065;bev.segments=3;return o
    objs.append(profile('lower_spring_leaf',[(-.009,0),(.020,0),(.038,.006),(.039,.008),(.020,.002),(-.009,.002)],mats['clip']))
    objs.append(profile('arched_upper_spring_leaf',[(-.009,.006),(.009,.008),(.023,.020),(.034,.024),(.039,.020),(.035,.019),(.024,.017),(.010,.006),(-.009,.0045)],mats['clip']))
    objs.append(vc.box('rubber_contact_pad',(0,-.007,.004),(.045,.009,.0015),mats['rubber'],.0005))
    objs.append(tube('rolled_spring_join',[(-.024,.036,.010),(.024,.036,.010)],.0025,mats['metal'],res=3))
    objs.append(vc.box('removable_hook_loop_back',(0,.016,-.002),(.054,.033,.004),mats['velcro'],.001))
    return objs


def export(name,objects):
    # Evaluated Blender meshes are the sole vertex source. MSH material IDs
    # and texture indices are serialized directly, including UV loops.
    deps=bpy.context.evaluated_depsgraph_get();materials=[];groups=[]
    for obj in objects:
        ev=obj.evaluated_get(deps);data=ev.to_mesh();data.calc_loop_triangles()
        material=obj.data.materials[0]
        if material not in materials:materials.append(material)
        tex=material.get('texture','');ti=TEXTURES.index(tex)+1 if tex else 0
        uv=data.uv_layers.get('Print');vertices=[];indices={};triangles=[]
        for tri in data.loop_triangles:
            face=[]
            for li in reversed(tri.loops):
                v=ev.matrix_world@data.vertices[data.loops[li].vertex_index].co
                n=(ev.matrix_world.to_3x3()@data.corner_normals[li].vector).normalized()
                u=uv.data[li].uv if uv else (.5,.5)
                values=tuple(round(q,7) for q in (v.x,v.z,v.y,n.x,n.z,n.y,u[0],1-u[1]))
                if values not in indices:indices[values]=len(vertices);vertices.append(values)
                face.append(indices[values])
            triangles.append(face)
        groups.append((obj.name,materials.index(material)+1,ti,vertices,triangles));ev.to_mesh_clear()
    lines=['MSHX1',f'GROUPS {len(groups)}']
    for label,mi,ti,v,t in groups:
        lines += [f'LABEL {label}',f'MATERIAL {mi}',f'TEXTURE {ti}',f'GEOM {len(v)} {len(t)}']
        lines += [' '.join(f'{q:.7f}' for q in row) for row in v]+[' '.join(map(str,row)) for row in t]
    lines += [f'MATERIALS {len(materials)}']+[m.name for m in materials]
    for m in materials:
        rgb=' '.join(f'{q:.6f}' for q in m.diffuse_color[:3]);lines += [f'MATERIAL {m.name}',f'{rgb} 1',f'{rgb} 1','0.18 0.18 0.18 1 32','0 0 0 1']
    lines += [f'TEXTURES {len(TEXTURES)}']+[f'{TEXTURE_PREFIX}\\{x}.dds' for x in TEXTURES]
    (MESHES/(name+'.msh')).write_text('\n'.join(lines)+'\n',encoding='ascii')
    return {'groups':len(groups),'vertices':sum(len(g[3]) for g in groups),'triangles':sum(len(g[4]) for g in groups)}


def import_msh(name,material_map):
    lines=(MESHES/(name+'.msh')).read_text().splitlines();i=2;objs=[]
    material_count=next(i for i,s in enumerate(lines) if s.startswith('MATERIALS '));n=int(lines[material_count].split()[1]);names=lines[material_count+1:material_count+1+n]
    while i<material_count:
        label=lines[i][6:];mi=int(lines[i+1].split()[1]);ti=int(lines[i+2].split()[1]);nv,nt=map(int,lines[i+3].split()[1:]);i+=4
        raw=[list(map(float,x.split())) for x in lines[i:i+nv]];i+=nv
        faces=[tuple(reversed(list(map(int,x.split())))) for x in lines[i:i+nt]];i+=nt
        mat=material_map[names[mi-1]];obj=mesh('MSH_'+label,[(p[0],p[2],p[1]) for p in raw],faces,mat,smooth=True)
        uv=obj.data.uv_layers['Print'];
        for loop in obj.data.loops:
            p=raw[loop.vertex_index];uv.data[loop.index].uv=(p[6],1-p[7])
        obj.data.normals_split_custom_set_from_vertices([(p[3],p[5],p[4]) for p in raw]);objs.append(obj)
    return objs


def transform(objects,rotation,position):
    m=rotation.to_4x4();m.translation=Vector(position)
    for obj in objects:obj.matrix_world=m@obj.matrix_world


def hide(objects,hidden=True):
    for o in objects:o.hide_render=hidden;o.hide_set(hidden)


def main():
    MESHES.mkdir(parents=True,exist_ok=True);bpy.ops.wm.read_factory_settings(use_empty=True)
    mats={name:mat(name,color,rough,metal,texture) for name,color,rough,metal,texture in [
        ('paper',(.87,.86,.81),.92,0,None),('paper_alt',(.79,.81,.76),.92,0,None),('back',(.58,.57,.49),.86,0,None),
        ('metal',(.48,.49,.48),.25,.78,None),('clip',(.38,.31,.16),.32,.68,None),('rubber',(.16,.15,.13),.94,0,None),
        ('velcro',(.18,.33,.41),.95,0,None),('cord',(.32,.23,.14),.92,0,None),('thread',(.66,.62,.51),.94,0,None),
        ('webbing',(.49,.46,.36),.94,0,None),('fabric',(.70,.66,.54),.95,0,'fabric'),('pocket_label',(.9,.89,.82),.9,0,'pocket_label'),
        *[(x,(.91,.90,.85),.87,0,x) for x in ('cover','contents','orb','sys','eps','labels')]]}
    originals={'closed':book(mats),'open':book(mats,True),'pocket':pocket(mats),'clamp':clamp(mats)}
    report={k:export(k,v) for k,v in originals.items()}
    for v in originals.values():hide(v)
    material_map={m.name:m for m in mats.values()}
    imported={k:import_msh(k,material_map) for k in originals}
    for k,v in imported.items():
        assert len(v)==report[k]['groups']
        assert sum(len(o.data.polygons) for o in v)==report[k]['triangles']
        hide(v)
    (OUT/'export-audit.json').write_text(json.dumps(report,indent=2))
    # Read the actual DDS referenced by the exported MSH for each preview.
    for m in material_map.values():
        texture=m.get('texture','')
        if texture:
            for node in m.node_tree.nodes:
                if node.type=='TEX_IMAGE':
                    node.image=bpy.data.images.load(str(PAGES/(texture+'.dds')),check_existing=True)
                    node.image.pack()
    scene=bpy.context.scene;scene.render.engine='CYCLES';scene.cycles.device='CPU';scene.cycles.samples=12;scene.cycles.use_denoising=True
    scene.render.resolution_x=1440;scene.render.resolution_y=1080;scene.render.resolution_percentage=100
    scene.world=bpy.data.worlds.new('Neutral lighting');scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.28
    scene.view_settings.view_transform='Standard'
    bpy.ops.object.camera_add();camera=bpy.context.object;scene.camera=camera;camera.data.lens=55;camera.data.clip_start=.005
    lights=[]
    for pos,power,size in (((-.3,.2,.4),5,.35),((.3,.1,.25),3,.25),((0,-.35,.2),2,.25)):
        bpy.ops.object.light_add(type='AREA',location=pos);o=bpy.context.object;o.data.energy=power;o.data.size=size;vc.aim(o,(0,0,0));lights.append(o)
    def render(name,pos,target,lens=55):
        camera.location=pos;vc.aim(camera,target);camera.data.lens=lens;scene.render.filepath=str(OUT/(name+'.png'));bpy.ops.render.render(write_still=True)
    # Render re-imported MSH, rather than the richer authoring source.
    hide(imported['closed'],False);render('01-closed',(.24,-.24,.43),(0,0,.003));render('02-binding',(-.31,-.035,.13),(-.03,0,.003),52);hide(imported['closed'])
    hide(imported['open'],False);render('03-open',(.17,-.16,.49),(0,0,.003));hide(imported['open'])
    hide(imported['pocket'],False);render('06-empty-pocket',(.29,.12,.57),(0,0,.035));
    # Book in pouch, with its exposed ring edge and title accessible.
    transform(imported['closed'],Matrix.Rotation(-math.pi/2,3,'Z'),(0,.15,.045));hide(imported['closed'],False);render('05-stored',(.27,.18,.56),(0,.04,.04));hide(imported['closed']);hide(imported['pocket'])
    hide(imported['clamp'],False);render('07-clamp',(.11,-.11,.16),(.025,.02,.008),67);hide(imported['clamp'])
    for o in lights:o.hide_render=True
    # Cabin geometry already supplied by SSV. Textured panel and upholstery
    # meshes are imported using the same coordinate conversion as the MSH.
    cache={}
    for name in ('VC','panelF7','panelF6','panelF8','panelF2','panelF3','panelF4','panelF9','panelC2','panelC3','panelO1','panelO2','panelO3','panelL1','panelL2','panelR1','panelR2','panelA12A1','panelA12A2','panelA2','panelA1L','panelA1R','panelA1U','panelA7U','panelA8A1','panelA8A2','panelA8A3','panelA4'):
        path=ROOT/'Meshes/SSV/OV'/f'{name}.msh'
        if path.exists():vc.import_cabin(path,cache)
    # Actual console wall: ray cast in the modeled flight deck before placing
    # the storage backboard. [E] representative C4A position on the C3 side.
    bpy.context.view_layer.update()
    deps=bpy.context.evaluated_depsgraph_get()
    hit,point,normal,_,obj,_=scene.ray_cast(deps,vc.orbiter((-.48,1.68,13.89)),Vector((1,0,0)),distance=.45)
    pocket_center=(-.285,1.77,13.89)
    if hit and abs(normal.x)>.7:
        pocket_center=(point.x-.008,point.z+.09,point.y)
    bag=import_msh('pocket',material_map);stored=import_msh('closed',material_map)
    transform(stored,Matrix.Rotation(-math.pi/2,3,'Z'),(0,.12,.045))
    basis,origin=vc.frame(pocket_center,[-1,0,0]);transform(bag+stored,basis,origin)
    (OUT/'storage-placement.json').write_text(json.dumps({'center':pocket_center,'wall_hit':bool(hit),'wall':obj.name if hit else None,'normal':list(normal) if hit else None},indent=2))
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.58
    for pos in ((0,3.05,14.18),(0,3.25,12.85)):
        bpy.ops.object.light_add(type='AREA',location=vc.orbiter(pos));o=bpy.context.object;o.data.energy=18;o.data.size=.8;vc.aim(o,vc.orbiter((0,2.4,pos[2])))
    camera.data.clip_start=.015
    render('13-C4A-in-cabin',vc.orbiter((-.71,2.25,14.08)),vc.orbiter(pocket_center),32)
    mounts=[('08-CDR',[-1.14748,2.60710,14.61804],[.566725,-.594378,-.570559],[-.671,2.629,14.10]),('09-CRT4',[1.052,2.845,13.34],[-1,0,0],[.6,2.95,13]),('10-AFT',[-.403,3.102,12.055],[0,0,1],[0,2.95,13.2])]
    placed=[]
    for label,center,normal,camera_pos in mounts:
        books=import_msh('open',material_map);clips=import_msh('clamp',material_map)
        transform(clips,Matrix.Identity(3),(0,H/2-.004,.001))
        basis,origin=vc.frame(center,normal)
        transform(books+clips,basis,origin);placed+=books+clips
        render(label,vc.orbiter(camera_pos),vc.orbiter(center),35)
    render('11-cabin-documents',vc.orbiter((-.35,2.83,13.82)),vc.orbiter((-.25,2.63,14.96)),20)
    hide(placed);hide(stored)
    render('12-cabin-clear',vc.orbiter((-.35,2.83,13.82)),vc.orbiter((-.25,2.63,14.96)),20)
    for img in bpy.data.images:
        if img.source=='FILE' and img.has_data and not img.packed_file:
            try:img.pack()
            except RuntimeError:pass
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'STS31-FDF2.blend'))
    print(report)


if __name__=='__main__':main()
