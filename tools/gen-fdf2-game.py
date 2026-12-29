"""Export the approved Blender FDF2 model to the installed, local-coordinate MSH templates."""
import importlib.util
import json
from pathlib import Path
import bpy

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('prototype',Path(__file__).with_name('gen-fdf2-model.py'))
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
p.MESHES=ROOT/'Meshes/SSV/FDF'
p.TEXTURE_PREFIX='SSV\\FDF'
p.TEXTURES=['blank','labels_blank','fabric','C4F','C4A','R3F','R3A']


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    p.MESHES.mkdir(parents=True,exist_ok=True)
    entries=[('paper',(.87,.86,.81),0,.92,''),('paper_alt',(.79,.81,.76),0,.92,''),('back',(.58,.57,.49),0,.86,''),
             ('metal',(.48,.49,.48),.78,.25,''),('clip',(.38,.31,.16),.68,.32,''),('rubber',(.16,.15,.13),0,.94,''),
             ('velcro',(.18,.33,.41),0,.95,''),('cord',(.32,.23,.14),0,.92,''),('thread',(.66,.62,.51),0,.94,''),
             ('webbing',(.49,.46,.36),0,.94,''),('fabric',(.70,.66,.54),0,.95,'fabric'),
             ('cover',(.91,.90,.85),0,.87,'blank'),('sys',(.91,.90,.85),0,.87,'blank'),('orb',(.91,.90,.85),0,.87,'blank'),
             ('labels',(.91,.90,.85),0,.87,'labels_blank')]
    mats={}
    for name,color,metallic,roughness,texture in entries:
        mat=p.vc.material(name,color,metallic,roughness);mat['texture']=texture;mats[name]=mat
    counts={}
    for fmt,w,h in [('small',.1524,.2032),('large',.2159,.2794)]:
        p.W,p.H=w,h;p.HOLES=[(-w/2+.011,y) for y in (-h*.354,0,h*.354)]
        for variant in ('closed','open'):
            name=f'{variant}_{fmt}';objects=p.book(mats,variant=='open');counts[name]=p.export(name,objects)
            p.hide(objects)
        front=p.sheet(f'turning_leaf_{fmt}',.0036,mats['orb'],bend=.0008)
        reverse=p.sheet(f'turning_leaf_reverse_{fmt}',.00343,mats['paper'],bend=.0008)
        counts['leaf_'+fmt]=p.export('leaf_'+fmt,[front,reverse]);p.hide([front,reverse])
        # A removable coloured bookmark protrudes above the upper-right margin.
        marker=p.vc.box(f'bookmark_{fmt}',(w/2-.022,h/2+.004,.004),(.012,.024,.0006),mats['velcro'],.00015)
        counts['bookmark_'+fmt]=p.export('bookmark_'+fmt,[marker]);p.hide([marker])
        # 16-inch separate safety lanyard. The removable anchor location and
        # gathering of slack along the binding are engineering choices [E].
        import math
        left=-w/2+.002;top=h/2
        def lanyard_path(radius):
            path=[]
            for i in range(257):
                t=i/256; a=t*math.tau*16; r=radius*math.sin(math.pi*t)
                path.append((left+r*math.sin(a),(top+.011)*(1-t),.012+r*math.cos(a)))
            return path
        low,high=0,.010
        for _ in range(24):
            radius=(low+high)/2; points=lanyard_path(radius)
            if sum(math.dist(a,b) for a,b in zip(points,points[1:])) < .4064: low=radius
            else: high=radius
        points=lanyard_path((low+high)/2)
        cord=p.tube('lanyard',points,.00125,mats['cord'],res=2)
        anchor=p.vc.box('removable_anchor',(left,top+.011,.002),(.024,.024,.004),mats['velcro'],.001)
        hook=p.tube('snap_hook',[(left+.004*math.cos(i*math.tau/24),.008*math.sin(i*math.tau/24),.012) for i in range(24)],.0012,mats['metal'],closed=True,res=2)
        counts['tether_'+fmt]=p.export('tether_'+fmt,[cord,anchor,hook]);p.hide([cord,anchor,hook])
    counts['clamp']=p.export('clamp',p.clamp(mats))
    # Unit rectangular outline, scaled to actual interaction dimensions.
    outline=[]
    for i,(x,y) in enumerate(((0,-.496),(0,.496),(-.496,0),(.496,0))):
        dims=(1,.008,.001) if i<2 else (.008,1,.001)
        outline.append(p.vc.box('area_edge',(x,y,.007),dims,mats['velcro'],.0002))
    counts['area_outline']=p.export('area_outline',outline)
    for identifier in ('C4F','C4A','R3F','R3A'):
        label=p.vc.material(identifier,(.9,.89,.82),0,.9);label['texture']=identifier;mats['pocket_label']=label
        w,h=(.2413,.2921) if identifier.endswith('F') else (.2921,.2413)
        counts[identifier]=p.export(identifier,p.pocket(mats,w,h,identifier))
    (ROOT/'build').mkdir(exist_ok=True)
    (ROOT/'build/fdf2-game-audit.json').write_text(json.dumps(counts,indent=2))
    print(counts)


if __name__=='__main__':main()
