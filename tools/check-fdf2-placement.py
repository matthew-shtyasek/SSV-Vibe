"""Check production locker geometry and suggest a wall-contact candidate if necessary."""
import importlib.util
import json
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('clearance',Path(__file__).with_name('gen-fdf2-clearance.py'))
clearance=importlib.util.module_from_spec(spec);spec.loader.exec_module(clearance)


def mesh_groups(path):
    lines=path.read_text().splitlines();i=2;out=[]
    while lines[i].startswith('LABEL '):
        label=lines[i][6:];nv,nt=map(int,lines[i+3].split()[1:]);i+=4
        v=[Vector(tuple(map(float,s.split()[:3]))) for s in lines[i:i+nv]];i+=nv
        f=[tuple(map(int,s.split())) for s in lines[i:i+nt]];i+=nt;out.append((label,v,f))
    return out


def main():
    triangles=list(clearance.triangles());vertices=[p for t in triangles for p in t]
    tree=BVHTree.FromPolygons(vertices,[(3*i,3*i+1,3*i+2) for i in range(len(triangles))],all_triangles=True)
    config=json.loads(clearance.LAYOUT.read_text());out={}
    for locker in config['containers']:
        name=locker['id'];groups=mesh_groups(ROOT/'Meshes/SSV/FDF'/f'{name}.msh')
        normal=Vector(locker['normal']);up=Vector((0,1,0));right=normal.cross(up).normalized()
        def contacts(center):
            found={}
            for label,v,f in groups:
                world=[Vector(center)+right*p.x+normal*p.y+up*p.z for p in v]
                hits=BVHTree.FromPolygons(world,f,all_triangles=True).overlap(tree)
                if hits:found[label]=len(hits)
            return found
        def unexpected(hit):return {k:v for k,v in hit.items() if not k.startswith(('mount_flange','fixed_backboard','mount_fastener'))}
        original=contacts(locker['center']);out[name]={'contacts':original,'unexpected':unexpected(original)}
        print(name,locker['center'],out[name],flush=True)
        if not unexpected(original) and original:continue
        xstart=-.48 if name.startswith('C') else .75
        candidates=[]
        for dy in (0,-.025,.025,-.05,.05,-.08,.08):
            for dz in (0,-.035,.035,-.07,.07,-.105,.105):
                y=locker['center'][1]+dy;z=locker['center'][2]+dz
                hit,n,_,_=tree.ray_cast(Vector((xstart,y-.09,z)),Vector((1,0,0)),.45)
                if hit is None or abs(n.x)<.7:continue
                c=(hit.x-.008,y,z);result=contacts(c)
                if result and not unexpected(result):candidates.append((abs(dy)+abs(dz),c,result))
        if candidates:print('SUGGEST',name,min(candidates,key=lambda x:x[0]),flush=True)
    (ROOT/'build/fdf2-locker-audit.json').write_text(json.dumps(out,indent=2))
    assert all(v['contacts'] and not v['unexpected'] for v in out.values()), 'Locker body collision or missing attachment contact'


if __name__=='__main__':main()
