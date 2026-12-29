"""Validate emitted FDF2 MSH/DDS and the sample C4A mounting geometry.

Run with Blender on build/fdf2/STS31-FDF2.blend. Writes a standalone,
non-installed preview asset tree and the placement audit in build/fdf2.
"""
import json
import math
import shutil
from pathlib import Path
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

BASE=Path(__file__).resolve().parents[1]/'build/fdf2'
audit=json.loads((BASE/'export-audit.json').read_text())
assets=BASE/'preview-assets'
mesh_dir=assets/'Meshes/FDF2'; texture_dir=assets/'Textures/FDF2'
mesh_dir.mkdir(parents=True,exist_ok=True);texture_dir.mkdir(parents=True,exist_ok=True)


def parse_msh(path):
    lines=path.read_text().splitlines();i=2;out=[]
    assert lines[0]=='MSHX1'
    while lines[i].startswith('LABEL '):
        name=lines[i][6:]
        material=int(lines[i+1].split()[1]);texture=int(lines[i+2].split()[1])
        nv,nt=map(int,lines[i+3].split()[1:]);i+=4
        v=[list(map(float,s.split())) for s in lines[i:i+nv]];i+=nv
        f=[tuple(map(int,s.split())) for s in lines[i:i+nt]];i+=nt
        assert all(len(p)==8 and all(math.isfinite(x) for x in p) for p in v),name
        assert all(len(t)==3 and min(t)>=0 and max(t)<nv for t in f),name
        out.append((name,material,texture,v,f))
    assert len(out)==int(lines[1].split()[1])
    mcount=int(lines[i].split()[1]);i=next(j for j in range(i,len(lines)) if lines[j].startswith('TEXTURES '))
    tcount=int(lines[i].split()[1]);names=lines[i+1:]
    assert len(names)==tcount
    for path in names:
        src=BASE/'pages'/Path(path.replace('\\','/')).name
        data=src.read_bytes();assert data[:4]==b'DDS ' and data[84:88]==b'DXT1',str(src)
        height=int.from_bytes(data[12:16],'little');width=int.from_bytes(data[16:20],'little')
        assert height>0 and width>0 and len(data)==128+max(1,(width+3)//4)*max(1,(height+3)//4)*8,str(src)
        shutil.copyfile(src,texture_dir/src.name)
    assert all(1<=m<=mcount and 0<=t<=tcount for _,m,t,_,_ in out)
    return out


for name,counts in audit.items():
    path=BASE/'msh'/f'{name}.msh';groups=parse_msh(path)
    assert counts=={'groups':len(groups),'vertices':sum(len(v) for _,_,_,v,_ in groups),'triangles':sum(len(f) for _,_,_,_,f in groups)}
    shutil.copyfile(path,mesh_dir/path.name)

# Triangle contact test for the representative cabinet in the loaded cockpit.
# It detects surface crossing, not containment. Mounting flanges are the
# intentional interface with the console, and are reported separately.
vertices=[];polygons=[];names=[]
for obj in bpy.context.scene.objects:
    if obj.type!='MESH' or not obj.name.startswith(('VC_','panel')):
        continue
    offset=len(vertices);vertices.extend(obj.matrix_world@x.co for x in obj.data.vertices)
    for face in obj.data.polygons:
        polygons.append(tuple(offset+x for x in face.vertices));names.append(obj.name)
tree=BVHTree.FromPolygons(vertices,polygons)
x,y,z=json.loads((BASE/'storage-placement.json').read_text())['center']
contacts={}
for group,_,_,v,f in parse_msh(BASE/'msh/pocket.msh'):
    # C4A plane normal -x; Orbiter up +y, right -z; MSH coordinates are x,z,y.
    world=[Vector((x-p[1],z-p[0],y+p[2])) for p in v]
    pairs=BVHTree.FromPolygons(world,f,all_triangles=True).overlap(tree)
    if pairs:
        contacts[group]=sorted(set(names[j] for _,j in pairs))
unexpected={k:v for k,v in contacts.items() if not k.startswith(('mount_flange','fixed_backboard','mount_fastener'))}
(BASE/'placement-audit.json').write_text(json.dumps({'mount_contacts':contacts,'unexpected_body_contacts':unexpected},indent=2))
assert not unexpected,unexpected
print(f'Validated {len(audit)} MSH, {len(list(texture_dir.glob("*.dds")))} DDS; C4A body has no crossing contacts. Mount interfaces: {contacts}')
