"""Conservative surface obstruction map from the installed VC and panel triangles.

Each blocked rectangle covers projected geometry in the document/clamp slab.
It is a spatial broad phase used during continuous placement, not a set of slots.
"""
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
LAYOUT=ROOT/'Config/SSV/FDF/layout.json'
OUT=LAYOUT.with_name('clearance.json')
PANELS=('VC',*(p.stem for p in sorted((ROOT/'Meshes/SSV/OV').glob('panel*.msh'))))


def dot(a,b):return sum(x*y for x,y in zip(a,b))
def subtract(a,b):return tuple(x-y for x,y in zip(a,b))
def unit(a):
    n=math.sqrt(dot(a,a));return tuple(x/n for x in a)
def cross(a,b):return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])


def triangles():
    for name in PANELS:
        path=ROOT/'Meshes/SSV/OV'/f'{name}.msh'
        if not path.exists():continue
        lines=path.read_text(encoding='latin-1').splitlines()
        for i,line in enumerate(lines):
            if not line.startswith('GEOM '):continue
            nv,nt=map(int,line.split()[1:3]);v=[tuple(map(float,x.split()[:3])) for x in lines[i+1:i+1+nv]]
            if not v or max(x[2] for x in v)<8:continue
            for t in lines[i+1+nv:i+1+nv+nt]:yield tuple(v[j] for j in map(int,t.split()[:3]))


def clip(poly,z,positive):
    result=[]
    if not poly:return result
    previous=poly[-1];previous_in=(previous[2]>=z) if positive else (previous[2]<=z)
    for p in poly:
        inside=(p[2]>=z) if positive else (p[2]<=z)
        if inside != previous_in:
            u=(z-previous[2])/(p[2]-previous[2]);result.append(tuple(a+(b-a)*u for a,b in zip(previous,p)))
        if inside:result.append(p)
        previous,previous_in=p,inside
    return result


def build(surfaces):
    data=list(triangles());out={}
    for s in surfaces:
        n=unit(s['normal']);u=unit(subtract((0,1,0),tuple(x*n[1] for x in n)));r=unit(cross(n,u))
        w,h=s.get('bodyWidth',s['width']),s.get('bodyHeight',s['height']);step=.0125;nx=math.ceil(w/step);ny=math.ceil(h/step);dx=w/nx;dy=h/ny
        grid=set()
        for triangle in data:
            local=[subtract(p,s['center']) for p in triangle]
            p=[(dot(a,r),dot(a,u),dot(a,n)) for a in local]
            # Include geometry in front of the attachment plane; ignore its backing.
            if max(a[2] for a in p)<.009 or min(a[2] for a in p)>.045:continue
            if max(a[0] for a in p)<-w/2 or min(a[0] for a in p)>w/2 or max(a[1] for a in p)<-h/2 or min(a[1] for a in p)>h/2:continue
            poly=clip(clip(p,.009,True),.045,False)
            if not poly:continue
            x0=max(0,int((min(a[0] for a in poly)+w/2)/dx));x1=min(nx-1,int((max(a[0] for a in poly)+w/2)/dx))
            y0=max(0,int((min(a[1] for a in poly)+h/2)/dy));y1=min(ny-1,int((max(a[1] for a in poly)+h/2)/dy))
            for x in range(x0,x1+1):
                for y in range(y0,y1+1):grid.add((x,y))
        rects=[]
        for y in range(ny):
            start=None
            for x in range(nx+1):
                if (x,y) in grid:
                    if start is None:start=x
                elif start is not None:
                    rects.append([round((start+x)*dx/2-w/2,6),round((y+.5)*dy-h/2,6),round((x-start)*dx/2,6),round(dy/2,6)])
                    start=None
        out[s['id']]=rects
        print(s['id'],len(grid),'blocked cells;',len(rects),'rectangles')
    return out


def triangle_box(triangle, center, half):
    points=[subtract(p,center) for p in triangle]
    axes=((1,0,0),(0,1,0),(0,0,1))
    edges=[subtract(points[(i+1)%3],points[i]) for i in range(3)]
    for axis in (*axes,cross(edges[0],edges[1]),*(cross(e,a) for e in edges for a in axes)):
        projected=[dot(p,axis) for p in points]
        extent=sum(abs(a)*h for a,h in zip(axis,half))
        if min(projected)>extent or max(projected)<-extent:return False
    return True


def reading_clearance(readers):
    data=list(triangles());out={};step=.025;half=(step/2,)*3
    for s in readers:
        n=unit(s['normal']);u=unit(subtract((0,1,0),tuple(x*n[1] for x in n)));r=unit(cross(n,u))
        grid=set();limits=(12,15,12)
        for triangle in data:
            p=[subtract(q,s['center']) for q in triangle]
            p=[(dot(a,r),dot(a,u),dot(a,n)) for a in p]
            ranges=[range(max(-l,math.ceil(min(a[k] for a in p)/step-.5)),min(l,math.floor(max(a[k] for a in p)/step+.5))+1) for k,l in enumerate(limits)]
            for x in ranges[0]:
                for y in ranges[1]:
                    for z in ranges[2]:
                        if (x,y,z) not in grid and triangle_box(p,(x*step,y*step,z*step),half):grid.add((x,y,z))
        out[s['id']]=[[round(x*step,6),round(y*step,6),round(z*step,6)] for x,y,z in sorted(grid)]
        print('reading',s['id'],len(grid),'occupied voxels')
    return out


if __name__=='__main__':
    layout=json.loads(LAYOUT.read_text())
    result=build(layout['mounts'])
    result['readers']=reading_clearance(layout.get('readers',[]))
    OUT.write_text(json.dumps(result,separators=(',',':'))+'\n',encoding='utf-8')
