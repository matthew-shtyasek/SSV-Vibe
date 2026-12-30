"""Audit all mission FDF editions against the attachment/obstruction geometry."""
import json, math, zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
LAYOUT=json.loads((ROOT/'Config/SSV/FDF/layout.json').read_text())
CLEAR=json.loads((ROOT/'Config/SSV/FDF/clearance.json').read_text())
FORMATS={'small':(.1524,.2032),'large':(.2159,.2794)}
ANGLES=(0,-15,15,-30,30,-45,45,-60,60,-90,90,180)
def projection(rect,axis):
    return rect[3]*abs(math.cos(axis-rect[2]))+rect[4]*abs(math.sin(axis-rect[2]))
def intersects(a,b):
    for axis in (a[2],a[2]+math.pi/2,b[2],b[2]+math.pi/2):
        if abs((a[0]-b[0])*math.cos(axis)+(a[1]-b[1])*math.sin(axis))>=projection(a,axis)+projection(b,axis):return False
    return True
def anchors(surface):
    for deg in ANGLES:
        angle=math.radians(deg);c=math.cos(angle);s=math.sin(angle)
        aw=.031*abs(c)+.028*abs(s);ah=.031*abs(s)+.028*abs(c)
        mx=surface['width']/2-aw;my=surface['height']/2-ah
        if mx<0 or my<0:continue
        # Match the tiny inset used by ClampToSurface, including at the edges.
        mx=max(0,mx-1e-8);my=max(0,my-1e-8)
        for ix in range(21):
            for iy in range(21):
                yield mx*(ix-10)/10,my*(iy-10)/10,angle

def pose_at_anchor(anchor,fmt):
    ax,ay,angle=anchor
    _,h=FORMATS[fmt]
    shift=h/2+.012
    return ax+shift*math.sin(angle),ay-shift*math.cos(angle),angle

def fits(surface,blocks,anchor,fmt):
    w,h=FORMATS[fmt]
    x,y,angle=pose_at_anchor(anchor,fmt)
    body=(x-.017*math.sin(angle),y+.017*math.cos(angle),angle,w/2+.015,h/2+.026)
    if abs(body[0])+projection(body,0)>surface['bodyWidth']/2 or abs(body[1])+projection(body,math.pi/2)>surface['bodyHeight']/2:return False
    return not any(intersects(body,block) for block in blocks)

def witness(surface,fmt):
    blocks=[(x,y,0,hw,hh) for x,y,hw,hh in CLEAR[surface['id']]]
    def preference(anchor):
        x,y,angle=pose_at_anchor(anchor,fmt)
        return ANGLES.index(round(math.degrees(angle))),x*x+(y+.017)**2
    for anchor in sorted(anchors(surface),key=preference):
        if fits(surface,blocks,anchor,fmt):
            x,y,angle=pose_at_anchor(anchor,fmt)
            return round(x,4),round(y,4),round(math.degrees(angle))
    return None

def audit_reuse(surface):
    blocks=[(x,y,0,hw,hh) for x,y,hw,hh in CLEAR[surface['id']]]
    small_only=shared=0
    for anchor in anchors(surface):
        small=fits(surface,blocks,anchor,'small')
        large=fits(surface,blocks,anchor,'large')
        # At a fixed clamp grip, the smaller footprint is contained in the
        # larger one. A large-to-small replacement must therefore fit.
        assert not large or small, (surface['id'],anchor)
        if large:shared+=1
        elif small:small_only+=1
    assert shared>0, surface['id']
    return shared,small_only
def main():
    with zipfile.ZipFile(ROOT/'tools/fdf-pages.zip') as archive:
        editions=[(name,b['id'],b['format']) for name in archive.namelist() if name.endswith('runtime.json') for b in json.loads(archive.read(name))['books']]
    assert len(editions)==66
    matrix={s['id']:{fmt:witness(s,fmt) for fmt in FORMATS} for s in LAYOUT['mounts']}
    print('| Surface | Small | Large |');print('|---|---|---|')
    for s,row in matrix.items():print('|',s,'|',row['small'] or 'blocked','|',row['large'] or 'blocked','|')
    pairs=[(mission,id,fmt,surface,bool(row[fmt])) for mission,id,fmt in editions for surface,row in matrix.items()]
    print(f'{len(editions)} editions, {len(pairs)} edition/surface pairs, {sum(p[-1] for p in pairs)} accessible')
    assert all(any(p[-1] for p in pairs if p[:3]==edition) for edition in editions)
    assert all(matrix[s]['large'] for s in ('FWD_CDR_GLASS','FWD_PLT_GLASS','FWD_CENTER'))
    print('| Surface | Clamp poses reusable by both sizes | Small-only clamp poses |')
    print('|---|---:|---:|')
    for surface in LAYOUT['mounts']:
        shared,small_only=audit_reuse(surface)
        print(f"| {surface['id']} | {shared} | {small_only} |")
    for reader in LAYOUT['readers']:
        for fmt,(w,h) in FORMATS.items():
            z=.045 if fmt=='small' else reader['largeNormalOffset']
            assert not any(abs(x)<w/2+.0275 and abs(y)<h/2+.0305 and abs(v-z)<.0345 for x,y,v in CLEAR['readers'][reader['id']]), (reader['id'],fmt)
    print(f'{len(LAYOUT["readers"])*2} default reading envelopes clear of the sampled static cockpit geometry')
if __name__=='__main__':main()
