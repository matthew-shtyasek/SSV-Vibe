"""Audit all mission FDF editions against the attachment/obstruction geometry."""
import json, math, zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
LAYOUT=json.loads((ROOT/'Config/SSV/FDF/layout.json').read_text())
CLEAR=json.loads((ROOT/'Config/SSV/FDF/clearance.json').read_text())
FORMATS={'small':(.1524,.2032),'large':(.2159,.2794)}
def projection(rect,axis):
    return rect[3]*abs(math.cos(axis-rect[2]))+rect[4]*abs(math.sin(axis-rect[2]))
def intersects(a,b):
    for axis in (a[2],a[2]+math.pi/2,b[2],b[2]+math.pi/2):
        if abs((a[0]-b[0])*math.cos(axis)+(a[1]-b[1])*math.sin(axis))>=projection(a,axis)+projection(b,axis):return False
    return True
def witness(surface,fmt):
    w,h=FORMATS[fmt]; blocks=[(x,y,0,hw,hh) for x,y,hw,hh in CLEAR[surface['id']]]
    for deg in (0,-15,15,-30,30,-45,45,-60,60,-90,90,180):
        angle=math.radians(deg);c=math.cos(angle);s=math.sin(angle)
        aw=.031*abs(c)+.028*abs(s);ah=.031*abs(s)+.028*abs(c)
        mx=surface['width']/2-aw;my=surface['height']/2-ah
        if mx<0 or my<0:continue
        points=sorted(((mx*(ix-10)/10,my*(iy-10)/10) for ix in range(21) for iy in range(21)),key=lambda p:(p[0]+(h/2+.012)*s)**2+(p[1]-(h/2+.012)*c+.017)**2)
        for ax,ay in points:
            x=ax+(h/2+.012)*s;y=ay-(h/2+.012)*c
            body=(x-.017*s,y+.017*c,angle,w/2+.015,h/2+.026)
            if abs(body[0])+projection(body,0)>surface['bodyWidth']/2 or abs(body[1])+projection(body,math.pi/2)>surface['bodyHeight']/2:continue
            if any(intersects(body,block) for block in blocks):continue
            return round(x,4),round(y,4),deg
    return None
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
    for reader in LAYOUT['readers']:
        for fmt,(w,h) in FORMATS.items():
            z=.045 if fmt=='small' else reader['largeNormalOffset']
            assert not any(abs(x)<w/2+.0275 and abs(y)<h/2+.0305 and abs(v-z)<.0345 for x,y,v in CLEAR['readers'][reader['id']]), (reader['id'],fmt)
    print(f'{len(LAYOUT["readers"])*2} default reading envelopes clear of the sampled static cockpit geometry')
if __name__=='__main__':main()
