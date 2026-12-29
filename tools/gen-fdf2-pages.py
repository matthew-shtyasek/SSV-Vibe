"""STS-31 ORB OPS visual prototype; deliberately separate from release pages."""
import importlib.util
import json
import random
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/fdf2/pages'
FONT = Path('C:/Windows/Fonts')
SIZE = (1024, 1365)
PAPER = (242, 240, 230)
INK = (29, 33, 35)
spec = importlib.util.spec_from_file_location('fdf', Path(__file__).with_name('gen-fdf-pages.py'))
fdf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fdf)


def font(size, bold=False):
    return ImageFont.truetype(str(FONT / ('arialbd.ttf' if bold else 'arial.ttf')), size)


def wrap(draw, text, fnt, width):
    line = ''
    for word in text.split():
        candidate = (line + ' ' + word).strip()
        if line and draw.textlength(candidate, font=fnt) > width:
            yield line
            line = word
        else:
            line = candidate
    if line:
        yield line


def save(image, name):
    image.save(OUT / (name + '.png'))
    # Full-sheet UVs, no crop; DDS uses power-of-two dimensions.
    image.resize((1024, 1024), Image.Resampling.LANCZOS).save(OUT / (name + '.dds'), pixel_format='DXT1')


def page(title, number, section):
    img = Image.new('RGB', SIZE, PAPER)
    d = ImageDraw.Draw(img)
    d.text((145, 137), title.upper(), font=font(39, True), fill=INK)
    d.line((145, 194, 962, 194), fill=INK, width=2)
    d.text((145, 1260), 'ORB OPS / STS-31', font=font(23), fill=INK)
    d.text((962, 1260), f'{section}-{number}', anchor='ra', font=font(23), fill=INK)
    return img, d


def rows_page(title, section, source, rows):
    img, d = page(title, 1, section)
    y = 235
    d.text((145, y), 'PANEL', font=font(22, True), fill=INK)
    d.text((300, y), 'PROCEDURE', font=font(22, True), fill=INK)
    y += 37
    d.line((145,y,962,y),fill=INK,width=2)
    y += 18
    record = []
    for row, text, info in rows:
        d.text((145, y), row['panel'], font=font(26, True), fill=INK)
        for line in wrap(d, text, font(31), 660):
            d.text((300,y),line,font=font(31),fill=INK)
            y += 39
        for line in wrap(d, info, font(25), 640):
            d.text((315,y),line,font=font(25),fill=INK)
            y += 32
        y += 19
        record.append({'source':source,'row':row['source_row'],'printed':text,'note':info})
    if y > 1230:
        raise ValueError(f'Page overflow {title}: {y}')
    save(img, section.lower())
    return record


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    procedures = fdf.read_procedures(fdf.WORKBOOKS / 'STS-31.xls')
    # SFOM fig. 3.2-2 lists the commander's ORBIT OPS C/L in red.
    # The precise pigment for this flight is not known [E].
    book = Image.new('RGB', SIZE, (211, 155, 141))
    d = ImageDraw.Draw(book)
    d.rectangle((145, 127, 945, 1207), outline=INK, width=3)
    d.text((545, 180), 'NATIONAL SPACE TRANSPORTATION SYSTEM', font=font(27, True), fill=INK, anchor='ma')
    d.text((545, 235), 'FLIGHT DATA FILE', font=font(38, True), fill=INK, anchor='ma')
    # Original schematic insignia inspired by period document covers.
    d.polygon([(545,345),(395,610),(695,610)], outline=INK, width=7)
    d.polygon([(545,395),(520,479),(520,529),(480,570),(610,570),(570,529),(570,479)], fill=INK)
    d.text((545, 695), 'ORBIT OPS', font=font(68, True), fill=INK, anchor='ma')
    d.text((545, 780), 'CHECKLIST', font=font(56, True), fill=INK, anchor='ma')
    d.text((545, 920), 'STS-31', font=font(54, True), fill=INK, anchor='ma')
    d.text((545, 1140), 'SSV SIMULATION EDITION', font=font(25), fill=INK, anchor='ma')
    spine=Image.new('RGBA',(840,38),(0,0,0,0));sd=ImageDraw.Draw(spine)
    sd.text((420,19),'ORBIT OPS C/L  •  STS-31',font=font(31,True),anchor='mm',fill=INK)
    spine=spine.rotate(90,expand=True)
    book.paste(spine,(102,(SIZE[1]-spine.height)//2),spine)
    save(book, 'cover')
    img,d=page('Table of contents',1,'CONT')
    sections = [('ORBIT OPERATIONS','ORB-1'),('NOMINAL SYSTEM CHECKS','SYS-1'),('ELECTRICAL POWER','EPS-1')]
    for i,(name,ref) in enumerate(sections):
        y=260+i*100
        d.text((145,y),name,font=font(33,True),fill=INK)
        d.text((962,y),ref,font=font(30),anchor='ra',fill=INK)
        d.line((145,y+58,962,y+58),fill=(160,160,150),width=1)
    save(img,'contents')
    manifest=[]
    name='Fork Nominal System Checks'
    source=procedures[name]['rows']
    rows=[]
    for row in source:
        text=row['text'].replace('without modeled faults','with no fault indications')
        info=row['info']
        if row['source_row']==2:
            info='Confirm loads, temperatures, leak status and failure indications.'
        rows.append((row,text,info))
    manifest += rows_page('Nominal system checks','SYS',name,rows)
    name='Fork Orbit Operations'
    rows=[]
    for row in procedures[name]['rows']:
        info=row['info'].replace('Use the mission PDF and PDRS display;','Use PDRS display;')
        rows.append((row,row['text'],info))
    manifest += rows_page('Orbit operations','ORB',name,rows)
    name='Fork EPS Nominal'
    rows=[]
    for row in procedures[name]['rows']:
        info=row['info'].replace('For degraded power use Procedures_checklist_RU.pdf and EPS indications.','For degraded power, refer to appropriate contingency procedures and EPS indications.')
        rows.append((row,row['text'],info))
    manifest += rows_page('Electrical power','EPS',name,rows)
    # Labels, exported as an atlas with the book geometry.
    labels=Image.new('RGB',(1024,1024),(232,230,218)); d=ImageDraw.Draw(labels)
    d.text((512,75),'ORBIT OPS C/L  •  STS-31',font=font(53,True),anchor='mm',fill=INK)
    for i,(label,color) in enumerate([('CONT',(173,191,167)),('ORB',(163,187,190)),('SYS',(216,192,145)),('EPS',(180,193,154))]):
        x=i*256
        d.rectangle((x,160,x+255,512),fill=color)
        d.text((x+128,336),label,font=font(55,True),anchor='mm',fill=INK)
    labels.save(OUT/'labels.png'); labels.save(OUT/'labels.dds',pixel_format='DXT1')
    # Subtle woven cloth relief in the actual diffuse atlas, so the MSH
    # retains the visual character without Blender-only shader graphs.
    rng=random.Random(31); fabric=Image.new('RGB',(512,512)); pixels=fabric.load()
    for y in range(512):
        for x in range(512):
            weave=(3 if x%4<2 else -3)+(3 if y%4<2 else -3)+rng.randint(-4,4)
            pixels[x,y]=(177+weave,169+weave,148+weave)
    fabric.save(OUT/'fabric.png');fabric.save(OUT/'fabric.dds',pixel_format='DXT1')
    badge=Image.new('RGB',(512,256),(209,204,186));d=ImageDraw.Draw(badge)
    d.rectangle((15,15,497,241),outline=(125,119,105),width=4)
    d.text((256,100),'C4A',font=font(78,True),anchor='mm',fill=INK)
    d.text((256,181),'FDF',font=font(35,True),anchor='mm',fill=INK)
    badge.save(OUT/'pocket_label.png');badge.save(OUT/'pocket_label.dds',pixel_format='DXT1')
    (OUT/'source-map.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    for item in manifest:
        assert not any(word in (item['printed']+' '+item['note']).upper() for word in ('FORK','AUTO ONLY','REVIEW THE MISSION PDF','PRO / FAIL','CHECKLIST_RU.PDF'))
    print(f'{len(manifest)} source rows, 5 sample pages, 1 label atlas')


if __name__ == '__main__':
    main()
