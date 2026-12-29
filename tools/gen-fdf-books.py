"""Generate original Flight Data File 3D book models (.msh) and cover texture (.dds) for the SSV VC.

Own procedural geometry and original cover artwork (no third-party FDF scans or textures).
Book positions are read from FdfBookMap.h (single source of truth shared with click quads).
Output: Meshes/SSV/OV/fdfBooks.msh and Textures/SSV/OV/fdfBooks.dds (uncompressed A8R8G8B8, 2048x1024).
Requires Pillow (PIL).
"""
import os
import re
import struct
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
HDR = ROOT / 'Orbitersdk/Space Shuttle Vessel/OV/vc/FdfBookMap.h'
MSH_OUT = ROOT / 'Meshes/SSV/OV/fdfBooks.msh'
DDS_OUT = ROOT / 'Textures/SSV/OV/fdfBooks.dds'

BOOKS_META = [
    # title lines, subtitle lines, cover bg RGB, text RGB, accent RGB
    (['ASCENT', 'CHECKLIST'], ['PRELAUNCH - MECO', 'POST INSERTION'], (22, 42, 86), (245, 247, 252), (245, 190, 45)),
    (['BFS', 'PROCEDURES'], ['DPS QUICK REFERENCE', 'TRACK-ENGAGE-EXIT'], (28, 58, 54), (240, 248, 244), (120, 220, 200)),
    (['POCKET', 'CHECKLIST'], ['PCL - QUICK REF', 'CREW ACTION CARDS'], (240, 198, 32), (20, 20, 20), (20, 20, 20)),
    (['ORBIT OPS', 'CHECKLIST'], ['COAST - OPS 2', 'FLIGHT OPERATIONS'], (28, 56, 108), (245, 248, 252), (245, 190, 45)),
    (['ENTRY', 'CHECKLIST'], ['DEORBIT PREP', 'ENTRY - TAEM - LNDG'], (112, 28, 38), (250, 244, 244), (245, 195, 65)),
]


def read_layout():
    text = HDR.read_text(encoding='utf-8')
    block = text.split('BOOK_LAYOUT[FDF_BOOK_COUNT] = {', 1)[1].split('};', 1)[0]
    rows = re.findall(r'\{\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\}', block)
    assert len(rows) == 5, rows
    return [tuple(float(v) for v in r) for r in rows]


def load_font(size, bold=True):
    p = r'C:\Windows\Fonts\arialbd.ttf' if bold else r'C:\Windows\Fonts\arial.ttf'
    return ImageFont.truetype(p, size)


def draw_centered(draw, cx, y, text, font, fill, max_w=None):
    if max_w is not None:
        while draw.textlength(text, font=font) > max_w and font.size > 10:
            font = load_font(font.size - 1, bold=(font.path.endswith('bd.ttf')) if getattr(font, 'path', None) else True)
    w = draw.textlength(text, font=font)
    draw.text((cx - w / 2.0, y), text, font=font, fill=fill)


def build_texture(layouts, out_path, preview_path):
    W, H = 2048, 1024
    img = Image.new('RGB', (W, H), (24, 26, 30))
    draw = ImageDraw.Draw(img)
    art_ws = []
    for i, ((cx, cy, planeZ, w, h), meta) in enumerate(zip(layouts, BOOKS_META)):
        col, row = i % 4, i // 4
        tx, ty = col * 512, row * 512
        art_w = int(round(512.0 * (w / h)))  # exact aspect match to book cover quad -> zero UV stretch
        art_ws.append(art_w)
        x0, x1 = tx, tx + art_w
        y0, y1 = ty, ty + 512
        bg, fg, accent = meta[2], meta[3], meta[4]
        draw.rectangle([x0, y0, x1, y1], fill=bg)
        # spine strip on left (darker / lighter band like a binder spine)
        spine = tuple(max(0, min(255, int(c * 0.72))) for c in bg) if sum(bg) > 300 else tuple(min(255, int(c * 1.15)) for c in bg)
        draw.rectangle([x0, y0, x0 + 26, y1], fill=spine)
        # outer printed border
        draw.rectangle([x0 + 32, y0 + 10, x1 - 10, y1 - 10], outline=fg, width=3)
        # header band
        draw.rectangle([x0 + 32, y0 + 10, x1 - 10, y0 + 92], fill=accent)
        band_fg = (20, 24, 30) if sum(accent) > 350 else (255, 255, 255)
        draw_centered(draw, (x0 + 32 + x1 - 10) / 2, y0 + 20, 'FLIGHT DATA FILE', load_font(24), band_fg, art_w - 70)
        draw_centered(draw, (x0 + 32 + x1 - 10) / 2, y0 + 50, 'SPACE SHUTTLE SSV', load_font(20), band_fg, art_w - 70)
        # main title lines
        title_y = y0 + 118
        for ln in meta[0]:
            draw_centered(draw, (x0 + 32 + x1 - 10) / 2, title_y, ln, load_font(44), fg, art_w - 64)
            title_y += 56
        # divider line
        draw.line([(x0 + 44, title_y + 10), (x1 - 22, title_y + 10)], fill=fg, width=3)
        # subtitle card
        cy_card = title_y + 28
        card_bg = (246, 246, 244) if sum(bg) < 380 else (28, 30, 34)
        card_fg = (20, 24, 32) if sum(bg) < 380 else (240, 240, 240)
        draw.rectangle([x0 + 42, cy_card, x1 - 20, cy_card + 112], fill=card_bg)
        sy = cy_card + 16
        for ln in meta[1]:
            draw_centered(draw, (x0 + 42 + x1 - 20) / 2, sy, ln, load_font(20), card_fg, art_w - 86)
            sy += 40
        # bottom FDF badge and original artwork note-free markings
        draw_centered(draw, (x0 + 32 + x1 - 10) / 2, y1 - 88, 'NSTS / FDF SERIES', load_font(19), fg, art_w - 80)
        draw_centered(draw, (x0 + 32 + x1 - 10) / 2, y1 - 58, 'SSV ORIGINAL COVER', load_font(15, False), fg, art_w - 80)
        draw.rectangle([x0 + 44, y1 - 30, x1 - 22, y1 - 22], fill=fg)
    # Standard uncompressed 32-bit DDS written by Pillow's native DDS writer (header masks and byte order guaranteed consistent)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out_path), format='DDS')
    if preview_path:
        # save downscaled preview of the 5 cover art rectangles side-by-side for visual QA
        pv = Image.new('RGB', (5 * 200 + 60, 270), (50, 50, 50))
        for i, aw in enumerate(art_ws):
            col, row = i % 4, i // 4
            crop = img.crop((col * 512, row * 512, col * 512 + aw, row * 512 + 512)).resize((200, 270 - 20))
            pv.paste(crop, (10 + i * 205, 10))
        pv.save(preview_path)
    return art_ws


def fmt(v):
    return ('%.6f' % v).rstrip('0').rstrip('.') or '0'


def write_msh(layouts, art_ws, path):
    lines = ['MSHX1', 'GROUPS %d' % (len(layouts) * 2)]
    for i, (cx, cy, planeZ, w, h) in enumerate(layouts):
        col, row = i % 4, i // 4
        aw = art_ws[i]
        u0 = (col * 512.0) / 2048.0
        u1 = (col * 512.0 + aw) / 2048.0
        v0 = row * 0.5
        v1 = v0 + 0.5
        xL, xR = cx - w / 2.0, cx + w / 2.0
        yB, yT = cy - h / 2.0, cy + h / 2.0
        zc = planeZ + 0.031  # cover quad offset (COVER_OFFSET in FdfBookMap.h)
        lines.append('LABEL fdfBook%d_cover' % i)
        lines.append('MATERIAL 1')
        lines.append('TEXTURE 1')
        lines.append('GEOM 4 4')
        lines.append('%s %s %s 0 0 1 %s %s' % (fmt(xL), fmt(yT), fmt(zc), fmt(u0), fmt(v0)))
        lines.append('%s %s %s 0 0 1 %s %s' % (fmt(xR), fmt(yT), fmt(zc), fmt(u1), fmt(v0)))
        lines.append('%s %s %s 0 0 1 %s %s' % (fmt(xL), fmt(yB), fmt(zc), fmt(u0), fmt(v1)))
        lines.append('%s %s %s 0 0 1 %s %s' % (fmt(xR), fmt(yB), fmt(zc), fmt(u1), fmt(v1)))
        # both windings on 2 triangles covering the full quad
        lines.extend(['0 1 2', '0 2 1', '1 3 2', '1 2 3'])

        # 3D binder body box: back at planeZ+0.002, front at planeZ+0.030 (BACK_OFFSET / FRONT_OFFSET)
        zb, zf = planeZ + 0.002, planeZ + 0.030
        faces = [
            # normal +z (front under cover), normal -z (back against wall), +x, -x, +y, -y
            ([(xL, yB, zf), (xR, yB, zf), (xR, yT, zf), (xL, yT, zf)], (0, 0, 1)),
            ([(xR, yB, zb), (xL, yB, zb), (xL, yT, zb), (xR, yT, zb)], (0, 0, -1)),
            ([(xR, yB, zf), (xR, yB, zb), (xR, yT, zb), (xR, yT, zf)], (1, 0, 0)),
            ([(xL, yB, zb), (xL, yB, zf), (xL, yT, zf), (xL, yT, zb)], (-1, 0, 0)),
            ([(xL, yT, zf), (xR, yT, zf), (xR, yT, zb), (xL, yT, zb)], (0, 1, 0)),
            ([(xL, yB, zb), (xR, yB, zb), (xR, yB, zf), (xL, yB, zf)], (0, -1, 0)),
        ]
        idxs = []
        for f in range(6):
            b = f * 4
            idxs.extend([(b, b + 1, b + 2), (b, b + 2, b + 3), (b, b + 2, b + 1), (b, b + 3, b + 2)])
        lines.append('LABEL fdfBook%d_body' % i)
        lines.append('MATERIAL %d' % (2 + i))
        lines.append('TEXTURE 0')
        lines.append('GEOM 24 %d' % len(idxs))
        for quad, n in faces:
            for vx, vy, vz in quad:
                lines.append('%s %s %s %d %d %d 0 0' % (fmt(vx), fmt(vy), fmt(vz), n[0], n[1], n[2]))
        for a1, b1, c1 in idxs:
            lines.append('%d %d %d' % (a1, b1, c1))

    body_rgb = [(18, 30, 60), (20, 46, 44), (200, 165, 22), (22, 42, 82), (90, 20, 30)]
    lines.append('MATERIALS 6')
    lines.extend([
        'MATERIAL FDF_Cover',
        '0.92 0.92 0.92 1',
        '0.92 0.92 0.92 1',
        '0.06 0.06 0.06 1 12',
        '0.34 0.34 0.34 1',
    ])
    for rgb in body_rgb:
        r, g, b = rgb
        lines.extend([
            'MATERIAL FDF_Body_%d_%d_%d' % rgb,
            '%.3f %.3f %.3f 1' % (r / 255.0, g / 255.0, b / 255.0),
            '%.3f %.3f %.3f 1' % (r / 255.0, g / 255.0, b / 255.0),
            '0.05 0.05 0.05 1 10',
            '%.3f %.3f %.3f 1' % (r / 255.0 * 0.25, g / 255.0 * 0.25, b / 255.0 * 0.25),
        ])
    lines.extend(['TEXTURES 1', r'SSV\OV\fdfBooks.dds'])
    path.write_bytes(('\r\n'.join(lines) + '\r\n').encode('ascii'))
    print('Wrote', path, 'groups', len(layouts) * 2, 'and', DDS_OUT)


if __name__ == '__main__':
    layouts = read_layout()
    preview = os.environ.get('FDF_PREVIEW_PNG', '')
    art_ws = build_texture(layouts, DDS_OUT, preview if preview else None)
    write_msh(layouts, art_ws, MSH_OUT)
