"""Makes the meshes and the textures of the panels of the lower aft wall of the flight deck (A11, A12, A13, A14, A15) from the panel diagrams of the Crew Operations Manual
(USA007587 Rev. A, appendix A: A11 on page A-49 = page 1071 of docs\\apu\\COM.pdf, A12 and A13 on A-51 = 1073, A14 on A-52 = 1074, A15 (OV-104) on A-53 = 1075).

The texture of a panel is the diagram turned to the tones of the wall texture (stsvc02.dds): the face is the dark grey of the wall, the lines and the lettering the light grey of its paint.

A12, A13, A14: a plane facing forward (z = 0), the origin at the corner with the lowest x (the diagram is seen by a crew member who faces aft, so the left of the diagram is the starboard
side, the highest x). The three panels fill the block of the wall that the wall texture has painted panels in (x from -0.90 to 0.90, y from 1.78 to 2.08); the diagram keeps its proportions
in the middle of the texture and the margins are the face of the panel. A14 gets its six levers (the PYRO PORT RMS row) on the positions of the toggles of the diagram; they are copied from
the mesh of the levers of the first version.

A11 and A15: in the cabin they are on the side walls, so the diagram is a flat sheet on the plane of the side wall (VC.msh, group 081_cockpit: the wall leans inward, the plane goes through
the slanted edge of the aft wall and runs forward along z), starting at the aft corner and keeping the proportions of the diagram (no squeezing and no shear). The strip of the aft wall between
the block of the panels and the edge, where the wall texture has painted bits of a panel, is covered by a plain face (one texel of the face is used for it), the same height as the panels of the row.

Usage: python -I tools\\gen-aft-panels.py [path to pdftoppm.exe]
The numbers that the code needs (the place of the panels and of the levers) are printed at the end."""
import subprocess, sys, os, tempfile, math
import numpy as np
from PIL import Image, ImageDraw

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
pdf = r"H:\!SSV\docs\apu\COM.pdf"
pdftoppm = sys.argv[1] if len(sys.argv) > 1 else r"F:\Program Files\MiKTeX\miktex\bin\x64\pdftoppm.exe"
DPI = 300
K = DPI / 130.0  # the boxes below were read on pages rendered at 130 dpi

BLOCK_HALF_WIDTH = 0.90  # [m] the block of the wall that has the painted panels (the seams of the lockers are at +0.89 and -0.90)
GAP = 0.0075  # [m] between the panels of the row
PANEL_W = (2.0 * BLOCK_HALF_WIDTH - 2.0 * GAP) / 3.0  # [m]
PANEL_H = 0.30  # [m]
ROW_Y = 1.78  # [m] the lower edge: where the lockers (A16, A17) begin on the wall texture
TEX_W = 1024
TEX_H = int(round(TEX_W * PANEL_H / PANEL_W))
FACE = np.array([77.0, 79.0, 80.0])  # B, G, R of the face (the wall texture: (80, 79, 77) at the cover of the pyro section)
INK = np.array([196.0, 202.0, 204.0])  # B, G, R of the lines and the lettering
INK_GAIN = 2.0  # the thin lines of the diagram lose strength when the diagram is made smaller

ROW = {
    # name: (page, box on the page at 130 dpi: left, top, right, bottom, x of the lowest x corner)
    "A12": (1073, (163, 130, 970, 578), BLOCK_HALF_WIDTH - PANEL_W),
    "A13": (1073, (163, 672, 970, 1100), -PANEL_W / 2.0),
    "A14": (1074, (165, 133, 968, 585), -BLOCK_HALF_WIDTH),
}
WALL_Z = 12.476
PANEL_Z = WALL_Z + 0.002

# the side strips: the wall mesh (VC.msh, group 081_cockpit) is a trapezoid, the edge goes from x = 1.36 at y = 1.584 to x = 1.046 at y = 2.109 (starboard) and from -1.365 to -1.051 (port)
EDGE_STBD = ((1.584, 1.36), (2.109, 1.046))
EDGE_PORT = ((1.584, -1.365), (2.109, -1.051))
STRIP_Y = (1.59, ROW_Y + PANEL_H)  # [m] the lower edge of the strips (the wall is from 1.584) and the upper edge: the same as the top of the row of the panels
PANEL_LIFT = PANEL_Z - WALL_Z  # [m] the distance of the panels from the surface they are on (the aft wall, the side wall)
FACE_UV = (0.02, 0.005)  # a texel of the textures of the strips that is the face (outside of the polygon of the diagram)
STRIPS = {
    # name: (page, box at 130 dpi, side, the inside of the outline of the diagram as a polygon, in the pixels of a copy of the crop that is 700 x 867 (A11) and 678 x 900 (A15) pixels big)
    # The diagrams are drawn with the outline of the real panel, with the lines of the breaks (zigzags, steps, tabs) and with the sloped edge: the strips have their own edge (the edge of the wall), so only
    # the inside of the outline is used and the outline and the marks of the breaks are not drawn (the panel is a rectangle on the side wall).
    "A11": (1071, (400, 622, 752, 1058), "stbd", (700, 867), [(88, 14), (668, 14), (668, 848), (475, 848), (475, 826), (435, 826), (435, 848), (17, 848), (17, 528), (45, 528), (45, 478), (17, 478), (17, 118), (30, 118)]),
    "A15": (1075, (160, 128, 975, 1210), "port", (678, 900), [(40, 14), (430, 14), (642, 370), (642, 415), (628, 415), (628, 462), (642, 462), (642, 688), (333, 874), (40, 874)]),
}
STRIP_TEX_W = 768

# the toggles of the row PORT RMS on the diagram A14, in the fractions of the width (from the left, the starboard side) and of the height (from the top) of the diagram
A14_LEVERS_FX = [0.510, 0.572, 0.633, 0.698, 0.761, 0.842]
A14_LEVERS_FY = 0.742
LEVER_AXIS_ABOVE_CENTER = 0.0921 - 0.09145  # [m] the axis of a lever is a little above the middle of its box (the same in all the versions of the mesh)


def render(page):
    d = tempfile.mkdtemp()
    subprocess.run([pdftoppm, "-f", str(page), "-l", str(page), "-r", str(DPI), "-png", pdf, os.path.join(d, "p")], check=True, stderr=subprocess.DEVNULL)
    f = [x for x in os.listdir(d) if x.endswith(".png")][0]
    return Image.open(os.path.join(d, f)).convert("L")


def inside_only(diagram, size, polygon):
    """white outside of the polygon (the polygon is given in the pixels of a copy of the diagram of the size `size`)"""
    w, h = diagram.size
    mask = Image.new("L", (w, h), 0)
    ImageDraw.Draw(mask).polygon([(x * w / size[0], y * h / size[1]) for (x, y) in polygon], fill=255)
    white = Image.new("L", (w, h), 255)
    return Image.composite(diagram, white, mask)


def tone(diagram, w, h, margin_fill=True):
    """the diagram in the tones of the wall; the texture is w x h, the diagram keeps its proportions in the middle (the margins are the face)"""
    dw, dh = diagram.size
    scale = min(w / dw, h / dh)
    nw, nh = int(round(dw * scale)), int(round(dh * scale))
    small = diagram.resize((nw, nh), Image.LANCZOS)
    canvas = Image.new("L", (w, h), 255)
    canvas.paste(small, ((w - nw) // 2, (h - nh) // 2))
    ink = 1.0 - np.asarray(canvas, dtype=float) / 255.0
    t = np.clip(ink * INK_GAIN, 0.0, 1.0)
    out = FACE[None, None, :] + t[:, :, None] * (INK - FACE)[None, None, :]
    out += np.random.default_rng(12).normal(0.0, 1.6, (h, w, 1))
    out = np.clip(out, 0, 255).astype(np.uint8)
    return np.dstack([out, np.full((h, w, 1), 255, np.uint8)]), ((w - nw) / 2.0 / w, nw / w)  # BGRA, (the left margin, the width of the diagram) as the fractions of the texture


def write_dds(path, bgra):
    h, w = bgra.shape[:2]
    hdr = bytearray(128)
    hdr[0:4] = b"DDS "
    hdr[4:8] = (124).to_bytes(4, "little")
    hdr[8:12] = (0x100F).to_bytes(4, "little")  # caps, height, width, pitch, pixelformat
    hdr[12:16] = h.to_bytes(4, "little")
    hdr[16:20] = w.to_bytes(4, "little")
    hdr[20:24] = (w * 4).to_bytes(4, "little")
    hdr[76:80] = (32).to_bytes(4, "little")  # the size of the pixel format
    hdr[80:84] = (0x41).to_bytes(4, "little")  # alpha pixels, rgb
    hdr[88:92] = (32).to_bytes(4, "little")
    hdr[92:96] = (0x00FF0000).to_bytes(4, "little")
    hdr[96:100] = (0x0000FF00).to_bytes(4, "little")
    hdr[100:104] = (0x000000FF).to_bytes(4, "little")
    hdr[104:108] = (0xFF000000).to_bytes(4, "little")
    hdr[108:112] = (0x1000).to_bytes(4, "little")  # caps: texture
    open(path, "wb").write(bytes(hdr) + bgra.tobytes())


def fmt(v):
    return ("%.6f" % v).rstrip("0").rstrip(".") if abs(v) > 1e-9 else "0"


def plane_group(w, h):
    return ("LABEL panel\nMATERIAL 1\nTEXTURE 1\nGEOM 4 2\n"
            "%s %s 0 0 0 1 0 0\n0 %s 0 0 0 1 1 0\n%s 0 0 0 0 1 0 1\n0 0 0 0 0 1 1 1\n0 1 2\n1 3 2\n" % (fmt(w), fmt(h), fmt(h), fmt(w)))


def strip_group(side, diagram_aspect):
    """A11 / A15: the face on the strip of the aft wall (the plane z = 0 of the mesh) and the diagram on the side wall (the plane through the edge of the aft wall and the z axis).
    diagram_aspect = width / height of the diagram. The vertices are relative to the offset (0, 0, PANEL_Z)."""
    (y0, x0), (y1, x1) = EDGE_STBD if side == "stbd" else EDGE_PORT
    sign = 1.0 if side == "stbd" else -1.0
    slope = (x1 - x0) / (y1 - y0)  # dx/dy of the edge
    # the normal of the side wall, to the inside of the cabin
    norm = math.hypot(1.0, slope)
    n = (-sign / norm, -abs(slope) / norm)

    def edge_point(y):
        """the edge of the wall at the height y, lifted from the side wall"""
        return (x0 + slope * (y - y0) + PANEL_LIFT * n[0], y + PANEL_LIFT * n[1])

    ya, yb = STRIP_Y
    height = (yb - ya) * norm  # the height of the diagram along the slope of the side wall
    width = height * diagram_aspect
    verts = []  # x, y, z, nx, ny, nz, u, v
    inner = sign * BLOCK_HALF_WIDTH
    fu, fv = FACE_UV
    for y in (yb, ya):  # the aft wall: the upper row, then the lower row (the edge, the inner side)
        ex, ey = edge_point(y)
        verts.append((ex, ey, 0.0, 0.0, 0.0, 1.0, fu, fv))
        verts.append((inner, ey, 0.0, 0.0, 0.0, 1.0, fu, fv))
    for y, v in ((yb, 0.0), (ya, 1.0)):  # the side wall: the aft side, the forward side
        ex, ey = edge_point(y)
        u_aft, u_fwd = (1.0, 0.0) if side == "stbd" else (0.0, 1.0)  # facing the wall, the aft corner is on the right for the starboard wall and on the left for the port wall
        verts.append((ex, ey, 0.0, n[0], n[1], 0.0, u_aft, v))
        verts.append((ex, ey, width, n[0], n[1], 0.0, u_fwd, v))
    tris = [(0, 1, 2), (1, 3, 2), (4, 5, 6), (5, 7, 6)]
    fixed = []
    for (i, j, k) in tris:
        p, q, r = [verts[m] for m in (i, j, k)]
        e1 = (q[0] - p[0], q[1] - p[1], q[2] - p[2])
        e2 = (r[0] - p[0], r[1] - p[1], r[2] - p[2])
        c = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        facing = c[0] * p[3] + c[1] * p[4] + c[2] * p[5]  # the geometric normal against the normal of the vertex
        fixed.append((i, j, k) if facing > 0 else (i, k, j))
    text = "LABEL panel\nMATERIAL 1\nTEXTURE 1\nGEOM %d %d\n" % (len(verts), len(fixed))
    for v in verts:
        text += " ".join(fmt(c) for c in v) + "\n"
    for (i, j, k) in fixed:
        text += "%d %d %d\n" % (i, j, k)
    return text, width, height


def split_lever_groups(text):
    """the groups L1..L6 of the mesh of A14: label -> (head lines, vertex fields, triangle lines)"""
    lines = text.replace("\r\n", "\n").split("\n")
    groups, i = {}, 0
    while i < len(lines):
        if lines[i].startswith("LABEL L"):
            label = lines[i].split()[1]
            j = i + 1
            while not lines[j].startswith("GEOM"):
                j += 1
            nv, nt = map(int, lines[j].split()[1:3])
            groups[label] = (lines[i:j + 1], [l.split() for l in lines[j + 1:j + 1 + nv]], lines[j + 1 + nv:j + 1 + nv + nt])
            i = j + 1 + nv + nt
        else:
            i += 1
    mats = text.replace("\r\n", "\n")
    mats = mats[mats.index("MATERIALS 7"):mats.index("TEXTURES")]
    return groups, mats


def write_mesh(path, body):
    open(path, "wb").write(body.replace("\n", "\r\n").encode("latin-1"))


def main():
    mesh_dir = os.path.join(root, "Meshes", "SSV", "OV")
    tex_dir = os.path.join(root, "Textures", "SSV", "OV")
    old = open(os.path.join(mesh_dir, "panelA14.msh"), "rb").read().decode("latin-1")
    levers, mats = split_lever_groups(old)
    pages = {}

    def page_crop(page, box):
        if page not in pages:
            pages[page] = render(page)
        return pages[page].crop(tuple(int(v * K) for v in box))

    print("panel   x(lowest)   y(lower edge)   z")
    for name, (page, box, px) in ROW.items():
        bgra, (margin, dwidth) = tone(page_crop(page, box), TEX_W, TEX_H)
        write_dds(os.path.join(tex_dir, "panel%s.dds" % name), bgra)
        body = "MSHX1\nGROUPS %d\n" % (7 if name == "A14" else 1)
        body += plane_group(PANEL_W, PANEL_H)
        textures = "TEXTURES 1\nSSV\\OV\\panel%s.dds\n" % name
        if name == "A14":
            textures = "TEXTURES 2\nSSV\\OV\\panelA14.dds\nSSV\\OV\\panelC3.dds\n"
            cy = PANEL_H * (1.0 - A14_LEVERS_FY)
            xs_axis = []
            for i in range(6):
                head, verts, tris = levers["L%d" % (i + 1)]
                u = margin + A14_LEVERS_FX[i] * dwidth  # on the texture, from the left (the starboard side)
                x_axis = PANEL_W * (1.0 - u)
                xs_axis.append(round(x_axis, 4))
                xs = [float(v[0]) for v in verts]
                ys = [float(v[1]) for v in verts]
                dx = x_axis - (min(xs) + max(xs)) / 2.0
                dy = cy - ((min(ys) + max(ys)) / 2.0 + LEVER_AXIS_ABOVE_CENTER)
                body += "\n".join(head) + "\n"
                for v in verts:
                    v = list(v)
                    v[0] = fmt(float(v[0]) + dx)
                    v[1] = fmt(float(v[1]) + dy)
                    body += " ".join(v) + "\n"
                body += "\n".join(tris) + "\n"
            print("A14 levers: x = %s, y = %s (from the lower edge of the panel), the axis z = 0.0035; the panel is %.4f x %.4f m" % (xs_axis, round(cy, 4), PANEL_W, PANEL_H))
        body += mats + textures
        write_mesh(os.path.join(mesh_dir, "panel%s.msh" % name), body)
        print("%s   %.4f   %.3f   %.3f" % (name, px, ROW_Y, PANEL_Z))

    for name, (page, box, side, thumb, polygon) in STRIPS.items():
        crop = inside_only(page_crop(page, box), thumb, polygon)
        h = int(round(STRIP_TEX_W * crop.size[1] / crop.size[0]))
        bgra, _ = tone(crop, STRIP_TEX_W, h)
        write_dds(os.path.join(tex_dir, "panel%s.dds" % name), bgra)
        group, width, height = strip_group(side, crop.size[0] / float(crop.size[1]))
        body = "MSHX1\nGROUPS 1\n" + group + mats + "TEXTURES 1\nSSV\\OV\\panel%s.dds\n" % name
        write_mesh(os.path.join(mesh_dir, "panel%s.msh" % name), body)
        print("%s   %s side: the face on the aft wall and the diagram %.3f x %.3f m on the side wall (the vertices are on the wall coordinates, offset 0, 0, %.3f)" % (name, side, width, height, PANEL_Z))


if __name__ == "__main__":
    main()
