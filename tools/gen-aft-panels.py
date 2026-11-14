"""Makes the meshes and the textures of the panels of the lower aft wall of the flight deck (A12, A13, A14) from the panel diagrams of the Crew Operations Manual
(USA007587 Rev. A, appendix A, pages A-51 and A-52 = pages 1073 and 1074 of docs\\apu\\COM.pdf).

The texture of a panel is the diagram turned to the tones of the wall texture (stsvc02.dds): the face is the dark grey of the wall, the lines and the lettering the light grey of its paint.
The mesh is a plane of the size of the panel, facing forward (z = 0), its origin the corner with the lowest x (the diagram is seen by a crew member who faces aft, so the left of the diagram
is the starboard side, the highest x). A14 gets its six levers (the PYRO PORT RMS row) on the positions of the toggles of the diagram; they are copied from the mesh of the levers of the first version.

Usage: python -I tools\\gen-aft-panels.py [path to pdftoppm.exe]
The numbers that the code needs (the place of the panels and of the levers) are printed at the end."""
import subprocess, sys, os, tempfile
import numpy as np
from PIL import Image

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
pdf = r"H:\!SSV\docs\apu\COM.pdf"
pdftoppm = sys.argv[1] if len(sys.argv) > 1 else r"F:\Program Files\MiKTeX\miktex\bin\x64\pdftoppm.exe"
DPI = 300
K = DPI / 130.0  # the boxes below were read on pages rendered at 130 dpi

PANEL_W, PANEL_H = 0.52, 0.2925  # [m] the three panels have the same size on the diagrams (800 x 450 units); the width is that of A6U, A7U and A8A2 of the cabin mesh (0.52 m), under which they stand
TEX_W, TEX_H = 1024, 576
FACE = np.array([77.0, 79.0, 80.0])  # B, G, R of the face (the wall texture: (80, 79, 77) at the cover of the pyro section)
INK = np.array([196.0, 202.0, 204.0])  # B, G, R of the lines and the lettering
INK_GAIN = 2.0  # the thin lines of the diagram lose strength when the diagram is made smaller

PANELS = {
    # name: (page, box on the page at 130 dpi: left, top, right, bottom, place: x of the lowest x corner and y of the lower edge on the wall, z in front of the wall z = 12.476)
    "A12": (1073, (163, 130, 970, 578), (0.262, 1.78)),
    "A13": (1073, (163, 672, 970, 1100), (-0.263, 1.78)),
    "A14": (1074, (165, 133, 968, 585), (-0.790, 1.78)),
}
WALL_Z = 12.476
PANEL_Z = WALL_Z + 0.002

# the toggles of the row PORT RMS on the diagram A14, in the fractions of the width (from the left, the starboard side) and of the height (from the top) of the diagram
A14_LEVERS_FX = [0.510, 0.572, 0.633, 0.698, 0.761, 0.842]
A14_LEVERS_FY = 0.742
LEVER_AXIS_ABOVE_CENTER = 0.0921 - 0.09145  # [m] the axis of a lever is a little above the middle of its box (the same in all the versions of the mesh)


def render(page):
    d = tempfile.mkdtemp()
    subprocess.run([pdftoppm, "-f", str(page), "-l", str(page), "-r", str(DPI), "-png", pdf, os.path.join(d, "p")], check=True, stderr=subprocess.DEVNULL)
    f = [x for x in os.listdir(d) if x.endswith(".png")][0]
    return Image.open(os.path.join(d, f)).convert("L")


def tone(crop):
    crop = crop.resize((TEX_W, TEX_H), Image.LANCZOS)
    ink = 1.0 - np.asarray(crop, dtype=float) / 255.0
    t = np.clip(ink * INK_GAIN, 0.0, 1.0)
    out = FACE[None, None, :] + t[:, :, None] * (INK - FACE)[None, None, :]
    out += np.random.default_rng(12).normal(0.0, 1.6, (TEX_H, TEX_W, 1))
    out = np.clip(out, 0, 255).astype(np.uint8)
    return np.dstack([out, np.full((TEX_H, TEX_W, 1), 255, np.uint8)])  # BGRA


def write_dds(path, bgra):
    h, w = bgra.shape[:2]
    hdr = bytearray(128)
    hdr[0:4] = b"DDS "
    hdr[4:8] = (124).to_bytes(4, "little")
    hdr[8:12] = (0x1007 | 0x8).to_bytes(4, "little")  # caps, height, width, pixelformat, pitch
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


MATERIALS = None  # the text of the materials of the first version of the mesh of A14


def plane_group(w, h):
    return ("LABEL panel\nMATERIAL 1\nTEXTURE 1\nGEOM 4 2\n"
            "%s %s 0 0 0 1 0 0\n0 %s 0 0 0 1 1 0\n%s 0 0 0 0 1 0 1\n0 0 0 0 0 1 1 1\n0 1 2\n1 3 2\n" % (fmt(w), fmt(h), fmt(h), fmt(w)))


def split_lever_groups(text):
    """the groups L1..L6 of the first version of the mesh of A14: label -> lines of the group"""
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


def main():
    mesh_dir = os.path.join(root, "Meshes", "SSV", "OV")
    tex_dir = os.path.join(root, "Textures", "SSV", "OV")
    old = open(os.path.join(mesh_dir, "panelA14.msh"), "rb").read().decode("latin-1")
    levers, mats = split_lever_groups(old)
    pages = {}
    print("panel   x(lowest)   y(lower edge)   z")
    for name, (page, box, (px, py)) in PANELS.items():
        if page not in pages:
            pages[page] = render(page)
        crop = pages[page].crop(tuple(int(v * K) for v in box))
        write_dds(os.path.join(tex_dir, "panel%s.dds" % name), tone(crop))
        body = "MSHX1\nGROUPS %d\n" % (7 if name == "A14" else 1)
        body += plane_group(PANEL_W, PANEL_H)
        textures = "TEXTURES 1\nSSV\\OV\\panel%s.dds\n" % name
        if name == "A14":
            textures = "TEXTURES 2\nSSV\\OV\\panelA14.dds\nSSV\\OV\\panelC3.dds\n"
            cy = PANEL_H * (1.0 - A14_LEVERS_FY)
            for i in range(6):
                head, verts, tris = levers["L%d" % (i + 1)]
                xs = [float(v[0]) for v in verts]
                ys = [float(v[1]) for v in verts]
                dx = PANEL_W * (1.0 - A14_LEVERS_FX[i]) - (min(xs) + max(xs)) / 2.0
                dy = cy - ((min(ys) + max(ys)) / 2.0 + LEVER_AXIS_ABOVE_CENTER)
                body += "\n".join(head) + "\n"
                for v in verts:
                    v = list(v)
                    v[0] = fmt(float(v[0]) + dx)
                    v[1] = fmt(float(v[1]) + dy)
                    body += " ".join(v) + "\n"
                body += "\n".join(tris) + "\n"
            print("A14 levers: x = %s, y = %s (from the lower edge of the panel), the axis z = 0.0035" % ([round(PANEL_W * (1.0 - fx), 4) for fx in A14_LEVERS_FX], round(cy, 4)))
        body += mats + textures
        open(os.path.join(mesh_dir, "panel%s.msh" % name), "wb").write(body.replace("\n", "\r\n").encode("latin-1"))
        print("%s   %.3f   %.3f   %.3f" % (name, px, py, PANEL_Z))


if __name__ == "__main__":
    main()
