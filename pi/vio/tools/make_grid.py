#!/usr/bin/env python3
"""Draws the calibration grid: a PDF to print and the JSON that goes with it.

    python3 make_grid.py                       A3, 5 x 3 tags -> grid-A3.pdf, grid-A3.json
    python3 make_grid.py --paper A4 --cols 4 --rows 3

Print it at 100 % ("actual size", no "fit to page"), glue it onto something
flat and stiff (a glass pane, a cupboard door), and measure one tag's black
edge with a ruler: calibrate gets that number (--tag-mm). A bent grid or a
wrong size ends up as a wrong calibration.

The grid is an AprilGrid as Kalibr and Basalt use it: tags of the family
36h11 with a black border two cells wide, numbered from the bottom left, and
small black squares where the gaps cross. It is a tool for the bench; nothing
like it is needed at the field.
"""
import argparse
import json

PAPER = {"A4": (297.0, 210.0), "A3": (420.0, 297.0), "A2": (594.0, 420.0), "Letter": (279.4, 215.9),
         "Tabloid": (431.8, 279.4)}
SPACING = 0.3    # gap between tags / tag size
# Family 36h11, the first tags (36 bits, row by row from the top left; 1 = white)
CODES = [
    0xd5d628584, 0xd97f18b49, 0xdd280910e, 0xe479e9c98, 0xebcbca822, 0xf31dab3ac,
    0x056a5d085, 0x10652e1d4, 0x22b1dfead, 0x265ad0472, 0x34fe91b86, 0x3ff962cd5,
    0x43a25329a, 0x474b4385f, 0x4e9d243e9, 0x5246149ae, 0x5997f5538, 0x683bb6c4c,
    0x6be4a7211, 0x7e3158eea, 0x81da494af, 0x858339a74, 0x8cd51a5fe, 0x9f21cc2d7,
    0xa2cabc89c, 0xadc58d9eb, 0xb16e7dfb0, 0xb8c05eb3a, 0xd25ef139d, 0xd607e1962,
    0xe4aba3076, 0x2dde6a3da, 0x43d40c678, 0x5620be351, 0x64c47fa65, 0x686d7002a,
    0x6c16605ef, 0x6fbf50bb4, 0x8d06d39dc, 0x9f53856b5, 0xadf746dc9, 0xbc9b084dd,
    0xd290aa77b, 0xd9e28b305, 0xe4dd5c454, 0xfad2fe6f2, 0x181a8151a, 0x26be42c2e,
]


def rectangles(cols, rows, tag):
    """Black rectangles (x, y, w, h) in the grid's own mm, y up, origin at tag 0's corner."""
    gap = SPACING * tag
    cell = tag / 10.0
    out = []
    for r in range(rows):
        for c in range(cols):
            x0, y0 = c * (tag + gap), r * (tag + gap)
            code = CODES[r * cols + c]
            for row in range(10):          # from the top; runs of black cells become one rectangle
                run = None
                for col in range(11):
                    inside = 2 <= row < 8 and 2 <= col < 8
                    white = inside and (code >> (35 - ((row - 2) * 6 + col - 2))) & 1
                    black = col < 10 and not white
                    if black and run is None:
                        run = col
                    if not black and run is not None:
                        out.append((x0 + run * cell, y0 + tag - (row + 1) * cell, (col - run) * cell, cell))
                        run = None
    for r in range(rows + 1):
        for c in range(cols + 1):
            out.append((c * (tag + gap) - gap, r * (tag + gap) - gap, gap, gap))
    return out


def pdf(path, page, rects, ox, oy, note):
    k = 72.0 / 25.4
    ops = ["0 g"]
    ops += [f"{(ox + x) * k:.4f} {(oy + y) * k:.4f} {w * k + 0.02:.4f} {h * k + 0.02:.4f} re" for x, y, w, h in rects]
    ops.append("f")
    ops.append(f"{10 * k:.3f} {5 * k:.3f} {100 * k:.3f} {0.5 * k:.3f} re f")   # 100 mm bar
    ops.append(f"BT /F1 8 Tf {114 * k:.2f} {4.4 * k:.2f} Td ({note}) Tj ET")
    body = "\n".join(ops).encode()
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>", b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
            (f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {page[0] * k:.3f} {page[1] * k:.3f}] /Contents 4 0 R "
             "/Resources << /Font << /F1 5 0 R >> >> >>").encode(),
            b"<< /Length %d >>\nstream\n" % len(body) + body + b"\nendstream",
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    data, at = b"%PDF-1.4\n", []
    for i, o in enumerate(objs):
        at.append(len(data))
        data += b"%d 0 obj\n" % (i + 1) + o + b"\nendobj\n"
    xref = len(data)
    data += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    data += b"".join(b"%010d 00000 n \n" % a for a in at)
    data += b"trailer << /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    with open(path, "wb") as f:
        f.write(data)


def pgm(path, page, rects, ox, oy, dpmm):
    """The same page as a picture (for tools/synth.cpp)."""
    w, h = int(page[0] * dpmm), int(page[1] * dpmm)
    img = [bytearray(b"\xff" * w) for _ in range(h)]
    for x, y, rw, rh in rects:
        x0, x1 = round((ox + x) * dpmm), round((ox + x + rw) * dpmm)
        y0, y1 = h - round((oy + y + rh) * dpmm), h - round((oy + y) * dpmm)
        for row in img[max(y0, 0):y1]:
            row[max(x0, 0):x1] = bytes(min(x1, w) - max(x0, 0))
    with open(path, "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h) + b"".join(img))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--paper", choices=list(PAPER), default="A3")
    ap.add_argument("--cols", type=int, default=5)
    ap.add_argument("--rows", type=int, default=3)
    ap.add_argument("--out", default=None, help="name without ending")
    ap.add_argument("--pgm", type=float, default=0, metavar="DOTS_PER_MM", help="also a picture of the page")
    a = ap.parse_args()
    if a.cols * a.rows > len(CODES) or min(a.cols, a.rows) < 2:
        ap.error(f"2 x 2 to {len(CODES)} tags")
    page = PAPER[a.paper]
    # As large as fits, with 10 mm at the edges for the printer and the text.
    unit_w = a.cols + (a.cols + 1) * SPACING
    unit_h = a.rows + (a.rows + 1) * SPACING
    tag = min((page[0] - 16) / unit_w, (page[1] - 20) / unit_h)
    tag = int(tag * 2) / 2.0
    ox = (page[0] - unit_w * tag) / 2 + SPACING * tag
    oy = (page[1] - unit_h * tag) / 2 + SPACING * tag + 2
    rects = rectangles(a.cols, a.rows, tag)
    name = a.out or f"grid-{a.paper}"
    pdf(name + ".pdf", page, rects, ox, oy,
        f"This bar is 100 mm. {a.cols} x {a.rows} tags, black edge of one tag {tag:g} mm: measure it and tell calibrate --tag-mm")
    with open(name + ".json", "w") as f:
        json.dump({"tagCols": a.cols, "tagRows": a.rows, "tagSize": tag / 1000, "tagSpacing": SPACING}, f, indent=1)
    if a.pgm:
        pgm(name + ".pgm", page, rects, ox, oy, a.pgm)
    print(f"{name}.pdf: {a.paper}, {a.cols} x {a.rows} tags of {tag:g} mm; {name}.json goes with it")


if __name__ == "__main__":
    main()
