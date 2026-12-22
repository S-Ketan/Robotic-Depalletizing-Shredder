#!/usr/bin/env python3
"""Make the printable AprilTags for the PiPER camera setup.

Creates (in the current folder, or --out DIR):
  AprilTags_print.pdf   page 1: reference board B (2x2 tags), page 2: object tag A
  tags_layout.yaml      only with --yaml: tag IDs, sizes and positions (template for config/)

Run:  ros2 run object_detection make_tags [--out DIR] [--yaml]
A ready-made PDF is in object_detection/tags/. The settings the detector uses are in
object_detection/config/tags_layout.yaml - edit that file after measuring.
All sizes are in millimetres. Change them below and run again if needed.
"""
import os
import sys
import cv2
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

FAMILY = cv2.aruco.DICT_APRILTAG_36h11   # "tag36h11" - the most common AprilTag family

# Board B: 2x2 tags, fixed on the table near the arm (the reference)
BOARD_IDS = [[0, 1],                     # top row    (left, right) as seen on the paper
             [2, 3]]                     # bottom row (left, right)
BOARD_TAG = 60.0                         # black square edge (mm)
BOARD_GAP = 20.0                         # white space between neighbouring tags (mm)

# Tag A: on the object
OBJECT_ID = 10
OBJECT_TAG = 30.0                        # universal tag A (mm): fits on top of most objects
OBJECT_TAG_SMALL = 25.0                  # for objects with a narrow top (mm)
GRIP_OFFSET = 100                        # tag centre -> object's middle (mm), must match grip_offset

OUT = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else os.getcwd()
PDF = os.path.join(OUT, 'AprilTags_print.pdf')
YAML = os.path.join(OUT, 'tags_layout.yaml')
DICT = cv2.aruco.getPredefinedDictionary(FAMILY)


def draw_tag(c, tag_id, x, y, size):
    """Draw tag `tag_id` with its black square's bottom-left corner at (x, y) mm, edge `size` mm."""
    cells = cv2.aruco.drawMarker(DICT, tag_id, 8)          # 8x8: black border + 6x6 code
    cell = size / 8.0
    c.setFillColorRGB(0, 0, 0)
    for r in range(8):
        for col in range(8):
            if cells[r, col] == 0:                          # 0 = black cell
                c.rect((x + col * cell) * mm, (y + (7 - r) * cell) * mm,
                       cell * mm + 0.05, cell * mm + 0.05, stroke=0, fill=1)


def cut_box(c, x, y, w, h):
    c.setStrokeColorRGB(0.6, 0.6, 0.6)
    c.setDash(3, 3)
    c.setLineWidth(0.5)
    c.rect(x * mm, y * mm, w * mm, h * mm, stroke=1, fill=0)
    c.setDash()


def scale_bar(c, x, y):
    """100 mm bar to check that the printer did not scale the page."""
    c.setStrokeColorRGB(0, 0, 0)
    c.setLineWidth(0.8)
    c.line(x * mm, y * mm, (x + 100) * mm, y * mm)
    for i in range(0, 101, 10):
        h = 3 if i % 50 == 0 else 1.5
        c.line((x + i) * mm, y * mm, (x + i) * mm, (y + h) * mm)
    c.setFont('Helvetica', 8)
    c.drawString(x * mm, (y - 4) * mm, '0')
    c.drawRightString((x + 100) * mm, (y - 4) * mm, '100 mm  - measure this: it must be exactly 100 mm')


def arrow(c, x0, y0, x1, y1, label):
    import math
    c.setStrokeColorRGB(0.85, 0.35, 0.19)
    c.setFillColorRGB(0.85, 0.35, 0.19)
    c.setLineWidth(1.2)
    c.line(x0 * mm, y0 * mm, x1 * mm, y1 * mm)
    a = math.atan2(y1 - y0, x1 - x0)
    p = c.beginPath()
    p.moveTo(x1 * mm, y1 * mm)
    for s in (+1, -1):
        p.lineTo((x1 - 4 * math.cos(a + s * 0.4)) * mm, (y1 - 4 * math.sin(a + s * 0.4)) * mm)
    p.close()
    c.drawPath(p, stroke=0, fill=1)
    c.setFont('Helvetica-Bold', 9)
    c.drawString((x1 + 1.5) * mm, (y1 + 1.5) * mm, label)
    c.setFillColorRGB(0, 0, 0)


def text_block(c, x, y, lines, size=9):
    c.setFont('Helvetica', size)
    for i, line in enumerate(lines):
        c.drawString(x * mm, (y - i * (size * 0.45)) * mm, line)


def main():
    W, H = A4[0] / mm, A4[1] / mm
    c = canvas.Canvas(PDF, pagesize=A4)
    c.setTitle('AprilTags - PiPER camera setup')

    # ---------------- Page 1: board B ----------------
    span = 2 * BOARD_TAG + BOARD_GAP
    cx, cy = W / 2, H / 2 + 10                         # board centre on the page
    x0, y0 = cx - span / 2, cy - span / 2
    margin = 15
    cut_box(c, x0 - margin, y0 - margin, span + 2 * margin, span + 2 * margin)
    layout = []
    for r in range(2):
        for col in range(2):
            tid = BOARD_IDS[r][col]
            tx = x0 + col * (BOARD_TAG + BOARD_GAP)
            ty = y0 + (1 - r) * (BOARD_TAG + BOARD_GAP)
            draw_tag(c, tid, tx, ty, BOARD_TAG)
            c.setFont('Helvetica', 7)
            c.setFillColorRGB(0.5, 0.5, 0.5)
            c.drawCentredString((tx + BOARD_TAG / 2) * mm, (ty - 5) * mm if r == 1 else (ty + BOARD_TAG + 3) * mm, f'ID {tid}')
            c.setFillColorRGB(0, 0, 0)
            # tag centre relative to the board centre; x = to the right on paper, y = up on paper
            layout.append((tid, tx + BOARD_TAG / 2 - cx, ty + BOARD_TAG / 2 - cy))
    # centre cross = the point you measure from the arm base
    c.setStrokeColorRGB(0.85, 0.35, 0.19)
    c.setLineWidth(0.8)
    c.line((cx - 6) * mm, cy * mm, (cx + 6) * mm, cy * mm)
    c.line(cx * mm, (cy - 6) * mm, cx * mm, (cy + 6) * mm)
    c.circle(cx * mm, cy * mm, 2.5 * mm, stroke=1, fill=0)
    ax, ay = x0 - margin + 2, y0 + span + margin + 4          # axis arrows above the top-left corner
    arrow(c, ax, ay, ax + 20, ay, 'x  (= arm forward)')
    arrow(c, ax, ay, ax, ay + 9, 'y  (= arm left)')

    c.setFont('Helvetica-Bold', 14)
    c.drawString(20 * mm, (H - 20) * mm, 'Board B - fixed reference (tag36h11, IDs 0-3)')
    text_block(c, 20, H - 28, [
        f'Tag size: {BOARD_TAG:.0f} mm black square, gap {BOARD_GAP:.0f} mm. Print at 100 % ("actual size"), matte paper, then glue it flat.',
        'Cut along the dashed line only - keep the white border around the tags.',
    ])
    text_block(c, 20, y0 - margin - 18, [
        'How to place it next to the arm:',
        '  1. Put it flat on the table, inside the camera view, outside the spot where objects are picked.',
        '  2. Turn it so the orange x arrow points the SAME way as the arm\'s x (straight forward from the base)',
        '     and the y arrow points to the arm\'s left. Then the board is not rotated relative to the arm.',
        '  3. Measure from the centre of the arm base to the orange cross (centre of the board):',
        '     x = how far forward, y = how far to the left (negative = to the right). Write it here:',
        '',
        '     x = ________ mm      y = ________ mm      measured tag edge = ________ mm',
    ])
    scale_bar(c, 20, 18)
    c.showPage()

    # ---------------- Page 2: tag A ----------------
    c.setFont('Helvetica-Bold', 14)
    c.drawString(20 * mm, (H - 20) * mm, f'Tag A - on the object (tag36h11, ID {OBJECT_ID})')
    text_block(c, 20, H - 28, [
        'ONE universal tag for every object (same ID - never two in front of the camera at the same time).',
        'Cut along the thin line (the white border is needed). Fix it FLAT on top of the object, anywhere,',
        'arrow along the object\'s long side. The camera measures the object\'s width, length and height itself.',
        'The tag incl. its white border must lie INSIDE the top face where the fingers close (middle of the object);',
        'on a narrow long object (e.g. a spirit level) put it near one end instead.',
    ])
    for i, size in enumerate((OBJECT_TAG, OBJECT_TAG_SMALL)):
        bx = 45 + i * 85
        by = H - 110
        m = size / 8.0                       # one tag module of white border: the minimum to be detected
        cut_box(c, bx - m, by - m, size + 2 * m, size + 2 * m)
        draw_tag(c, OBJECT_ID, bx, by, size)
        arrow(c, bx + size / 2, by + size + m + 1.0, bx + size / 2, by + size + m + 5.0, '')  # outside the cut line
        c.setFont('Helvetica', 7)
        c.drawString((bx - m) * mm, (by + size + m + 6.5) * mm, 'arrow = top of tag: along the object\'s long side')
        c.setFont('Helvetica', 9)
        c.drawCentredString((bx + size / 2) * mm, (by - 2 * OBJECT_TAG / 8.0 - 6) * mm,
                            f'{size:.0f} mm  (card {size * 10 / 8:.1f} mm)' + ('  main' if i == 0 else '  narrow tops'))
    text_block(c, 20, H - 140, [
        'After printing, measure the black square of the tag you use and enter it as tag_a.tag_size:',
        '',
        '     tag A size used = ________ mm',
        '',
        'Tips: keep tags clean, flat and not glossy. Avoid lamps reflecting on them.',
        'A bent or creased tag gives wrong angles.',
    ])
    scale_bar(c, 20, 18)
    c.showPage()
    c.save()

    print('Wrote', PDF)
    if '--yaml' not in sys.argv:
        return
    if os.path.exists(YAML) and '--force' not in sys.argv:
        print('Kept the existing', YAML, '(your measurements). Use --force to overwrite it.')
        return
    with open(YAML, 'w') as f:
        f.write('# Written by make_tags.py - sizes in metres. Edit the sizes after measuring the print!\n')
        f.write('family: tag36h11\n')
        f.write('board_b:\n')
        f.write(f'  tag_size: {BOARD_TAG / 1000:.4f}      # black square edge\n')
        f.write('  # tag centres relative to the board centre (x = right on paper, y = up on paper)\n')
        f.write('  tags:\n')
        for tid, x, y in layout:
            f.write(f'    - {{id: {tid}, x: {x / 1000:+.4f}, y: {y / 1000:+.4f}}}\n')
        f.write('  # where the board centre is, measured from the arm base (fill in in the lab)\n')
        f.write('  position_in_arm_frame: {x: 0.200, y: -0.090, z: 0.0, yaw_deg: 0.0}\n')
        f.write('tag_a:\n')
        f.write(f'  id: {OBJECT_ID}\n')
        f.write(f'  tag_size: {OBJECT_TAG / 1000:.4f}      # change to {OBJECT_TAG_SMALL / 1000:.4f} if you use the small one\n')
        f.write('  height_above_surface: 0.048   # object height + card\n')
        f.write(f'  grip_offset: {GRIP_OFFSET / 1000:.3f}   # tag centre -> object middle, along the arrow\n')
        f.write('  object_length: 0.40\n')
        f.write('surfaces:\n')
        f.write('  board: {x_min: -0.30, x_max: 0.30, y_min: -0.175, y_max: 0.175, z: 0.0}\n')
        f.write('  around_z: -0.02\n')
        f.write('  edge_margin: 0.03\n')
        f.write('arm_frame: base_link\n')
    print('Wrote', YAML)


if __name__ == '__main__':
    main()
