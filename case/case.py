#!/usr/bin/env python3
"""DRAFT, never printed yet: 3D printed case for the ESP32-S31-Korvo-1 with its 4.3" display and two speakers.

    pip install manifold3d numpy
    python3 case.py            writes front.stl, back.stl and fit_test.stl next to this file

State and next steps: README.md, README.de.md. All sizes in mm. x and y are those of Espressif's drawing of the board: the origin is its lower
left corner, seen from the display side. z = 0 is the top side of the main board.
"""
import struct
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, Manifold, OpType

# --- Not in the drawings. Read from photos, about +-0.5 mm; the speaker is measured. ------------
GLASS_TOP = 18.1          # top of the main board to the top of the glass
SUB_TOP = 12.6            # top of the main board to the top of the display board: 11 mm standoffs
NUT, NUT_D = 3.0, 6.4     # nuts on the display board: height, across the corners
STUD = 6.0                # the threads in them reach this far above the display board
BELOW = 3.5               # space below the main board: solder pins of up to 2 mm
GLASS = (0.0, 7.8, 106.5, 74.6)       # left, bottom, right, top edge of the glass
SPEAKER = (35.0, 25.0, 9.0)           # width, height, depth
SPEAKER_CONE = (30.5, 22.0)           # opening in front of the membrane

# --- From the drawings --------------------------------------------------------------------------
PCB = 1.6
BOARD_W, BOARD_H, BOARD_H_RIGHT, BOARD_STEP = 106.5, 83.2, 89.2, 75.6
HOLES = [(4, 4), (96, 4), (4, 79.2), (96, 79.2)]
USB_C = [62.0, 48.3]      # y of the centers, right edge: power, UART
SWITCH_Y, USB_A_Y = 34.2, 18.05
SD_X = 65.4
MODULE = (20, 42)         # the antenna end of the ESP32 module reaches as high as the right side
BUTTONS = [(93.55, 86.8), (101.76, 86.8)]  # RESET, BOOT
POWER_LED = (90.0, 3.0)

# --- Design ---------------------------------------------------------------------------------------
WALL, FACE, FLOOR = 2.4, 2.4, 2.0
GAP = 0.8                 # around the glass and the board
FOAM = 0.5                # between glass and front, for thin foam tape
BEZEL = 1.8               # how far the front covers the edge of the glass
SPLIT = -PCB              # the shells meet at the bottom side of the main board
LIP = 2.0
FIT = 0.25                # between parts that go into each other
SCREW_HOLE, SCREW_CORE, SCREW_HEAD_D = 3.4, 2.6, 6.2   # M3, cutting its own thread
SPEAKER_X = [26.0, 80.5]
SPEAKER_RIM = 1.6
ROUND = 48                # corners per circle


IN_X0 = min(GLASS[0], 0) - GAP
IN_X1 = max(GLASS[2], 107.6) + GAP
IN_Y1 = BOARD_H_RIGHT + 2.2
SPEAKER_Y = -2.0 - SPEAKER_RIM - SPEAKER[1] / 2
IN_Y0 = SPEAKER_Y - SPEAKER[1] / 2 - SPEAKER_RIM - 7.0
IN_TOP = GLASS_TOP + FOAM
IN_BOTTOM = -PCB - BELOW
TOP, BOTTOM = IN_TOP + FACE, IN_BOTTOM - FLOOR
BOSSES = [(IN_X0 + 3.2, IN_Y0 + 3.2), ((IN_X0 + IN_X1) / 2, IN_Y0 + 3.2), (IN_X1 - 3.2, IN_Y0 + 3.2),
          (IN_X0 + 3.2, BOARD_H + 4.6), (49.5, BOARD_H + 4.6)]
HOOK = (84.0, 100.0)      # no room for a screw at the upper right corner of the board


def box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def rounded(x0, y0, x1, y1, r):
    return CrossSection.square((x1 - x0 - 2 * r, y1 - y0 - 2 * r)).translate((x0 + r, y0 + r)).offset(r, quality=ROUND)


def prism(section, z0, z1):
    return Manifold.extrude(section, z1 - z0).translate((0, 0, z0))


def cylinder(x, y, z0, z1, d, d_top=None):
    return Manifold.cylinder(z1 - z0, d / 2, (d if d_top is None else d_top) / 2, ROUND).translate((x, y, z0))


def outline(grow=0.0, r=4.0):
    return rounded(IN_X0 - grow, IN_Y0 - grow, IN_X1 + grow, IN_Y1 + grow, r)


def openings():
    """Cut through both shells."""
    right0, right1 = IN_X1 - 3, IN_X1 + WALL + 1
    # open down to the split: the switch and USB-A stick out of the board when it goes in
    cuts = [box(right0, min(USB_C) - 6.5, -2.4, right1, max(USB_C) + 6.5, 5.6),
            box(right0, SWITCH_Y - 5.5, SPLIT, right1, SWITCH_Y + 5.5, 8.2),
            box(right0, USB_A_Y - 7.6, SPLIT, right1, USB_A_Y + 7.6, 8.8)]
    # the card ends 7 mm inside the case: a bay for the finger, open to the back
    cuts.append(box(SD_X - 9.5, BOARD_H + 0.6, BOTTOM - 1, SD_X + 9.5, IN_Y1 + WALL + 1, 7.0))
    return Manifold.batch_boolean(cuts, OpType.Add)


def speaker_grille(x):
    slots = []
    w, h = SPEAKER_CONE
    cone = rounded(x - w / 2, SPEAKER_Y - h / 2, x + w / 2, SPEAKER_Y + h / 2, h / 2 - 0.1)
    n = int((w - 2) // 3.6)
    for i in range(n + 1):
        cx = x + (i - n / 2) * 3.6
        slots.append(rounded(cx - 0.9, SPEAKER_Y - h / 2, cx + 0.9, SPEAKER_Y + h / 2, 0.85))
    return prism(CrossSection.batch_boolean(slots, OpType.Add) ^ cone, IN_TOP - 1, TOP + 1)


def front():
    shell = prism(outline(WALL, 5.0), SPLIT, TOP - 1.2)
    shell = shell + Manifold.batch_hull([prism(outline(WALL, 5.0), TOP - 1.21, TOP - 1.2),
                                         prism(outline(WALL - 1.2, 4.4), TOP - 0.01, TOP)])
    shell -= prism(outline(), SPLIT - 1, IN_TOP)
    # window with a slanted edge
    g = (GLASS[0] + BEZEL, GLASS[1] + BEZEL, GLASS[2] - BEZEL, GLASS[3] - BEZEL)
    shell -= Manifold.batch_hull([prism(rounded(*g, 1.5), IN_TOP - 0.01, IN_TOP + 0.6),
                                  prism(rounded(g[0] - 1.6, g[1] - 1.6, g[2] + 1.6, g[3] + 1.6, 3.0), TOP, TOP + 0.01)])
    keep = box(IN_X0 - 0.5, IN_Y0 - 0.5, SPLIT, IN_X1 + 0.5, IN_Y1 + 0.5, IN_TOP + 0.5)

    # hold the display board down at its corners, around the nuts
    window = prism(rounded(g[0] - 1.6, g[1] - 1.6, g[2] + 1.6, g[3] + 1.6, 3.0), 0, TOP)
    glass = window + box(GLASS[0] - 0.4, GLASS[1] - 1.2, 0, GLASS[2] + 0.4, GLASS[3] + 0.4, IN_TOP)
    for x, y in HOLES:
        pillar = cylinder(x, y, SUB_TOP + 0.3, IN_TOP + 0.5, 10.4)
        pillar -= cylinder(x, y, SUB_TOP, SUB_TOP + NUT + 0.8, NUT_D + 0.8)
        shell += (pillar - glass) ^ keep
        shell -= cylinder(x, y, SUB_TOP, SUB_TOP + STUD + 0.8, 4.0)

    # speakers
    w, h, _ = SPEAKER
    for x in SPEAKER_X:
        x0, y0, x1, y1 = x - w / 2 - FIT, SPEAKER_Y - h / 2 - FIT, x + w / 2 + FIT, SPEAKER_Y + h / 2 + FIT
        rim = rounded(x0 - SPEAKER_RIM, y0 - SPEAKER_RIM, x1 + SPEAKER_RIM, y1 + SPEAKER_RIM, 4.0) - rounded(x0, y0, x1, y1, 2.6)
        rim = prism(rim, IN_TOP - 4.0, IN_TOP + 0.5)
        rim -= box(x0 - 5, SPEAKER_Y - 5, 0, x1 + 5, SPEAKER_Y + 5, IN_TOP)  # cable and the tab opposite
        shell += rim
        shell -= speaker_grille(x)

    for x, y in BOSSES:
        shell += cylinder(x, y, SPLIT, IN_TOP + 0.5, 7.4) ^ keep
    for x, y in BOSSES:
        shell -= cylinder(x, y, SPLIT - 1, SPLIT + 13, SCREW_CORE)
        shell -= cylinder(x, y, SPLIT - 0.01, SPLIT + 0.8, SCREW_CORE + 1.2, SCREW_CORE)

    for x, y in BUTTONS:
        shell -= cylinder(x, y, IN_TOP - 1, TOP + 1, 2.6)
    shell -= cylinder(*POWER_LED, IN_TOP - 1, TOP + 1, 2.0)
    # groove for the hook of the back
    shell -= box(HOOK[0] - 0.4, IN_Y1 - 0.1, SPLIT + 2.6, HOOK[1] + 0.4, IN_Y1 + 0.9, SPLIT + 4.4)
    return shell - openings()


def back():
    shell = Manifold.batch_hull([prism(outline(WALL - 1.2, 4.4), BOTTOM, BOTTOM + 0.01),
                                 prism(outline(WALL, 5.0), BOTTOM + 1.2, SPLIT)])
    shell -= prism(outline(), IN_BOTTOM, SPLIT + 1)
    # lip that keeps the shells aligned; not where bosses, the board's right side or openings are
    lip = outline(-FIT) - outline(-FIT - 1.2, 3.0)
    lip = prism(lip, SPLIT - 1.5, SPLIT + LIP) + prism(outline(0.3) - outline(-FIT - 1.2, 3.0), IN_BOTTOM - 0.5, SPLIT - 1.0)
    for x, y in BOSSES:
        lip -= cylinder(x, y, SPLIT, SPLIT + LIP + 1, 8.2)
    lip -= box(IN_X1 - 3, -1, SPLIT - 2, IN_X1 + 0.29, IN_Y1 - 4, SPLIT + LIP + 1)
    lip -= box(-0.4, -0.4, SPLIT, BOARD_W + 0.4, BOARD_H_RIGHT + 0.4, SPLIT + LIP + 1)
    shell += lip
    hook = box(HOOK[0], IN_Y1 - FIT - 1.2, SPLIT - 1, HOOK[1], IN_Y1 - FIT, SPLIT + 4.6)
    hook += Manifold.batch_hull([box(HOOK[0], IN_Y1 - FIT - 0.1, SPLIT + 2.9, HOOK[1], IN_Y1 - FIT, SPLIT + 4.6),
                                 box(HOOK[0], IN_Y1 - FIT, SPLIT + 3.1, HOOK[1], IN_Y1 + 0.45, SPLIT + 3.6)])
    shell += hook

    # posts below the corner holes of the board; an M3 screw from behind reaches its standoffs
    for x, y in HOLES:
        shell += cylinder(x, y, IN_BOTTOM - 0.5, -PCB - 0.1, 7.6)
    for x, y in BOSSES:
        shell += cylinder(x, y, IN_BOTTOM - 0.5, SPLIT, 8.6) ^ prism(outline(0.5), BOTTOM, TOP)
    for x, y in HOLES + BOSSES:
        shell -= cylinder(x, y, BOTTOM - 1, TOP, SCREW_HOLE)
        shell -= cylinder(x, y, BOTTOM - 0.01, BOTTOM + 3.2, SCREW_HEAD_D)

    # air: below the main board, and behind the speakers
    for i in range(12):
        x = 20 + i * 6
        shell -= prism(rounded(x - 1.2, 30, x + 1.2, 62, 1.1), BOTTOM - 1, IN_BOTTOM + 0.5)
    for sx in SPEAKER_X:
        for i in range(5):
            x = sx + (i - 2) * 5
            shell -= prism(rounded(x - 1.2, SPEAKER_Y - 7, x + 1.2, SPEAKER_Y + 7, 1.1), BOTTOM - 1, IN_BOTTOM + 0.5)
    return shell - openings()


def fit_test(front_shell):
    """The front, cut down to a flat frame with the four pillars: shows quickly whether window, holes,
    speakers and nuts fit, and whether the height of the glass is right."""
    keep = box(-50, -80, IN_TOP - 1.6, 200, 200, TOP + 1)
    for x, y in HOLES:
        keep += cylinder(x, y, SUB_TOP, IN_TOP, 10.4)
    return front_shell ^ keep


def dummy():
    """The boards and speakers, to check that nothing collides."""
    main_board = box(0, 0, -PCB, BOARD_W, BOARD_H, 0) + box(BOARD_STEP, 0, -PCB, BOARD_W, BOARD_H_RIGHT, 0)
    parts = {
        'main board': main_board,
        'module': box(MODULE[0], 60, 0, MODULE[1], BOARD_H_RIGHT, 3.3),
        'display board': box(0, 0, SUB_TOP - PCB, 10, BOARD_H, SUB_TOP) + box(90.5, 0, SUB_TOP - PCB, BOARD_W, BOARD_H, SUB_TOP)
                         + box(0, 8, SUB_TOP - PCB, BOARD_W, 75, SUB_TOP),
        'glass': box(GLASS[0], GLASS[1], SUB_TOP, GLASS[2], GLASS[3], GLASS_TOP),
        'USB-C': Manifold.batch_boolean([box(99.3, y - 4.5, 0, 107.2, y + 4.5, 3.3) for y in USB_C], OpType.Add),
        'switch': box(95, SWITCH_Y - 6.7, 0, 105.3, SWITCH_Y + 6.7, 7) + box(105.3, SWITCH_Y - 3.3, 1, 109.4, SWITCH_Y + 3.3, 6),
        'USB-A': box(93.5, 11.4, 0, 107.6, 24.7, 7.8),
        'buttons': Manifold.batch_boolean([box(x - 2, y - 2, 0, x + 2, y + 2, 2.8) for x, y in BUTTONS], OpType.Add),
        'solder pins': box(2, 9, -PCB - 2, 100, 74, -PCB),
        'SD card': box(59.5, 70, 0.3, 71.2, 84.4, 2.2),
        'speaker connectors': box(21, 1.5, 0, 29.2, 9, 9) + box(79.6, 1.5, 0, 87.7, 9, 9),
    }
    for i, x in enumerate(SPEAKER_X):
        w, h, d = SPEAKER
        parts[f'speaker {i + 1}'] = prism(rounded(x - w / 2, SPEAKER_Y - h / 2, x + w / 2, SPEAKER_Y + h / 2, 4.0), IN_TOP - d, IN_TOP)
    for i, (x, y) in enumerate(HOLES):
        parts[f'nut {i + 1}'] = cylinder(x, y, SUB_TOP, SUB_TOP + NUT, NUT_D) + cylinder(x, y, SUB_TOP, SUB_TOP + STUD, 3.0)
    return parts


def write_stl(path, solid):
    mesh = solid.to_mesh()
    tri = np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    data = np.zeros(len(tri), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    data['n'], data['v'] = normal, tri
    path.write_bytes(b'esp-mgba case, draft'.ljust(80) + struct.pack('<I', len(tri)) + data.tobytes())


def main():
    here = Path(__file__).resolve().parent
    shells = {'front': front(), 'back': back()}
    ok = True
    for name, solid in shells.items():
        pieces = len(solid.decompose())
        ok &= pieces == 1
        print(f'{name}: {solid.volume() / 1000:.1f} cm3, {pieces} piece(s)')
        for part, body in dummy().items():
            v = (solid ^ body).volume()
            if v > 0.01:
                ok = False
                print(f'  COLLISION with {part}: {v:.1f} mm3, {[round(c, 1) for c in (solid ^ body).bounding_box()]}')
    # the boards go into the front from behind, then the back is closed
    for part, body in dummy().items():
        for step in range(2, 40, 2):
            if (shells['front'] ^ body.translate((0, 0, -step))).volume() > 0.01:
                ok = False
                print(f'  {part} does not go in: hits the front {step} mm before its place')
                break
    v = (shells['front'] ^ shells['back']).volume()
    if v > 0.01:
        ok = False
        print(f'COLLISION of front and back: {v:.2f} mm3, {[round(c, 1) for c in (shells["front"] ^ shells["back"]).bounding_box()]}')
    print('no collisions' if ok else 'NOT OK')
    print(f'outside: {IN_X1 - IN_X0 + 2 * WALL:.1f} x {IN_Y1 - IN_Y0 + 2 * WALL:.1f} x {TOP - BOTTOM:.1f}')
    # as they lie on the print bed: the front on its face, the back on its floor
    write_stl(here / 'front.stl', shells['front'].rotate((180, 0, 0)).translate((0, 0, TOP)))
    write_stl(here / 'fit_test.stl', fit_test(shells['front']).rotate((180, 0, 0)).translate((0, 0, TOP)))
    write_stl(here / 'back.stl', shells['back'].translate((0, 0, -BOTTOM)))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
