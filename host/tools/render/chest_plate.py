"""The chest's plate: one carbon sheet bears both abduction drives, between shoulders and spine.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/chest_plate.py OUT.png

A drive's rod pulls its horn with 3 kN at its peak and its drive as hard the other way. The sheet takes that between the drive's collar and
the clevis's front pin, which runs on through it, and leaves the chest an arm's own load: on the two pins and on three screws into a tongue
of the spine's seat between the drives (`trunk_clamped`). Each drive is held in a printed collar round its motor, a flange of it ahead of
the sheet and screwed to it. Two printed arches of 400 g each bore the drives before, and stood through the housing of the trunk's own.
`held` tells each member's margin, `parts` draws them. docs/findings/chest.md
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import leaves  # noqa: E402
from tools.render import shoulder_kinematics as sk  # noqa: E402

#: The sheet's thickness and its air behind to the rods' pins; its round about a drive, that its arm to the clevis's pin takes on there, and
#: that about the pin; the round in its corners, m.
SHEET_M, BACK_AIR_M, ROUND_M, ARM_M, EAR_M, CORNER_M = 0.006, 0.0015, 0.0525, 0.040, 0.0145, 0.010
#: A collar: its play on the motor and the sheet's round it - clear of the round in its corner -, its round, its flange's, how far past the
#: housing's end it begins and short of the motor's end it ends; the film between two faces screwed together, m.
PLAY_M, CLEAR_M, COLLAR_M, FLANGE_M, PAST_M, SHORT_M, FILM_M = 0.0002, 0.0010, 0.0414, 0.0520, 0.002, 0.0012, 0.0001
#: The screws of a flange, M3, and their circle's radius; those into the seat's tongue, M4, up of its middle, one over the other between the
#: flanges; a head's radius and height, m; and what an M3 and an M4 yield at in shear, N.
SCREWS, CIRCLE_M, FOOT_M, HEAD_M = 6, 0.0467, (-0.0105, 0.0, 0.0105), ((0.5 * 0.0055, 0.0020), (0.5 * 0.0070, 0.0025))
SHEAR_N = 1870.0, 3260.0
#: The corners a round about a drive is told in as the sheet's outline is laid round it, and one about a pin.
DRIVE_N, EAR_N = 72, 48
#: The seat's tongue: half its width, how tall it is at the sheet, m.
TONGUE_M = 0.015, 0.032


def faces():
    """(From, to) the sheet stands ahead of the spine, m: clear of the pins of the rods behind it."""
    back = sk.Z_ROD + sk.EYE_M[0] + sk.PIN_PAST_M + BACK_AIR_M
    return back, back + SHEET_M


def pivot():
    """(x, y) of the left clevis's pin, the torso's frame, m."""
    return tuple(float(v) for v in sk.torso_frame()[2][:2])


def tongue():
    """(half its width, from and to up the trunk, how far ahead) of the seat's tongue that bears the sheet, m."""
    from tools.render import trunk_clamped as tc
    top = tc.seat_top()
    return TONGUE_M[0], top - TONGUE_M[1], top, faces()[0]


def _rings():
    """[(at, radius)]: the holes through the sheet - the collars', the clevises' pins'."""
    (ax, ay), (px, py) = sk.AXIS, pivot()
    return [((s * x, y), r) for s in (1.0, -1.0) for x, y, r in ((ax, ay, COLLAR_M + CLEAR_M), (px, py, sk.CLEVIS_PIN_R + PLAY_M))]


@functools.lru_cache(maxsize=None)
def sheet():
    """[(tri, colour)]: the sheet, both sides' in one - a round about each drive and all between the two, an arm up to each clevis's pin -, a
    CAD solid (`primitives.kept`)."""
    from tools.render import primitives
    z0, z1 = faces()
    (ax, ay), (px, py) = sk.AXIS, pivot()
    outlines = [leaves.hull(leaves.ring((ax, ay), ROUND_M, DRIVE_N) + leaves.ring((-ax, ay), ROUND_M, DRIVE_N))]
    outlines += [leaves.hull(leaves.ring((s * ax, ay), ARM_M, DRIVE_N) + leaves.ring((s * px, py), EAR_M, EAR_N)) for s in (1.0, -1.0)]
    told = [[(round(1e3 * float(x), 6), round(1e3 * float(y), 6)) for x, y in outline] for outline in outlines]
    holes = [((round(1e3 * x, 6), round(1e3 * y, 6)), round(1e3 * r, 6)) for (x, y), r in _rings()]
    low, thick, soft = round(1e3 * z0, 6), round(1e3 * (z1 - z0), 6), 1e3 * CORNER_M

    def make():
        import cadquery as cq
        flat = cq.Workplane('XY')
        whole = flat.polyline(told[0]).close().extrude(thick)
        for outline in told[1:]:
            whole = whole.union(flat.polyline(outline).close().extrude(thick))
        rim: Any = whole.faces('<Z').wires().vals()[0]
        for step in (soft, -soft):                                           # its inner corners rounded
            rim = rim.offset2D(step, 'arc')[0]
        out = cq.Workplane('XY', origin=(0.0, 0.0, low)).add(rim.moved(cq.Location(cq.Vector(0.0, 0.0, low)))).toPending().extrude(thick)
        for (x, y), r in holes:
            out = out.cut(cq.Workplane('XY', origin=(x, y, low - 1.0)).circle(r).extrude(thick + 2.0))
        return out
    return [(t, em.CARBON) for t in primitives.kept('chest sheet', make, repr(told), repr(holes), low, thick, soft)]


@functools.lru_cache(maxsize=None)
def collar():
    """[(tri, colour)]: the left drive's printed collar, its bed its flange's face ahead."""
    from tools.render import primitives, shoulder_rolled as sr
    pec, (_z0, z1) = sr.pectoral(), faces()
    r, back, front = sr.stack()['motor'][0] + PLAY_M, pec['house'][0] + PAST_M, pec['motor'][1] - SHORT_M
    profile = [(r, back), (COLLAR_M, back), (COLLAR_M, z1 + FILM_M), (FLANGE_M, z1 + FILM_M), (FLANGE_M, front), (r, front)]
    return [(t, em.FRAME) for t in primitives.revolved(profile, at=sk.AXIS, rounded=0.0008)]


def _bolts():
    """[(x, y, the face its head lies on, its (radius, height))]: the flanges' screws and the tongue's."""
    from tools.render import shoulder_rolled as sr
    front, (_half, y0, y1, _z) = sr.pectoral()['motor'][1] - SHORT_M, tongue()
    out = [(s * (sk.AXIS[0] + CIRCLE_M * math.cos(a)), sk.AXIS[1] + CIRCLE_M * math.sin(a), front, HEAD_M[0])
           for s in (1.0, -1.0) for a in ((k + 0.5) * 2.0 * math.pi / SCREWS for k in range(SCREWS))]
    return out + [(0.0, 0.5 * (y0 + y1) + up, faces()[1], HEAD_M[1]) for up in FOOT_M]


def parts():
    """{'sheet', 'screws': tris}: what both drives share, the torso's frame."""
    from tools.render import knee_mount as km
    return {'sheet': sheet(),
            'screws': [t for x, y, z, (r, tall) in _bolts() for t in km.rod((x, y, z + FILM_M), (x, y, z + tall), r, em.BOLT)]}


def whole():
    """[(tri, colour)]: `parts`, one after the other."""
    return [t for tris in parts().values() for t in tris]


def held():
    """{name: margin} of the sheet's arm and its eye on the pin, the collar's wall, the screws of a flange and of the foot, and the tongue:
    each at the drive's peak, the foot's as one arm lifts and the other is drawn in."""
    from machine.body import structural
    from tools.render import shoulder_rolled as sr
    _ld, own, _push, rod_f = sr.carried()
    allow, carbon, thick = structural.PAHT_CF[2], structural.CARBON[2], 1e3 * SHEET_M
    (ax, ay), (px, py), (half, y0, y1, z) = sk.AXIS, pivot(), tongue()
    apart = 1e3 * math.hypot(px - ax, py - ay)
    run = apart - 1e3 * ARM_M                                               # from the pin to where the arm leaves the drive's round
    wide = 2.0 * 1e3 * (EAR_M + (ARM_M - EAR_M) * run / apart)
    arm = 6.0 * own * run / apart / (thick * wide * wide) + rod_f / (thick * wide)
    wall = 1e3 * (COLLAR_M - sr.stack()['motor'][0])
    turned = own / (2.0 * math.pi * (1e3 * COLLAR_M - 0.5 * wall) ** 2 * wall)
    flange = own / (SCREWS * 1e3 * CIRCLE_M) + rod_f / SCREWS
    side = 2.0 * own / (1e3 * (py - 0.5 * (y0 + y1)))
    tall, deep = 1e3 * (y1 - y0), 1e3 * (z - sk.torso_frame()[1][2])
    root = 6.0 * side * deep / (tall * (2.0 * 1e3 * half) ** 2)
    return {'arm': carbon / arm, 'eye': 0.5 * carbon / (rod_f / (2.0 * 1e3 * sk.CLEVIS_PIN_R * thick)), 'collar': structural.PAHT_CF[2] / (2.0 * turned),
            'flange screws': SHEAR_N[0] / flange, 'foot screws': SHEAR_N[1] * len(FOOT_M) / side, 'tongue': allow / root}


def main(argv=None):
    """The plate with its drives, collars, cranks and rods drawn from ahead and from behind: known(form: its tiles, px, its views, deg and
    m)."""
    from PIL import Image
    from tools.render import mounting as m, shoulder_mount as sm, shoulder_rolled as sr
    out = (sys.argv[1:] if argv is None else argv)[:1]
    print({k: round(v, 2) for k, v in held().items()})
    if out:
        sheet_ = Image.new('RGB', (3 * 760, 800), m.PAPER)
        for i, (roll, yaw, tilt) in enumerate(((0.0, 20.0, 10.0), (0.0, 200.0, 10.0), (sr.TRAVEL[1], 20.0, 10.0))):
            tris = whole() + sr.chest(roll)['pectoral'] + sr.to_torso(
                [t for part in ('clevis', 'yoke', 'crossbar') for t in sm.posed(0.0, roll)[part]])
            sheet_.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.16, centre=(0.02, 0.25, 0.04)), (760 * i, 40))
        sheet_.save(out[0])
        print(out[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
