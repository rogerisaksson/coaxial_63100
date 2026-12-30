"""The chest's plate: one print clamps both abduction drives, between shoulders and spine.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/chest_plate.py OUT.png

A drive's rod pulls its horn with 3 kN at its peak and its drive as hard the other way. The plate takes that between the drive's motor and
the clevis's front pin, which turns in a bush of it, and leaves the chest an arm's own load: on the two pins and on three screws into a tongue
of the spine's seat between the drives (`trunk_clamped`). Each motor is held in a slit band of it, the plate's own thickness and a ring on
behind that as far as the motor reaches, shut by two screws across the slit in its foot. Printed on its face ahead, all of it stands on
its bed: known(laid so, 218 mm of bed). A sheet of carbon and two collars screwed to it bore the drives before: 80 g more, three parts and
one to be cut. `held` tells each member's margin, `parts` draws it. docs/findings/chest.md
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

#: The plate's thickness and its air behind to the rods' pins; its round about a drive, that its arm to the clevis's pin takes on there, and
#: that about the pin; the round in its corners, m.
PLATE_M, BACK_AIR_M, ROUND_M, ARM_M, EAR_M, CORNER_M = 0.010, 0.0015, 0.0525, 0.040, 0.0145, 0.010
#: How far in from the plate's round the foot behind a drive stands, m: on that very round the two cut slivers of no width out of each other.
HEEL_IN_M = 0.0003
#: A band: its play on the motor, its ring's round behind the plate - clear of the rod -, how far in from the motor's end that begins; how far
#: either side of its slit its foot stands on behind the plate, as wide as the plate's round, deg; the film between two faces, m.
PLAY_M, RING_M, SHORT_M, FOOT_DEG, FILM_M = 0.0002, 0.0414, 0.0005, 35.0, 0.0001
#: The two screws across a slit, M3: how far under the drive's axis, m; a hole's radius and its head's or its nut's, and how far off the slit
#: a head and a nut stand, m.
PINCH_DOWN_M, PINCH_R, PINCH_HEAD_R, PINCH_IN_M = 0.0445, 0.0017, 0.0030, 0.0095
#: The screws into the seat's tongue, M4, up of its middle, one over the other between the bands; a head's radius and height and the
#: hole's radius, m; and what an M4 yields at in shear, N.
FOOT_M, HEAD_M, FOOT_R, SHEAR_N = (-0.0105, 0.0, 0.0105), (0.5 * 0.0070, 0.0025), 0.0022, 3260.0
#: The corners a round about a drive is told in as the plate's outline is laid round it, and one about a pin.
DRIVE_N, EAR_N = 72, 48
#: The seat's tongue: half its width, how tall it is at the plate, m.
TONGUE_M = 0.015, 0.032


def faces():
    """(From, to) the plate stands ahead of the spine, m: clear of the pins of the rods behind it."""
    back = sk.Z_ROD + sk.EYE_M[0] + sk.PIN_PAST_M + BACK_AIR_M
    return back, back + PLATE_M


def grip():
    """(From, to) ahead of the spine a band holds its motor over, m: the ring's end behind, the plate's face ahead or the motor's end."""
    from tools.render import shoulder_rolled as sr
    m0, m1 = sr.pectoral()['motor']
    return m0 + SHORT_M, min(faces()[1], m1)


def pivot():
    """(x, y) of the left clevis's pin, the torso's frame, m."""
    return tuple(float(v) for v in sk.torso_frame()[2][:2])


def tongue():
    """(half its width, from and to up the trunk, how far ahead) of the seat's tongue that bears the plate, m."""
    from tools.render import trunk_clamped as tc
    top = tc.seat_top()
    return TONGUE_M[0], top - TONGUE_M[1], top, faces()[0]


def bore():
    """The radius of the hole a clevis's pin turns in, round its bush, m."""
    return sk.CLEVIS_PIN_R + sk.BUSH_M + PLAY_M


def _feet():
    """[(x, y)] of the screws into the seat's tongue."""
    _half, y0, y1, _z = tongue()
    return [(0.0, 0.5 * (y0 + y1) + up) for up in FOOT_M]


@functools.lru_cache(maxsize=None)
def plate():
    """[(tri, colour)]: the print, both sides' in one - a round about each drive and all between the two, an arm up to each clevis's pin, a
    ring and a foot behind it round each motor -, a CAD solid (`primitives.kept`)."""
    from tools.render import primitives, shoulder_rolled as sr
    (z0, z1), (back, _to) = faces(), grip()
    (ax, ay), (px, py), motor = sk.AXIS, pivot(), sr.stack()['motor'][0] + PLAY_M
    outlines = [leaves.hull(leaves.ring((ax, ay), ROUND_M, DRIVE_N) + leaves.ring((-ax, ay), ROUND_M, DRIVE_N))]
    outlines += [leaves.hull(leaves.ring((s * ax, ay), ARM_M, DRIVE_N) + leaves.ring((s * px, py), EAR_M, EAR_N)) for s in (1.0, -1.0)]
    told = [[(round(1e3 * float(x), 6), round(1e3 * float(y), 6)) for x, y in outline] for outline in outlines]

    def mm(*sizes):
        return tuple(round(1e3 * v, 6) for v in sizes)
    pins = [(*mm(s * px, py), *mm(bore())) for s in (1.0, -1.0)] + [(*mm(x, y), *mm(FOOT_R)) for x, y in _feet()]
    drives = [mm(s * ax, ay) for s in (1.0, -1.0)]
    low, high, behind, round_, ring, hole, soft, heel = mm(z0, z1, back, ROUND_M, RING_M, motor, CORNER_M, ROUND_M - HEEL_IN_M)
    slit, pinch = mm(em.SLIT_M)[0], mm(PINCH_DOWN_M, PINCH_R, PINCH_HEAD_R, PINCH_IN_M)
    # one screw in the plate's own thickness, one in the foot behind it, each as far from the skin its hole's 45 degree roof comes to as from the other
    roof = 0.5 * (math.sqrt(2.0) - 1.0) * PINCH_HEAD_R
    levels = mm(0.5 * (z0 + z1) + roof, 0.5 * (back + z0) + roof)

    def make():
        import cadquery as cq

        def rod(x, y, z, r, long, way):
            return cq.Workplane(obj=cq.Solid.makeCylinder(r, long, cq.Vector(x, y, z), cq.Vector(*way)))

        def lying(x, y, z, r, long, way):                                    # a hole across the print's layers' way, its roof at 45 degrees
            flank = r * math.sqrt(0.5)
            gable = cq.Workplane('YZ', origin=(x, y, z)).polyline([(0.0, 0.0), (flank, -flank), (0.0, -2.0 * flank), (-flank, -flank)]).close().extrude(way * long)
            return rod(x, y, z, r, long, (way, 0, 0)).union(gable)
        flat = cq.Workplane('XY')
        whole = flat.polyline(told[0]).close().extrude(high - low)
        for outline in told[1:]:
            whole = whole.union(flat.polyline(outline).close().extrude(high - low))
        rim: Any = whole.faces('<Z').wires().vals()[0]
        for step in (soft, -soft):                                           # its inner corners rounded
            rim = rim.offset2D(step, 'arc')[0]
        out = cq.Workplane('XY', origin=(0.0, 0.0, low)).add(rim.moved(cq.Location(cq.Vector(0.0, 0.0, low)))).toPending().extrude(high - low)
        wedge = 2.0 * round_ * math.tan(math.radians(FOOT_DEG))
        for x, y in drives:
            foot = cq.Workplane('XY', origin=(x, y, behind)).polyline([(0.0, 0.0), (-wedge, -2.0 * round_), (wedge, -2.0 * round_)]).close().extrude(low - behind + 1.0)
            out = out.union(rod(x, y, behind, ring, low - behind + 1.0, (0, 0, 1))).union(
                foot.intersect(rod(x, y, behind, heel, low - behind + 1.0, (0, 0, 1))))
        for x, y in drives:
            out = out.cut(rod(x, y, behind - 1.0, hole, high - behind + 2.0, (0, 0, 1)))
            out = out.cut(cq.Workplane('XY', origin=(x, y - round_, behind - 1.0)).rect(slit, 2.0 * round_).extrude(high - behind + 2.0))
            down, r, head, off = pinch
            for z in levels:
                out = out.cut(lying(x - off - 1.0, y - down, z, r, 2.0 * off + 2.0, 1.0))
                for way in (1.0, -1.0):
                    out = out.cut(lying(x + way * off, y - down, z, head, round_, way))
        for x, y, r in pins:
            out = out.cut(rod(x, y, low - 1.0, r, high - low + 2.0, (0, 0, 1)))
        return out
    return [(t, em.FRAME) for t in primitives.kept('chest plate', make, repr((told, pins, drives, low, high, behind, round_, ring, hole, soft, heel,
                                                                              slit, pinch, levels, FOOT_DEG)))]


def bushes():
    """[(tri, colour)]: the bush each clevis's pin turns in, in the plate."""
    from tools.render import shoulder_rolled as sr
    (z0, z1), (px, py) = faces(), pivot()
    return [t for s in (1.0, -1.0) for t in sr.ring_of(sk.CLEVIS_PIN_R + PLAY_M, bore() - PLAY_M, z0 + PLAY_M, z1 - PLAY_M, sk.POLYMER, (s * px, py))]


def parts():
    """{'plate', 'bushes', 'screws': tris}: what both drives share, the torso's frame."""
    from tools.render import knee_mount as km
    front, (r, tall) = faces()[1], HEAD_M
    return {'plate': plate(), 'bushes': bushes(),
            'screws': [t for x, y in _feet() for t in km.rod((x, y, front + FILM_M), (x, y, front + tall), r, em.BOLT)]}


def whole():
    """[(tri, colour)]: `parts`, one after the other."""
    return [t for tris in parts().values() for t in tris]


def held():
    """{name: margin} of the plate's arm, its ear round the pin and the bush in that, the band's screws and its wall - the drive's torque and what
    the rod, off the band's middle, tilts it by -, the plate between the drives as both rods bow it, the screws of the foot, and the tongue:
    each at the drive's peak, the foot's as one arm lifts and the other is drawn in."""
    from machine.body import structural
    from tools.render import shoulder_rolled as sr, sized
    _ld, own, _push, rod_f = sr.carried()
    allow, thick = structural.PAHT_CF[2], 1e3 * PLATE_M
    (ax, ay), (px, py), (half, y0, y1, z) = sk.AXIS, pivot(), tongue()
    apart = 1e3 * math.hypot(px - ax, py - ay)
    run = apart - 1e3 * ARM_M                                               # from the pin to where the arm leaves the drive's round
    wide = 2.0 * 1e3 * (EAR_M + (ARM_M - EAR_M) * run / apart)
    arm = 6.0 * own * run / apart / (thick * wide * wide) + rod_f / (thick * wide)
    ear = rod_f / (2.0 * 1e3 * (EAR_M - bore()) * thick)
    (g0, g1), motor = grip(), 1e3 * sr.stack()['motor'][0]
    long, tilt = 1e3 * (g1 - g0), rod_f * 1e3 * abs(0.5 * (g0 + g1) - sk.Z_ROD)
    asked = sized.leant(own, tilt, motor, long)
    # The hoop's section: the plate out to its round, and the ring behind it, told as one wall over the whole grip.
    wall = 1e3 * ((faces()[1] - faces()[0]) * (ROUND_M - 1e-3 * motor) + (faces()[0] - g0) * (RING_M - 1e-3 * motor)) / (g1 - g0)
    bow = 6.0 * rod_f * 1e3 * (0.5 * sum(faces()) - sk.Z_ROD) / (2.0 * 1e3 * ROUND_M * thick * thick)
    side = 2.0 * own / (1e3 * (py - 0.5 * (y0 + y1)))
    tall, deep = 1e3 * (y1 - y0), 1e3 * (z - sk.torso_frame()[1][2])
    root = 6.0 * side * deep / (tall * (2.0 * 1e3 * half) ** 2)
    return {'arm': allow / arm, 'ear': allow / ear, 'bush': sr.BUSH_MPA / (rod_f / (2.0 * 1e3 * sk.CLEVIS_PIN_R * thick)),
            'band screws': sized.held(asked, motor), 'band': sized.hooped(asked, motor, long, wall),
            'between': allow / bow, 'foot screws': SHEAR_N * len(FOOT_M) / side, 'tongue': allow / root}


def main(argv=None):
    """The plate with its drives, cranks and rods drawn from ahead and from behind: known(form: its tiles, px, its views, deg and m)."""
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
