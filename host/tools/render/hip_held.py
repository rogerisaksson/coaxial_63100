"""The hip's members held to its loads by hand: each one's stress or load against what it may bear.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/hip_held.py

`checks` holds each member of the hip as `hip_laid` lays it to the hip's loads (`hip_laid.loads`): the arm, its foot,
the knuckle, the cheeks, the hub's and the plate's screws, the two joints' screws and sleeves, the needle bearings,
the pin, the teeth - the hub's moments taken down the neck as they stand at the hub, as the arm's check takes them.
"""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import hip_laid as hl  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import sized as ks  # noqa: E402


def checks():
    """{member: (its stress or load, what it may bear)} at the hip's loads, MPa or N: the arm, its foot on its pad
    and the knuckle bent, twisted and pulled at once (`sized.borne`), the cheeks bent, the hub's screws' tension
    against their preload and the swing on their sleeves in the head, the plate's screws, each joint's screws' pull
    against their preload - or what their cross dowels bear in the print - and their sleeves' bearing, each needle
    bearing's load against its static rating, the pin bent, the pinion's tooth's root."""
    from machine.body import structural
    ld, allow = hl.loads(), structural.PAHT_CF[2]
    (fx, fy, fz), (mx, my, mz) = ld['force'], ld['moment']
    pitch, yaw = hl.stacks()['pitch'], hl.stacks()['yaw']
    out = {}
    wide, thick = 1e3 * (hl.ARM_Z[1] - hl.ARM_Z[0]), 1e3 * hl.ARM_M
    bent = 6.0 * mz / (wide * thick ** 2) + 6.0 * mx / (thick * wide ** 2) + fy / (wide * thick)
    shear = my * (3.0 * wide + 1.8 * thick) / (wide * wide * thick * thick)
    out['arm'] = (bent / 2.0 + math.hypot(bent / 2.0, shear), allow)
    reach = 1e3 * (pitch['gear'][1] + hl.arm_x() + 0.5 * hl.ARM_M) + 9.0        # the arm's middle to the tube's line
    # The knuckle between the tube and the arm, its section whole - the jog, its chin, its swell -: bent about both,
    # twisted by the swing and pulled at once. The arm's foot at the knuckle's upper screws, its pad on: one section.
    collar = 1e-3 * kl.tube()[0] + em.COLLAR_M
    whole = [(1e3 * r, 1e3 * w) for r, w in hl.jog(collar + hl.NOSE_M, collar)]
    out['knuckle'] = (ks.borne(whole, (mz + fy * reach, my), mx, fx), allow)
    row, face, pad = 1e3 * hl.KNUCKLE_AT[0][0], reach - 0.5 * thick - 9.0, 1e3 * hl.PAD_M
    back = 1e3 * (hl.JOG_Z[0] + hl.JOG_CUT) - (row - 1e3 * hl.JOG[0])           # the knuckle's cut corner there
    foot = [(face + thick, 1e3 * hl.ARM_Z[0]), (face + thick, 1e3 * hl.JOG_Z[1]), (face - pad, 1e3 * hl.JOG_Z[1]),
            (face - pad, back), (face, back), (face, 1e3 * hl.ARM_Z[0])]
    out['arm foot'] = (ks.borne(foot, (mz, mx), my, fy), allow)
    # The knuckle on the arm's pad: its screws pull by the jog's bending, their sleeves bear its twist and its shear.
    spots = [(1e3 * r, 1e3 * w) for r, w in hl.KNUCKLE_AT]
    mid = [sum(q[k] for q in spots) / len(spots) for k in (0, 1)]
    down, ahead = (sum((q[k] - mid[k]) ** 2 for q in spots) for k in (0, 1))
    about, grip = mz + fy * (face - pad + 9.0), 2e6 * hl.SLEEVE[0] * hl.SLEEVE[1]
    out['knuckle screws'] = (max(about * abs(r - mid[0]) / down + my * abs(w - mid[1]) / ahead for r, w in spots)
                             + fx / len(spots), kl.SCREWS[hl.JOINT][0])
    out['knuckle sleeves'] = ((mx * max(math.hypot(r - mid[0], w - mid[1]) for r, w in spots) / (down + ahead)
                               + math.hypot(fy, fz) / len(spots)) / grip, allow)
    up = 1e3 * min(a for a, _b, _r in yaw.values())                             # the hub's face over the hip's middle
    tilt = math.hypot(mx + fz * up, mz + fx * up)                               # what tilts the yaw's hub, N mm
    slab, wide = 1e3 * hl.CROWN_M, 2e3 * hl.cheek()[1]                       # the crown and its two cheeks: a section
    rib, each = 1e3 * hl.cheek()[2] - up, 1e3 * (hl.cheek()[1] - hl.cheek()[0])
    areas = ((wide * slab, 0.5 * slab), (2.0 * each * rib, slab + 0.5 * rib))
    mid = sum(a * y for a, y in areas) / sum(a for a, _y in areas)
    inertia = (wide * slab ** 3 / 12.0 + areas[0][0] * (mid - areas[0][1]) ** 2
               + 2.0 * each * rib ** 3 / 12.0 + areas[1][0] * (mid - areas[1][1]) ** 2)
    out['cheeks'] = (tilt * max(mid, slab + rib - mid) / inertia, allow)
    count, circle = kl.HUB
    out['hub screws'] = (2.0 * tilt / (count * circle) + fy / count, kl.SCREWS['M5'][0])
    out['hub sleeves'] = (mx / (count * circle) / (2e6 * hl.HUB_SLEEVE * (hl.ARM_M + hl.arm_x() - 0.0005)), allow)
    # The block on the yoke's cheeks and fins: the hip's loads at the joint's middle - behind the hip's middle and
    # over it -, its screws' pull held by their cross dowels' bearing in the yoke, the twist by their sleeves.
    (wide, y0), (_wide, y1) = ((1e3 * x, 1e3 * y) for x, y in hl.block_at())
    aft, high, tall = -1e3 * hl.stacks()['roll']['gear'][1], 0.5 * (y0 + y1), 0.5 * (y1 - y0)
    out['block screws'] = ((mx + fy * aft + fz * high) / (4.0 * tall) + (my + fx * aft) / (4.0 * wide) + fz / 4.0,
                           min(kl.SCREWS[hl.JOINT][0], allow * 2e6 * hl.BARREL[0] * hl.BARREL[1]))
    out['block sleeves'] = (((mz + fx * high) / (4.0 * math.hypot(wide, tall)) + math.hypot(fx, fy) / 4.0) / grip,
                            allow)
    lever = 2e3 * (hl.SADDLE_Y - 0.006)                                            # the plate's screws, top and bottom
    out['plate screws'] = ((mx + fy * 1e3 * abs(hl.plate()[0])) / lever / 2.0, kl.SCREWS['M6'][0])
    (f0, f1), (b0, b1) = hl.needles()
    span, out_by = 1e3 * (0.5 * (f0 + f1) - 0.5 * (b0 + b1)), -1e3 * 0.5 * (f0 + f1)
    front = math.hypot(mx / span + fy * (out_by + span) / span, my / span + fx * (out_by + span) / span)
    back = math.hypot(mx / span + fy * out_by / span, my / span + fx * out_by / span)
    out['front needle'], out['back needle'] = (front, hl.NEEDLE[2]), (back, hl.NEEDLE[2])
    r, bore = 1e3 * hl.KINGPIN[0], 1e3 * hl.KINGPIN[1]
    out['pin'] = (math.hypot(mx + fy * out_by, my + fx * out_by) * 32.0 * 2.0 * r
                  / (math.pi * ((2.0 * r) ** 4 - (2.0 * bore) ** 4)), hl.YIELD_MPA)
    small, _big, _tip = hl.teeth()
    form = 0.29                                                                 # Lewis, 15 teeth
    out['tooth'] = (mz / (1e3 * hl.teeth()[1]) / (1e3 * hl.PLATE_M * hl.geared()[0][0] * form), hl.ROOT_MPA)
    return out


def main(argv=None):
    hl.main(argv)
    for member, (got, may) in checks().items():
        print('%-13s %8.1f of %8.1f  x%.2f' % (member, got, may, may / got))
    return 0


if __name__ == '__main__':
    sys.exit(main())
