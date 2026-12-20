"""The foot read as an engineer reads it: keel and plate a beam, bond, cheeks, pillars - no voxels.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/foot_checked.py
    foot_checked.read()     # {'margin', 'keel', 'plate', 'bond', 'cheeks', 'pillars', 'cases'}

The foot's FE is no reading: its half is drawn amid the whole foot (`prints.drawn_parts`), which holds it all over. So
it is read as it is sized (`foot.depth`). The keel and the carbon plate are one beam, the plate its tension flange
n = E_carbon / E_print times as wide, at STATIONS along the foot under the ankle's push at the margin
(`sized.torque`) taken by the ground on the ball, on the toes' tip and on the heel - the keel's top in compression,
the plate's bottom in tension, each within its allowable (`structural`). The bond carries the plate's tension in as
the shear flow V Q / I over the keel's footprint, the ground's force spread evenly over the pad it presses (the heel's
soft sole, the ball's, the toes' ahead of the ball), against the shear the printed face yields at under it
(`materials.toml`'s [bond]): a continuous bond's local shear - a lap's average is no measure of it -; a printed pan
under the plate would share none of it, its strip about 3 % of the plate's stiffness. Under the ankle the leg's force
at the margin (`knee_loads`' row, as the cross bears it) presses the roll pin's two bores - the cheeks', the pin's
width by each cheek's length - and stands on the two pillars, each a column of the portal the bridge joins: its
foot's moment (H h / 2)(3k + 1)/(6k + 1), k the bridge's stiffness over the pillar's (a cantilever pair at k = 0,
fixed both ends as k grows).
"""
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: How many stations along the foot the beam is read at.
STATIONS = 400


def _pads():
    """{case: (the ground's force N, where it acts along the foot mm for the bending, the pad it spreads over mm)}:
    the ankle's push at the margin taken on the ball, on the toes' tip and on the heel (`foot.depth`'s cases)."""
    from machine.body.figure import BALL, HEEL, TOE_M
    from tools.render import foot, sized
    push, tip, run = sized.torque('ankle'), BALL + TOE_M, foot.sole_run()
    ball = (1e3 * (run[-2][0] - foot.ARCH_IN), 1e3 * (tip - foot.TIP_IN_M))
    return {'ball': (push / (1e3 * BALL), 1e3 * BALL, ball), 'toe': (push / (1e3 * tip), 1e3 * tip, (1e3 * BALL, ball[1])),
            'heel': (push / (1e3 * HEEL), -1e3 * HEEL, (-1e3 * HEEL, 1e3 * (run[0][0] + foot.ARCH_IN)))}


def beam():
    """{case: (keel MPa, plate MPa, bond MPa)} the most along the foot, clear of the block under the ankle."""
    import numpy as np
    from machine.body import skeleton, structural
    from machine.body.figure import BALL, HEEL, SOLE_HALF, TOE_M
    from tools.render import foot
    tip, n = BALL + TOE_M, structural.CARBON[0] / structural.PAHT_CF[0]
    # known(the keel's width, both its halves, m to mm)
    b, t, half = 2e3 * foot.KEEL_X, 1e3 * foot.PLATE_T, 1e3 * skeleton.CROSS[2]
    zs = np.linspace(-1e3 * HEEL + 0.5, 1e3 * tip - 0.5, STATIONS)
    h = 1e3 * foot.depth(1e-3 * zs)
    w = 2e3 * foot.sole(1e-3 * zs, -HEEL, tip, BALL, SOLE_HALF)              # known(both halves, m to mm)
    keel, plate = b * h, n * w * t
    mid = (keel * (t + 0.5 * h) + plate * 0.5 * t) / (keel + plate)          # the neutral axis over the plate's bottom
    inertia = (b * h ** 3 / 12.0 + keel * (t + 0.5 * h - mid) ** 2 + n * w * t ** 3 / 12.0
               + plate * (0.5 * t - mid) ** 2)
    flow = plate * (mid - 0.5 * t) / inertia             # the bond's shear flow per newton of shear, 1/mm
    clear = np.abs(zs) > half                            # under the ankle the block stands: no keel section there
    out = {}
    for case, (force, at, (lo, hi)) in _pads().items():
        ahead = at > 0.0
        lever = np.clip(at - zs, 0.0, None) * (zs > 0.0) if ahead else np.clip(zs - at, 0.0, None) * (zs < 0.0)
        moment = force * lever
        share = np.clip((hi - zs) / (hi - lo), 0.0, 1.0) * (zs > 0.0) if ahead else \
            np.clip((zs - lo) / (hi - lo), 0.0, 1.0) * (zs < 0.0)
        out[case] = (float((moment * (t + h - mid) / inertia)[clear].max()), float((n * moment * mid / inertia)[clear].max()),
                     float((force * share * flow / b)[clear].max()))
    return out


def under():
    """{'cheeks': the roll pin's bores' bearing MPa, 'pillars': a pillar's most stress MPa} under the leg's force at
    the margin."""
    import math
    import numpy as np
    from machine.body import drives, mechatronics, skeleton, structural
    from machine.body.figure import SHANK
    from tools.render import foot, knee_loads as kl
    row = mechatronics.load_table().get('knee')          # a build with no row of its own: the knee's measured push
    across, up, ahead = structural.MARGIN * np.array(row['force'] if row else (0.0, kl.measured('knee')['axial'], 0.0),
                                                     float)
    pin_r, half = (1e3 * float(v) for v in skeleton.CROSS[1:])
    roll = math.radians(max(abs(t) for t in drives.TRAVEL['ankle_roll']))
    y_a = -1e3 * SHANK
    bridge = y_a - 1e3 * (foot.KEEL_X * math.sin(roll) + skeleton.CROSS[1] * math.cos(roll) + foot.AIR_M)
    sunk = 1e3 * float(foot.roof(np.array([-skeleton.CROSS[2], skeleton.CROSS[2]])).min()) - 2.0   # the taller pillar
    # known(the keel's width, both its halves, m to mm)
    width, deep, beam_d = 2e3 * foot.KEEL_X, 1e3 * foot.PILLAR_M, 1e3 * foot.BRIDGE_M
    tall, span = bridge - beam_d - sunk, 2.0 * (half - 1e3 * foot.PILLAR_M) + deep
    cheeks = math.hypot(up, across) / (2.0 * 2.0 * pin_r * 1e3 * foot.CHEEK_M)
    k = (width * beam_d ** 3 / 12.0 / span) / (width * deep ** 3 / 12.0 / tall)
    bend = 0.5 * ahead * tall * (3.0 * k + 1.0) / (6.0 * k + 1.0)
    pillars = 0.5 * up / (width * deep) + bend / (width * deep ** 2 / 6.0)
    return {'cheeks': cheeks, 'pillars': pillars, 'tall': tall, 'k': k}


def read():
    """{'margin': the least, then each check's margin, 'cases': each case's (keel, plate, bond) MPa}."""
    from machine.body import mechatronics, structural
    allow, carbon = structural.PAHT_CF[2], structural.CARBON[2]
    face = float(mechatronics.materials()['bond']['face_shear_mpa'])
    cases, low = beam(), under()
    out = {'keel': allow / max(c[0] for c in cases.values()), 'plate': carbon / max(c[1] for c in cases.values()),
           'bond': face / max(c[2] for c in cases.values()), 'cheeks': allow / low['cheeks'],
           'pillars': allow / low['pillars']}
    return dict({k: round(v, 2) for k, v in out.items()}, margin=round(min(out.values()), 2),
                cases={k: [round(x, 1) for x in v] for k, v in cases.items()})


if __name__ == '__main__':
    import json
    print(json.dumps(read()))
