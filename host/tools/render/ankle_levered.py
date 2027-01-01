"""The ankle's drives' levers: a slit clamp on each output ring, out to its rod's pin in dry bushings.

    at = ankle_levered.levered('ankle')          # the `levered.Lever` of a kind's, mm, the knee's frame
    tris, faces = ankle_levered.lever('ankle')   # as drawn, with the carbon tube and the bushings in its eye
    parts = ankle_levered.linked(30.0, 5.0)      # both levers and both rods, the ankle at so many deg of pitch and roll

Each drive turns its lever, the lever's pin pulls its rod, the rods the heel's shaft (`leaves`). Bonded on its shaft in the print an eye pressed 62 MPa on it, x0.8 of what the print bears; here the shaft turns in two
flanged bushings, bought (`materials.toml`: `plain`), in a tube that spreads what they bear.
"""
import functools
import math
from typing import Any

from tools.render import clamped as cl, elbow_mount as em, knee_clamped as kc, knee_loads as kl, leaves, mounting as m

#: An ankle's lever's ring's wall, m: thick for what its one screw bends it by beside its ears, and as thin as it bears that opposite them (6 mm bore x0.55) where its rod comes in over it with the toes down (`necked`); where its slit stands, rad from the thigh toward ahead: as it turns
#: its ears pass between the cover's arms and the rod, and nothing stands in the way of its screw's driver from behind - ahead of the roll's the knee's pipes did, a millimetre off its middle -; how far it stands out past the drive's own
#: ring, mm, for a wall round its screw's recess.
LEVER_WALL_M, LOW_WALL_M, LEVER_SLIT, EARS_PAST_MM = {'ankle': 0.012, 'ankle_roll': 0.0120}, 0.0108, 0.0, 0.6
#: Between the boss and the ring on that side the outline goes round a hollow of so much, mm, so far off either that a line of its own joins them: of 5 its
#: corner bore x0.77 as its screw draws the ring, of 8 x0.90.
HOLLOW_MM, APART_MM = 10.0, 0.5
#: The lever: its band clear of the drive's still housing; what is glued in its eye round the rod's shaft, its wall, m - two dry bushings the shaft turns in, their flanges on the lever's two faces, in a carbon tube, for the shaft in the print
#: itself pressed 62 MPa on it, x0.8 -; its boss past the ball's, m: the nearer the head's fork's floor comes to the pin the less its cheeks are bent at their root (`necked`);
#: how far off the pin its ring keeps from the rod's fork past that one's round; and the play its bushings' two flanges have between that fork's cheeks, each, m.
SPLIT_M, SLEEVE_M, BOSS_PAST_M, FORK_AIR_M, SLIDE_M = em.SPLIT_M, 0.002, 0.0055, 0.0040, 0.0001
#: The ink of a dry bushing, its lining.
LINED = (118, 112, 100)


def lap():
    """How far off its drive's axis an ankle's lever's ring reaches where its rod comes in over it, m."""
    return kc.laid()['pitch'][0]['gear'][2] + LOW_WALL_M


def _flanked(kind, thick) -> Any:
    """((y, z, r) the circle an ankle's lever's ring's outside is: its wall `thick` away from the rod, LOW_WALL_M where that comes in over it; ((y, z, r)) the hollow between it and the boss there), mm, the lever at rest. The
    hollow stands APART_MM off both, for a line of its own to either: laid on the rod's own line instead its arm stood 5 mm out past that, in the rod's head's neck with the toes down."""
    import numpy as np
    from machine.body import drives, skeleton
    hub, low, near = np.array(skeleton.rod('left_', kind)[1][1:]), lap(), None
    for pitch in drives.TRAVEL['ankle']:
        for roll in drives.TRAVEL['ankle_roll']:
            pin, _bend, ball, turn = leaves.ends(kind, pitch, roll)
            c, s = math.cos(turn), math.sin(turn)
            back = lambda at, c=c, s=s: np.array(((c, -s), (s, c))) @ (np.array(at[1:]) - hub)         # as the lever stands at rest
            way = back(ball) - back(pin)
            way /= np.linalg.norm(way)
            aside = back(pin) - float(back(pin) @ way) * way                                          # from the axis square to the rod's line
            # with the toes up it passes that over its pin's end
            if float(back(pin) @ way) < 0.0 and (near is None or np.linalg.norm(aside) < np.linalg.norm(near[2])):
                near = back(pin), way, aside
    assert near is not None
    pin, way, aside = near
    out = aside / np.linalg.norm(aside)
    boss, soft, ease = leaves.BALL_M + BOSS_PAST_M, 1e-3 * HOLLOW_MM, 0.5 * (thick - LOW_WALL_M)
    far, clear = float(np.linalg.norm(pin)), soft + 1e-3 * APART_MM
    along = (far ** 2 + (boss + clear) ** 2 - (low + clear) ** 2) / (2.0 * far)                  # known(a triangle of three sides: from the pin toward the axis, to under its third corner)
    in_ = -pin / far
    square = out - float(out @ in_) * in_
    middle = pin + along * in_ + math.sqrt((boss + clear) ** 2 - along ** 2) * square / np.linalg.norm(square)
    mm = lambda at, r: (*(round(1e3 * float(v), 6) for v in hub + at), round(1e3 * r, 6))
    return mm(-ease * out, low + ease), (mm(middle, -soft),)


def levered(kind):
    """The `levered.Lever` of an ankle drive's, the knee's frame, mm: a clamp on its output ring - LEVER_WALL_M round it, one screw through its ears, where nothing of the calf stands in
    their way as it turns (LEVER_SLIT) - and out to its rod's pin (`skeleton.rod`'s), a plate between the rod's fork's cheeks (`leaves`) as wide round the pin as the ball's boss, a sleeve
    round the shaft in it (SLEEVE_M), from the ring's inner face, the bed it is printed on, to GAP_X past the pin."""
    from machine.body import skeleton
    from tools.render import levered as lv, pinched
    drive = kc.laid()['pitch' if kind == 'ankle' else 'roll'][0]
    _seg, hub, pin, _bend, _ball = skeleton.rod('left_', kind)
    (gx0, gx1, ring), (mx0, _mx1, _mr) = drive['gear'], drive['motor']
    face, way = (gx1, 1.0) if gx0 >= mx0 else (gx0, -1.0)
    mm: Any = lambda *row: tuple(round(1e3 * float(v), 6) for v in row)
    low, high = face - way * ((1.0 - em.OUTPUT_SHARE) * (gx1 - gx0) - SPLIT_M), face       # its bed, the drive's own way, and where the ring ends
    out = (0.0, math.cos(LEVER_SLIT), math.sin(LEVER_SLIT))
    frame, (x0, x1) = pinched.facing((-way, 0.0, 0.0), out, mm(0.0, hub[1], hub[2]), way), mm(-way * high, -way * low)
    bore, outside = mm(ring, ring + LEVER_WALL_M[kind])
    ears = pinched.Ears((0.0, 0.0), 0.0, bore, outside, (x0 - EARS_PAST_MM, x1), 1, 'M4', frame=frame)
    faces = tuple(sorted(mm(low, pin[0] + way * (leaves.GAP_X - 1e-3 * kl.PLAIN['eye'][5] - SLIDE_M))))
    sunk = (0.5 * kl.PLAIN['eye'][4] + 1e3 * SLIDE_M, 1e3 * (1e-3 * kl.PLAIN['eye'][5] + SLIDE_M - leaves.PLAY_M))        # on its bed the one's flange lies in the eye
    boss, hole, room = mm(leaves.BALL_M + BOSS_PAST_M, leaves.SHAFT_M + SLEEVE_M + 1e-3 * kl.BOND, leaves.FORK_R + FORK_AIR_M)
    round_, flank = _flanked(kind, LEVER_WALL_M[kind])
    return lv.Lever(ears, tuple((x, bore, outside) for x in (x0 - EARS_PAST_MM, x1)), mm(*pin[1:]), boss, hole, faces, 0.0, room, round_, flank, sunk)


def lever(kind):
    """([(tri, colour)], the two planes, x, from the bed's on, m, its rod's fork's cheeks keep PLAY_M off: what of it is furthest out between them, its bushing's flange on the one face): the clamp on an ankle drive's output ring, one solid with the arm out to its rod's pin (`levered`), and in its eye a carbon tube and the two dry
    bushings in that, a flange on either side, the knee's frame."""
    from tools.render import levered as lv
    at = levered(kind)
    faces, (y, z) = [1e-3 * x for x in at.faces], at.pin
    (_number, _bore, outside, _long, wide, thick), (_r, sunk) = kl.PLAIN['eye'], at.sunk
    lined, way = 0.5 * 1e-3 * outside, math.copysign(1.0, faces[0])
    bed, face = sorted(faces, key=abs)
    bed += way * 1e-3 * sunk
    x0, x1 = sorted((bed, face))
    sleeve = m.band_x(lined, leaves.SHAFT_M + SLEEVE_M, x0, x1, em.CARBON) + m.band_x(leaves.SHAFT_M, lined, x0, x1, LINED)
    for at_, out in ((bed, -way), (face, way)):
        x0, x1 = sorted((at_, at_ + out * 1e-3 * thick))
        sleeve += m.band_x(leaves.SHAFT_M, 0.5 * 1e-3 * wide, x0, x1, LINED)
    return [(tri, em.FRAME) for tri in lv.drawn(at)] + [(tri + (0.0, 1e-3 * y, 1e-3 * z), c) for tri, c in sleeve], (bed - way * 1e-3 * sunk, face + way * (1e-3 * thick + SLIDE_M - leaves.PLAY_M))


def linked(pitch=0.0, roll=0.0, bow=None):
    """{'levers', 'leaf KIND': tris}: each ankle drive's lever, turned to where its rod then holds
    it, and the rod - its cartridge of leaves bowed `bow` (else as printed), its stem and eye, its head
    (`leaves.laid`) - the ankle at `pitch` and `roll`, deg."""
    from machine.body import skeleton
    out = {'levers': []}
    for kind in leaves.KINDS:
        turn, hub = leaves.ends(kind, pitch, roll)[3], skeleton.rod('left_', kind)[1]
        tris, faces = lever(kind)
        out['levers'] += cl.tilted(tris, -turn, (hub[1], hub[2]))
        out['leaf ' + kind] = [t for part in leaves.laid(kind, pitch, roll, faces, bow) for t in part]
    return out


@functools.lru_cache(maxsize=8)
def _swept_cached(robot, turns):
    """Cached tuple of `(tri, colour)` swept through the ankle's travel."""
    import numpy as np
    from machine.body import drives
    _ = robot
    out, (r0, r1), bow = [], drives.TRAVEL['ankle_roll'], leaves.stops()['push'][0]
    for pitch in np.linspace(*drives.TRAVEL['ankle'], turns):
        for roll in (r0, 0.5 * (r0 + r1), r1):
            out += [t for part in linked(pitch, roll, bow).values() for t in part]
    return tuple(out)


def swept(turns=7):
    """[(tri, colour)]: each ankle drive's lever and its whole rod, its leaves bowed as far as their stop lets them
    (`leaves.stops`), at `turns` pitches through the ankle's travel, each at its roll's ends and middle: what a
    guard by them clears."""
    from machine.body import mechatronics
    return list(_swept_cached(mechatronics.ROBOT, int(turns)))
