"""The trunk's linkage: a printed clamp on each drive, a rod to the pelvis on two cardan crosses.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/trunk_rods.py

Each drive's crank is a lever as the calf's (`ankle_levered.lever`): a slit band printed round the drive's output
ring, gripping its torque with the pinch screws hid (`sized.band`), and an arm out to an eye at the crank's radius,
printed as one from the band's inner face; through the eye a solid carbon pin, bonded, out to the rod's upper
cross. The rod runs down to its lower cross on a carbon pin bonded into the end of the pelvis's yoke's bar
(`trunk_laid`). Through the trunk's travel the rod stands up to 36 deg out of the pelvis's pin's square and 25 out
of its crank's (`trunk_laid.able`'s 'lean'), more than a spherical eye leans, so each end rides a cardan cross - a
steel collar on a polymer bushing round its pin, two stubs out of it square to the pin and to the rod, a printed
fork's two cheeks on the stubs over polymer bushings, all of them off the shelf (`knee_loads.PLAIN`), the fork narrowing to its base as wide as the leaves. Two
crosses alone would bind: as the trunk rolls and bows, their stubs turn up to 34 deg apart about the rod (`ends`),
so the lower fork's stem turns in the cartridge's lower block, a swivel on a polymer thrust washer. From that block
to the upper fork's base the calf's leaves, narrowed, side by side fore and aft (`leaves.sizes`); the cartridge
turns with the upper cross, as its crank does. No ball bearing: a full-ceramic one of 12 mm bore - a 6201, 32 mm
round - holds 1.5 to 2.2 kN standing where a pivot here is asked 1.7 kN, and the rod's ends are 26 to 32 mm round.
`ends` gives a rod's ends at a pose, `lever` draws a drive's lever, `rods` both rods, `held` what each part may
bear over what it bears.
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import mechatronics  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import foot  # noqa: E402
from tools.render import hip_frame as hf  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import leaves  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import trunk_laid as tl  # noqa: E402

#: The rods' pins, solid pultruded carbon (`structural.ROD`), their radii - the pelvis's, then the crank's, as thick
#: as the lever's eye's 22 mm of print bears it bonded -; how far in from the lower cross's middle the pelvis's pin's
#: seat's face stands - leant 36 deg in toward the middle and bowed back, the lower fork, washer and block pass over
#: the bar's end, the leaves' width's edge a line beside the rod: 21 mm in they came within 1 mm - and how deep the
#: pin is bonded into the bar's end; m.
PIN_R, LEAN_M, SEAT_LEAST = (0.008, 0.011), 0.026, 0.030
#: What a rod's crosses, forks and swivel turn in, off the shelf (`materials.toml`: `plain`): on each end's pin, on a stub, on the stem and under it.
ON_PINS, ON_STUB, ON_STEM, UNDER = (kl.PLAIN['pelvis_pin'], kl.PLAIN['crank_pin']), kl.PLAIN['stub'], kl.PLAIN['swivel'], kl.PLAIN['thrust']
#: A cross: its collar's radius round each end's pin - its bushing and 4 and 3.5 mm of steel -, its half length
#: along the pin, the bushing's, its stubs' radius; m.
COLLAR_R, COLLAR_X, STUB_R = (0.013, 0.016), 0.5 * 1e-3 * ON_PINS[0][3], 0.5 * 1e-3 * ON_STUB[1]
#: A fork: its cheeks' thickness, as deep as their bushings go in, and how far off the collar they stand, those ones' flanges between with a tenth's play; their round about the stubs and the bushings' in
#: them, its base's thickness and how far up the rod from its cross's middle the base stands - at the pelvis, at the
#: crank: leant 36 and 25 deg the collars' corners reach 15.0 and 17.7 mm up toward it -; m.
CHEEK_LEAST, PLAY_M, FORK_LEAST, BUSH_R = 1e-3 * (ON_STUB[3] - ON_STUB[5]), 1e-3 * ON_STUB[5] + 0.0001, 0.013, 0.5 * 1e-3 * ON_STUB[2]
BASE_M, BASE_UP = 0.008, (0.018, 0.020)
#: The swivel: its stem's radius and its thread's pitch - a steel M8 -, its thrust washer's radius and
#: thickness, the pocket for the stem's nut in the lower block; m.
STEM_R, STEM_P, WASHER_R, WASHER_M, NUT_M = 0.5 * 1e-3 * ON_STEM[1], 0.00125, 0.5 * 1e-3 * UNDER[2], 1e-3 * UNDER[3], 0.006
#: A lever: the eye's outer face out from the joint's
#: middle, m - leant 25 deg the upper fork's cheeks come to 75.7 mm -, how far in from the gable the band's outer
#: face stands, still on the output ring - leant 35 deg and bowed back near dead centre the leaves' inner edge sweeps
#: the gable's plane 0.7 mm off, 35 to 38 mm round -, how far off the gearbox's still housing what grips begins, and how far off its round what of
#: the band stands beside it, m.
EYE_X, BAND_IN, HOUSE_AIR, STILL_AIR = 0.073, 0.0009, 0.0014, 0.0015
#: The eye's wall as a build prints it (`[trunk] eye_m`) - thinner where what rides the chest stands before the
#: crank's swing -, else the stock's: of 11 mm it went 0.5 mm into a plate of the back with the waist turned as far as it goes; `held` tells what it bears across the bore.
EYE_M = float(mechatronics.robot().get('trunk', {}).get('eye_m', 0.0080))
#: The cartridge's width - the calf's leaves narrowed: there a 15 mm cartridge passes the drive's output ring's
#: face 1.5 mm off -, m, and a leaf's bow as a share of its length.
WIDE_M, BOW = 0.0135, 0.095
#: What a polymer plain bushing's surface bears at rest at room temperature, MPa, the bushings' and the thrust washer's ink.
BUSHING_MPA, POLYMER = float(kl.PLAIN['polymer']), (226, 222, 206)
#: A pin's end past its cross's collar, a stub's past its fork's cheek and its root
#: in the collar, a bushing's end past its cheek's, the cartridge's blocks' half past the outermost leaf, m.
PIN_PAST_M, STUB_PAST_M, STUB_IN_M, SKIN_M, BLOCK_PAST_M = 0.003, 0.0015, 0.002, 0.0003, 0.003
#: The least of a lever's ring's wall, m, for what its one screw bends it by beside its ears.
LEVER_WALL_M = 0.0126
#: What a fork's cheeks and round grow by at a time till they carry the pull (`_grown`), m.
CHEEK_STEP = 0.0005


def ends(roll=0.0, pitch=0.0):
    """[(the pelvis's pin, its crank's, the rod's way up, the lower cross's stubs' way, the upper's, how far the
    swivel turns from rest, deg)] the left rod's then the right's, the joint's frame, the trunk at `roll` and
    `pitch`, deg: a cross's stubs square to its pin and to the rod; None where a rod cannot reach."""
    import numpy as np
    got = tl.cranked(roll, pitch)
    if got is None:
        return None
    x = np.array((1.0, 0.0, 0.0))
    own, out = tl.turn(roll, pitch)[1] @ x, []
    for _bearing, pin, ball in got:
        up = (pin - ball) / np.linalg.norm(pin - ball)
        low, high = (np.cross(a, up) / np.linalg.norm(np.cross(a, up)) for a in (x, own))
        out.append((ball, pin, up, low, high,
                    math.degrees(math.atan2(float(np.cross(low, high) @ up), float(low @ high)))))
    return out


@functools.lru_cache(maxsize=None)
def laid() -> dict[str, Any]:
    """{'at': the hub's (y, z), 'x0': where what of the band grips begins, 'x1': its outer face, BAND_IN in from
    the gable, 'grip': how long its bore grips the ring, 'gable', 'g0': the gearbox's inner end, 'ring': the output
    ring's radius, 'wall': the band's, 'pin': the crank's pin's (y, z) at rest, 'rim': the band's outside} of the left
    drive's lever, the chest's frame, m: the band on the ring the gearbox's still housing leaves (`knee_clamped`)."""
    import numpy as np
    from tools.render import knee_clamped as kc
    from tools.render import sized as ks
    g0, g1, ring = kc.laid()['pitch'][0]['gear']
    x0, x1 = g0 + em.OUTPUT_SHARE * (g1 - g0) + HOUSE_AIR, g1 - BAND_IN
    wall, at = max(1e-3 * ks.band(ks.torque('ankle'), 1e3 * ring, 1e3 * (x1 - x0)), LEVER_WALL_M), np.array(tl.HUB[1:])
    return {'at': at, 'x0': x0, 'x1': x1, 'grip': x1 - x0, 'gable': g1, 'g0': g0, 'ring': ring,
            'wall': wall, 'rim': ring + wall, 'pin': at + tl.CRANK[0] * tl.spoke(math.radians(tl.CRANK[1]))[1:]}


def inside() -> float:
    """How far out from the chest's middle a lever's inner face stands, the bed it is printed on, m."""
    return float(laid()['x0']) - EYE_IN


def _put(tris, at, ways):
    """`tris` drawn in a frame of three ways - rows, each a unit -, laid at `at`."""
    import numpy as np
    turn = np.array(ways)
    return [(tri @ turn + at, colour) for tri, colour in tris]


def _cross(at, axis, stubs, end):
    """A cross on its pin, the pelvis's or with `end` 1 the crank's: the collar round `axis` about `at` and the bushing in it, its two stubs out along `stubs` through the
    cheeks."""
    import numpy as np
    a, c, r, lined = np.asarray(axis, float), np.asarray(stubs, float), COLLAR_R[end], 0.5 * 1e-3 * ON_PINS[end][2]
    reach = r + PLAY_M + CHEEK_M + STUB_PAST_M
    tris = m.band_x(lined, r, -COLLAR_X, COLLAR_X, hf.STEEL) + m.band_x(PIN_R[end], lined, -COLLAR_X, COLLAR_X, POLYMER)
    for way in (1.0, -1.0):
        tris += km.rod((0.0, 0.0, way * (r - STUB_IN_M)), (0.0, 0.0, way * reach), STUB_R, hf.STEEL)
    return _put(tris, at, (a, np.cross(c, a), c))


def _fork(at, along, stubs, base, r):
    """A fork on a cross at `at`, its collar `r` round: its two cheeks on the stubs (`stubs` their way) over their
    bushings, those ones' flanges against the collar, narrowing to its base `base` m `along` the rod, as wide as the leaves."""
    import numpy as np
    h, c = np.asarray(along, float), np.asarray(stubs, float)
    inner, wide = r + PLAY_M, 0.5 * WIDE_M
    cheek = leaves.hull(leaves.ring((0.0, 0.0), FORK_R) + [(-wide, base), (wide, base)])
    tris = hf.slab(hf.box((-wide, wide), (base, base + BASE_M)), -inner - CHEEK_M, inner + CHEEK_M, em.FRAME, 2)
    for way in (1.0, -1.0):
        c0, c1 = sorted((way * inner, way * (inner + CHEEK_M)))
        tris += hf.slab(cheek, c0, c1, em.FRAME, 2, False)
        tris += km.rod((0.0, 0.0, way * inner), (0.0, 0.0, way * (inner + CHEEK_M + SKIN_M)), BUSH_R, POLYMER)
        tris += km.rod((0.0, 0.0, way * (inner - 1e-3 * ON_STUB[5])), (0.0, 0.0, way * inner), 0.5 * 1e-3 * ON_STUB[4], POLYMER)
    return _put(tris, at, (np.cross(h, c), h, c))


def _cartridge(ball, up, side, low, top, block):
    """The cartridge from `low` to `top` m up the rod from the pelvis's pin: its lower block, `block` m long, and
    over it the calf's leaves side by side along `side`, bowed either way about the rod's line."""
    import numpy as np
    s = leaves.sizes()
    pitch = s['t'] + leaves.AIR_M
    half = 0.5 * s['n'] * pitch + BLOCK_PAST_M

    def slab(outline):
        return foot.slab(np.array(outline), -0.5 * WIDE_M, 0.5 * WIDE_M, em.FRAME)
    tris = slab([(low, -half), (low, half), (low + block, half), (low + block, -half)])
    low, us = low + block, np.linspace(0.0, 1.0, 17)
    for k in range(s['n']):
        mid = (k - 0.5 * (s['n'] - 1)) * pitch
        edge = [(low + u * (top - low), mid + math.copysign(BOW * (top - low), mid) * leaves.bump(u)) for u in us]
        tris += slab([(h, o + 0.5 * s['t']) for h, o in edge] + [(h, o - 0.5 * s['t']) for h, o in edge][::-1])
    return _put(tris, ball, (np.cross(up, side), up, side))


def rods(roll=0.0, pitch=0.0):
    """{(the rod, its part): [(tri, colour)]} of the two rods at `roll` and `pitch`, deg, the joint's frame: each
    rod's two crosses and two forks, its swivel's washer and stem, its leaves over the lower block."""
    import numpy as np
    got = ends(roll, pitch)
    if got is None:
        raise ValueError('a rod does not reach at roll %.1f, pitch %.1f deg' % (roll, pitch))
    x = np.array((1.0, 0.0, 0.0))
    own, block, out = tl.turn(roll, pitch)[1] @ x, leaves.BLOCK_M + NUT_M, {}
    for side, (ball, pin, up, low, high, _turn) in zip(('left', 'right'), got):
        rod, long = side + ' rod', float(np.linalg.norm(pin - ball))
        over = ball + (BASE_UP[0] + BASE_M) * up                     # the lower fork's base's top face
        out[(rod, 'lower cross')] = _cross(ball, x, low, 0)
        out[(rod, 'upper cross')] = _cross(pin, own, high, 1)
        out[(rod, 'lower fork')] = _fork(ball, up, low, BASE_UP[0], COLLAR_R[0])
        out[(rod, 'upper fork')] = _fork(pin, -up, high, BASE_UP[1], COLLAR_R[1])
        out[(rod, 'swivel')] = (km.rod(over, over + WASHER_M * up, WASHER_R, POLYMER)
                                + km.rod(over + WASHER_M * up, over + (WASHER_M + 1e-3 * ON_STEM[3]) * up, 0.5 * 1e-3 * ON_STEM[2], POLYMER)
                                + km.rod(over, over + (WASHER_M + block) * up, STEM_R, hf.STEEL))
        out[(rod, 'leaves')] = _cartridge(ball, up, high, BASE_UP[0] + BASE_M + WASHER_M,
                                          long - BASE_UP[1] - BASE_M, block)
    return out


@functools.lru_cache(maxsize=None)
def worst():
    """The most a rod is asked, N: a drive's own torque at the margin (`structural.MARGIN`) on its crank's least
    lever over the travel (`trunk_laid.able`'s 'pull')."""
    from machine.body import structural
    return structural.MARGIN * max(v['pull'] for v in tl.reached().values() if v)


def _arm(load):
    """The most stress in a lever's arm where it leaves the band, Pa, the rod's pull `load` N on the pin at any way
    across it: bent in the arm's plane and out of it - the pull reaches out along the pin past the arm's middle -,
    pulled along it and twisted (a solid rectangle's twist, as `sized.neck`'s), von Mises; as deep as the band and as wide there as the lines that touch it and the eye's boss."""
    import numpy as np
    lay = laid()
    lean = math.asin((lay['rim'] - PIN_R[1] - EYE_M) / tl.CRANK[0])
    w, t = 2.0 * lay['rim'] * (1.0 - math.sin(lean)) / math.cos(lean), lay['x1'] - inside()    # known(a line that touches two rounds, how far off the way between them at the one's rim)
    reach, out = tl.HUB[0] - 0.5 * (lay['x1'] + inside()), tl.CRANK[0] - lay['rim']
    lo, hi = sorted((w, t))
    worst_pa = 0.0
    for way in np.linspace(0.0, 0.5 * math.pi, 19):
        across, along = load * math.sin(way), load * math.cos(way)
        bent = 6.0 * across * out / (t * w * w) + 6.0 * along * reach / (w * t * t) + along / (w * t)
        # known(Roark's twisted rectangle, T (3 a + 1.8 b) / (a^2 b^2))
        twist = across * reach * (3.0 * hi + 1.8 * lo) / (hi * hi * lo * lo)
        worst_pa = max(worst_pa, math.hypot(bent, math.sqrt(3.0) * twist))
    return worst_pa


def _seated(load, out, r, deep):
    """A bonded pin's most pressure on its bore, Pa: its pull `load` N acts `out` m from the mouth of a bore `r` m round and `deep` m long. The pin leans about the bore's middle, half that one's depth further off: told about the
    mouth the eye bore x1.29, the elements x0.65."""
    return 6.0 * load * (out + 0.5 * deep) / (2.0 * r * deep * deep) + load / (2.0 * r * deep)


def _grown():
    """(SEAT_M, CHEEK_M, FORK_R, EYE_IN) as a build's own pull asks: the least - the stock's -, each grown
    by its step until it carries the most a rod is asked (`worst`) - the pelvis's pin's seat a millimetre at a
    time, the forks' cheeks half a one where they bear on their bushings, the forks' round half a one where the
    cheeks are pulled across beside them, a lever's eye's bore a millimetre
    in past where its band grips, toward the chest's middle."""
    from machine.body import structural
    load, solid = worst(), 1e6 * structural.PAHT_CF[2]
    seat, cheek, fork, eye = SEAT_LEAST, CHEEK_LEAST, FORK_LEAST, 0.0
    while _seated(load, LEAN_M, PIN_R[0], seat) > solid:
        seat = round(seat + 0.001, 6)
    while load > solid * 2.0 * 2.0 * BUSH_R * cheek:
        cheek = round(cheek + CHEEK_STEP, 6)
    while load > solid * 2.0 * 2.0 * (fork - BUSH_R) * cheek:
        fork = round(fork + CHEEK_STEP, 6)
    deep = EYE_X - laid()['x0']
    while _seated(load, tl.HUB[0] - EYE_X, PIN_R[1], deep + eye) > solid:
        eye = round(eye + 0.001, 6)
    return seat, cheek, fork, eye


def held():
    """{check: what a part may bear over what it bears}, the most a rod is asked on each (`worst`): a lever's band
    gripping the drive's torque (`sized.hooped`), its arm (`_arm`), its eye round the bonded pin - the pin's moment
    and pull on the bore -, the crank's and the pelvis's carbon pins bent where they leave what holds them, the
    pelvis's pin's seat in the bar; a cross's stubs bent and sheared on their cheeks (von Mises); the collars' and the
    cheeks' polymer bushings; the cheeks borne on their bushings and pulled across beside them; the swivel's stem
    pulled through its thread's stress area (ISO 898: d - 0.9382 P across); the printed block under its washer."""
    from machine.body import structural
    from tools.render import sized as ks
    load, steel, solid, rod = worst(), 1e6 * structural.STEEL[2], 1e6 * structural.PAHT_CF[2], 1e6 * structural.ROD[2]
    lay, bushing = laid(), 1e6 * BUSHING_MPA
    arm, d = PLAY_M + 0.5 * CHEEK_M, 2.0 * STUB_R
    bent, sheared = 32.0 * 0.5 * load * arm / (math.pi * d ** 3), 4.0 / 3.0 * 0.5 * load / (math.pi * STUB_R ** 2)
    crank, eye_l, pelvis = load * (tl.HUB[0] - EYE_X), EYE_X - inside(), load * LEAN_M
    return {'band': ks.hooped(ks.torque('ankle'), 1e3 * lay['ring'], 1e3 * lay['grip'], 1e3 * lay['wall']),
            'lever arm': solid / _arm(load),
            'lever eye': solid / _seated(load, tl.HUB[0] - EYE_X, PIN_R[1], eye_l),
            'eye wall': solid * 2.0 * EYE_M * eye_l / load,
            'crank pin': rod / (32.0 * crank / (math.pi * (2.0 * PIN_R[1]) ** 3)),
            'pelvis pin': rod / (32.0 * pelvis / (math.pi * (2.0 * PIN_R[0]) ** 3)),
            'pelvis seat': solid / _seated(load, LEAN_M, PIN_R[0], SEAT_M),
            'stubs': steel / math.hypot(bent, math.sqrt(3.0) * sheared),
            'collar bushings': bushing * 2.0 * PIN_R[0] * 2.0 * COLLAR_X / load,
            'cheek bushings': bushing * 2.0 * 2.0 * STUB_R * 1e-3 * ON_STUB[3] / load,
            'cheeks': solid * 2.0 * 2.0 * BUSH_R * CHEEK_M / load,
            'cheeks across': solid * 2.0 * 2.0 * (FORK_R - BUSH_R) * CHEEK_M / load,
            # known(ISO 898's stress area of a thread, d - 0.9382 P across)
            'stem': steel * 0.25 * math.pi * (2.0 * STEM_R - 0.9382 * STEM_P) ** 2 / load,
            'washer': solid * math.pi * (WASHER_R ** 2 - STEM_R ** 2) / load}


#: The seat, the cheeks, the arm's root and the eye's boss as this build's rods' pull asks: the stock's where they
#: carry it.
SEAT_M, CHEEK_M, FORK_R, EYE_IN = _grown()


def main():
    import numpy as np
    (r0, r1), (p0, p1) = tl.travel()
    got = [ends(float(a), float(b)) for a in np.linspace(r0, r1, 5) for b in np.linspace(p0, p1, 9)]
    turns = [t for pose in got if pose is not None for *_e, t in pose]
    print('a rod asked %.0f N at the most; its swivel turns %.0f to %.0f deg' % (worst(), min(turns), max(turns)))
    for name, ratio in held().items():
        print('%-16s x%.2f' % (name, ratio))
    return 0


if __name__ == '__main__':
    sys.exit(main())
