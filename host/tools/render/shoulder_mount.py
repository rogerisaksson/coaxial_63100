"""The shoulder's mount, sketched: boardless MN6007 + B pitch drum on the abduction gimbal.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/shoulder_mount.py OUT.png

`shoulder_laid` sizes Stage 2 (the compact boardless MN6007 + B coaxial pitch drive and concentric bus coil);
`shoulder_rolled` sizes Stage 1 (the pectoral drive, pushrod and z-axis crossbar gimbal). Stage 2's hollow carbon arbor
is carried by Stage 1's gimbal bridge so arm pitch (`turn`) spins only the 78 mm housing, coil drum, motor endcap and
upper-arm carbon tube, never twisting the pushrod. Frame: `shoulder_laid`'s.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import clamped as cl  # noqa: E402
from tools.render import covered as cv  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import shoulder_laid as sl  # noqa: E402
from tools.render import sockets  # noqa: E402
from tools.render import tees  # noqa: E402

#: Band pinch relief, gimbal flange thickness, clearance past coil fitting, M4 nut (radius, height), m.
RELIEF_M, SIDE_M, PAST_M, NUT = 0.0012, 0.008, 0.004, (0.007 / 2.0, 0.0032)
HUB_M, ARM = 0.009, 0.45
#: How deep one print runs into the next it is one with, m.
INTO_M = 0.002
#: The crossbar's carbon: past the clevis's root and never nearer the pivot than this, m; the arbor's end past the hub.
BAR_PAST_M, BAR_FROM_M, ARBOR_PAST_M = 0.005, 0.025, 0.006
#: The saddle: its print's rim past the flange's oval, its flare toward the band, its corners' round, m.
RIM_M, FLARE_M, SADDLE_SOFT_M = 0.002, 0.004, 0.0025
#: The housing: the least run of the cone from its rims to its bore, the lap of two of its turned pieces, the rib's
#: start before that cone, its slit's width, m; a round's corner.
CONE_M, LAP_M, RIB_PAST_M, SLIT_M, ROUND_M = 0.003, 0.0005, 0.003, 0.020, 0.0015
#: The endcap's play round the motor, m.
CAP_FIT_M = 0.0005
#: How many points the coil's line has.
COIL_N = 400
STILL = ('arbor', 'crossbar foot', 'studs', 'hub plate', 'block')
TURNING = ('housing', 'arm saddle', 'guard', 'lid')


def _leant(tris):
    """`tris` drawn along the torso's crossbar from `cant`, in `shoulder_laid`'s frame."""
    return [(sl.canted(tri), colour) for tri, colour in tris]


def _arc(inner, outer, x0, x1, low, high, colour, *, k=12):
    """Rounded ring sector around x between radii and bearings (rad, +y toward +z), from x0 to x1."""
    import numpy as np
    from tools.render import foot
    turn = np.linspace(low, high, max(k, int(math.degrees(abs(high - low)) / 5.0) + 2))
    outline = np.r_[np.c_[outer * np.cos(turn), outer * np.sin(turn)],
                    np.c_[inner * np.cos(turn[::-1]), inner * np.sin(turn[::-1])]]
    return foot.slab(cl.filleted(outline, r=ROUND_M), x0, x1, colour)


def _banjo(at, along, stem=(0.0, 0.0, 0.0), out=0.0):
    """Hose fitting lying back along `along` from `at`, with a stem to `out` or `stem`."""
    import numpy as np
    at, along = np.asarray(at, float), np.asarray(along, float)
    back = at - tees.FITTING[0] * along / np.linalg.norm(along)
    off = float(np.hypot(back[1], back[2]))
    reach = np.array([0.0, back[1], back[2]]) * (out - off) / off if out else np.asarray(stem, float)
    return (km.rod(back, at, tees.FITTING[1], tees.PIPE_INK)
            + km.rod(back, back + reach, tees.PIPE[1], tees.PIPE_INK))


def _horn():
    """(from, to), rad: bearings of the pitch stop horns on Stage 1's flange."""
    lay, (lo, hi), rib = sl.laid(), sl.travel(), math.radians(sl.drummed())
    half = 0.5 * sl.RIB_M / lay['meet']
    return rib + math.radians(hi) + half, rib + math.radians(lo) + 2.0 * math.pi - half


@functools.lru_cache(maxsize=None)
def still():
    """{name: tris} of Stage 2's stator on Stage 1's gimbal, plus `'crossbar'` fixed on the torso."""
    import numpy as np
    from tools.render import shoulder_rolled as sr
    lay, sz = sl.laid(), sl.sizes()
    bar, arbor, disc, play = lay['bar'], lay['arbor'], lay['disc'], kl.BOND * 1e-3
    (f0, f1), (p0, p1), ring = lay['foot'], lay['plate'], sl.stack()['gear'][0]
    side = sl.FOOT_X + lay['coil'][1] + sl.MOUTH_M
    collar = [(f1 - 0.002, arbor + play, arbor + play + 1e-3 * sz['collar']),
              (f1 + kl.COLLAR_SHARE * 2.0 * arbor, arbor + play, arbor + play + 1e-3 * sz['collar'])]
    studs = []
    for i in range(sl.STUDS):
        a = (i + 0.5) * 2.0 * math.pi / sl.STUDS
        at = (lay['studs'] * math.cos(a), lay['studs'] * math.sin(a))
        studs += (em.drum(sl.WASHER_M, f1, f1 + 0.001, em.BOLT, at)
                  + em.drum(NUT[0], f1, f1 + 0.001 + NUT[1], em.BOLT, at))
    low, high = _horn()
    far = lay['meet'] + 0.5 * sl.RIB_UP
    start = sl.coil(0.0, 9)[0]
    round_, at = float(np.hypot(*start[1:])) + tees.FITTING[1] + PAST_M, math.atan2(start[2], start[1])
    hub = arbor + HUB_M
    # The hub bored for the arbor that goes on through it, and its edges chamfered: rounded, its round left the flange's sides along their own plane.
    block = (cl.turned([(side, arbor + play, hub), (side + SIDE_M, arbor + play, hub)], None)
             + _arc(hub - INTO_M, round_, side, side + SIDE_M, at - ARM, at + ARM, em.FRAME))
    wide = min(sl.HORN_M / far, 0.5 * (high - low))
    past = 1e-3 * kl.LINE / far                          # the flange a line wider than the rib on it: flush, their rounds' ends stood 0.04 mm apart
    for a, b in ((low, low + wide), (high - wide, high)):
        block += (_arc(hub - INTO_M, far, side, side + SIDE_M, a - past, b + past, em.FRAME)
                  + _arc(far - sl.RIB_UP + sl.AIR_M, far, side - sl.MOUTH_M - sl.HOLD_M, side, a, b, em.FRAME))
    c0_bar = max(sr.laid()['root'] - lay['cant'] + BAR_PAST_M, BAR_FROM_M)
    c1_bar = (sl.pivot()[0] - sl.BLOCK_M) / math.cos(math.radians(sl.pivot()[1])) - lay['cant']
    return {'crossbar': _leant(em.drum(bar, c0_bar, c1_bar, em.CARBON)),
            'arbor': em.drum(arbor, f0 + INTO_M, side + SIDE_M + ARBOR_PAST_M, em.CARBON),
            'crossbar foot': em.drum(disc, f0, f1, em.FRAME) + cl.turned(collar, None),
            'studs': studs, 'hub plate': em.drum(disc, p0, p1, em.CARBON),
            'output ring': em.drum(ring, lay['ring'][0], lay['ring'][1], em.OUTPUT), 'block': block}


def _saddle(lay):
    """Compact PAHT-CF upper-arm saddle under Stage 2's slit band, grown cleanly along +x without overhang."""
    tube, out = lay['tube'], lay['band'][2]
    half = em.flanged(tube, kl.loads('shoulder'), sl.ALONG)[2]
    x_half, z_seat = half[1] + RIM_M, half[0] + RIM_M
    y_hi, y_lo = -(out - INTO_M), -lay['top']
    prof = cl.filleted([(y_hi, -z_seat - FLARE_M), (y_hi, z_seat + FLARE_M), (y_lo, z_seat), (y_lo, -z_seat)], r=SADDLE_SOFT_M)
    return [(tri[:, (2, 0, 1)], col) for tri, col in em.rounded(prof, -x_half, x_half, em.FRAME, axis=2, r=em.SOFT_M)]


def _housing(lay, can, ring):
    """Printed PAHT-CF housing turning with the arm: slit band, skirt, rims' bore, coil drum, rib and arm saddle."""
    import numpy as np
    from tools.render import foot
    band0, band1, out = lay['band']
    plate0, f1, rims = lay['plate'][0], lay['f1'], lay['disc'] + sl.PLAY_M
    bore, m1, skirt = lay['bore'], lay['motor'][1], lay['skirt']
    cone, mouth = f1 + max(bore - rims, CONE_M), f1 + lay['coil'][1]
    grip = max(ring, can - (band1 - m1))                 # the bore's cone off the can: to the ring, or the band's end
    neck = m1 + max(can - grip, 0.0)
    shell = cl.turned([(band0, can, out), (m1, can, out), (neck, grip, out)]
                      + ([(band1, grip, out)] if band1 - neck > 1e-9 else []), 0.0)
    shell += cl.slotted(skirt, out, band1 - LAP_M, plate0 - max(rims - skirt, 0.0) + LAP_M,
                        [(0.0, band1 - LAP_M, band1 + RELIEF_M, SLIT_M)], em.FRAME)
    shell += cl.turned([(band1, grip, out), (band1 + max(skirt - grip, 0.0), skirt, out)], 0.0, gap=SLIT_M / skirt)
    shell += cl.turned([(plate0 - max(rims - skirt, 0.0), skirt, out), (lay['rim'], rims, out),
                        (f1, rims, out), (cone, bore, bore + sl.DRUM_M)], None)
    shell += cl.honeycomb(bore, bore + sl.DRUM_M, cone - LAP_M, mouth)
    low, r0 = bore + sl.DRUM_M, cone - sl.RIB_UP - RIB_PAST_M
    foot_rib = np.array([(r0, -(out - INTO_M)), (cone, -(low + sl.RIB_UP)), (mouth, -(low + sl.RIB_UP)),
                         (mouth, -(bore + LAP_M)), (cone, -(bore + LAP_M)), (r0, -(rims + 0.001))])
    rib_tris = [(tri[:, (1, 2, 0)], col) for tri, col in foot.slab(foot_rib, -0.5 * sl.RIB_M, 0.5 * sl.RIB_M, em.FRAME)]
    return shell + km.turn(rib_tris, sl.drummed() - 180.0)


@functools.lru_cache(maxsize=None)
def turning():
    """{name: tris} of Stage 2's rotor at `turn = 0, roll = 0`: boardless MN6007 + B, slim endcap, housing & arm foot
    - the build's board on the motor's back under its guard where the layout has one (`shoulder_laid.laid`)."""
    lay, st = sl.laid(), sl.stack()
    can, ring, tube = st['motor'][0], st['gear'][0], lay['tube']
    (m0, m1), (h0, _h1), _out = lay['motor'], lay['house'], lay['band'][2]
    drive = em.drum(can, m0, m1, em.SERVO) + em.drum(ring, h0, lay['ring'][1], em.GEAR)
    g0, g1, g_out = lay['guard']
    within = can + CAP_FIT_M
    if 'board' in lay:                                   # the build's board on the motor's back, the guard round it
        drive += em.drum(st['board'][0], lay['board'][0], lay['board'][1], em.BOARD)
        within = g_out - cv.WALL_M
    guard = [(t, cv.BLACK) for t, _c in cl.turned([(g0 + cv.WALL_M, within, g_out),
                                                   (g1, within, g_out)], None)]
    lid = em.drum(g_out, g0, g0 + cv.WALL_M, cv.BLACK)
    e = sockets.bored(tube, em.BORE_R)
    arm = kl.loads('shoulder')
    dress, limb = em.limb_seat(-lay['down'], -1.0, tube, -e, 'torx', False, arm, along=sl.ALONG, flange_m=em.ARM_FLANGE_M, spigot_share=em.ARM_SPIGOT_SHARE)
    seat = em.rounded(em.oval(em.flanged(tube, arm, sl.ALONG)[2]), -lay['top'], -lay['down'], em.PLATE, r=em.SOFT_M) + dress + limb
    line = sl.coil(0.0, COIL_N)
    return {'drive': drive, 'leads': [], 'guard': guard, 'lid': lid, 'housing': _housing(lay, can, ring),
            'arm saddle': _saddle(lay), 'arm seat': seat,
            'coil stem': _banjo(line[-1], line[-1] - line[-2], out=lay['bore'] + 0.001)}


def posed(turn=0.0, roll=0.0, chest=False):
    """{name: tris}: Stage-1 clevis & gimbal (`roll`) carrying Stage-2 pitch drum (`turn`), coil and bus hoses."""
    from tools.render import shoulder_hosed as sh, shoulder_rolled as sr
    st_still, st_turn = still(), turning()
    line = sl.coil(turn, COIL_N)
    coil_tris = tees.hose(line) + _banjo(line[0], line[0] - line[1], (sl.MOUTH_M + tees.HOSE_R + 0.001, 0.0, 0.0))
    raised, bus = sr.posed(roll, chest_parts=chest), sh.parts()
    out = {'crossbar': st_still['crossbar'], 'clevis': raised['still'] + bus['fork'], 'span': raised['span']}
    if 'pectoral' in raised:
        out['pectoral'] = raised['pectoral']
    # Stage 1 parts turn with `roll` only:
    out['yoke'] = raised['yoke']
    for k in ('arbor', 'crossbar foot', 'studs', 'hub plate', 'output ring', 'block'):
        out[k] = sr.rolled(st_still[k], roll)
    out['coil'] = sr.rolled(coil_tris, roll)
    out['bus'] = sr.rolled(bus['still'], roll)
    # Stage 2 parts turn first by `turn` about x, then by `roll` about z:
    for k, tris in st_turn.items():
        out[k] = sr.rolled(km.turn(tris, turn), roll)
    out['bus on the arm'] = sr.rolled(km.turn(bus['yoke'], turn), roll)
    return out


@functools.lru_cache(maxsize=None)
def aired(step=10.0, ease=3.0):
    """Least air between Stage 2's turning housing/cap and Stage 1's gimbal/stator across pitch travel, m."""
    import numpy as np
    from tools.render import shoulder_rolled as sr
    lo, hi = sl.travel()
    h = km.NEAR_M
    a = km.points([t for name in STILL if name != 'hub plate' for t in still()[name]
                    if name not in ('crossbar foot', 'arbor') or t[0][:, 0].min() > sl.laid()['foot'][1] - 1e-9]
                   + sr.parts()['yoke'])
    pts = km.points([t for name in TURNING for t in turning()[name]])
    near = km.tree(a)
    return min(float(km.least(near, pts @ km.rx(float(deg)).T, h))
               for deg in np.arange(lo + ease, hi - ease + 0.1, step))


def checked():
    """{'held', 'air', 'crossing', 'coil', 'bend', 'travel', 'asked'}: what `test_views_built` holds."""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import clips, shoulder_rolled as sr
    lo, hi = sl.travel()
    st_fixed = [still()[b] for b in STILL] + [sr.parts()['yoke']]
    crossing = sum(clips.crossed(turning()[a], b_tris) for a in TURNING for b_tris in st_fixed)
    coil, bend = 0, []
    for turn in np.linspace(lo, hi, 5):
        parts = posed(float(turn), 0.0)
        hose = tees.hose(sl.coil(float(turn), COIL_N))
        coil += sum(clips.crossed(hose, tris) for name, tris in parts.items()
                    if name not in ('coil', 'coil stem', 'bus'))
        bend.append(tees.tightest(hose))
    return {'held': round(min(sl.held().values()), 3), 'air': round(1e3 * aired(), 2), 'crossing': crossing,
            'coil': coil, 'bend': (round(1e3 * min(bend), 1), 1e3 * float(mechatronics.materials()['hoses']['bus'][4])),
            'travel': tuple(round(v, 1) for v in (lo, hi)), 'asked': (sl.BACK, sl.SWUNG)}


def main(argv=None):
    """The shoulder's sheet: known(form: its tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    lo, hi = sl.travel()
    views = [(0.0, 35.0, 18.0), (0.0, -150.0, 14.0), (lo, 35.0, 18.0), (hi, 35.0, 18.0)]
    sheet = Image.new('RGB', (760 * len(views), 800), m.PAPER)
    for i, (turn, yaw, pitch) in enumerate(views):
        tris = [t for part in posed(turn, 0.0, chest=True).values() for t in part]
        sheet.paste(m.draw(tris, yaw=yaw, pitch=pitch, px=760, half=0.18, centre=(0.04, -0.04, -0.04)), (760 * i, 40))
    ImageDraw.Draw(sheet).text((12, 10), 'shoulder pitch (%s): rest ahead | behind | stops %%.0f and %%.0f deg'
                               % ('its board on its motor' if 'board' in sl.laid() else 'boardless')
                               % (lo, hi), fill=m.INK)
    sheet.save(args.out)
    print(args.out, 'travel %.0f .. %.0f deg' % (lo, hi))
    return 0


if __name__ == '__main__':
    sys.exit(main())
