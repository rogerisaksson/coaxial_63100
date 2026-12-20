"""The bus through the shoulder: Stage-1 span to Stage-2 coil and down into the upper-arm tube.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/shoulder_hosed.py OUT.png

Across Stage 1's rear z-axis clevis pin (`shoulder_rolled.span`), the bus hangs free from a fitting on the torso's
crossbar fork (`fork`: its stem into the fork's plate where the plate stands nearest) onto a black elbow on the
gimbal's rear lever. From that elbow (`still`), a clipped hose runs gently inboard along the
rear gimbal cheek into Stage 2's concentric bus coil (`shoulder_laid.coil`). Leaving the coil's drum stem (`yoke`), a
second clipped hose curves outside Stage 2's turning housing into a black pipe on the upper-arm saddle and down the
carbon tube's bore to the elbow (`elbow_mount`). Frame: `shoulder_laid`'s.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import shoulder_laid as sl  # noqa: E402
from tools.render import shoulder_rolled as sr  # noqa: E402
from tools.render import tees  # noqa: E402

AIR_M = 0.001
#: How densely the part a fitting's stem runs into is sampled, and the runs and their neighbours, m.
FOOT_STEP_M, STEP_M = 0.0005, 0.002
#: The hose's end off the coil's mouth past its own radius, the drum stem's hose's off the coil's drum, and off the stem
#: and the clevis's hub along the arm's axis, m.
MOUTH_PAST_M, DRUM_AIR_M, STEM_AIR_M = 0.008, 0.004, 0.006
#: The least air looked for where none is found nearer, m: any part's is less.
FAR_M = 9.0


def _pipe(at, out, up, toward, stub=None):
    """`tees.pipe` off a face whose outward normal is `out`, bent toward `toward`."""
    import numpy as np
    out, up, at = np.asarray(out, float), np.asarray(up, float), np.asarray(at, float)
    turn = np.c_[-out, up, np.cross(-out, up)]
    tris, end = tees.pipe(np.zeros(3), toward, stub)
    return [(tri @ turn.T + at, c) for tri, c in tris], turn @ end + at, turn @ np.array([0.0, toward[0], toward[1]])


def _fitting(at, leaves, onto):
    """Span fitting with mouth at `at` (hose leaving along `leaves`), its stem from its middle to the nearest of the
    part `onto` (tris) stands and on into it by the stem's radius."""
    import numpy as np
    at, leaves = np.asarray(at, float), np.asarray(leaves, float)
    back = at - tees.FITTING[0] * leaves
    mid = 0.5 * (at + back)
    near = km.tree(km._points(list(onto), FOOT_STEP_M))
    foot = near.data[near.query(mid)[1]]
    way = (foot - mid) / max(float(np.linalg.norm(foot - mid)), 1e-12)
    return (km.rod(back, at, tees.FITTING[1], tees.PIPE_INK)
            + km.rod(mid, foot + tees.PIPE[1] * way, tees.PIPE[1], tees.PIPE_INK)), back


def _elbow(at, leaves, way, face_z):
    """Black pipe elbow turning from `way` (incoming hose unit) to `leaves` (span mouth unit), stemmed to `face_z`."""
    import numpy as np
    at, v, w, (rb, r) = np.asarray(at, float), np.asarray(leaves, float), np.asarray(way, float), tees.PIPE
    back = at - tees.FITTING[0] * v
    to_v, to_w = (w @ v) * v - w, v - (v @ w) * w
    centre = back + rb * to_v / np.linalg.norm(to_v)
    to_w = to_w / np.linalg.norm(to_w)
    bend = [centre + rb * (-to_w * math.cos(a) + w * math.sin(a)) for a in np.linspace(0.0, math.acos(w @ v), 9)]
    inlet = bend[0] - tees.PIPE_LEG * w
    mid = bend[4]
    tris = (km.rod(back, at, tees.FITTING[1], tees.PIPE_INK)
            + km.rod(inlet - tees.FITTING[0] * w, inlet, tees.FITTING[1], tees.PIPE_INK)
            + km.rod(inlet, bend[0], r, tees.PIPE_INK)
            + km.rod(mid, np.array([mid[0], mid[1], face_z]), r, tees.PIPE_INK))
    return (tris + [t for p, q in zip(bend[:-1], bend[1:]) for t in km.rod(p, q, r, tees.PIPE_INK)],
            inlet - tees.FITTING[0] * w)


def _ends():
    """{'still', 'turning': (mouth, leaves)} of Stage 1's rear span in `shoulder_laid`'s frame."""
    import numpy as np
    back, sp, piv = np.array(sr.BACK), sr.span(), np.array([sr.X_ABD, 0.0, 0.0])
    return {side: (back @ np.array(sp[key][1]) + piv, back @ np.array(sp[key][2]))
            for side, key in (('still', 'from'), ('turning', 'to'))}


@functools.lru_cache(maxsize=None)
def laid():
    """{'still', 'lever', 'saddle': fitting/pipe tris, 'up', 'down': hose centre lines (k, 3)}: known(form:
    the ways the hoses leave the elbow, the stem and the saddle's pipe, parts of a unit, and the saddle's rim, m)."""
    import numpy as np
    from tools.render import knee_loads as kl
    lay_r, lay_s = sr.laid(), sl.laid()
    ends = _ends()
    still_fit, _b0 = _fitting(*ends['still'], sr.parts()['still'])
    c_line = sl.coil(0.0, 64)
    c_in = c_line[0] + np.array([sl.MOUTH_M + tees.HOSE_R + MOUTH_PAST_M, 0.0, 0.0])
    c_dir = (c_line[0] - c_line[1])
    c_dir = c_dir / float(np.linalg.norm(c_dir))
    way_in = np.array([-0.52, -0.35, 0.78])
    way_in /= float(np.linalg.norm(way_in))
    lever_fit, elbow_in = _elbow(*ends['turning'], way_in, sr.lever_z()[1])
    up = tees.laid(elbow_in, -way_in, c_in, c_dir)
    # Run 2 (`down`, on Stage 2 rotor): from coil stem (`c_line[-1]`) outside housing into rear-bottom saddle pipe!
    tube = lay_s['tube']
    z_sad = em.flanged(tube, kl.loads('shoulder'), sl.ALONG)[2][0] + 0.002
    y_sad = -0.5 * (lay_s['band'][2] + lay_s['top'])
    saddle_pipe, s_end, s_way = _pipe((0.0, y_sad, z_sad), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (0.60, 0.80))
    r_clear = lay_s['bore'] + sl.DRUM_M + tees.HOSE_R + DRUM_AIR_M
    a_stem = math.atan2(float(c_line[-1][2]), float(c_line[-1][1]))
    stem_out = np.array([min(float(c_line[-1][0]) - STEM_AIR_M, sr.X_ABD - sr.HUB_R - STEM_AIR_M),
                         r_clear * math.cos(a_stem), r_clear * math.sin(a_stem)])
    stem_tan = np.array([-0.60, -math.sin(a_stem), math.cos(a_stem)])
    stem_tan /= float(np.linalg.norm(stem_tan))
    down = tees.laid(stem_out, stem_tan, s_end, s_way)
    return {'still': still_fit, 'lever': lever_fit, 'saddle': saddle_pipe, 'up': up, 'down': down}


@functools.lru_cache(maxsize=None)
def parts():
    """{'fork': on the torso's crossbar fork, 'still': on Stage 1's gimbal, 'yoke': on Stage 2's turning housing}."""
    from tools.render import shoulder_mount as sm
    got = laid()
    gimbal = sr.parts()['yoke'] + sm.still()['block'] + got['lever']
    rotor = sm.turning()['housing'] + sm.turning()['arm saddle'] + got['saddle']
    return {'fork': got['still'], 'still': got['lever'] + tees.hose(got['up']) + tees.clipped(got['up'], gimbal),
            'yoke': got['saddle'] + tees.hose(got['down']) + tees.clipped(got['down'], rotor)}


@functools.lru_cache(maxsize=None)
def aired(step=15.0):
    """Least air, m, between Stage 1's hose run, Stage 2's hose run and moving neighbors across travel, and
    between the fork's fitting and the gimbal rolling by it."""
    import numpy as np
    got = parts()
    h, out = 0.006, FAR_M
    fixed_1 = km._points(got['still'] + sr.parts()['yoke'], STEP_M)
    mov_2 = km._points(got['yoke'], STEP_M)
    near = km.tree(fixed_1)
    lo, hi = sl.travel()
    for turn in np.arange(lo, hi + 0.1, step):
        out = min(out, float(km._least(near, mov_2 @ km.rx(float(turn)).T, h)))
    fork_pts = km._points(sr.parts()['still'] + got['fork'], STEP_M)
    fork = km.tree(fork_pts)
    piv = np.array([sr.X_ABD, 0.0, 0.0])
    run_1 = km._points(tees.hose(laid()['up']), STEP_M) - piv
    gimbal = km._points(sr.parts()['yoke'] + sr.parts()['ring'] + got['still'], STEP_M) - piv
    fitted = km.tree(km._points(got['fork'], STEP_M))
    for roll in np.linspace(sr.TRAVEL[0], sr.TRAVEL[1], 7):
        c, s = math.cos(math.radians(float(roll))), math.sin(math.radians(float(roll)))
        rz = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        out = min(out, float(km._least(fork, run_1 @ rz.T + piv, h)), float(km._least(fitted, gimbal @ rz.T + piv, h)))
    return out


def checked():
    """{'bend', 'free', 'air'}: what `test_views_built` holds."""
    from machine.body import mechatronics
    got, own = parts(), 1e3 * float(mechatronics.materials()['hoses']['bus'][4])
    bend = min(tees.tightest(got[side]) for side in ('still', 'yoke'))
    free = max(tees.loosest(got[side]) for side in ('still', 'yoke'))
    return {'bend': (round(1e3 * bend, 1), own), 'free': (round(1e3 * free, 1), round(1e3 * tees.unheld(), 1)),
            'air': round(1e3 * aired(), 2)}


def main(argv=None):
    """The bus's sheet: known(form: its tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    from tools.render import shoulder_mount as sm
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    views = [(0.0, 35.0, 18.0), (0.0, -145.0, 14.0), (sr.TRAVEL[1], 35.0, 18.0), (sr.TRAVEL[0], -145.0, 14.0)]
    sheet = Image.new('RGB', (760 * len(views), 800), (18, 18, 18))
    for i, (roll, yaw, tilt) in enumerate(views):
        tris = [t for part in sm.posed(0.0, roll, chest=True).values() for t in part]
        sheet.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.18, centre=(0.04, -0.04, -0.04)), (760 * i, 40))
    ImageDraw.Draw(sheet).text((12, 10), "the shoulder's bus: rest ahead | behind | T+ %.0f | in %.0f"
                               % sr.TRAVEL[::-1], fill=(235, 235, 235))
    sheet.save(args.out)
    print(args.out, checked())
    return 0


if __name__ == '__main__':
    sys.exit(main())
