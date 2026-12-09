"""The shoulder's abduction checked: its least air through its travel, its crossings, its numbers.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/shoulder_checked.py OUT.png

`shoulder_rolled` lays the pectoral drive, crank, pushrod and clevis; here they are swept through `TRAVEL` against
what stays (`aired`, `crossed`) and told with the drive's members held and the bus span's bend (`checked`), and
`main` draws the four-view sheet.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_mount as km  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import shoulder_laid as sl  # noqa: E402
from tools.render import shoulder_rolled as sr  # noqa: E402


@functools.lru_cache(maxsize=None)
def aired(step=5.0, ease=3.0):
    """Least air, m, between Stage-1 turning sr.parts + Stage 2 and the fixed fork across `sr.TRAVEL`."""
    import numpy as np
    from tools.render import shoulder_mount as sm
    piv, h, near = np.array([sr.X_ABD, 0.0, 0.0]), 0.006, sr.laid()['pin'] + sr.BUSH_M + 0.003
    fixed = km._points([t for t in sr.parts()['still'] if np.hypot(t[0][:, 0] - sr.X_ABD, t[0][:, 1]).min() > near - 0.001]
                       + sm.still()['crossbar'], 0.002)
    keys = km._key(np.floor(fixed / h).astype(np.int64))
    order = np.argsort(keys)
    mov_pts = km._points(sr.parts()['yoke']
                         + [t for k, v in sm.still().items() if k != 'crossbar' for t in v]
                         + [t for v in sm.turning().values() for t in v if t[0][:, 1].min() > -sr.laid()['down']], 0.002)
    moving = mov_pts[np.hypot(mov_pts[:, 0] - sr.X_ABD, mov_pts[:, 1]) > near] - piv
    out = 9.0
    for roll in np.arange(sr.TRAVEL[0] + ease, sr.TRAVEL[1] - ease + 0.1, step):
        c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        out = min(out, float(km._least(keys[order], fixed[order], moving @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]).T + piv, h)))
    return out


@functools.lru_cache(maxsize=None)
def crossed():
    """Triangle crossings across `sr.TRAVEL`: bilateral overlap plus moving crank/rod vs stack/arm."""
    from tools.render import clips, shoulder_mount as sm
    still, total = sr._pectoral_still(), 0
    for roll in (sr.TRAVEL[0], -15.0, 0.0, 45.0, 90.0, sr.TRAVEL[1]):
        cr = sr._crank_parts(roll)
        mov = [t for k, v in cr.items() if k != 'ring' for t in v]
        left = still + [t for v in cr.values() for t in v]
        sh_p = sm.posed(0.0, roll)
        total += (clips.crossed(left, [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in left])
                  + clips.crossed(mov, still) + clips.crossed(cr['rod'], sr.to_torso(sh_p['housing'] + sh_p['arm saddle'])))
    return total


def checked():
    """{'sr.held', 'air', 'travel', 'reaches', 'bend', 'length', 'lever', 'crossing'}: suite checks."""
    from machine.body import mechatronics
    from tools.render import hung
    return {'sr.held': round(min(sr.held().values()), 3), 'air': round(1e3 * aired(), 2), 'travel': sr.TRAVEL,
            'reaches': sr.TRAVEL[1] + sl.pivot()[1],
            'bend': (round(1e3 * sr.span_least(), 1), 1e3 * float(mechatronics.materials()['hoses']['bus'][4])),
            'length': round(1e3 * hung.long(sr.span()), 1), 'lever': round(sr.linkage()['eff'], 3), 'crossing': crossed()}


def main(argv=None):
    """Render 4-view abduction contact sheet and print safety margins."""
    from PIL import Image
    from tools.render import shoulder_mount as sm
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('out')
    args = ap.parse_args(argv)
    views = ((0.0, 28.0, 14.0), (0.0, -155.0, 14.0), (sr.TRAVEL[1], 25.0, 12.0), (sr.TRAVEL[0], 35.0, 12.0))
    sheet = Image.new('RGB', (760 * len(views), 800), (18, 18, 18))
    for i, (roll, yaw, tilt) in enumerate(views):
        tris = [t for part in sm.posed(0.0, roll, chest=True).values() for t in part]
        sheet.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.19, centre=(0.04, -0.05, -0.04)), (760 * i, 40))
    sheet.save(args.out)
    print(args.out, checked(), {k: round(v, 2) for k, v in sr.held().items()})
    return 0


if __name__ == '__main__':
    sys.exit(main())
