"""The way's shaped costs in C as in numpy, a slope's camber, a ditch seen (test_registry's)."""
import math

import numpy as np


def test_c11_shaped_ditch_and_slope_parity(report, _c):
    """C11 `wy_shaped` matches `shaped_twin` bit-for-bit, cross-slope camber outweighs longitudinal grade, and
    stereo ditches block `route.costs` and `cocoon.blocked`."""
    from machine.eyes import sight
    from machine.process import worker
    from machine.way import cocoon, obstacles, route, words
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    up_r = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    tilt_r = ((1.0, 0.0, 0.0), (0.0, math.cos(-0.1745), -math.sin(-0.1745)), (0.0, math.sin(-0.1745), math.cos(-0.1745)))
    at_g, shp = route.grid()
    mix = [('wall', (-1.0, 1.0, 0.5), (0.12, 1.0, 1.2), up_r, 1, 1.0, 0.0),
           ('wall', (1.0, 1.0, 0.5), (0.12, 1.0, 1.2), up_r, 2, 1.0, 0.0),
           ('chair', (0.0, 0.5, 1.2), (0.20, 0.4, 0.20), up_r, 3, 1.0, 0.0, (0.5, -0.3)),
           ('step', (0.2, 0.05, 0.2), (0.18, 0.05, 0.10), up_r, 4, 1.0, 0.0),
           ('slope', (0.0, 0.1, 2.0), (0.6, 0.05, 0.6), tilt_r, 5, 1.0, 0.0)]
    base = obstacles.costed(at_g, mix, 0.0, np.ones(len(at_g))).reshape(shp)
    dm = np.zeros(shp, dtype=bool)
    dm[5, 5] = True
    crd = ((0.1, 0.4, 0.85),)
    c_sh = obstacles.shaped(base, at_g, mix, 0.0, crd, dm)
    py_sh = obstacles.shaped_twin(base, at_g, mix, 0.0, crd, dm)
    report.check('C11 wy_shaped matches numpy shaped_twin bit-for-bit across thalweg, movers, steps, slopes, crowd, and ditches',
                 np.array_equal(c_sh.view(np.uint64), py_sh.view(np.uint64)) and bool(np.isinf(c_sh[5, 5])),
                 'max_ulp=%d' % int(np.max(np.abs(c_sh.view(np.int64) - py_sh.view(np.int64)))))
    c_slp = route.costs([('slope', (0.0, 0.1, 0.0), (1.2, 0.05, 1.2), tilt_r, 9, 1.0, 0.0)], 0.0)
    cells_s, pad_s = np.isinf(c_slp), route.padded(np.isinf(c_slp))
    lc_up, _ = route.line_cost(c_slp, cells_s, pad_s, (0.0, -0.5), (0.0, 0.5), True, True)
    lc_cam, _ = route.line_cost(c_slp, cells_s, pad_s, (-0.5, 0.0), (0.5, 0.0), True, True)
    s = worker.session()
    g = s['g']
    for _ in range(15):
        worker.stepped(s)
    kp = sight.Keep()
    kp.map.looks = 3
    qx, qz = float(g['inekf']['p'][0]), float(g['inekf']['p'][2])
    ci_h, cj_h = route.cell(qx, qz + 0.8)
    kp.low_n[ci_h, cj_h], kp.low_y[ci_h, cj_h] = 10, -1.2
    g_ditch: dict = dict(g, eyes=1, vision=None, keep=kp, things=[], asked=(1.0, 0.0, 0.0), heading=0.0,
                         est=dict(g['est'], vel=np.array([0.0, 0.0, 1.1])))
    dg = words.ditch_grid(g_ditch)
    c_dt = route.costs([], 0.0, ditch=dg)
    report.check('cross-slope camber outweighs longitudinal grade and stereo ditches block route.costs and cocoon',
                 lc_cam > lc_up + 0.02 and dg is not None and bool(np.isinf(c_dt[ci_h, cj_h])) and cocoon.blocked(g_ditch),
                 (round(lc_up, 4), round(lc_cam, 4), dg is not None))
