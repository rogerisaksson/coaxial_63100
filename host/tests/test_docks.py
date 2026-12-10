#!/usr/bin/env python3
"""The robot's docks foreseen on its page (`machine.way.peek`): the lodge bed's long side and its foot.

The robot's page draws each thing's faces its wayfinder reaches (`peek.told`) before F is said. Woken in the lodge
and standing as the robot wakes, the bed offers its long side to the room and its foot: on the world's boxes
(`physics.SIGHT`
0) and on the robot's own eyes as its page's worker runs them (`machine.process.worker.run`: its eyes, its vision and its
planners each a process apart), its gaze looking round as it wakes."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: The seconds the robot stands as it wakes, its peeks asked anew each round.
WAKE_S = 30.0


def _faces():
    """{name: (a point on the face's line (x, z), its outward normal (x, z), its half length)} of the lodge's bed:
    its long side to the room (+x, the west wall behind its other) and its foot (-z, the gable behind its head)."""
    from machine.world import room
    (x, z), (hx, _hy, hz) = room.BED_AT, room.BED
    return {'long side': ((x + hx, z), (1.0, 0.0), hz), 'foot': ((x, z - hz), (0.0, -1.0), hx)}


def _woke(sight):
    """[(x, z)] the bed's docks the robot's page draws WAKE_S s after it woke in the lodge: on the world's
    boxes, or on its eyes (`sight`) with its vision apart as its worker runs it; the
    robot's planner and its peeks apart either way."""
    from machine.world import physics
    from machine.process import worker
    from machine.way import peek, planner
    from machine.eyes import vision
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, float(sight), float(sight)
    s = worker.session()
    g = s['g']
    g['planner'], s['peeker'] = planner.Planner(), planner.Planner()
    if sight:
        g['vision'] = vision.Apart()
    parts = [g['planner'], s['peeker']] + ([g['vision']] if sight else [])
    try:
        for part in parts:
            part.start()
        while g['t'] < WAKE_S and s['fallen_at'] is None:
            worker.stepped(s)
            peek.peeked(s)
        return [(float(p[0]), float(p[2])) for d in peek.told(s) if d['kind'] == 'lie_bed' for p in d['at']]
    finally:
        for part in parts + [g.get('keep')]:
            if part is not None and hasattr(part, 'close'):
                part.close()
        physics.ROOM, physics.CAMERA, physics.SIGHT = 0.0, 0.0, 0.0


def _on(docks):
    """{face: the docks lying on it}: within a cell (`voxels.CELL_M`) of its line, along it within its length."""
    from machine.eyes.voxels import CELL_M
    out = {}
    for name, ((px, pz), (nx, nz), half) in _faces().items():
        out[name] = [(x, z) for x, z in docks
                     if abs((x - px) * nx + (z - pz) * nz) <= CELL_M and abs((x - px) * nz - (z - pz) * nx) <= half]
    return out


def _check(report, sight, label):
    docks = _woke(sight)
    on = _on(docks)
    report.check("the bed offers its long side to the room and its foot %s, %.0f s awake" % (label, WAKE_S),
                 all(on.values()), 'long side %s, foot %s; all its docks %s' % (
                     on['long side'], on['foot'], [(round(x, 2), round(z, 2)) for x, z in docks]))


def test_the_bed_offers_its_long_side_and_its_foot_on_the_worlds_boxes(report, _c=None):
    """The robot's registry told the world's boxes (`physics.SIGHT` 0): the bed's long side and its foot both
    offered."""
    _check(report, False, "on the world's boxes")


def test_the_bed_offers_its_long_side_and_its_foot_on_the_robots_eyes(report, _c=None):
    """The robot's registry told by its own eyes as its page's worker runs them: the bed's
    long side and its foot both offered, as on the world's boxes."""
    _check(report, True, 'on the robot\'s eyes')


def test_the_robots_floor_mosaic_holds_gain_and_descent(report, _c=None):
    """The robot's floor mosaic (`machine.eyes.ground.Mosaic`): a shifted and turned speckled look recovers its
    pose; an inverted-grey look with negative photometric gain returns zero fix and zero information rather than
    diverging; an edge-shifted uncorrelated look never steps into worse fit or off half its overlap."""
    import math
    import numpy as np
    from machine.eyes import ground
    rng = np.random.default_rng(63100)
    mosaic = ground.Mosaic(0.01)
    gx, gz = np.meshgrid(np.linspace(-0.8, 0.8, 120), np.linspace(0.6, 2.2, 120))
    pts = np.column_stack([gx.ravel(), np.zeros(gx.size), gz.ravel()])
    base = 0.5 + 0.25 * np.sin(9.0 * pts[:, 0]) * np.cos(7.0 * pts[:, 2]) + 0.15 * np.cos(13.0 * pts[:, 0] + 5.0 * pts[:, 2])
    for _ in range(ground.HITS):
        mosaic.add(pts, base)
    eye = np.array([0.0, 1.5, 0.0])
    want = np.array([0.03, -0.025, 0.0, 0.02])
    moved = ground.laid(pts, eye, -want)
    fix, info, fit = mosaic.fixed(moved, 1.1 * base + 0.05, eye)
    err = np.abs(fix - want)
    report.check('a shifted and turned speckled look recovers its pose on the mosaic',
                 err[0] < 0.005 and err[1] < 0.005 and err[3] < 0.005 and fit > 0.9,
                 'fix %s want %s fit %.3f' % (np.round(fix, 4).tolist(), want.tolist(), fit))
    inv_fix, inv_info, inv_fit = mosaic.fixed(pts, 1.0 - base, eye)
    report.check('an inverted-grey look (negative gain) returns zero fix and zero information',
                 np.all(inv_fix == 0.0) and np.all(inv_info == 0.0) and math.isnan(inv_fit),
                 'fix %s fit %s' % (inv_fix.tolist(), inv_fit))
    edge = np.column_stack([np.linspace(0.45, 0.95, 400), np.zeros(400), np.linspace(1.7, 2.3, 400)])
    noise = rng.uniform(0.1, 0.9, len(edge))
    efix, _einfo, efit = mosaic.fixed(edge, noise, eye)
    kept = mosaic._kept()[-1]
    e_ok0 = mosaic._fit(kept[0], kept[1], edge[:, [0, 2]] - eye[[0, 2]], noise, eye, np.zeros(3))
    e_ok1 = mosaic._fit(kept[0], kept[1], edge[:, [0, 2]] - eye[[0, 2]], noise, eye, efix[[0, 1, 3]])
    report.check('an edge uncorrelated look never steps into worse fit or below half overlap',
                 (math.isnan(efit) and np.all(efix == 0.0))
                 or (e_ok0 is not None and e_ok1 is not None and e_ok1[4] >= max(4, e_ok0[4] // 2) and e_ok1[5] > 0.0 and e_ok1[7] >= e_ok0[7] - 1e-12),
                 'fix %s fit %s' % (np.round(efix, 4).tolist(), efit))


def test_peek_slot_migration_and_steer_spin_hysteresis(report, _c=None):
    """Foreseen docks migrate across stereo slot renumbering without dropping rings (`peek.peeked`), and
    `steer.steer` holds spin-in-place past `GAIN = 1` until aligned within `modal.LIST_RAD` while deadbanding
    small straight-leg sway to zero turn rate."""
    from machine.law import latent, modal, se2
    from machine.process import worker
    from machine.senses import edge
    from machine.way import peek, planner, steer
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    spin_tw = []
    g['asked'], g['has_heading'], g['_steer_spin'], g['_steer_arc'] = None, 0.0, True, False
    g['st'][latent.NOW][latent.GAIN] = 1.0
    py0 = float(edge.yaw(g['sense']))
    g['heading'] = py0
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.30, 1.0, 1.0, 0.30, pyaw=py0)
    g['asked'] = None
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.10, 1.0, 1.0, 0.10, pyaw=py0)
    g['asked'] = None
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.03, 1.0, 1.0, 0.03, pyaw=py0)
    report.check('steer holds spin past GAIN=1 until within LIST_RAD and deadbands small straight-leg sway to wz=0',
                 len(spin_tw) == 3 and spin_tw[0] == (0.0, 0.0, se2.YAW_RATE)
                 and spin_tw[1][0] == 1.0 and spin_tw[2] == (1.0, 0.0, 0.0) and modal.LIST_RAD < 0.30,
                 spin_tw)
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    g_sp: dict = dict(g, eyes=1, t=1.0, _afforded={},
                      things=[('chair', (0.85, 0.45, -0.80), (0.24, 0.02, 0.24), ident, 127, 1.0, 0.0)])
    sp: dict = {'epoch': 0, 'peeker': planner.Here(), 'g': g_sp}
    for _ in range(11):
        peek.peeked(sp)
    docks_127 = peek.told(sp)
    sp['g'] = dict(g_sp, t=2.0, _afforded={},
                   things=[('chair', (0.86, 0.45, -0.79), (0.24, 0.02, 0.24), ident, 185, 1.0, 0.0)])
    sp['peek']['todo'] = []
    sp['peek']['poll'] = 10
    peek.peeked(sp)
    docks_185 = peek.told(sp)
    report.check('peek migrates foreseen docks across stereo slot renumbering without dropping rings',
                 len(docks_127) == 1 and docks_127[0]['slot'] == 127
                 and len(docks_185) == 1 and docks_185[0]['slot'] == 185,
                 (docks_127, docks_185))


ROSTER = (test_the_bed_offers_its_long_side_and_its_foot_on_the_worlds_boxes,
          test_the_bed_offers_its_long_side_and_its_foot_on_the_robots_eyes,
          test_the_robots_floor_mosaic_holds_gain_and_descent,
          test_peek_slot_migration_and_steer_spin_hysteresis)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
