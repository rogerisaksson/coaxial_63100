"""The robot's footprint as static arrays: its reach each way by height, standing, walking, turning.

    python tools/cores/footprint.py --write     # machine/body/footprint_rows.py
    laid = footprint.laid()                     # what the file holds, laid anew on the robot's loop

The robot's own motions on its loop in the open (`physics.ROOM` 0). Each pass every geom of the robot's body,
its shape's extreme points, into each band of BAND_M - the robot's map's cell - it spans over the floor: the
support h(phi) = max p . (cos phi forward + sin phi left) + its radius at K directions, the most over the
motion. Standing, walking, the robot's walk back and its sidesteps, each with its stop: about the
robot's pelvis in its own heading's frame. A turn in place by each of TURN_DEG either way, from still
after a walk's stop - the robot's soles bearing alike - as an errand turns: about its pelvis's place
and heading as the turn began, its stop's settling with it, the most over WALKS walked before; its carry the
mean of the robot's pelvis's end there. `machine.body.footprint` reads them.

STEP_M: the least the robot's swinging soles clear the floor at the top of a swing over its steady walk.
"""
import itertools
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.cores import ROBOT_VAR, written

if __name__ == '__main__' and '--write' in sys.argv:
    os.environ.pop(ROBOT_VAR, None)

from tools import REPO
from machine.moves import leap
from machine.law import modal, rhythm, se2
from machine.eyes import voxels

PATH = os.path.join(REPO, 'host', 'machine', 'body', 'footprint_rows.py')
NOTICE = "The robot's footprint as static arrays: written by host/tools/cores/footprint.py, not by hand."

#: Directions about the robot, bands over the floor, m; its bodies (`mjcf`'s, the pelvis down).
K, BAND_M = 32, voxels.CELL_M
STOCK = ('pelvis', 'spine_roll', 'torso', 'neck', 'head', 'hair', 'left_', 'right_')
#: The robot's motions in its own frame, by mode: (seconds, twist told) in turn, after SETTLE_S standing.
SETTLE_S = 1.0
MOTIONS = {
    'stand': ((2.0, (0.0, 0.0, 0.0)),),
    'walk': ((5.0, (se2.WALK_SPEED, 0.0, 0.0)), (3.0, (0.0, 0.0, 0.0))),
    'dock': ((3.0, (rhythm.R['spin_still_m_s'] + rhythm.R['edge_m_s'], 0.0, 0.0)), (2.0, (0.0, 0.0, 0.0))),
    'back': ((3.0, (-se2.BACK_SPEED, 0.0, 0.0)), (2.0, (0.0, 0.0, 0.0))),
    'side': ((2.0, (0.0, se2.STRAFE_SPEED, 0.0)), (2.0, (0.0, 0.0, 0.0)), (2.0, (0.0, -se2.STRAFE_SPEED, 0.0)),
             (2.0, (0.0, 0.0, 0.0))),
}
#: The robot's steady walk's swings read for STEP_M: from this many seconds into the walk to its stop.
STEADY_S = 1.5
#: The robot's turns in place, deg; the walks before each - seconds, and straight or on its arc either
#: way -, its gait's phase and its heading's swing at its stop varied; the most a turn and its
#: settling may take, s.
TURN_DEG, TURN_MOST_S = (45, 90, 135, 180), 16.0
#: What a turn's own process is booked at on the relay, GB, and the most it may run, s.
TURN_GB, TURN_WAIT_S = 0.6, 1800.0
WALKS = ((1.0, 0.0), (1.4, 0.0), (1.8, 0.0), (1.0, se2.YAW_RATE), (1.4, -se2.YAW_RATE))


def _points(m, d, i):
    """(k, 3) the extreme points of geom `i`'s shape and the radius about them."""
    import numpy as np
    c, R, sz, t = d.geom_xpos[i], d.geom_xmat[i].reshape(3, 3), m.geom_size[i], int(m.geom_type[i])
    corners = np.array([[sx, sy, sz_] for sx in (-1, 1) for sy in (-1, 1) for sz_ in (-1, 1)], float)
    shapes = {2: (c[None, :], float(sz[0])), 3: (np.stack([c - R[:, 2] * sz[1], c + R[:, 2] * sz[1]]), float(sz[0])),
              5: (np.stack([c - R[:, 2] * sz[1], c + R[:, 2] * sz[1]]), float(sz[0])), 6: (c + (corners * sz[:3]) @ R.T, 0.0)}
    return shapes.get(t, (c[None, :], float(m.geom_rbound[i])))


def _session():
    from machine.world import physics
    from machine.process import sprung, worker
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    sprung.relaid(s['g'], (0.0, 0.0), 0.0)
    m = s['g']['world'].model
    body = [m.body(int(m.geom_bodyid[i])).name for i in range(m.ngeom)]
    return s, [i for i in range(m.ngeom) if body[i].startswith(STOCK)], body


def _frame(g, d):
    """(the robot's pelvis (x, z), its heading)."""
    import numpy as np
    from machine.senses import edge
    return np.array([float(d.qpos[0]), float(d.qpos[2])]), edge.yaw(g['sense'])


def _reach(m, d, robot_own, root, yaw, h):
    """`h` (bands, K) widened by the robot's body about `root` facing `yaw`, bands added as its body spans
    them."""
    import numpy as np
    phi = 2.0 * np.pi * np.arange(K) / K
    f, left = np.array([math.sin(yaw), math.cos(yaw)]), np.array([math.cos(yaw), -math.sin(yaw)])
    dirs = np.cos(phi)[:, None] * f + np.sin(phi)[:, None] * left
    for i in robot_own:
        pts, r = _points(m, d, i)
        lo, hi = float(pts[:, 1].min()) - r, float(pts[:, 1].max()) + r
        first, last = max(0, int(math.floor(lo / BAND_M))), int(math.floor(max(hi, 0.0) / BAND_M))
        h = np.vstack([h, np.full((last + 1 - len(h), K), -np.inf)]) if last + 1 > len(h) else h
        h[first:last + 1] = np.maximum(h[first:last + 1], ((pts[:, [0, 2]] - root) @ dirs.T).max(axis=0) + r)
    return h


def _go(s, seconds, each=lambda: None, until=lambda: False):
    """`seconds` of passes or till `until`, `each` every ten passes."""
    from machine.process import worker
    g, t0 = s['g'], s['g']['t']
    while g['t'] - t0 < seconds and not until():
        worker.stepped(s)
        if s['fallen_at'] is not None:
            raise RuntimeError('fell at %.2f s' % s['fallen_at'])
        _ = g['n'] % 10 or each()


def _still(s, e):
    """Still as an errand turns the robot: settled, its rhythm still, its soles bearing alike
    (`dock.even`)."""
    from machine.way import dock, errand
    from machine.law import latent
    g = s['g']
    return errand.settled_on(g) > 0.0 and float(g['st'][latent.NOW][latent.GAIN]) < 1e-6 and dock.even(g, e)


def moved(mode):
    """((bands, K) the robot's reach about its pelvis in its own frame over `mode`'s motion, [each swing's top
    over its steady walk, m])."""
    import numpy as np
    from machine.process import worker
    s, robot_own, body = _session()
    g, m, d = s['g'], s['g']['world'].model, s['g']['world'].data
    feet = {side: [i for i in robot_own if body[i] in ('%s_foot' % side, '%s_toes' % side)] for side in ('left', 'right')}
    out = {'h': np.full((1, K), -np.inf)}
    lows = {side: [] for side in feet}
    _go(s, SETTLE_S)
    for k, (seconds, twist) in enumerate(MOTIONS[mode]):
        worker.apply(s, {'twist': twist})
        t0 = g['t']

        def each():
            out['h'] = _reach(m, d, robot_own, *_frame(g, d), out['h'])
            steady = mode == 'walk' and k == 0 and g['t'] - t0 >= STEADY_S
            for side, ids in feet.items():
                lows[side] += [min(float(p[:, 1].min()) - r for p, r in (_points(m, d, i) for i in ids))] * steady
        _go(s, seconds, each)
    # each swing's top, the walk's first and last cut off by its window
    tops = [top for side in lows for top in [max(run) for up, run in itertools.groupby(
        lows[side], lambda v: v > leap.TOUCH_M) if up][1:-1]]
    return out['h'], tops


def turned(deg, way, walked_s, arc=0.0) -> tuple[Any, Any, Any]:
    """((bands, K) the robot's reach over a turn in place by `deg` toward `way` (+1 left) and its settling,
    about the robot's pelvis's place and heading as it began - walked `walked_s` turning `arc` rad/s, and
    still -, (forward, left) m the robot's pelvis's end there, s it took)."""
    import numpy as np
    from machine.process import worker
    s, robot_own, _body = _session()
    g, m, d = s['g'], s['g']['world'].model, s['g']['world'].data
    _go(s, SETTLE_S)
    worker.apply(s, {'heading': 0.0, 'twist': (se2.WALK_SPEED, 0.0, arc)})
    _go(s, walked_s)
    worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
    even0: dict = {}
    _go(s, TURN_MOST_S, until=lambda: _still(s, even0))
    root, yaw = _frame(g, d)
    to = se2.wrap_angle(yaw + way * math.radians(deg))
    out = {'h': np.full((1, K), -np.inf), 'told': False}
    worker.apply(s, {'twist': (0.0, 0.0, way * se2.YAW_RATE)})

    def each():
        out['h'] = _reach(m, d, robot_own, root, yaw, out['h'])
        near = abs(se2.wrap_angle(to - _frame(g, d)[1])) <= modal.LIST_RAD
        _ = near and not out['told'] and (worker.apply(s, {'heading': to, 'twist': (0.0, 0.0, 0.0)}) or out.update(told=True))
    t0 = g['t']
    even1: dict = {}
    _go(s, TURN_MOST_S, each, until=lambda: out['told'] and _still(s, even1))
    end = _frame(g, d)[0] - root
    return (out['h'], (float(end @ (math.sin(yaw), math.cos(yaw))), float(end @ (math.cos(yaw), -math.sin(yaw)))),
            g['t'] - t0)


def _relayed(specs):
    """{(deg, way, walked): `turned`'s} each its own process on the relay's batons (`focus.relay`)."""
    import json
    import numpy as np
    from tools.dev import focus
    jobs = [focus.Job('footprint_%d' % k, [sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--turn']
                      + [str(v) for v in spec], TURN_GB, TURN_WAIT_S, None) for k, spec in enumerate(specs)]
    out = {}
    for job, text_, _code, _s in focus.relay(jobs):
        line = [ln for ln in (text_ or '').splitlines() if ln.startswith('{')]
        if not line:
            raise RuntimeError('%s: %s' % (job.name, (text_ or '')[-400:]))
        got = json.loads(line[-1])
        out[specs[int(job.name.split('_')[1])]] = (np.array(got['h']), tuple(got['carry']), got['took'])
    return out


def _turned_way(turns, way):
    """{a key of `laid`'s, its side's name aside: its value} of the turns one `way`, by their angles: the reach, the pelvis's end, its spread and
    the time, each over the walks before."""
    import numpy as np
    runs = [[turns[(deg, way, w, a)] for w, a in WALKS] for deg in TURN_DEG]
    bands = max(len(h) for row in runs for h, _c, _t in row)
    reach = [np.max([np.vstack([h, np.full((bands - len(h), K), -np.inf)]) for h, _c, _t in row], axis=0) for row in runs]
    means = [np.mean([c for _h, c, _t in row], axis=0) for row in runs]
    return {'': reach, 'CARRY_': tuple(tuple(round(float(v), 4) for v in mean) for mean in means),
            'SPREAD_': tuple(round(float(max(np.hypot(c[0] - mean[0], c[1] - mean[1]) for _h, c, _t in row)), 4)
                             for row, mean in zip(runs, means)),
            'TOOK_': tuple(round(float(max(t for _h, _c, t in row)), 2) for row in runs)}


def laid():
    """{'K', 'BAND_M', 'STEP_M', 'TURN_DEG', 'STAND', 'WALK', 'BACK', 'SIDE', 'LEFT', 'RIGHT', 'CARRY_*', 'TOOK_*'}:
    the robot's footprint on its loop, as the file holds it."""
    out: dict[str, Any] = {'K': K, 'BAND_M': BAND_M, 'TURN_DEG': TURN_DEG}
    swings = []
    for mode in MOTIONS:
        h, tops = moved(mode)
        out[mode.upper()], swings = h, swings + tops
    out['STEP_M'] = round(min(swings), 4)
    turns = _relayed([(deg, way, w, a) for way in (1.0, -1.0) for deg in TURN_DEG for w, a in WALKS])
    for name, way in (('LEFT', 1.0), ('RIGHT', -1.0)):
        for mark, value in _turned_way(turns, way).items():
            out[mark + name] = value
    return out


def _rows(h):
    import numpy as np
    return tuple(tuple(round(float(v), 4) for v in np.maximum(row, 0.0)) for row in h)


def text(rows):
    """The file `rows` (`laid`) is written as."""
    lines = ['"""%s"""' % NOTICE, '',
             '#: Directions about the robot, K: the k-th at 2 pi k / K from its heading toward its left; its bands',
             '#: BAND_M m apart over the floor; the robot\'s turns in place, deg.',
             'K, BAND_M, TURN_DEG = %d, %r, %r' % (rows['K'], rows['BAND_M'], rows['TURN_DEG']),
             "#: The least the robot's swinging soles clear the floor at a swing's top over its steady walk, m.",
             'STEP_M = %r' % rows['STEP_M']]
    for name, what in (('STAND', 'Standing'), ('WALK', 'Walking and its stop'),
                       ('DOCK', 'Approaching a dock and its stop'),
                       ('BACK', 'Walking back and its stop'), ('SIDE', 'Sidesteps either way and their stops')):
        lines += ['#: %s: each band from the floor up, the robot\'s reach about its pelvis along each direction, m.' % what,
                  '%s = (' % name] + ['    %s,' % (row,) for row in _rows(rows[name])] + [')']
    for name in ('LEFT', 'RIGHT'):
        lines += ['#: A turn in place to the robot\'s %s by each of TURN_DEG and its settling: each band, the robot\'s reach about its' % name.lower(),
                  "#: pelvis's place and heading as it began, m.", '%s = (' % name]
        lines += ['    (%s),' % ''.join('\n        %s,' % (row,) for row in _rows(h)) for h in rows[name]]
        lines += [')', "#: The robot's pelvis's end after each, forward and left of where it began, m.",
                  'CARRY_%s = %r' % (name, rows['CARRY_' + name]),
                  '#: The most an end lay off that mean, m.', 'SPREAD_%s = %r' % (name, rows['SPREAD_' + name]),
                  '#: The most seconds each took from its word to still.', 'TOOK_%s = %r' % (name, rows['TOOK_' + name])]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    import argparse
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--write', action='store_true', help='write %s' % PATH)
    p.add_argument('--turn', nargs=4, type=float, metavar=('DEG', 'WAY', 'WALKED', 'ARC'), help='one turn, as JSON')
    args = p.parse_args(argv)
    if args.turn:
        import json
        h, carry, took = turned(*args.turn)
        print(json.dumps({'h': [[float(v) for v in row] for row in h], 'carry': carry, 'took': took}), flush=True)
        return 0
    rows = laid()
    print(text(rows) if not args.write else 'written %s' % PATH)
    if args.write:
        written(PATH, text(rows))
    return 0


if __name__ == '__main__':
    sys.exit(main())
