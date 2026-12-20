"""The robot's stereo gaze: pushrod eye gimbals driven in minimum-jerk saccades and smooth fixations.

    gz = gaze.moved(g)               # current gaze (across, down, vergence) rad
    gaze.settled(g)                  # True once saccade lands and fixation holds without blur
    gaze.aimed(world, gz)            # swing gimbals (`swung`) and place eye cameras (`placed`)
    gaze.asked(g, gz)                # step scans, active errand glances, walk anchors, or exploration
    gaze.scan(g, points); gaze.fix(g, point, way, lead); gaze.rest(g)
"""
import math

from machine import libm
from machine.eyes import gimbal, registry
from machine.senses import inekf
from machine.eyes.epipolar import F
from machine.eyes.gimbal import DOWN_DEG, EYES, turned
from machine.eyes.stereo import BASELINE_M, H, W, _np
from machine.eyes.voxels import FAR_M, NEAR_M

#: Eye gimbal reach across, pitch window and vergence ceiling at `NEAR_M`, rad.
YAW, PITCH, VERGE = math.radians(50.0), (math.radians(-25.0), math.radians(35.0)), 2.0 * libm.arctan(BASELINE_M / 2.0 / 0.7)
#: Gimbal servo slew rate (rad/s), main-sequence saccade timing `(s, s/deg)`, vergence lag (s) and rest pose.
RATE = math.radians(60.0) / 0.1
MAIN, TAU, REST = (0.025, 0.0022), 0.13, (0.0, 0.0, 0.0)
#: Walking floor-anchor reach clamp, near pad (m), yaw re-anchor share and quintic peak/mean velocity ratio.
ANCHOR_REACH_SHARE, ANCHOR_NEAR_PAD_M, ANCHOR_YAW_SHARE, MIN_JERK_PEAK_X = 0.95, 0.35, 0.9, 1.875
#: Errand walk gaze distances: terminal dock lock, passing-obstacle glance window, travel horizon, and swell re-glance threshold.
_FINAL_FIX_M, _PASS_GLANCE_M, _PASS_ASIDE_M, _HORIZON_M, _HORIZON_DROP_M = 1.35, 1.8, 1.1, 2.0, 0.25
_SWELL_REGLANCE_M, _SWELL_PRIO_GAIN = 0.04, 4.0
#: Looks held per scanned waypoint, half field-of-view angles (rad) and unseen exploration bearings (`SECTORS`).
HELD = math.ceil(registry.TAKEN / registry.HIT)
HALF = (libm.arctan(W / 2.0 / F), libm.arctan(H / 2.0 / F))
SECTORS = tuple((math.tau * k / math.ceil(math.tau / HALF[0]), row) for row in (0.0, HALF[1])
                for k in range(math.ceil(math.tau / HALF[0])))


def _frame(q):
    """The rotation of quaternion `q` (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q)
    return _np().array([[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)]])


def quat(R):
    """The quaternion (w, x, y, z) of rotation `R`, its w not negative."""
    np = _np()
    r00, r01, r02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    r10, r11, r12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    r20, r21, r22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r00 - r11 - r22))
        w, x, y, z = (r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s
    elif r11 > r22:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r11 - r00 - r22))
        w, x, y, z = (r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s
    else:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r22 - r00 - r11))
        w, x, y, z = (r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    n = float(np.linalg.norm(q))
    if not (n > 1e-12 and math.isfinite(n)):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    q /= n
    if q[0] < 0.0 or (q[0] == 0.0 and any(v < 0.0 for v in q[1:] if v != 0.0) and next((v for v in q[1:] if v != 0.0), 1.0) < 0.0):
        q = -q
    return q


_EX, _EY, _EZ = float(EYES[0]), float(EYES[1]), float(EYES[2])
_DOWN_RAD = math.radians(DOWN_DEG)
#: Under a diagonal's sum a root is taken of: rounding may leave it below zero.
_QUAT_DIAG_FLOOR = 1e-18


def _bearings(head, point):
    """(across, down, vergence) rad the robot's eyes look at world `point` with from its `head` {pos, quat}."""
    w, x, y, z = (float(v) for v in head['quat'])
    pos = head['pos']
    px, py, pz = float(point[0]) - float(pos[0]), float(point[1]) - float(pos[1]), float(point[2]) - float(pos[2])
    dx = (1.0 - 2.0 * (y * y + z * z)) * px + 2.0 * (x * y + w * z) * py + 2.0 * (x * z - w * y) * pz - _EX
    dy = 2.0 * (x * y - w * z) * px + (1.0 - 2.0 * (x * x + z * z)) * py + 2.0 * (y * z + w * x) * pz - _EY
    dz = 2.0 * (x * z + w * y) * px + 2.0 * (y * z - w * x) * py + (1.0 - 2.0 * (x * x + y * y)) * pz - _EZ
    a0, a1 = libm.arctan2(dx, dz), libm.arctan2(dx + BASELINE_M, dz)
    diff = math.remainder(a1 - a0, math.tau)
    down = libm.arctan2(-dy, math.hypot(dx + 0.5 * BASELINE_M, dz)) - _DOWN_RAD
    return math.remainder(a0 + 0.5 * diff, math.tau), down, diff


def toward(head, point, told=None):
    """(across, down, vergence) rad of `_bearings` (or `told` of them) within the robot's eyes' reach."""
    a, d, v = told or _bearings(head, point)
    return max(-YAW, min(YAW, a)), max(PITCH[0], min(PITCH[1], d)), max(0.0, min(VERGE, v))


def reached(head, point, told=None):
    """Whether the robot's eyes reach world `point` from its `head` (`_bearings`, or `told`, in YAW and PITCH)."""
    a, d, _v = told or _bearings(head, point)
    return abs(a) <= YAW and PITCH[0] <= d <= PITCH[1]


def _heading(head):
    """rad: the robot's `head`'s bearing across the floor, the world's (its z's)."""
    w, x, y, z = (float(v) for v in head['quat'])
    return libm.arctan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y))


def shown(head, sector):
    """(3,) a sector's (`SECTORS`) fixation: FAR_M from the robot's eye along its bearing, its row down past
    its eyes' rest."""
    np = _np()
    down = math.radians(DOWN_DEG) + sector[1]
    eye = np.asarray(head['pos'], float) + _frame(head['quat']) @ np.asarray(EYES, float)
    return eye + FAR_M * np.array([libm.sin(sector[0]) * libm.cos(down), -libm.sin(down), libm.cos(sector[0]) * libm.cos(down)])


def _head(g):
    """The robot's head {pos, quat} in its things' frame: its filter's (`inekf.head`) under its eyes, its sense's
    without."""
    return inekf.head(g['inekf'], g['body']) if g.get('eyes') and 'inekf' in g else g['s']['head']


def _floor(g):
    """The robot's lower sole's height (m) in its things' frame."""
    off = float(g['inekf']['p'][1]) - float(g['est']['pos'][1]) if g.get('eyes') and 'inekf' in g else 0.0
    return min(float(f['sole'][1]) for f in g['s']['feet']) + off


def laid(g):
    """The robot's gaze memory, laid once on first read (avoids per-pass `setdefault` allocation)."""
    st = g.get('_gaze')
    if st is None:
        head = _head(g)
        st = g['_gaze'] = {'at': REST, 'to': REST, 'from': REST, 't0': float(g['t']), 'T': 0.0, 'jump': True,
                           'on': False, 't': float(g['t']), 'points': [], 'held': 0, 'after': None, 'fix': None,
                           'way': None, 'lead': 0.0, 'ground': None, 'walking': False, 'anchor': None, 'exploring': True,
                           'explore': None, 'seen': set(), 'visited': set(),
                           'here': (float(head['pos'][0]), float(head['pos'][2])), 'heading': _heading(head)}
    return st


def _glimpses(g):
    """[(slot, centre)] live registry slots not yet confirmed in `g['things']`; empty without vision."""
    if g.get('vision') is None:
        return []
    taken = {t[4] for t in g.get('things') or () if len(t) > 4}
    return [(t[4], tuple(map(float, t[1]))) for t in g['vision'].boxes(g, -math.inf) if len(t) > 4 and t[4] not in taken]


def _next(g, st):
    """Next reachable unseen sector or unvisited glimpse maximizing information rate, or None."""
    from machine.eyes.sight import LOOK_S
    head, at = _head(g), st['at']
    open_ = [(shown(head, s), 1, ('sector', s)) for s in SECTORS if s not in st['seen']]
    open_ += [(c, HELD, ('slot', k)) for k, c in _glimpses(g) if k not in st['visited']]
    best, rate = None, 0.0
    for point, need, key in open_:
        if not reached(head, point):
            continue
        aim = toward(head, point)
        r = 1.0 / (saccade(math.hypot(aim[0] - at[0], aim[1] - at[1])) + need * LOOK_S)
        if r > rate:
            best, rate = {'point': tuple(map(float, point)), 'need': need, 'looks': 0, 'key': key}, r
    return best


def _told_of(g, st, gz):
    """Mark sectors wholly within the robot's field of view at gaze `gz` as seen."""
    view, wide = _heading(_head(g)) + gz[0], math.tau / len({s[0] for s in SECTORS}) / 2.0
    for s in SECTORS:
        if (abs(math.remainder(s[0] - view, math.tau)) + wide <= HALF[0] + 1e-9
                and abs(s[1] - gz[1]) + HALF[1] / 2.0 <= HALF[1] + 1e-9):
            st['seen'].add(s)


def _aim(g, st, told=(None, None), head=None):
    """(across, down, vergence) rad of what the robot looks at now, from its head (`_head`), else rest."""
    point = next((p for p in (st['points'][0] if st['points'] else None, st['ground'], st['fix'], st['anchor'],
                              (st['explore'] or {}).get('point')) if p is not None), None)
    return REST if point is None else toward(_head(g) if head is None else head, point, told[1] if point is told[0] else None)


def anchored(g):
    """(x, y, z) floor anchor `HELD * LOOK_S` ahead along the robot's twist, clamped to reachable near floor."""
    from machine.eyes.sight import LOOK_S
    head, T = _head(g), HELD * LOOK_S
    vx, vy, wz = (float(v) for v in g.get('twist', (0.0, 0.0, 0.0)))
    a = (libm.arctan2(float(g['inekf']['R'][0, 2]), float(g['inekf']['R'][2, 2])) if g.get('eyes') and 'inekf' in g
         else (float(g['heading']) if 'heading' in g else _heading(head)))
    b = a + wz * T
    # the robot's heading's sine and cosine walked over T: a turn's arc, or a line
    sn, cs = ((libm.cos(a) - libm.cos(b)) / wz, (libm.sin(b) - libm.sin(a)) / wz) if abs(wz) * T > 1e-9 else (libm.sin(a) * T, libm.cos(a) * T)
    p = (float(head['pos'][0]) + vx * sn + vy * cs, _floor(g),
         float(head['pos'][2]) + vx * cs - vy * sn)
    if reached(head, p):
        return p
    if math.hypot(vx, vy) <= 1e-6:
        return None
    np = _np()
    a_c, _, _ = _bearings(head, p)
    a_c, down = max(-ANCHOR_REACH_SHARE * YAW, min(ANCHOR_REACH_SHARE * YAW, a_c)), math.radians(DOWN_DEG) + ANCHOR_REACH_SHARE * PITCH[1]
    R = _frame(head['quat'])
    mid = np.asarray(head['pos'], float) + R @ (np.asarray(EYES, float) - np.array([0.5 * BASELINE_M, 0.0, 0.0]))
    ray = R @ np.array([libm.sin(a_c) * libm.cos(down), -libm.sin(down), libm.cos(a_c) * libm.cos(down)])
    dist = (float(mid[1]) - _floor(g)) / max(-float(ray[1]), 0.25)
    q = tuple(map(float, mid + min(FAR_M, max(NEAR_M + ANCHOR_NEAR_PAD_M, dist)) * ray))
    return q if reached(head, q) else None


def _shows(head, gz, point):
    """Whether a look at gaze `gz` from the robot's `head` shows world `point`: ahead of its left eye, within
    its view."""
    np = _np()
    eye = gazed(head, gz)
    d = gimbal.mounted().T @ (_frame(eye['quat']).T @ (np.asarray(point, float) - eye['pos']) - np.asarray(EYES, float))
    return bool(d[2] < 0.0 and 2.0 * F * abs(d[0]) <= -d[2] * W and 2.0 * F * abs(d[1]) <= -d[2] * H)


def _ahead(g, st):
    """`(x, y, z)` floor point `lead` s ahead along `st['way']` when reachable and outside `fix` view, else `None`."""
    np = _np()
    head, way = _head(g), st['way']
    here = np.array([float(head['pos'][0]), float(head['pos'][2])])
    a, ab, s, v = way[:-1, :2], np.diff(way[:, :2], axis=0), way[:, 2], way[:, 3]
    u = np.clip(np.einsum('ij,ij->i', here - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-300), 0.0, 1.0)
    k = int(np.argmin(np.linalg.norm(a + u[:, None] * ab - here, axis=1)))
    # the robot's way's time walked to each of its places, each leg at its ends' pace's mean
    t = np.r_[0.0, np.cumsum(np.diff(s) / np.maximum(0.5 * (v[:-1] + v[1:]), 1e-300))]
    to = float(np.interp(float(np.interp(s[k] + u[k] * (s[k + 1] - s[k]), s, t)) + st['lead'], t, s))
    p = (float(np.interp(to, s, way[:, 0])), _floor(g), float(np.interp(to, s, way[:, 1])))
    return None if not reached(head, p) or _shows(head, toward(head, st['fix']), p) else p


def _arrived(g, st):
    """Update idle exploration or walking floor anchor when no errand scan or fixation overrides gaze."""
    if st['points'] or st['fix'] is not None or (g.get('_errand') or {}).get('phase') not in (None, 'look'):
        return
    twist = g.get('twist', (0.0, 0.0, 0.0))
    walking = any(abs(float(v)) > 1e-9 for v in twist[:2])
    if walking != st['walking']:
        st.update(walking=walking, anchor=None, jump=True, **({'exploring': False, 'explore': None} if walking else {}))
    if walking and st['anchor'] is None:
        st['anchor'] = anchored(g)
        st['jump'] = st['jump'] or st['anchor'] is not None
    # exploring or walking neither row below reads the robot's head: its heading told each law pass was 20 us
    # of it
    if st['exploring'] or walking:
        return
    head = _head(g)
    here, heading = (float(head['pos'][0]), float(head['pos'][2])), _heading(head)
    if not st['exploring'] and not any(abs(float(v)) > 1e-9 for v in twist) and math.dist(here, st['here']) > NEAR_M:
        st.update(exploring=True, explore=None, seen=set(), visited=set(), here=here, heading=heading)
    elif not walking and not st['exploring'] and abs(math.remainder(heading - st.get('heading', heading), math.tau)) > 0.5 * HALF[0]:
        st.update(exploring=True, explore=None, heading=heading)


def _quintic(u):
    """A minimum jerk's share of its way at `u` of its time: 10 u^3 - 15 u^4 + 6 u^5."""
    u = max(0.0, min(1.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def saccade(a):
    """s: a saccade's time over `a` rad - the main sequence's (MAIN), no shorter than a minimum jerk's peak (1.875 of
    its mean pace) the robot's servos reach (RATE)."""
    return max(MAIN[0] + MAIN[1] * math.degrees(a), MIN_JERK_PEAK_X * a / RATE)


def moved(g):
    """Return current gaze `(across, down, vergence)` rad: launch or step minimum-jerk saccades (`jump`),
    slew held fixations at `RATE` with `TAU` vergence lag, and mark `on` when settled."""
    st = laid(g)
    _arrived(g, st)
    point, head = (None if st['explore'] is None else st['explore']['point']), _head(g)
    told = (point, None if point is None else _bearings(head, point))
    if st['explore'] is not None and not reached(head, point, told[1]):
        st['explore'] = None
    if st['exploring'] and st['explore'] is None and not st['points'] and st['fix'] is None:
        st['explore'] = _next(g, st)
        st['exploring'], st['jump'] = st['explore'] is not None, True
    t, aim = float(g['t']), _aim(g, st, told, head)
    dt, at = max(t - st['t'], 0.0), st['at']
    if st['jump']:
        st.update(jump=False, t0=t, T=saccade(math.hypot(aim[0] - at[0], aim[1] - at[1])),
                  **{'from': at[:2], 'to': aim[:2]})
    if t < st['t0'] + st['T']:
        s = _quintic((t - st['t0']) / st['T'])
        turn = tuple(a + s * (b - a) for a, b in zip(st['from'], st['to']))
    else:
        reach = RATE * dt
        turn = tuple(a + max(-reach, min(reach, b - a)) for a, b in zip(at[:2], aim[:2]))
    verge = aim[2] + (at[2] - aim[2]) * libm.exp(-dt / TAU)
    st['on'] = t >= st['t0'] + st['T'] and all(abs(a - b) <= RATE * dt for a, b in zip(turn, aim[:2]))
    st['at'], st['t'] = turn + (verge,), t
    return st['at']


def settled(g):
    """Whether the robot's eyes stand on what they look at: no saccade in flight, its fixation held (`moved`'s
    `on`)."""
    return bool((g.get('_gaze') or {}).get('on', False))


def cruise_glance(g, st):
    """Mid-route spatial glance `(x, y, z)` for an active walking errand: route glimpses, swell-weighted
    passing obstacles, unseen corner floor pockets, else travel horizon; `None` within `_FINAL_FIX_M`."""
    er = g.get('_errand')
    if er is None or er.get('phase') != 'walk' or st['fix'] is None:
        return _ahead(g, st) if st['way'] is not None else None
    head = _head(g)
    hx, hy, hz = float(head['pos'][0]), float(head['pos'][1]), float(head['pos'][2])
    fx, _fy, fz = st['fix']
    if math.hypot(fx - hx, fz - hz) <= _FINAL_FIX_M:
        return None
    if st['way'] is not None:
        lead_pt = _ahead(g, st)
        if lead_pt is not None:
            return lead_pt
    hd = _heading(head)
    sh, ch = libm.sin(hd), libm.cos(hd)
    glanced = er.setdefault('_glanced', set())
    best, best_d = None, _PASS_GLANCE_M
    for slot, pt in _glimpses(g):
        if slot not in glanced:
            dx, dz = pt[0] - hx, pt[2] - hz
            along_d, aside_d = dx * sh + dz * ch, abs(dx * ch - dz * sh)
            if NEAR_M <= along_d < best_d and aside_d <= _PASS_ASIDE_M and reached(head, pt):
                best, best_d = (slot, pt), along_d
    if best is None:
        for k, t in enumerate(g.get('things') or ()):
            if len(t) < 3 or len(t[1]) < 3:
                continue
            slot = int(t[4]) if len(t) > 4 else k
            swell = float(t[6]) if len(t) > 6 else 0.0
            if slot == er.get('slot') or (slot in glanced and swell < _SWELL_REGLANCE_M):
                continue
            dx, dz = float(t[1][0]) - hx, float(t[1][2]) - hz
            along_d, aside_d = dx * sh + dz * ch, abs(dx * ch - dz * sh)
            score = along_d - _SWELL_PRIO_GAIN * swell
            if NEAR_M <= along_d < _PASS_GLANCE_M and score < best_d and aside_d <= _PASS_ASIDE_M:
                pt = (float(t[1][0]), float(t[1][1]) + float(t[2][1]), float(t[1][2]))
                if reached(head, pt):
                    best, best_d = (slot, pt), score
    if best is not None:
        glanced.add(best[0])
        return best[1]
    keep = g.get('keep') if g.get('eyes') else None
    vm = getattr(keep, 'map', None) if keep is not None else None
    if vm is not None and getattr(vm, 'looks', 0) > 0:
        cv = er.get('curve')
        pts_w = (cv[int(er.get('k', 0)):, :2] if (cv is not None and len(cv) > 0) else (er.get('way') or ()))
        fy = _floor(g)
        fix_gz = toward(head, st['fix'])
        for wx, wz in pts_w:
            d_w = math.hypot(float(wx) - hx, float(wz) - hz)
            if NEAR_M <= d_w <= FAR_M:
                ci, cj = vm.cell(float(wx), float(wz))
                if (0 <= ci < vm.nx and 0 <= cj < vm.nz
                        and not bool((vm.hits[ci, :, cj] > 0).any()) and not bool((vm.free[ci, :, cj] > 0).any())):
                    up = (float(wx), fy, float(wz))
                    if reached(head, up) and not _shows(head, fix_gz, up):
                        return up
    hor = (hx + _HORIZON_M * sh, hy - _HORIZON_DROP_M, hz + _HORIZON_M * ch)
    return hor if (reached(head, hor) and not _shows(head, toward(head, st['fix']), hor)) else None


def asked(g, gz):
    """A look taken at gaze `gz` (`settled`): advance waypoint scans, alternate errand target fixation with
    way-lead or mid-cruise spatial glances, refresh free-walk floor anchors, or step unseen sector exploration."""
    st = laid(g)
    if st['points']:
        st['held'] += 1
        if st['held'] >= HELD:
            st['points'], st['held'], st['jump'] = st['points'][1:], 0, True
            st['after'] = 0 if not st['points'] else None
    elif st['after'] is not None:
        st['after'] += 1
    elif st['way'] is not None or (st['fix'] is not None and (g.get('_errand') or {}).get('phase') == 'walk'):
        st['held'] += 1
        if st['held'] >= HELD:
            was, st['held'] = st['ground'], 0
            st['ground'] = None if was is not None else cruise_glance(g, st)
            st['jump'] = was is not None or st['ground'] is not None
    elif st['walking']:
        # the robot's anchor held while a look at it shows the ground it walks onto, else a saccade on to it:
        # a sawtooth
        head, a, ahead = _head(g), st['anchor'], anchored(g)
        if (a is None or ahead is None or not reached(head, a) or not _shows(head, toward(head, a), ahead)
                or math.dist(a, ahead) > ANCHOR_NEAR_PAD_M and abs(_bearings(head, ahead)[0]) >= ANCHOR_YAW_SHARE * YAW):
            st['anchor'], st['jump'] = ahead, True
    elif st['fix'] is None and st['exploring']:
        _told_of(g, st, gz)
        e = st['explore']
        if e is not None:
            e['looks'] += 1
            if e['looks'] >= e['need']:
                st['visited' if e['key'][0] == 'slot' else 'seen'].add(e['key'][1])
                st['explore'] = _next(g, st)
                st['exploring'], st['jump'] = st['explore'] is not None, True


def _over(g, **told):
    """Reset exploration and floor anchor in `laid(g)` and apply errand gaze fields `told`."""
    head = _head(g)
    laid(g).update(dict(held=0, after=None, exploring=False, explore=None, jump=True, way=None, lead=0.0, ground=None,
                         walking=False, anchor=None, heading=_heading(head)), **told)


def scan(g, points):
    """The robot's eyes on each of `points` [(x, y, z)] in turn, HELD looks each (`asked`), its exploring
    over."""
    _over(g, points=[tuple(map(float, p)) for p in points], fix=None)


def scanned(g):
    """Whether the robot's eyes looked at each place told (`scan`), and a look on: their things its own."""
    st = g.get('_gaze') or {}
    return not st.get('points') and (st.get('after') or 0) >= 1


def fix(g, point, way=None, lead=0.0):
    """Hold gaze on world `point` (x, y, z) and alternate `HELD` looks along `way` `lead` s ahead (`_ahead`)."""
    np = _np()
    _over(g, points=[], fix=tuple(map(float, point)), lead=float(lead),
          way=None if way is None or len(way) < 2 else np.array(np.asarray(way, float)[:, :4]))


def rest(g):
    """The robot's gaze let go: its eyes at rest and held there till it stands somewhere new (`arrived`)."""
    _over(g, points=[], fix=None)


def aimed(world, gz):
    """The robot's eyes' cameras on its head at its servos' gaze `gz`: its gimbals swung to it (`swung`), its
    cameras placed on them (`placed`)."""
    swung(world, gz)
    placed(world)


def swung(world, gz):
    """Swing `world.gimbals` to servo gaze `gz` through pushrod play (`gimbal.played`) and draw head-bus servo power."""
    was = getattr(world, 'gimbals', None) or {s: (0.0, 0.0) for s in ('left', 'right')}
    world.gimbals = {s: gimbal.played(was[s], gimbal.angles(s, gz), s) for s in ('left', 'right')}
    gimbal.servo_draw(world, gz, RATE)


def placed(world):
    """Place the robot's eye cameras on `world.gimbals` and refresh `mj_camlight` when a look is due."""
    for side, a in world.gimbals.items():
        i, R = world.model.camera('eye_' + side).id, gimbal.eye(side, a)
        world.model.cam_quat[i], world.model.cam_pos[i] = quat(R), gimbal.place(side, a, R=R)
    world._mj.mj_camlight(world.model, world.data)


def held(g, gz):
    """{side: (across, down) rad} calibrated gimbal angles after play for gaze `gz` (`sight.Eyes.stereo`)."""
    st = laid(g)
    was = st.get('gimbals') or {s: (0.0, 0.0) for s in ('left', 'right')}
    st['gimbals'] = {s: gimbal.played(was[s], gimbal.angles(s, gz, True), s, True) for s in ('left', 'right')}
    return st['gimbals']


def gazed(head, gz):
    """Virtual head `{pos, quat}` turned by `gz[:2]` about the left eye (`EYES`)."""
    np = _np()
    R = _frame(head['quat'])
    turn = R @ turned(gz[:2])
    eye = np.asarray(head['pos'], float) + R @ np.asarray(EYES, float)
    return {'pos': eye - turn @ np.asarray(EYES, float), 'quat': quat(turn)}
