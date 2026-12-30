"""The robot's stereo gaze: pushrod eye gimbals driven in minimum-jerk saccades and smooth fixations.

    gz = gaze.moved(g)               # current gaze (across, down, vergence) rad
    gaze.settled(g)                  # True once saccade lands and fixation holds without blur
    gaze.aimed(world, gz)            # swing gimbals (`swung`) and place eye cameras (`placed`)
    gaze.asked(g, gz)                # step scans, active errand glances, walk anchors, or exploration
    gaze.scan(g, points); gaze.fix(g, point, way, lead); gaze.rest(g)
"""
import math
from typing import Any

from machine import blas, libm
from machine.eyes import foot, gimbal, registry, sightline
from machine.senses import inekf
from machine.eyes.epipolar import F
from machine.eyes.gimbal import DOWN_DEG, EYES
from machine.eyes.stereo import BASELINE_M, H, W, numpy_once
from machine.eyes.voxels import FAR_M, NEAR_M

#: A head's bearing across the floor; what its eyes reach, see and look at (`sightline`).
heading_of, toward, reached, gazed, quat = sightline.heading, sightline.toward, sightline.reached, sightline.gazed, sightline.quat
_frame, _bearings, _shows, YAW, PITCH = sightline.frame, sightline.bearings, sightline.shows, sightline.YAW, sightline.PITCH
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


def shown(head, sector):
    """(3,) a sector's (`SECTORS`) fixation: FAR_M from the robot's eye along its bearing, its row down past
    its eyes' rest."""
    np = numpy_once()
    down = math.radians(DOWN_DEG) + sector[1]
    eye = np.asarray(head['pos'], float) + blas.mm(_frame(head['quat']), np.asarray(EYES, float))
    return eye + FAR_M * np.array([libm.sin(sector[0]) * libm.cos(down), -libm.sin(down), libm.cos(sector[0]) * libm.cos(down)])


def head_pose(g):
    """The robot's head {pos, quat} in its things' frame: its filter's (`inekf.head`) under its eyes, its sense's
    without."""
    return inekf.head(g['inekf'], g['body']) if g.get('eyes') and 'inekf' in g else g['s']['head']


def floor(g):
    """The robot's lower sole's height (m) in its things' frame."""
    off = float(g['inekf']['p'][1]) - float(g['est']['pos'][1]) if g.get('eyes') and 'inekf' in g else 0.0
    return min(float(f['sole'][1]) for f in g['s']['feet']) + off


#: What the robot's eyes explore next is to be chosen yet (`_next`); the floor it walks onto, none of it in their reach.
CHOOSE, NOWHERE = 'to be chosen', ()


def laid(g) -> dict[str, Any]:
    """The robot's gaze memory, laid once on first read (avoids per-pass `setdefault` allocation). `points`: the places
    its errand's scan has left, () once each is looked at, None with no scan; `held`: the looks taken where they are;
    `anchor`: the floor walked onto, NOWHERE with none in reach, None standing; `explore`: what is explored now
    (`_next`), CHOOSE before one is chosen, None once nothing is left or something else has the eyes."""
    st = g.get('_gaze')
    if st is None:
        head = head_pose(g)
        st = g['_gaze'] = {'at': REST, 'to': REST, 'from': REST, 't0': float(g['t']), 'T': 0.0, 'jump': True,
                           'on': False, 't': float(g['t']), 'points': None, 'held': 0, 'fix': None,
                           'way': None, 'lead': 0.0, 'ground': None, 'anchor': None,
                           'explore': CHOOSE, 'seen': set(), 'visited': set(), 'foot': None, 'footed': 0, 'bow': 0.0, 'feet': [],
                           'here': (float(head['pos'][0]), float(head['pos'][2])), 'heading': heading_of(head)}
    return st


def _glimpses(g):
    """[(slot, centre)] live registry slots not yet confirmed in `g['things']`; empty without vision."""
    if g.get('vision') is None:
        return []
    taken = {t[4] for t in g.get('things') or () if len(t) > 4}
    return [(t[4], tuple(map(float, t[1]))) for t in g['vision'].boxes(g, -math.inf) if len(t) > 4 and t[4] not in taken]


def _next(g, st):
    """Next reachable unseen sector or unvisited glimpse maximizing information rate, or None."""
    from machine.eyes.sight_eyes import LOOK_S
    head, at = head_pose(g), st['at']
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
    view, wide = heading_of(head_pose(g)) + gz[0], math.tau / len({s[0] for s in SECTORS}) / 2.0
    for s in SECTORS:
        if (abs(math.remainder(s[0] - view, math.tau)) + wide <= HALF[0] + 1e-9
                and abs(s[1] - gz[1]) + HALF[1] / 2.0 <= HALF[1] + 1e-9):
            st['seen'].add(s)


def _sought(st):
    """The place the robot's eyes explore now, None where they explore none."""
    return st['explore']['point'] if isinstance(st['explore'], dict) else None


def _aim(g, st, told=(None, None), head=None):
    """(across, down, vergence) rad of what the robot looks at now, from its head (`head_pose`), else rest."""
    point = next((p for p in (st['points'][0] if st['points'] else None, st['ground'], st['fix'],
                              st['foot'][0] if st['foot'] is not None and st['footed'] < HELD else None, st['anchor'] or None,
                              _sought(st)) if p is not None), None)
    return REST if point is None else toward(head_pose(g) if head is None else head, point, told[1] if point is told[0] else None)


def anchored(g):
    """(x, y, z) floor anchor `HELD * LOOK_S` ahead along the robot's twist, clamped to reachable near floor."""
    from machine.eyes.sight_eyes import LOOK_S
    head, T = head_pose(g), HELD * LOOK_S
    vx, vy, wz = (float(v) for v in g.get('twist', (0.0, 0.0, 0.0)))
    a = (libm.arctan2(float(g['inekf']['R'][0, 2]), float(g['inekf']['R'][2, 2])) if g.get('eyes') and 'inekf' in g
         else (float(g['heading']) if 'heading' in g else heading_of(head)))
    b = a + wz * T
    # the robot's heading's sine and cosine walked over T: a turn's arc, or a line
    sn, cs = ((libm.cos(a) - libm.cos(b)) / wz, (libm.sin(b) - libm.sin(a)) / wz) if abs(wz) * T > 1e-9 else (libm.sin(a) * T, libm.cos(a) * T)
    p = (float(head['pos'][0]) + vx * sn + vy * cs, floor(g),
         float(head['pos'][2]) + vx * cs - vy * sn)
    if reached(head, p):
        return p
    if math.hypot(vx, vy) <= 1e-6:
        return None
    np = numpy_once()
    a_c, _, _ = _bearings(head, p)
    a_c, down = max(-ANCHOR_REACH_SHARE * YAW, min(ANCHOR_REACH_SHARE * YAW, a_c)), math.radians(DOWN_DEG) + ANCHOR_REACH_SHARE * PITCH[1]
    R = _frame(head['quat'])
    mid = np.asarray(head['pos'], float) + blas.mm(R, np.asarray(EYES, float) - np.array([0.5 * BASELINE_M, 0.0, 0.0]))
    ray = blas.mm(R, np.array([libm.sin(a_c) * libm.cos(down), -libm.sin(down), libm.cos(a_c) * libm.cos(down)]))
    dist = (float(mid[1]) - floor(g)) / max(-float(ray[1]), 0.25)
    q = tuple(map(float, mid + min(FAR_M, max(NEAR_M + ANCHOR_NEAR_PAD_M, dist)) * ray))
    return q if reached(head, q) else None


def _ahead(g, st):
    """`(x, y, z)` floor point `lead` s ahead along `st['way']` when reachable and outside `fix` view, else `None`."""
    np = numpy_once()
    head, way = head_pose(g), st['way']
    here = np.array([float(head['pos'][0]), float(head['pos'][2])])
    a, ab, s, v = way[:-1, :2], np.diff(way[:, :2], axis=0), way[:, 2], way[:, 3]
    u = np.clip(blas.einsum('ij,ij->i', here - a, ab) / np.maximum(blas.einsum('ij,ij->i', ab, ab), 1e-300), 0.0, 1.0)
    k = int(np.argmin(np.linalg.norm(a + u[:, None] * ab - here, axis=1)))
    # the robot's way's time walked to each of its places, each leg at its ends' pace's mean
    t = np.r_[0.0, np.cumsum(np.diff(s) / np.maximum(0.5 * (v[:-1] + v[1:]), 1e-300))]
    to = float(np.interp(float(np.interp(s[k] + u[k] * (s[k + 1] - s[k]), s, t)) + st['lead'], t, s))
    p = (float(np.interp(to, s, way[:, 0])), floor(g), float(np.interp(to, s, way[:, 1])))
    return None if not reached(head, p) or _shows(head, toward(head, st['fix']), p) else p


def _arrived(g, st):
    """Update idle exploration or walking floor anchor when no errand scan or fixation overrides gaze."""
    if st['points'] or st['fix'] is not None or (g.get('_errand') or {}).get('phase') not in (None, 'look'):
        return
    twist = g.get('twist', (0.0, 0.0, 0.0))
    walking = any(abs(float(v)) > 1e-9 for v in twist[:2])
    if walking != (st['anchor'] is not None):
        st.update(anchor=NOWHERE if walking else None, jump=True, **({'explore': None} if walking else {}))
    if st['anchor'] == NOWHERE:
        st['anchor'] = anchored(g) or NOWHERE
        st['jump'] = st['jump'] or st['anchor'] != NOWHERE
    # exploring or walking the robot's head is not read: its heading told each law pass was 20 us of it
    if st['explore'] is None and not walking:
        _roused(g, st, twist)


def _roused(g, st, twist):
    """The robot's idle eyes set exploring: anew once it stands NEAR_M off where it last did, on once it has turned."""
    head = head_pose(g)
    here, heading = (float(head['pos'][0]), float(head['pos'][2])), heading_of(head)
    if not any(abs(float(v)) > 1e-9 for v in twist) and math.dist(here, st['here']) > NEAR_M:
        st.update(explore=CHOOSE, seen=set(), visited=set(), here=here, heading=heading)
    elif abs(math.remainder(heading - st.get('heading', heading), math.tau)) > 0.5 * HALF[0]:
        st.update(explore=CHOOSE, heading=heading)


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
    point, head = _sought(st), head_pose(g)
    told = (point, None if point is None else _bearings(head, point))
    lost = point is not None and not reached(head, point, told[1])
    if (lost or st['explore'] == CHOOSE) and not st['points'] and st['fix'] is None:
        st['explore'], st['jump'] = _next(g, st), True
    t = float(g['t'])
    dt, at = max(t - st['t'], 0.0), st['at']
    st['jump'] |= foot.footing(g, st, head, dt, ANCHOR_REACH_SHARE * PITCH[1])
    aim = _aim(g, st, told, head)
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


def _beside(head, way, x, z):
    """(how far on along the robot's heading, how far aside of it) m the place (`x`, `z`) is: `way` its sine and cosine."""
    dx, dz = x - float(head['pos'][0]), z - float(head['pos'][2])
    return dx * way[0] + dz * way[1], abs(dx * way[1] - dz * way[0])


def _glimpse_passed(g, head, way, glanced):
    """(its slot, its centre) the nearest glimpse the robot goes by and has not `glanced` at, else None."""
    best, best_d = None, _PASS_GLANCE_M
    for slot, pt in _glimpses(g):
        if slot in glanced:
            continue
        along_d, aside_d = _beside(head, way, pt[0], pt[2])
        if NEAR_M <= along_d < best_d and aside_d <= _PASS_ASIDE_M and reached(head, pt):
            best, best_d = (slot, pt), along_d
    return best


def _thing_passed(g, er, head, way, glanced):
    """(its slot, its top's middle) the thing the robot goes by that its errand `er` is not of, the nearer the more its
    blind spot has swollen; one `glanced` at only as it has swollen since, else None."""
    best, best_d = None, _PASS_GLANCE_M
    for k, t in enumerate(g.get('things') or ()):
        if len(t) < 3 or len(t[1]) < 3:
            continue
        slot = int(t[4]) if len(t) > 4 else k
        swell = float(t[6]) if len(t) > 6 else 0.0
        if slot == er.get('slot') or (slot in glanced and swell < _SWELL_REGLANCE_M):
            continue
        along_d, aside_d = _beside(head, way, float(t[1][0]), float(t[1][2]))
        score = along_d - _SWELL_PRIO_GAIN * swell
        if not (NEAR_M <= along_d < _PASS_GLANCE_M and score < best_d and aside_d <= _PASS_ASIDE_M):
            continue
        pt = (float(t[1][0]), float(t[1][1]) + float(t[2][1]), float(t[1][2]))
        if reached(head, pt):
            best, best_d = (slot, pt), score
    return best


def _unseen(vm, x, z):
    """Whether the map `vm` holds the floor's place (`x`, `z`) and no look has hit or seen through a voxel over it."""
    ci, cj = vm.cell(x, z)
    return (0 <= ci < vm.nx and 0 <= cj < vm.nz
            and not bool((vm.hits[ci, :, cj] > 0).any()) and not bool((vm.free[ci, :, cj] > 0).any()))


def _corner(g, st, er, head):
    """The first of the floor's places on along the errand `er`'s way that the robot's map has not seen (`_unseen`), its
    eyes reach and their look at `fix` does not show, else None."""
    vm = getattr(g.get('keep') if g.get('eyes') else None, 'map', None)
    if vm is None or getattr(vm, 'looks', 0) <= 0:
        return None
    cv, hx, hz = er.get('curve'), float(head['pos'][0]), float(head['pos'][2])
    pts_w = (cv[int(er.get('k', 0)):, :2] if (cv is not None and len(cv) > 0) else (er.get('way') or ()))
    fy, fix_gz = floor(g), toward(head, st['fix'])
    for wx, wz in pts_w:
        if not (NEAR_M <= math.hypot(float(wx) - hx, float(wz) - hz) <= FAR_M and _unseen(vm, float(wx), float(wz))):
            continue
        up = (float(wx), fy, float(wz))
        if reached(head, up) and not _shows(head, fix_gz, up):
            return up
    return None


def cruise_glance(g, st):
    """Mid-route spatial glance `(x, y, z)` for an active walking errand: route glimpses, swell-weighted
    passing obstacles, unseen corner floor pockets, else travel horizon; `None` within `_FINAL_FIX_M`."""
    er = g.get('_errand')
    if er is None or er.get('phase') != 'walk' or st['fix'] is None:
        return _ahead(g, st) if st['way'] is not None else None
    head = head_pose(g)
    hx, hy, hz = float(head['pos'][0]), float(head['pos'][1]), float(head['pos'][2])
    if math.hypot(st['fix'][0] - hx, st['fix'][2] - hz) <= _FINAL_FIX_M:
        return None
    lead_pt = None if st['way'] is None else _ahead(g, st)
    if lead_pt is not None:
        return lead_pt
    hd = heading_of(head)
    way, glanced = (libm.sin(hd), libm.cos(hd)), er.setdefault('_glanced', set())
    best = _glimpse_passed(g, head, way, glanced) or _thing_passed(g, er, head, way, glanced)
    if best is not None:
        glanced.add(best[0])
        return best[1]
    up = _corner(g, st, er, head)
    if up is not None:
        return up
    hor = (hx + _HORIZON_M * way[0], hy - _HORIZON_DROP_M, hz + _HORIZON_M * way[1])
    return hor if (reached(head, hor) and not _shows(head, toward(head, st['fix']), hor)) else None


def _glanced(g, st):
    """A look on an errand's way: HELD looks at its target, then HELD where the robot goes (`cruise_glance`), in turn."""
    st['held'] = (st['held'] + 1) % HELD
    if st['held']:
        return
    was = st['ground']
    st['ground'] = None if was is not None else cruise_glance(g, st)
    st['jump'] = was is not None or st['ground'] is not None


def _reanchored(g, st):
    """The robot's floor anchor held while a look at it shows the ground it walks onto, else a saccade on to it: a
    sawtooth."""
    head, a, ahead = head_pose(g), st['anchor'], anchored(g)
    if (not a or ahead is None or not reached(head, a) or not _shows(head, toward(head, a), ahead)
            or math.dist(a, ahead) > ANCHOR_NEAR_PAD_M and abs(_bearings(head, ahead)[0]) >= ANCHOR_YAW_SHARE * YAW):
        st['anchor'], st['jump'] = ahead or NOWHERE, True


def _explored(g, st, gz):
    """A look of the robot's exploring at gaze `gz`: its sectors told seen, and on to the next once this has had its looks."""
    _told_of(g, st, gz)
    e = st['explore']
    if e == CHOOSE:
        return
    e['looks'] += 1
    if e['looks'] >= e['need']:
        st['visited' if e['key'][0] == 'slot' else 'seen'].add(e['key'][1])
        st['explore'], st['jump'] = _next(g, st), True


def _next_point(st):
    """The point looked at held a look longer, or the next taken up."""
    st['held'] = (st['held'] + 1) % HELD
    if not st['held']:
        st['points'], st['jump'] = st['points'][1:], True


def asked(g, gz):
    """A look taken at gaze `gz` (`settled`): advance waypoint scans, alternate errand target fixation with
    way-lead or mid-cruise spatial glances, refresh free-walk floor anchors, or step unseen sector exploration."""
    st = laid(g)
    mine, turned = foot.footed(st, HELD)
    st['jump'] |= turned
    if mine:
        return
    if st['points']:
        _next_point(st)
    elif st['points'] is not None:          # the scan over: the looks since it
        st['held'] = st['held'] + 1
    elif st['way'] is not None or (st['fix'] is not None and (g.get('_errand') or {}).get('phase') == 'walk'):
        _glanced(g, st)
    elif st['anchor'] is not None:
        _reanchored(g, st)
    elif st['fix'] is None and st['explore'] is not None:
        _explored(g, st, gz)


def _over(g, **told):
    """Reset exploration and floor anchor in `laid(g)` and apply errand gaze fields `told`."""
    head = head_pose(g)
    laid(g).update(dict(points=None, held=0, explore=None, jump=True, way=None, lead=0.0, ground=None, anchor=None,
                         heading=heading_of(head)), **told)


def scan(g, points):
    """The robot's eyes on each of `points` [(x, y, z)] in turn, HELD looks each (`asked`), its exploring
    over."""
    _over(g, points=tuple(tuple(map(float, p)) for p in points), fix=None)


def scanned(g):
    """Whether the robot's eyes looked at each place told (`scan`), and a look on: their things its own."""
    st = g.get('_gaze') or {}
    return st.get('points') == () and st['held'] >= 1


def fix(g, point, way=None, lead=0.0):
    """Hold gaze on world `point` (x, y, z) and alternate `HELD` looks along `way` `lead` s ahead (`_ahead`)."""
    np = numpy_once()
    _over(g, fix=tuple(map(float, point)), lead=float(lead),
          way=None if way is None or len(way) < 2 else np.array(np.asarray(way, float)[:, :4]))


def rest(g):
    """The robot's gaze let go: its eyes at rest and held there till it stands somewhere new (`arrived`)."""
    _over(g, fix=None)


def dropped(g):
    """The robot's gaze let go where an errand held it - on its dock, in a scan or past one - as another's word drops
    that errand: left held, the robot's eyes stayed on the dock and never looked where a key took it."""
    st = g.get('_gaze')
    if st is not None and (st['points'] is not None or st['fix'] is not None):
        rest(g)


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
    """{side: (across, down) rad} calibrated gimbal angles after play for gaze `gz` (`sight_eyes.Eyes.stereo`)."""
    st = laid(g)
    was = st.get('gimbals') or {s: (0.0, 0.0) for s in ('left', 'right')}
    st['gimbals'] = {s: gimbal.played(was[s], gimbal.angles(s, gz, True), s, True) for s in ('left', 'right')}
    return st['gimbals']
