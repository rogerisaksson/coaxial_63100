"""Pre-dock checkpoint scenario evaluators for parallel motor engram Monte Carlo sweeps."""
import math
import os

#: The steps (1 ms) a scene takes to its checkpoint: walked toward the lodge's chair and stopped there, walked into a
#: turn, stood for the rest.
APPROACHED, STOPPED, WALKED, STOOD = 600, 300, 950, 400
#: A hand's jerk: its place's mean over this many steps, the percentile it is told by.
JERK_STEPS, JERK_PERCENTILE = 20, 99
#: How long a sit may take, at a chair behind the robot and in the lodge, and a crouch down, s.
SIT_S, LODGE_SIT_S, CROUCH_S = 14.0, 18.0, 3.6
#: A sit is held with the pelvis this far in from the seat's front, m, this share of the robot's weight on the seat, and
#: its joints under this, rad/s; the robot has risen with this share on its soles, and out of a crouch to this of its height.
SEAT_IN_M, SEATED, SPASM_RAD_S, RISEN, RECOVERED = 0.18, 0.85, 1.8, 0.85, 0.88
#: What a unit's distance from the take costs a score's logarithm: a sit's, a lie's and a turn's; a crouch's.
FAR_COST, CROUCH_FAR_COST = 0.08, 0.20
#: A seat's depth past this was never read, m.
UNREAD_M = 9.0


def worker_init():
    """Pin single-threaded BLAS and deterministic kernels in each worker subprocess."""
    from tools.dev import arithmetic
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    arithmetic.hold()

SCENES = {
    'chair_dock': {'task': 'chair', 'world_scene': 'chair_behind', 'room': 0.0, 'stunt': 'stand_to_sit'},
    'chair_low_dock': {'task': 'chair', 'world_scene': 'chair_low_behind', 'room': 0.0, 'stunt': 'stand_to_sit'},
    'lodge_chair_dock': {'task': 'chair', 'world_scene': 'lodge', 'room': 1.0, 'stunt': 'stand_to_sit'},
    'bed_dock': {'task': 'bed', 'world_scene': 'bed_foot_behind', 'room': 0.0, 'stunt': 'lying_down_from_sitting'},
    'crouch_dock': {'task': 'crouch', 'world_scene': 'flat', 'room': 0.0, 'stunt': 'crouching_down'},
    'turn_dock': {'task': 'turn', 'world_scene': 'flat', 'room': 0.0, 'stunt': 'left_turn'},
}


def chair_geom(m, scene_name):
    """Return `(geom_id, geom_name)` for the target chair seat in `scene_name`."""
    explicit = {'chair_dock': 'chair_seat', 'chair_low_dock': 'chair_low_seat'}.get(scene_name)
    if explicit is not None:
        return m.geom(explicit).id, explicit
    for g in range(m.ngeom):
        name = m.geom(g).name or ''
        if 'chair' in name and 'seat' in name:
            return g, name
    for g in range(m.ngeom):
        name = m.geom(g).name or ''
        if 'chair' in name:
            return g, name
    raise KeyError('no chair geom found for %s' % scene_name)


def apply_wobble(world, wobble):
    """Apply yaw perturbation `wobble` rad to the robot pelvis in `world` before branching."""
    if not wobble:
        return
    d = world.data
    q = d.qpos[3:7].copy()
    cw, sw = math.cos(0.5 * wobble), math.sin(0.5 * wobble)
    d.qpos[3:7] = (q[0] * cw - q[2] * sw, q[1] * cw + q[3] * sw, q[2] * cw + q[0] * sw, q[3] * cw - q[1] * sw)
    world._mj.mj_forward(world.model, d)


def setup_checkpoint(scene_name, sight=False):
    """Initialize a session for `scene_name`, advance to pre-dock state, and return `(s, snap_or_none)`."""
    from machine.process import checkpoint, worker
    from machine.world import physics
    from tools.sim.player import STOP, WALK

    spec = SCENES[scene_name]
    physics.ROOM = float(spec['room'])
    physics.CAMERA = physics.SIGHT = float(bool(sight))
    s = worker.session()
    try:
        if sight:
            worker.readied(s)
        if not spec['room']:
            worker.apply(s, {'scenario': spec['world_scene']})
        if scene_name == 'lodge_chair_dock':
            worker.apply(s, {'heading': 1.0, 'twist': WALK})
            for _ in range(APPROACHED):
                worker.stepped(s)
            worker.apply(s, {'twist': STOP})
            for _ in range(STOPPED):
                worker.stepped(s)
        elif scene_name == 'turn_dock':
            worker.apply(s, {'say': 'walk'})
            for _ in range(WALKED):
                worker.stepped(s)
        else:
            for _ in range(STOOD):
                worker.stepped(s)
        return s, (None if sight else checkpoint.capture(s))
    except BaseException:
        worker.close_session(s)
        raise


def record_step(g, w, hands_id, rows, track, told_at, prev_at=None, *, jump=0.0, track_jump=False):
    """Append hand positions, throttled look rows, and optional move-entry handover jump."""
    import numpy as np
    from machine.senses import edge
    from tools.sim import look, scenarios
    if track_jump:
        p = g.get('played')
    if track_jump and p is not None and p.get('at') != prev_at and p.get('at') is not None:
        prev_at = p['at']
        jump = max(jump, float(np.max(np.abs(p['cmd'] - np.degrees(g['sense'][edge.Q])))))
    track.append(w.data.xpos[hands_id].ravel().tolist())
    if rows is not None and g['t'] - told_at >= 1.0 / look.RATE_HZ:
        told_at = g['t']
        rows.append(scenarios.row(g, w))
    return told_at, prev_at, jump


def prep_trial(s, combo, wobble):
    """Apply yaw wobble, hot-swap `combo`, and return `(g, w, m, d, hands_id)`."""
    from machine.process import engrams
    g = s['g']
    w = g['world']
    apply_wobble(w, wobble)
    for name in combo:
        if name:
            engrams.swap(g, name, s=s)
    m = w.model
    return g, w, m, w.data, [m.body('left_hand').id, m.body('right_hand').id]


def hand_jerk(track):
    """Compute 99th-percentile smoothed hand jerk magnitude (`m/s^3`) from 1 kHz `(left, right)` positions."""
    import numpy as np
    if len(track) < 100:
        return 0.0
    arr = np.asarray(track, float)
    w = JERK_STEPS
    best = 0.0
    for sl in (slice(0, 3), slice(3, 6)):
        p = arr[:, sl]
        sm = np.cumsum(p, axis=0)[w:] / w - np.cumsum(p, axis=0)[:-w] / w
        j = np.linalg.norm(np.diff(sm, n=3, axis=0), axis=1) / (0.001 ** 3)
        best = max(best, float(np.percentile(j, JERK_PERCENTILE)))
    return best


def _stunt_far_from_rows(rows, stunt_key, t0, t1):
    """Evaluate dynamic-similarity `stunts.far` distance against reference take `stunt_key`."""
    from tools.sim import staged, stunts
    ref = stunts.reference().get(stunt_key)
    if not ref or len(rows) < 6 or t1 <= t0 + 0.1:
        return math.nan
    sig = staged.STUNTS[stunt_key][4]
    moved = stunts.moved(rows, t0, t1)
    return float(stunts.far(moved, ref, sig))


def scored(reasons, far, cost=FAR_COST):
    """A trial's score, 100 as its take moved, less `cost` a unit of distance in its logarithm; 0 where it failed."""
    return round(100.0 * math.exp(-cost * max(0.0, far)) if (not reasons and not math.isnan(far)) else 0.0, 2)


def running(s):
    """Whether the robot of session `s` has neither fallen nor been laid anew."""
    return s['fallen_at'] is None and s['epoch'] == 0


class _Seat:

    """A chair's seat under the robot: how the chair tips, how far in the pelvis sits, what the seat and the soles bear, how
    fast the joints go while the sit is held."""

    def __init__(self, g, scene_name):
        import numpy as np
        from machine.body import figure
        from machine.law import modal
        self.g, self.w = g, g['world']
        m = self.w.model
        self.gid, _gname = chair_geom(m, scene_name)
        self.bid = int(m.geom_bodyid[self.gid])
        ids = lambda *names: {m.body(n).id for n in names}
        self.feet = ids('left_foot', 'left_toes', 'right_foot', 'right_toes')
        self.seat_parts = ids('pelvis', 'left_thigh', 'right_thigh')
        self.hands = ids('left_hand', 'left_fingers', 'right_hand', 'right_fingers')
        self.pelvis = m.body('pelvis').id
        self.dofs = [int(m.jnt_dofadr[m.joint(jn).id]) for jn in figure.JOINTS]
        self.weight, self.force = float(g['fr'][modal.WEIGHT]), np.zeros(6)
        self.tilt = self.qvel = self.soles = 0.0
        self.front = self.seat_up = math.inf

    def seat_turn(self):
        """The seat's turn, its tilt off level kept."""
        sR = self.w.data.geom_xmat[self.gid].reshape(3, 3)
        self.tilt = max(self.tilt, math.degrees(math.acos(max(-1.0, min(1.0, float(sR[1, 1]))))))
        return sR

    def _bears(self, i):
        """(what contact `i` lays on the soles from the floor, what on the seat from the robot), N."""
        m, d = self.w.model, self.w.data
        c = d.contact[i]
        b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
        other = self.seat_parts | self.feet | self.hands
        sole = b1 in self.feet and b2 not in other or b2 in self.feet and b1 not in other
        seat = b1 in self.seat_parts and b2 == self.bid or b2 in self.seat_parts and b1 == self.bid
        if not sole and not seat:
            return 0.0, 0.0
        self.w._mj.mj_contactForce(m, d, i, self.force)
        return (abs(float(self.force[0])) if sole else 0.0), (abs(float(self.force[0]) * float(c.frame[1])) if seat else 0.0)

    def note_hold(self, sR, late):
        """A moment of the hold: how far in the robot sits, what bears it, and, `late` enough, how fast its joints go."""
        import numpy as np
        from machine import blas
        m, d = self.w.model, self.w.data
        pel = blas.mm(sR.T, d.xpos[self.pelvis] - d.geom_xpos[self.gid])
        self.front = min(self.front, float(pel[2] + m.geom_size[self.gid][2]))
        soles_n = seat_up = 0.0
        for i in range(d.ncon):
            on_soles, on_seat = self._bears(i)
            soles_n, seat_up = soles_n + on_soles, seat_up + on_seat
        self.soles = max(self.soles, soles_n)
        self.seat_up = min(self.seat_up, seat_up / self.weight)
        if late:
            self.qvel = max(self.qvel, float(np.abs(d.qvel[self.dofs]).max()))

    def seat_faults(self):
        """What of the sit is past its bounds, in order."""
        return [name for name, past in (
            ('shallow_seat', self.front < SEAT_IN_M), ('foot_load', self.soles >= 1.5), ('low_seat_load', self.seat_up < SEATED),
            ('chair_tilt', self.tilt >= 6.0), ('spasm', self.qvel >= SPASM_RAD_S)) if past]


class _Moved:

    """A trial's hands' track and look rows as `record_step` keeps them, its programs' entries' jumps."""

    def __init__(self, g, w, hands_id):
        self.g, self.w, self.hands, self.rows, self.track = g, w, hands_id, [], []
        self.told_at, self.entered, self.jump = -math.inf, None, 0.0

    def note_pass(self, rows=True):
        """The pass just stepped, its look row kept where `rows`."""
        self.told_at, self.entered, self.jump = record_step(
            self.g, self.w, self.hands, self.rows if rows else None, self.track, self.told_at, self.entered, jump=self.jump,
            track_jump=True)


def _sat_down(s, seat, moved, max_s):
    """The robot stepped till its sit is held 2.5 s, or for `max_s`, or to its fall: when the hold began, None where none."""
    from machine.process import sprung, worker
    g, t0, t_hold, hold_s = s['g'], float(s['g']['t']), None, 2.5
    while g['t'] < t0 + max_s and running(s):
        worker.stepped(s)
        moved.note_pass()
        sR = seat.seat_turn()
        if t_hold is None and sprung.doing(g) == 'seated' and g.get('played') is None:
            t_hold = float(g['t'])
        if t_hold is None:
            continue
        if g['t'] >= t_hold + hold_s:
            break
        if g['n'] % 10 == 0:
            seat.note_hold(sR, g['t'] >= t_hold + 0.5)
    return t_hold


def _rose_up(s, seat, moved):
    """The rise said and stepped: whether the robot stood on its soles within 10 s."""
    from machine.process import sprung, worker
    g = s['g']
    worker.apply(s, {'say': 'rise_chair'})
    t_r0 = float(g['t'])
    while g['t'] < t_r0 + 10.0 and running(s):
        worker.stepped(s)
        moved.note_pass(rows=False)
        seat.seat_turn()
        if (sprung.doing(g) in ('stand', 'rest') and g.get('played') is None and g['t'] >= t_r0 + 1.0
                and sum(g['loads']) / seat.weight >= RISEN):
            return True
    return False


def eval_chair(s, scene_name, combo, wobble):
    """Run one pre-dock chair trial (`mount` x `dismount`) and return metrics plus world verdict."""
    from machine.process import worker

    g, w, _m, _d, hands_id = prep_trial(s, combo, wobble)
    seat, moved, t0 = _Seat(g, scene_name), _Moved(g, w, hands_id), float(g['t'])
    worker.apply(s, {'say': 'sit_chair'})
    t_hold = _sat_down(s, seat, moved, SIT_S if scene_name != 'lodge_chair_dock' else LODGE_SIT_S)
    t_sit_end = float(g['t'])
    rose_ok = s['fallen_at'] is None and t_hold is not None and _rose_up(s, seat, moved)

    reasons = (([] if running(s) else ['fell']) + (['no_hold'] if t_hold is None else []) + seat.seat_faults()
               + ([] if rose_ok else ['rise_failed']))
    far_sit = _stunt_far_from_rows(moved.rows, 'stand_to_sit', t0, t_sit_end)
    return {
        'ok': not reasons, 'reasons': reasons, 'stunt_far': far_sit, 'score': scored(reasons, far_sit),
        'handover_deg': moved.jump, 'jerk': hand_jerk(moved.track),
        'seat_depth_m': round(float(seat.front if seat.front < UNREAD_M else -1.0), 3),
        'chair_tilt_deg': round(seat.tilt, 2),
    }


def eval_bed(s, combo, wobble):
    """Run one pre-dock bed trial and grade bed bearing, alignment, jerk, and mocap similarity."""
    import numpy as np
    from machine.law import modal
    from machine.process import worker
    from machine.senses import edge
    from tools.sim import scenarios

    g, w, m, d, hands_id = prep_trial(s, combo, wobble)
    robot_own = np.array([edge.rooted(m, b, w.pelvis) for b in range(m.nbody)], int)
    robot_own[[m.body(n).id for n in edge.INSOLES]] = 2
    kinds = {m.body(n).id: k for n, k in scenarios.BEARS.items()}
    force, moved, t0 = np.zeros(6), _Moved(g, w, hands_id), float(g['t'])
    worker.apply(s, {'say': 'lie_bed'})
    bore_bed, ended_bed, ended_soles = 0.0, 0.0, 0.0
    while g['t'] < t0 + 15.0 and running(s):
        worker.stepped(s)
        moved.note_pass()
        if g['n'] % 10 != 0:
            continue
        now, _ = scenarios.borne(w, robot_own, kinds, force)
        ended_bed, ended_soles = now.get('bed', 0.0), now.get('soles', 0.0)
        if ended_bed > ended_soles:
            bore_bed += 0.01
    qw, qx, qy, qz = (float(v) for v in d.qpos[3:7])
    rolled = abs(math.degrees(math.atan2(2.0 * (qw * qz + qx * qy),
                                         math.hypot(1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qz - qw * qy)))))
    reasons = [name for name, past in (
        ('fell', not running(s)), ('insufficient_bed_hold', bore_bed < scenarios.HELD_S),
        ('not_lain_on_bed', ended_bed <= ended_soles), ('excess_roll', rolled > math.degrees(modal.LIST_RAD))) if past]
    far_bed = _stunt_far_from_rows(moved.rows, 'lying_down_from_sitting', t0, float(g['t']))
    return {
        'ok': not reasons, 'reasons': reasons, 'stunt_far': far_bed, 'score': scored(reasons, far_bed),
        'handover_deg': moved.jump, 'jerk': hand_jerk(moved.track),
        'bed_bore_s': round(bore_bed, 2), 'rolled_deg': round(rolled, 1),
    }


def eval_crouch(s, combo, wobble):
    """Run one crouch-down -> crouch-up combinatorial trial against mocap crouch stunts."""
    from machine.process import engrams, worker

    g, w, _m, d, hands_id = prep_trial(s, combo, wobble)
    down_slot = engrams.get(combo[0]).slot
    up_slot = engrams.get(combo[1]).slot
    y0 = y_min = float(d.qpos[1])
    rows, track, told_at, t0 = [], [], -math.inf, float(g['t'])

    worker.apply(s, {'say': down_slot})
    while g['t'] < t0 + CROUCH_S and s['fallen_at'] is None and s['epoch'] == 0:
        worker.stepped(s)
        y_min = min(y_min, float(d.qpos[1]))
        told_at, _, _ = record_step(g, w, hands_id, rows, track, told_at)
    t_mid = float(g['t'])
    if s['fallen_at'] is None and s['epoch'] == 0:
        worker.apply(s, {'say': up_slot})
        while g['t'] < t_mid + 4.0 and s['fallen_at'] is None and s['epoch'] == 0:
            worker.stepped(s)
            told_at, _, _ = record_step(g, w, hands_id, rows, track, told_at)

    drop = y0 - y_min
    recovered = float(d.qpos[1]) >= RECOVERED * y0
    reasons = []
    if s['fallen_at'] is not None or s['epoch'] != 0:
        reasons.append('fell')
    if drop < 0.10:
        reasons.append('shallow_crouch')
    if not recovered:
        reasons.append('incomplete_rise')
    far_crouch = _stunt_far_from_rows(rows, 'crouching_down', t0, t_mid)
    return {
        'ok': not reasons, 'reasons': reasons, 'stunt_far': far_crouch, 'score': scored(reasons, far_crouch, CROUCH_FAR_COST),
        'handover_deg': 0.0, 'jerk': hand_jerk(track), 'drop_m': round(drop, 3),
    }


def eval_turn(s, combo, wobble):
    """Run one turn-left combinatorial trial against `left_turn` mocap take."""
    from machine.process import engrams, worker

    g, w, _m, _d, hands_id = prep_trial(s, combo, wobble)
    slot = engrams.get(combo[0]).slot
    yaw0, t0 = float(g['heading']), float(g['t'])
    rows, track, told_at = [], [], -math.inf

    worker.apply(s, {'say': slot})
    while g['t'] < t0 + 2.5 and s['fallen_at'] is None and s['epoch'] == 0:
        worker.stepped(s)
        told_at, _, _ = record_step(g, w, hands_id, rows, track, told_at)
    dyaw = math.degrees(float(g['heading']) - yaw0)
    reasons = []
    if s['fallen_at'] is not None or s['epoch'] != 0:
        reasons.append('fell')
    if abs(dyaw) < 15.0:
        reasons.append('insufficient_turn')
    far_turn = _stunt_far_from_rows(rows, 'left_turn', t0, float(g['t']))
    return {
        'ok': not reasons, 'reasons': reasons, 'stunt_far': far_turn, 'score': scored(reasons, far_turn),
        'handover_deg': 0.0, 'jerk': hand_jerk(track), 'dyaw_deg': round(dyaw, 1),
    }
