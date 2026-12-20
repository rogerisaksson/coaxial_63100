"""The lazy crab up a bed from its end, a regime of `tools/sim/puppet.py`'s: sit, crab, lie.

    python tools/sim/puppet.py crab --scene bed_foot_behind --say lie_bed --trunk 55 --gain 30
"""
from tools.sim.puppet import JI, SIDES, Regime, Scene, both, side

#: How long a phase lasts at the least, s: the sit, the hands behind, the lean, a leg's fold, the pelvis set down, the
#: heels drawn in, the lie, the legs straight; and a push, or a plant that bears nothing, at the most.
SIT_S, HANDS_S, LEAN_S, FOLD_S, SETDOWN_S, DRAW_S, LIE_S, STRAIGHT_S, LATEST_S = 0.35, 0.3, 0.4, 0.35, 0.2, 0.3, 0.4, 1.2, 0.8
#: A heel is down where its foot bears this, N; hands that bear less are set again, N.
FOOT_N, HANDS_N = 40.0, 25.0
#: A heel this far past the furniture's end is on it, m; one short of that is lifted again.
OVER_M = 0.05
#: The hip a heel is set down by, deg, and how fast, deg/s; the hip the heels are drawn in by; the knee's most as the
#: pelvis is set down; how much further behind the hands are set again, deg.
SET_HIP, SET_DEG_S, DRAW_HIP, KNEE_DEG, BEHIND_DEG = -80.0, 40.0, -112.0, 135.0, 5.0
#: The lie: the hip and the elbow it reclines by, deg, the hip's and the shoulder's speed, deg/s.
RECLINE_HIP, RECLINE_ELBOW, RECLINE_HIP_DEG_S, RECLINE_ARM_DEG_S = -40.0, 5.0, 75.0, 45.0
#: The legs straightened: the hip's and the knee's speed, deg/s.
STRAIGHT_HIP_DEG_S, STRAIGHT_KNEE_DEG_S = 40.0, 150.0


class Crab(Regime):
    """The lazy crab from the robot's sit at the furniture's end: the hands behind, the trunk held `trunk` deg by
    the anchored hips (`gain`), a leg at a time up and over the edge, the heels set by their felt load, the push
    sized to `mark` m along, the lie with the heels lifted."""
    first = 'sit'
    scene: Scene

    def __init__(self, trunk=55.0, gain=30.0, mark=-0.65, up_hip=-103.0, fold_knee=160.0, hands=-45.0, push_knee=100.0,
                 **params):
        super().__init__(trunk=trunk, gain=gain, mark=mark, up_hip=up_hip, fold_knee=fold_knee, hands=hands,
                         push_knee=push_knee, **params)
        self.strokes, self.retry = 0, {s: 0 for s in SIDES}
        self.end_at = None

    def trunk(self, legs, sense):
        self.hold([s + '_hip' for s in legs], self.params['trunk'] - sense['trunk'], self.params['gain'], sense['dt'])

    def p_sit(self, el, sense):
        self.set(**both(hip=-80.0, shoulder=self.params['hands'], elbow=60.0))
        return 'hands' if el > SIT_S else None

    def p_hands(self, el, sense):
        self.set(**both(elbow=0.0, hip=-70.0))
        return 'lean' if el > HANDS_S else None

    def p_lean(self, el, sense):
        self.trunk(SIDES, sense)
        return 'lift_left' if el > LEAN_S and abs(self.params['trunk'] - sense['trunk']) < 6.0 else None

    def _leg(self, phase, el, sense):
        step, s = phase.split('_')
        other = 'right' if s == 'left' else 'left'
        p = self.params
        if step == 'lift':
            self.set(**side(s, hip=p['up_hip'], knee=30.0))
            self.trunk((other,), sense)
            return 'fold_' + s if el > 0.5 else None
        if step == 'fold':
            self.set(**side(s, knee=p['fold_knee'], hip_roll=0.0, hip_yaw=0.0))
            self.trunk((other,), sense)
            return 'set_' + s if el > FOLD_S else None
        self.ramp(s + '_hip', SET_HIP, SET_DEG_S, sense['dt'])
        self.trunk((other,), sense)
        if sense[s + '_foot'] >= FOOT_N or el > 1.0:
            if self.end_at is not None and self.scene.along(s + '_foot') < self.end_at + OVER_M and self.retry[s] < 2:
                self.retry[s] += 1
                return 'lift_' + s
            return 'lift_right' if s == 'left' else 'push'
        return None

    def __getattr__(self, name):
        if name.startswith('p_') and name[2:].split('_')[0] in ('lift', 'fold', 'set') and name.count('_') == 2:
            return lambda el, sense: self._leg(name[2:], el, sense)
        raise AttributeError(name)

    def p_push(self, el, sense):
        for s in SIDES:
            self.ramp(s + '_knee', self.params['push_knee'], 100.0, sense['dt'])
        self.trunk(SIDES, sense)
        done = sense['pelvis'] >= self.params['mark'] or self.cmd[JI['left_knee']] <= self.params['push_knee']
        return 'setdown' if done or el > LATEST_S else None

    def p_setdown(self, el, sense):
        self.set(**both(knee=min(KNEE_DEG, float(self.cmd[JI['left_knee']]) + 15.0)))
        self.trunk(SIDES, sense)
        if el > SETDOWN_S:
            self.strokes += 1
            if sense['pelvis'] >= self.params['mark'] or self.strokes >= 6:
                return 'lie'
            return 'rehand' if sense['hands'] < HANDS_N else 'draw'
        return None

    def p_rehand(self, el, sense):
        self.set(**both(shoulder=self.params['hands'] - BEHIND_DEG, elbow=60.0))
        self.trunk(SIDES, sense)
        return 'replant' if el > 0.25 else None

    def p_replant(self, el, sense):
        self.set(**both(elbow=0.0))
        self.trunk(SIDES, sense)
        return 'draw' if el > 0.25 else None

    def p_draw(self, el, sense):
        self.set(**both(knee=self.params['fold_knee']))
        for s in SIDES:
            self.ramp(s + '_hip', DRAW_HIP, 60.0, sense['dt'])
        return 'plant' if el > DRAW_S else None

    def p_plant(self, el, sense):
        for s in SIDES:
            self.ramp(s + '_hip', SET_HIP, SET_DEG_S, sense['dt'])
        return 'push' if (sense['left_foot'] >= FOOT_N and sense['right_foot'] >= FOOT_N) or el > LATEST_S else None

    def p_lie(self, el, sense):
        self.set(**both(knee=self.params['fold_knee'], hip=-115.0))
        return 'recline' if el > LIE_S else None

    def p_recline(self, el, sense):
        for s in SIDES:
            self.ramp(s + '_hip', RECLINE_HIP, RECLINE_HIP_DEG_S, sense['dt'])
            self.ramp(s + '_shoulder', 0.0, RECLINE_ARM_DEG_S, sense['dt'])
            self.ramp(s + '_elbow', RECLINE_ELBOW, 60.0, sense['dt'])
        return 'straight' if el > 1.0 else None

    def p_straight(self, el, sense):
        for s in SIDES:
            self.ramp(s + '_hip', -3.0, STRAIGHT_HIP_DEG_S, sense['dt'])
            self.ramp(s + '_knee', 6.0, STRAIGHT_KNEE_DEG_S, sense['dt'])
        self.set(spine=0.0, waist=0.0, neck=0.0)
        return 'end' if el > STRAIGHT_S else None
