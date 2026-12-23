"""What each mounted joint bears through one scenario, its outer segment's frame: `legload.py --all`'s.

    row = legload_borne.borne('hop_down')       # {name, stood, fell_at, weight, hips, feet, joint: {force, moment, ..}}
"""
from typing import Any

import numpy as np

from machine import blas

#: The cells a hip's pose is told in, deg.
CELL_DEG = 5
#: The span a mount's load is meant over (22 Hz: a blow shorter counts by its impulse), how long a load is kept on
#: end to be a still one the robot's weight has to explain, and how long a scenario's start is left out of both -
#: its figure settling -, s.
MEAN_S, KEPT_S, SETTLE_S = 0.02, 1.0, 0.5
#: The segment past each joint, whose force from the segment before it is read (a side's where it has sides).
OUTER = {'knee': 'shank', 'elbow': 'forearm', 'hip_yaw': 'hip_yaw', 'hip_roll': 'hip_roll', 'hip': 'thigh',
         'spine_roll': 'spine_roll', 'spine': 'torso', 'neck': 'neck', 'head': 'head', 'shoulder': 'upper_arm'}


def _reach(m, d, body, joint):
    """How far the limb past `joint` reaches from its anchor, m: the farthest of its bodies' shapes, each by its
    bounding radius - as the scenario lays the robot."""
    far = 0.0
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        while b not in (0, body):
            b = int(m.body_parentid[b])
        if b == body:
            far = max(far, float(blas.norm(d.geom_xpos[g] - d.xanchor[joint])) + float(m.geom_rbound[g]))
    return far


def over(t, v, span, told):
    """(6,): the most `told` (a mean, a least) made of each of `v`'s columns (n, 6) over `span` s on end, its
    rows at `t` s."""
    if len(t) < 2:
        return np.zeros(6)
    wide = int(np.ceil(span / float(np.median(np.diff(t))))) + 1
    if len(t) < wide:
        return np.zeros(6)
    return told(np.lib.stride_tricks.sliding_window_view(v, wide, axis=0), axis=-1).max(axis=0)


def lasted(series, top):
    """How long, s, the value stayed above half its peak about the peak."""
    if not series or top <= 0.0:
        return 0.0
    t, v = np.array(series).T
    i = int(np.argmax(v))
    above = v >= 0.5 * top
    lo, hi = i, i
    while lo > 0 and above[lo - 1]:
        lo -= 1
    while hi < len(v) - 1 and above[hi + 1]:
        hi += 1
    return float(t[hi] - t[lo])


def _posed(m, d, joints):
    """[[deg a joint] a side] of `joints` [(name, 1 where the right's is mirrored to the left's)]."""
    return [[(mirror if turned else 1.0) * float(np.degrees(d.qpos[m.jnt_qposadr[m.joint(side + j).id]])) for j, turned in joints]
            for side, mirror in (('left_', 1.0), ('right_', -1.0))]


class _Borne:

    """A scenario's passes: each joint's force and moment, either side's most, its angle, and the hips' and feet's poses."""

    def __init__(self):
        self.rows, self.times, self.posed, self.footed = [], [], [], []
        self.series, self.angles, self.reach = {joint: [] for joint in OUTER}, {joint: [] for joint in OUTER}, {}
        self.weight = 0.0

    def _found(self, m, d):
        """The robot's mounted joints in its world, either side, how far the limb past each reaches, and what the robot weighs."""
        names = {m.body(b).name for b in range(m.nbody)}
        for joint, segment in OUTER.items():
            sides = [side for side in ('left_', 'right_') if side + segment in names] or ['']
            self.rows.append((joint, [(m.body(side + segment).id, m.joint(side + joint).id) for side in sides]))
            self.reach[joint] = max(_reach(m, d, b, j) for b, j in self.rows[-1][1])
        root = m.body_rootid[self.rows[0][1][0][0]]
        self.weight = float(m.body_subtreemass[root]) * float(blas.norm(m.opt.gravity))

    def note_pass(self, s):
        """A pass of the scenario's session."""
        import mujoco
        world = s.get('g', {}).get('world') if isinstance(s, dict) else None
        if world is None:
            return
        m, d = world.model, world.data
        if not self.rows:
            self._found(m, d)
        mujoco.mj_rnePostConstraint(m, d)  # pyright: ignore[reportAttributeAccessIssue]
        self.times.append(float(d.time))
        self.posed.append(_posed(m, d, (('hip', False), ('hip_roll', True), ('hip_yaw', True))))
        self.footed.append(_posed(m, d, (('ankle', False), ('ankle_roll', True), ('knee', False))))
        for joint, pairs in self.rows:
            six = np.zeros(6)
            for b, j in pairs:
                torque, force = d.cfrc_int[b, :3], d.cfrc_int[b, 3:]
                moment = torque + np.cross(d.subtree_com[m.body_rootid[b]] - d.xanchor[j], force)
                frame = d.xmat[b].reshape(3, 3)
                six = np.maximum(six, np.abs(np.concatenate([blas.mm(force, frame), blas.mm(moment, frame)])))
            self.series[joint].append(six)
            turns = [float(d.qpos[m.jnt_qposadr[j]]) for _b, j in pairs]
            self.angles[joint].append((min(turns), max(turns)))

    def joint_row(self, joint, t, upto, crash):
        """A joint's row: what it bore to pass `upto` of the passes at `t` s, and in those of its `crash`."""
        got, turned = np.array(self.series[joint]), np.array(self.angles[joint])
        v, late = got[:upto].reshape(-1, 6), t[:upto] >= SETTLE_S
        top = v.max(axis=0, initial=0.0)
        when = t[:upto][v.argmax(axis=0)] if len(v) else np.zeros(6)
        fell = got[crash].reshape(-1, 6)
        return {'force': np.round(top[:3], 1).tolist(), 'moment': np.round(top[3:], 1).tolist(),
                'at': np.round(when, 3).tolist(),
                'turned': np.round(np.degrees([np.min(turned[:upto, 0], initial=0.0), np.max(turned[:upto, 1], initial=0.0)]),
                                   1).tolist(),
                'lasted': [round(lasted(list(zip(t[:upto], v[:, k])), float(top[k])), 4) for k in range(6)],
                'mean': np.round(over(t[:upto][late], v[late], MEAN_S, np.mean), 1).tolist(),
                'kept': np.round(over(t[:upto][late], v[late], KEPT_S, np.min), 1).tolist(),
                'crash': np.round(over(t[crash], fell, MEAN_S, np.mean), 1).tolist(),
                'pinned': np.round(over(t[crash], fell, KEPT_S, np.min), 1).tolist(),
                'reach': round(self.reach.get(joint, 0.0), 3)}


def borne(name) -> dict[str, Any]:
    """{name, stood, fell_at, joint: {force, moment: [x, y, z] the most of each, N and N m, at: [six] s when,
    lasted: [six] s above half that most, turned: [least, most] deg its angle went}}: every mounted joint's
    (OUTER) through one scenario, either side, in its outer segment's frame at its anchor - up to the robot's
    fall where it fell; hips: [[pitch, roll, yaw]] the cells of CELL_DEG a hip was posed in, the right's mirrored
    to the left's; feet: [[pitch, roll, knee]] the cells an ankle was posed in with its knee, likewise."""
    from tools.sim import scenarios
    run = _Borne()
    told: dict[str, Any] = scenarios.ran(name, laid=run.note_pass)
    fell = told.get('fell_at')
    t = np.array(run.times)
    upto = int(np.searchsorted(t, fell)) if fell is not None else len(t)
    crash = slice(upto, max(upto, int(np.argmax(t)) + 1 if len(t) else 0))   # from its fall on, the run's own passes
    out = {'name': name, 'stood': bool(told.get('stood')), 'fell_at': fell, 'weight': round(run.weight, 1)}
    for key, posed in (('hips', run.posed), ('feet', run.footed)):
        cells = np.unique(np.floor(np.array(posed)[:upto].reshape(-1, 3) / CELL_DEG).astype(int), axis=0)
        out[key] = (cells * CELL_DEG).tolist()
    out.update({joint: run.joint_row(joint, t, upto, crash) for joint in OUTER})
    return out
