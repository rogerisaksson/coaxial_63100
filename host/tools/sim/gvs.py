#!/usr/bin/env python3
"""Invariant kinematic evaluation and CI guillotine on SO(3).

    python host/tools/sim/gvs.py --eval               # evaluate simulated walk against mocap
    python host/tools/sim/gvs.py --record RECORD.csv  # evaluate recorded walk against mocap
    python host/tools/sim/gvs.py TAKE.fbx [REF.fbx]   # evaluate FBX take against reference

Hof's scaling eliminates M, L0, g: tau = t/sqrt(L0/g), r* = r/L0, v* = v/sqrt(g*L0).
Synchronization uses strictly forward Capture Point progression xi* = c*_along + v*_along.
Geodesic distance on SO(3): Delta theta_i = arccos((tr(R_ref,i^T R_rob,i) - 1) / 2).
"""
import argparse
import math
import os
import sys

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np

from machine.body import figure
from tools.sim import fbx, gvs_so3 as _so3, normal

EVAL_JOINTS, GATE_BOUNDS = _so3.EVAL_JOINTS, _so3.GATE_BOUNDS
L0_DEFAULT, MASS_DEFAULT = _so3.L0_DEFAULT, _so3.MASS_DEFAULT
MAX_TOLERANCE_DEG, MAX_TOLERANCE_RAD = _so3.MAX_TOLERANCE_DEG, _so3.MAX_TOLERANCE_RAD
align_initial_phase, anatomical_frames = _so3.align_initial_phase, _so3.anatomical_frames
canonical_stride, capture_point = _so3.canonical_stride, _so3.capture_point
compute_gvs, extract_take_rotations = _so3.compute_gvs, _so3.extract_take_rotations
geodesic_distance_so3, hof_scaling = _so3.geodesic_distance_so3, _so3.hof_scaling
sample_rotations_at_phase = _so3.sample_rotations_at_phase
_frame_from_y, _norm, _robot_phase, _stride_pairs = (
    _so3.frame_from_y, _so3.norm, _so3.robot_phase, _so3.stride_pairs)

#: A first step aborted in place, shares of the leg: the foot's lift, its height down again, how far apart the feet then
#: are; the body's way on a landing is a step's past.
LIFTED, LANDED, IN_PLACE, STEPPED = 0.035, 0.012, 0.08, 0.12
#: How far the capture point goes, legs, before a start is committed to its walk.
COMMITTED = 0.35
#: The fewest samples a start's own signals are read over; the percentile a foot's clearance is told by.
ACTIVE_MIN, CLEAR_PERCENTILE = 20, 95
#: The fewest frames a walk is judged on.
FRAMES_MIN = 30


def _landed_apart(sig, clr_max, lifted, leg):
    """How far apart the ankles have come at the first landing past the first lift, in legs; inf where there is none."""
    if not len(lifted):
        return float('inf')
    k0 = int(lifted[0])
    landed = np.flatnonzero(clr_max[k0:] < LANDED * leg)
    if not len(landed):
        return float('inf')
    k_land = k0 + int(landed[0])
    sep_0 = float(sig['ankleLeft'][0] - sig['ankleRight'][0])
    return float(abs((sig['ankleLeft'][k_land] - sig['ankleRight'][k_land]) - sep_0) / leg)


def _first_step_star(times, joints_places, xi_star):
    """Dimensionless step length (ankle separation / L0) at the very first foot landing."""
    if not joints_places or 'LeftUpLeg' not in joints_places or len(times) < 10:
        return math.nan
    sig, rate, leg, _looped = normal.signals(times, joints_places)
    # Detect aborted first step in place: foot lifts > 3.5% L0 and lands back down (< 1.2% L0) with < 0.08 L0 separation
    ly = np.asarray(joints_places['LeftFoot'], float)[:, 1]
    ry = np.asarray(joints_places['RightFoot'], float)[:, 1]
    clr_max = np.maximum(ly - np.min(ly), ry - np.min(ry))
    lifted = np.flatnonzero(clr_max > LIFTED * leg)
    sep_land = _landed_apart(sig, clr_max, lifted, leg)
    if sep_land < IN_PLACE:
        return sep_land
    soft = 2 * max(1, int(rate / normal.SOFT_HZ)) + 1
    w = max(2, int(0.25 * rate))
    candidates = []
    for s, o in (('Left', 'Right'), ('Right', 'Left')):
        for idx in normal.peaks(normal.mean(sig['ankle' + s], soft), w):
            if idx < len(xi_star) and (xi_star[idx] - xi_star[0]) >= STEPPED and sig['ankle' + s][idx] > 0.01 * leg:
                step_val = float((sig['ankle' + s][idx] - sig['ankle' + o][idx]) / leg)
                candidates.append((idx, step_val))
    if not candidates:
        return math.nan
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]


def _signed_knee_min(sig, joints_places, mask):
    """Minimum signed sagittal knee flexion (deg) across both legs over `mask` (< 0 means hyperextended)."""
    side = sig['side'][:len(mask)]
    vals = []
    for s in ('Left', 'Right'):
        u1 = np.asarray(joints_places[s + 'Leg'], float) - np.asarray(joints_places[s + 'UpLeg'], float)
        u2 = np.asarray(joints_places[s + 'Foot'], float) - np.asarray(joints_places[s + 'Leg'], float)
        ang = np.degrees(np.arctan2((np.cross(u1, u2) * side).sum(1), (u1 * u2).sum(1)))
        vals.append(float(np.min(ang[mask])))
    return min(vals)


def _start_signals(times, joints_places, active, xi_star):
    """A start's joints as `capture_gates` judges them: its step, its walk's ratio, its arm, its heel, its knee and how
    unlike its feet lift; `active` the samples it walks in, nan what was never read."""
    if int(np.sum(active)) >= 60:
        t_act = np.asarray(times, float)[active]
        j_act = {k: (v[active] if isinstance(v, np.ndarray) and v.ndim >= 2 else v)
                 for k, v in joints_places.items()}
        meas = normal.measured(t_act, j_act)
    else:
        meas = normal.measured(times, joints_places)
    got = {'step_star': float(meas.get('step', math.nan)),
           'first_step_star': _first_step_star(times, joints_places, xi_star),
           'walk_ratio': float(meas.get('walk ratio', math.nan)), 'arm_deg': float(meas.get('arm', math.nan)),
           'heel_deg': float(meas.get('heel at lift', math.nan)), 'knee_min_deg': math.nan, 'lift_asym': math.nan}
    if len(times) < 10:
        return got
    sig, _r, _l, _lp = normal.signals(times, joints_places)
    if math.isnan(got['arm_deg']):
        got['arm_deg'] = float(max(np.ptp(sig['armLeft']), np.ptp(sig['armRight'])))
    act_m = active if int(np.sum(active)) >= ACTIVE_MIN else np.ones(len(times), dtype=bool)
    got['knee_min_deg'] = _signed_knee_min(sig, joints_places, act_m)
    ly = np.asarray(joints_places['LeftFoot'], float)[act_m, 1]
    ry = np.asarray(joints_places['RightFoot'], float)[act_m, 1]
    cl_l = float(np.percentile(ly - np.min(ly), CLEAR_PERCENTILE))
    cl_r = float(np.percentile(ry - np.min(ry), CLEAR_PERCENTILE))
    got['lift_asym'] = abs(cl_l - cl_r) / max(cl_l + cl_r, 1e-6)
    return got


def _violated(metrics, has_joints):
    """[(gate, its value, the bound it broke)] of `metrics`: one never read breaks its gate where joints were given."""
    violations = []
    for name, (lo, hi) in GATE_BOUNDS.items():
        val = metrics.get(name, math.nan)
        if val != val and has_joints:
            violations.append((name, -1.0, lo))
        elif val < lo or val > hi:
            violations.append((name, val, lo if val < lo else hi))
    return violations


def capture_gates(times, com_along, joints_places=None, leg=L0_DEFAULT, gps_rad=0.0):
    """Evaluate dimensionless ballistic capture dynamics & invariant gates.
    Returns (metrics_dict, violations_list)."""
    tau, xi_star = capture_point(times, com_along, leg=leg)
    dxi = np.gradient(xi_star, tau) if len(tau) > 2 else np.ones_like(tau)
    # Dimensionless time to commit to ballistic capture velocity (dxi/dtau >= 0.25) AND advance xi* by >= 0.35 L0
    committed = np.flatnonzero((dxi >= 0.25) & ((xi_star - xi_star[0]) >= COMMITTED))
    init_tau = float(tau[committed[0]] - tau[0]) if len(committed) else float(tau[-1] - tau[0]) + 10.0
    # After initial unweighting, fraction of samples where forward capture progression stalls
    active_start = tau[committed[0]] if len(committed) else (tau[0] + min(2.0, 0.25 * (tau[-1] - tau[0])))
    active = tau >= active_start
    stall_share = float(np.mean(dxi[active] <= 0.0)) if np.any(active) else 1.0
    has_joints = joints_places is not None and 'LeftUpLeg' in joints_places
    read = _start_signals(times, joints_places, active, xi_star) if has_joints else dict.fromkeys(
        ('step_star', 'first_step_star', 'walk_ratio', 'arm_deg', 'heel_deg', 'knee_min_deg', 'lift_asym'), math.nan)
    metrics = {
        'gps_deg': math.degrees(gps_rad),
        'step_star': read['step_star'],
        'first_step_star': read['first_step_star'],
        'walk_ratio': read['walk_ratio'],
        'stall_share': stall_share,
        'init_tau': init_tau,
        'arm_deg': read['arm_deg'],
        'heel_deg': read['heel_deg'],
        'knee_min_deg': read['knee_min_deg'],
        'lift_asym': read['lift_asym'],
    }
    return metrics, _violated(metrics, has_joints)


def sim_joints(frames_list):
    """Convert a sequence of `figure.frames` dicts into HumanIK `{joint: (N, 3)}` arrays."""
    out = {}
    for seg_name, *_rest in figure.SEGMENTS:
        b_name = fbx.bone(seg_name)
        out[b_name] = np.array([fr[seg_name][0] for fr in frames_list], float)
    return out


def _walked(g, until, first_at):
    """The gym `g` passed to `until` s or its fall: its (times, body frames) from `first_at` s, 60 a second."""
    from machine.errors import MachineError
    from machine.process import sprung
    world = g['world']
    d = world.data
    robot_times, frames_list = [], []
    dt_sample = 1.0 / 60.0
    last_sample = -1.0

    while g['t'] < until and sprung.tilt(g) <= sprung.DOWN_DEG and d.qpos[1] >= sprung.DOWN_M:
        try:
            sprung.passed(g)
        except MachineError:
            break
        t = g['t']
        if t >= first_at and t - last_sample >= dt_sample - 1e-9:
            last_sample = t
            robot_times.append(t)
            angles = {j_name: math.degrees(float(d.qpos[world.qadr[i]]))
                      for i, j_name in enumerate(figure.JOINTS)}
            q = d.qpos[3:7]
            pelvis_quat = figure.quat(float(q[0]), float(q[1]), float(q[2]), float(q[3]))
            frames_list.append(figure.frames(angles, tuple(float(x) for x in d.qpos[0:3]), pelvis_quat))
    return robot_times, frames_list


def evaluate_simulation(ref_path, duration=15.0, joints=EVAL_JOINTS, tolerance=MAX_TOLERANCE_RAD,
                        asked=None, text=None):
    """Run simulation on the latent loop from plan onset, evaluate against reference FBX take,
    execute CI guillotine check across both SO(3) GPS and ballistic initiation gates."""
    from machine.texts import ortho
    from machine.process import sprung
    from tools.sim import ortho as run
    ref_times, ref_joints, ref_rots = extract_take_rotations(ref_path)
    ref_com = ref_joints['Hips'][:, 2]

    asked = asked or ['%s@%g' % entry for entry in sprung.WALK]
    plan = run.planned(asked, text)
    g = sprung.laid(sprung.STACK_EVERY)
    for at, label, wire, names in sorted(plan, key=lambda item: item[0]):
        sprung.said(g, label, wire, names, at)
    first_at = min(item[0] for item in plan)
    walks = max(at + 1e-3 * (r[1] + r[2]) for at, _label, wire, _names in plan for r in ortho.rows(wire)
                if not (r[3] & ortho.REST))
    robot_times, frames_list = _walked(g, walks + duration, first_at)

    if len(robot_times) < FRAMES_MIN:
        sys.stderr.write("ERROR: Simulation did not generate enough walking frames!\n")
        return 1

    rob_joints = sim_joints(frames_list)
    robot_com, _v, robot_rots, leg = anatomical_frames(robot_times, rob_joints)
    gvs, gps = compute_gvs(ref_times, ref_com, ref_rots,
                           robot_times, robot_com, robot_rots,
                           joints=joints, leg=leg, ref_joints=ref_joints, rob_joints=rob_joints)
    metrics, violations = capture_gates(robot_times, robot_com, rob_joints, leg=leg, gps_rad=gps)
    return report_and_gate(gvs, gps, tolerance, metrics=metrics, violations=violations)


def evaluate_recording(record_path, ref_path, joints=EVAL_JOINTS, tolerance=MAX_TOLERANCE_RAD):
    """Evaluate recorded CSV telemetry against reference FBX take."""
    from tools.sim import tabular
    ref_times, ref_joints, ref_rots = extract_take_rotations(ref_path)
    ref_com = ref_joints['Hips'][:, 2]

    defaults = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0}
    cols = tabular.numeric_columns(record_path, ('t',) + tuple(defaults) + figure.JOINTS, defaults)
    robot_times = cols['t'].tolist()
    j_cols = [j for j in figure.JOINTS if j in cols]
    frames_list = [
        figure.frames({j: float(cols[j][i]) for j in j_cols},
                      (float(cols['x'][i]), float(cols['y'][i]), float(cols['z'][i])),
                      figure.quat(float(cols['qw'][i]), float(cols['qx'][i]),
                                  float(cols['qy'][i]), float(cols['qz'][i])))
        for i in range(len(robot_times))
    ]

    rob_joints = sim_joints(frames_list)
    robot_com, _v, robot_rots, leg = anatomical_frames(robot_times, rob_joints)
    gvs, gps = compute_gvs(ref_times, ref_com, ref_rots,
                           robot_times, robot_com, robot_rots,
                           joints=joints, leg=leg, ref_joints=ref_joints, rob_joints=rob_joints)
    metrics, violations = capture_gates(robot_times, robot_com, rob_joints, leg=leg, gps_rad=gps)
    return report_and_gate(gvs, gps, tolerance, metrics=metrics, violations=violations)


def _metrics_told(metrics):
    """Each metric of the walk beside the bounds it is held to."""
    print("-" * 60)
    for k in ('init_tau', 'first_step_star', 'step_star', 'walk_ratio', 'arm_deg', 'heel_deg',
              'knee_min_deg', 'lift_asym', 'stall_share'):
        if k in metrics:
            lo, hi = GATE_BOUNDS.get(k, (0.0, 0.0))
            val = metrics[k]
            v_str = f"{val:.3f}" if val == val else "NaN"
            print(f"{k:<20} {v_str:<15} [{lo:.2f} .. {hi:.2f}]")


def report_and_gate(gvs, gps, tolerance=MAX_TOLERANCE_RAD, metrics=None, violations=None):
    """Print GVS table, aggregate GPS, capture gates, and enforce the CI guillotine gate."""
    print("=" * 60)
    print("INVARIANT KINEMATIC EVALUATION (SO(3) LIE LOG MAP)")
    print("=" * 60)
    print(f"{'Joint':<20} {'GVS (rad)':<15} {'GVS (deg)':<15}")
    print("-" * 60)
    for joint, score in sorted(gvs.items()):
        print(f"{joint:<20} {score:<15.4f} {math.degrees(score):<15.2f}")
    print("-" * 60)
    print(f"{'GAIT PROFILE SCORE':<20} {gps:<15.4f} {math.degrees(gps):<15.2f}")
    print(f"{'MAX TOLERANCE':<20} {tolerance:<15.4f} {math.degrees(tolerance):<15.2f}")
    if metrics:
        _metrics_told(metrics)
    print("=" * 60)

    gate_fails = [v for v in (violations or ()) if v[0] != 'gps_deg']
    if not (gps > tolerance or gate_fails):
        print(f"\n[CI PASSED] GPS ({math.degrees(gps):.2f} deg) <= MAX_TOLERANCE ({math.degrees(tolerance):.2f} deg).")
        print("KINEMATIC CONVERGENCE CERTIFIED.\n")
        return 0
    if gps > tolerance:
        print(f"\n[CI GUILLOTINE TRIPPED] GPS ({math.degrees(gps):.2f} deg) > MAX_TOLERANCE ({math.degrees(tolerance):.2f} deg).")
    if gate_fails:
        print("\n[CI GUILLOTINE TRIPPED] INVARIANT GATES BROKEN: "
              + ", ".join(f"{n}={v:.2f} (bound {b:.2f})" for n, v, b in gate_fails))
    print("TERMINATING BUILD WITH STATUS 1.\n")
    return 1


DEFAULT_MOCAP = r"C:\sources\Projects\electronics\Mocaps\02-walkforward.fbx"
REF_DEFAULT = DEFAULT_MOCAP if os.path.isfile(DEFAULT_MOCAP) else os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'tests', 'takes', 'walk.fbx')


def main(argv=None):
    parser = argparse.ArgumentParser(description="Invariant Kinematic Evaluation & CI Guillotine on SO(3)")
    parser.add_argument('take', nargs='?', default=None, help="FBX take to evaluate")
    parser.add_argument('reference', nargs='?', default=REF_DEFAULT,
                        help=f"Reference normative mocap take (default: {REF_DEFAULT})")
    parser.add_argument('--eval', action='store_true', help="Run live simulation and evaluate against reference")
    parser.add_argument('--record', default=None, help="Path to telemetry recording CSV")
    parser.add_argument('--plan', nargs='*', default=None, help="Optional plan entries for --eval")
    parser.add_argument('--file', default=None, help="Optional Lisp file for --eval")
    parser.add_argument('--tolerance', type=float, default=MAX_TOLERANCE_DEG,
                        help=f"Max tolerance for GPS in degrees (default: {MAX_TOLERANCE_DEG})")
    parser.add_argument('--to', type=float, default=15.0, help="Simulation duration (s)")
    args = parser.parse_args(argv)

    tolerance_rad = math.radians(args.tolerance)
    text = None
    if args.file:
        with open(args.file, encoding='utf-8') as f:
            text = f.read()

    if args.eval:
        code = evaluate_simulation(args.reference, duration=args.to, tolerance=tolerance_rad,
                                   asked=args.plan, text=text)
        sys.exit(code)

    if args.record:
        code = evaluate_recording(args.record, args.reference, tolerance=tolerance_rad)
        sys.exit(code)

    if args.take:
        ref_times, ref_joints, ref_rots = extract_take_rotations(args.reference)
        tak_times, tak_joints, tak_rots = extract_take_rotations(args.take)
        ref_com = ref_joints['Hips'][:, 2]
        tak_com = tak_joints['Hips'][:, 2]
        gvs, gps = compute_gvs(ref_times, ref_com, ref_rots,
                               tak_times, tak_com, tak_rots,
                               ref_joints=ref_joints, rob_joints=tak_joints)
        code = report_and_gate(gvs, gps, tolerance_rad)
        sys.exit(code)

    parser.print_help()
    sys.exit(0)


if __name__ == '__main__':
    main()
