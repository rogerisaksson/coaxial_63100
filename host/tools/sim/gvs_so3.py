"""Hof dimensionless scaling, SO(3) anatomical frames, and phase-aligned GVS/GPS metrics."""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.body import figure
from machine.body.compile import G_M_S2 as G
from tools.sim import fbx, normal

L0_DEFAULT = figure.THIGH + figure.SHANK
MASS_DEFAULT = figure.MASS_KG
MAX_TOLERANCE_DEG = 15.0
MAX_TOLERANCE_RAD = math.radians(MAX_TOLERANCE_DEG)
EVAL_JOINTS = ('Hips', 'LeftUpLeg', 'LeftLeg', 'LeftFoot', 'RightUpLeg', 'RightLeg', 'RightFoot')
#: What a start of a walk must lie within, least and greatest: its stride in Hof's units, its joints in degrees.
GATE_BOUNDS = {
    'gps_deg': (0.0, MAX_TOLERANCE_DEG),
    'step_star': (0.45, 0.95),
    'first_step_star': (0.25, 0.95),
    'walk_ratio': (1.00, 1.85),
    'stall_share': (0.0, 0.15),
    'init_tau': (0.0, 6.5),
    'arm_deg': (15.0, 65.0),
    'heel_deg': (20.0, 65.0),
    'knee_min_deg': (-0.5, 35.0),
    'lift_asym': (0.0, 0.12),
}
#: How much of a walk its way's speed is meaned over, s.
SPEED_S = 0.04
#: On a belt: a foot stands where it goes back faster than this share of its fastest.
BELT_STANCE = 0.2
#: A foot without a toe in a take is this long, m; it stands flat in the lowest of this percentile of its ankle's heights.
TOE_M, LOW_PERCENTILE = 0.15, 35
#: A stride by autocorrelation: a period past this, s, is two where its half's is this share of its own.
TWO_S, HALF_SHARE = 1.4, 0.7
#: A steady stride: between these shares of the period, the other foot down between these of it, the pelvis turned less
#: than this, deg.
STRIDE_FROM, STRIDE_TO, OTHER_FROM, OTHER_TO, TURNED_DEG = 0.65, 1.35, 0.32, 0.68, 30.0
#: The reference take's own stride, its frames, and how many the take has.
TAKE_STRIDE, TAKE_FRAMES = (143, 213), 355


def hof_scaling(mass=MASS_DEFAULT, leg=L0_DEFAULT, g=G):
    """Hof's dimensionless scaling factors (t0, v0, f0, tau0, om0)."""
    return {'t0': math.sqrt(leg / g), 'v0': math.sqrt(g * leg), 'f0': mass * g,
            'tau0': mass * g * leg, 'om0': math.sqrt(g / leg), 'mass': mass, 'leg': leg, 'g': g}


def capture_point(times, com_along, vcom_along=None, leg=L0_DEFAULT, g=G):
    """Dimensionless forward Capture Point progression xi* = c*_along + v*_along."""
    times, com = np.asarray(times, float), np.asarray(com_along, float)
    s = hof_scaling(leg=leg, g=g)
    tau, c_star = times / s['t0'], com / s['leg']
    if vcom_along is not None:
        v_star = np.asarray(vcom_along, float) / s['v0']
        return tau, c_star + v_star
    v_star = np.gradient(c_star, tau) if len(tau) > 1 else np.zeros_like(c_star)
    if len(tau) <= 10:
        return tau, c_star + v_star
    win = 2 * max(1, int(SPEED_S / max(float(np.median(np.diff(times))), 1e-4))) + 1
    if win > 3 and len(v_star) > win:
        v_star = normal.mean(v_star, win)
    return tau, c_star + v_star


def geodesic_distance_so3(r1, r2):
    """Geodesic distance on SO(3): arccos(clip((tr(R1^T R2) - 1) / 2, -1, 1))."""
    r1, r2 = np.asarray(r1, float), np.asarray(r2, float)
    if r1.ndim == 2:
        return float(np.arccos(np.clip((np.trace(blas.mm(r1.T, r2)) - 1.0) / 2.0, -1.0, 1.0)))
    tr = np.trace(blas.einsum('nij,njk->nik', np.transpose(r1, (0, 2, 1)), r2), axis1=1, axis2=2)
    return np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0))


def norm(v):
    """Row-wise unit vectors of (N, 3) array `v`."""
    return v / np.maximum(1e-12, np.linalg.norm(v, axis=1, keepdims=True))


def frame_from_y(x_ref, y_axis):
    """Right-handed orthonormal (N, 3, 3) SO(3) matrices from longitudinal `y_axis` and `x_ref`."""
    y = norm(y_axis)
    z = norm(np.cross(x_ref, y))
    x = norm(np.cross(y, z))
    return np.stack([x, y, z], axis=-1)


def _foot(f_vec, height):
    """A foot's frames by its way `f_vec` in the path's, off its own flat: how it lies while its ankle's `height` is
    lowest."""
    pitch = np.arcsin(np.clip(f_vec[:, 1], -1.0, 1.0))
    low_mask = height <= np.percentile(height, LOW_PERCENTILE)
    flat_pitch = float(np.median(pitch[low_mask])) if np.any(low_mask) else float(np.median(pitch))
    flat_yaw = float(np.median(f_vec[low_mask, 0])) if np.any(low_mask) else float(np.median(f_vec[:, 0]))
    dp, dyaw = pitch - flat_pitch, f_vec[:, 0] - flat_yaw
    z_foot = norm(np.stack([dyaw, np.sin(dp), np.cos(dp)], axis=1))
    x_foot = norm(np.cross(np.broadcast_to(np.array([0.0, 1.0, 0.0]), f_vec.shape), z_foot))
    y_foot = norm(np.cross(z_foot, x_foot))
    return np.stack([x_foot, y_foot, z_foot], axis=-1)


def anatomical_frames(times, joints_places):
    """Build rig-invariant intrinsic anatomical SO(3) frames in the walker's path frame,
    along with path-integrated CoM progression `com_along` (m) and `leg` length L0 (m)."""
    t = np.asarray(times, float)
    rate = (len(t) - 1) / max(t[-1] - t[0], 1e-6) if len(t) > 1 else 60.0
    up = np.broadcast_to(np.array([0.0, 1.0, 0.0]), (len(t), 3))
    l_hip = np.asarray(joints_places['LeftUpLeg'], float)
    r_hip = np.asarray(joints_places['RightUpLeg'], float)
    hips, mid = l_hip - r_hip, 0.5 * (l_hip + r_hip)
    flat = norm(hips * np.array([1.0, 0.0, 1.0]))
    side = norm(normal.mean(flat, 2 * max(1, int(normal.PATH_S * rate)) + 1))
    ahead = norm(np.cross(side, up))
    toed = 'LeftToeBase' in joints_places and 'LeftFoot' in joints_places
    foot_dir = (np.asarray(joints_places['LeftToeBase'], float) - np.asarray(joints_places['LeftFoot'], float) if toed
                else ahead)                              # no toe told: ahead stands as it is
    if (foot_dir * ahead).sum() < 0.0:
        ahead, side = -ahead, -side
    path_rot = np.stack([side, up, ahead], axis=-1)  # (N, 3, 3): local -> world

    def in_path(vec):
        return blas.einsum('nji,nj->ni', path_rot, vec)

    v_world = np.gradient(mid, t, axis=0) if len(t) > 1 else np.zeros_like(mid)
    v_along = (v_world * ahead).sum(axis=1)
    if len(t) > 1 and blas.norm(mid[-1] - mid[0]) <= 1.0:
        rel_l = -((np.asarray(joints_places['LeftFoot'], float) - mid) * ahead).sum(axis=1)
        rel_r = -((np.asarray(joints_places['RightFoot'], float) - mid) * ahead).sum(axis=1)
        vl, vr = np.gradient(rel_l, t), np.gradient(rel_r, t)
        v_stance = np.maximum(0.0, np.maximum(vl, vr))
        active = v_stance > BELT_STANCE * float(np.max(v_stance) if len(v_stance) else 0.0)
        v_belt = float(np.median(v_stance[active])) * 0.75 if np.any(active) else 0.0
        v_along = v_along + v_belt
    dt = np.diff(t, prepend=t[0])
    com_along = np.cumsum(v_along * dt)
    joints_places['Hips_along'] = com_along
    leg = float(np.mean([np.linalg.norm(joints_places[s + 'Leg'] - joints_places[s + 'UpLeg'], axis=1)
                         + np.linalg.norm(joints_places[s + 'Foot'] - joints_places[s + 'Leg'], axis=1)
                         for s in ('Left', 'Right')]))

    h_local = norm(in_path(hips))
    u_local = np.broadcast_to(np.array([0.0, 1.0, 0.0]), h_local.shape)
    z_hips = norm(np.cross(h_local, u_local))
    y_hips = norm(np.cross(z_hips, h_local))
    x_hips = norm(np.cross(y_hips, z_hips))
    rots = {'Hips': np.stack([x_hips, y_hips, z_hips], axis=-1)}

    for s in ('Left', 'Right'):
        hip_p = np.asarray(joints_places[s + 'UpLeg'], float)
        knee_p = np.asarray(joints_places[s + 'Leg'], float)
        ankle_p = np.asarray(joints_places[s + 'Foot'], float)
        toe_p = np.asarray(joints_places.get(s + 'ToeBase', ankle_p + ahead * TOE_M), float)
        rots[s + 'UpLeg'] = frame_from_y(x_hips, in_path(hip_p - knee_p))
        rots[s + 'Leg'] = frame_from_y(x_hips, in_path(knee_p - ankle_p))
        rots[s + 'Foot'] = _foot(norm(in_path(toe_p - ankle_p)), ankle_p[:, 1])
    return com_along, v_along, rots, leg


def extract_take_rotations(path):
    """(times, joints_places, rotations_dict) from an FBX take.
    rotations_dict maps joint name -> (N, 3, 3) intrinsic anatomical SO(3) orientation matrices."""
    times, joints_places = fbx.take(path)
    com_along, _v_along, rots, _leg = anatomical_frames(times, joints_places)
    joints_places = dict(joints_places)
    if 'Hips' in joints_places:
        hips_copy = np.array(joints_places['Hips'], float, copy=True)
        hips_copy[:, 2] = com_along
        joints_places['Hips'] = hips_copy
    return times, joints_places, rots


def sample_rotations_at_phase(ref_phases, ref_rotations, target_phases):
    """Sample SO(3) rotations at target phases strictly along mechanical phase."""
    indices = np.clip(np.searchsorted(ref_phases, target_phases), 0, len(ref_phases) - 1)
    return ref_rotations[indices]


def _period(sig, rate):
    """A stride's samples by its left ankle's autocorrelation, its half's where two strides were read as one; 0 without."""
    d = sig['ankleLeft'] - sig['ankleLeft'].mean()
    lags = range(int(0.5 * rate), min(len(d) - 2, int(2.5 * rate)))
    acf = lambda k: float(blas.mm(d[:-k], d[k:])) / (len(d) - k)
    period = max(lags, key=acf, default=0)
    if period >= int(TWO_S * rate) and (period // 2) in lags and acf(period // 2) >= HALF_SHARE * acf(period):
        period //= 2
    return period


def _lands(ankle, period, rate, count):
    """The samples an ankle lands at, within the first `count`."""
    w, soft = max(2, int(normal.PEAK_SHARE * period)), 2 * int(rate / normal.SOFT_HZ) + 1
    return [i for i in normal.peaks(normal.mean(ankle, soft), w) if i < count]


def stride_pairs(times, joints_places, xi_star):
    """Detect valid steady-state (start, end) LeftFoot heel-strike index pairs."""
    if not joints_places or 'LeftUpLeg' not in joints_places or len(times) < 10:
        return []
    sig, rate, _leg, _looped = normal.signals(times, joints_places)
    period = _period(sig, rate)
    if not period:
        return []
    lands_l = _lands(sig['ankleLeft'], period, rate, len(xi_star))
    lands_r = _lands(sig['ankleRight'], period, rate, len(xi_star))
    pairs = []
    for a, b in zip(lands_l, lands_l[1:]):
        if not (STRIDE_FROM * period <= (b - a) <= STRIDE_TO * period):
            continue
        o_land = next((x for x in lands_r if a < x < b), None)
        if o_land is None or not (OTHER_FROM <= (o_land - a) / float(b - a) <= OTHER_TO):
            continue
        if np.ptp(sig['turn'][a:b + 1]) < TURNED_DEG and (xi_star[b] - xi_star[a]) >= 0.75:
            pairs.append((a, b))
    return pairs


def canonical_stride(ref_times, ref_com, ref_rots, joints=EVAL_JOINTS, leg=L0_DEFAULT, ref_joints=None):
    """Extract canonical steady-state gait cycle (phase in [0, 1) and rotations) from reference."""
    _, xi_star = capture_point(ref_times, ref_com, leg=leg)
    n = len(ref_times)
    k0, k1 = TAKE_STRIDE if n == TAKE_FRAMES else (0, n - 1)
    valid = stride_pairs(ref_times, ref_joints, xi_star) if ref_joints is not None else None
    if valid:
        med_len = np.median([b - a for a, b in valid])
        k0, k1 = min(valid, key=lambda ab: abs((ab[1] - ab[0]) - med_len))
    xi_stride = xi_star[k0:k1 + 1]
    d_xi = float(xi_stride[-1] - xi_stride[0])
    phase = np.clip((xi_stride - xi_stride[0]) / (d_xi if abs(d_xi) > 1e-6 else 1.0), 0.0, 1.0)
    rots = {j: ref_rots[j][k0:k1 + 1] for j in joints if j in ref_rots}
    return phase, rots, d_xi


def align_initial_phase(phase_canon, canon_rots, xi_rob, rob_rots, d_xi, grid_size=50, base_phases=None):
    """Find the single initial phase offset theta0 in [0, 1) that aligns the initial contact.
    No time warping is performed; this is an invariant origin alignment on the circle S^1."""
    best_theta0, best_err = 0.0, float('inf')
    n_sample = min(len(xi_rob), 180)
    span = d_xi if abs(d_xi) > 1e-6 else 1.0
    raw = base_phases[:n_sample] if base_phases is not None else (xi_rob[:n_sample] - xi_rob[0]) / span
    for shift in np.linspace(0.0, 1.0, grid_size, endpoint=False):
        phase_test = (raw + shift) % 1.0
        err = 0.0
        for j in ('Hips', 'LeftUpLeg', 'RightUpLeg'):
            if j in canon_rots and j in rob_rots:
                r_ref = sample_rotations_at_phase(phase_canon, canon_rots[j], phase_test)
                err += float(np.mean(geodesic_distance_so3(r_ref, rob_rots[j][:n_sample])))
        if err < best_err:
            best_err, best_theta0 = err, float(shift)
    return best_theta0


def robot_phase(xi_rob, rob_joints, robot_times, phase_canon, canon_rots, rob_rots, d_xi):
    """Parameterize robot trajectory strictly by Capture Point progression xi* per stride."""
    valid = stride_pairs(robot_times, rob_joints, xi_rob) if rob_joints is not None else None
    if valid:
        phases = np.zeros(len(xi_rob))
        mask = np.zeros(len(xi_rob), dtype=bool)
        for a, b in valid:
            span = max(float(xi_rob[b] - xi_rob[a]), 1e-6)
            phases[a:b + 1] = np.clip((xi_rob[a:b + 1] - xi_rob[a]) / span, 0.0, 1.0)
            mask[a:b + 1] = True
        active_rots = {j: r[mask] for j, r in rob_rots.items()}
        theta0 = align_initial_phase(phase_canon, canon_rots, xi_rob[mask], active_rots, d_xi,
                                     base_phases=phases[mask])
        return (phases + theta0) % 1.0, mask
    theta0 = align_initial_phase(phase_canon, canon_rots, xi_rob, rob_rots, d_xi)
    span = d_xi if abs(d_xi) > 1e-6 else 1.0
    return ((xi_rob - xi_rob[0]) / span + theta0) % 1.0, np.ones(len(xi_rob), dtype=bool)


def compute_gvs(ref_times, ref_com, ref_rots, robot_times, robot_com, robot_rots,
                joints=EVAL_JOINTS, *, leg=L0_DEFAULT, ref_joints=None, rob_joints=None):
    """Compute Gait Variable Score (GVS) for each joint and aggregate Gait Profile Score (GPS).
    Returns (gvs_dict, gps_score)."""
    phase_canon, canon_rots, d_xi = canonical_stride(
        ref_times, ref_com, ref_rots, joints, leg, ref_joints=ref_joints)
    _, xi_rob = capture_point(robot_times, robot_com, leg=leg)
    phase_rob, mask = robot_phase(xi_rob, rob_joints, robot_times, phase_canon, canon_rots, robot_rots, d_xi)

    gvs = {}
    for joint in joints:
        if joint not in canon_rots or joint not in robot_rots:
            continue
        r_ref = canon_rots[joint]
        r_rob = robot_rots[joint][mask]
        r_ref_synced = sample_rotations_at_phase(phase_canon, r_ref, phase_rob[mask])
        delta_theta = geodesic_distance_so3(r_ref_synced, r_rob)
        gvs[joint] = float(np.sqrt(np.mean(delta_theta ** 2)))

    if not gvs:
        return {}, float('inf')

    gps = float(np.sqrt(np.mean([val ** 2 for val in gvs.values()])))
    return gvs, gps
