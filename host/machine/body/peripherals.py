"""Static meta-compiler for the robot's fieldbus, thermal SOA, cooling, harness, eyes, world and sysid.

    b = peripherals.bus()         # fieldbus wire timing, SEA observer share and wear window
    t = peripherals.thermal()     # board SOA derating and trip recovery envelope
    c = peripherals.cooling()     # finned aluminium heatsink and fan parameters
    h = peripherals.harness()     # pelvic safety harness stiffness and damping
    e = peripherals.eyes()        # stereo camera optics, SGM penalties and gimbal geometry
    w = peripherals.world()       # contact solver, simulation plant switches and virtual slew
    i = peripherals.identify()    # on-line wear filter, ridge correction, stand campaign and sysid

Reads declarative hardware specifications (`world.toml`, `inverters.toml`, `materials.toml`,
`<robot>.toml`) and caches the compiled parameterization in `.cache/compiled/`, re-running
automatically on first run or whenever any input `.toml` or compiler file changes.
"""
import math
import os
from typing import Any

from machine.body import (build, compile as _compile, compile_peripherals as _solved, drives, figure, mechatronics,
                          peripherals_cfg as _c, thermals)
from machine.solver import drivetrain

#: The drives' heat, a source of each table solved from it.
_HEAT = os.path.join(os.path.dirname(__file__), 'heat.py')

#: The least share of a link's nominal mass an identification leaves that link (`identified.KEPT`): the
#: identification's own, a quarter.
KEPT = 0.25




def _compiled():
    srcs = mechatronics.body_sources() + mechatronics.craft_sources() + (__file__, _c.__file__, _compile.__file__, _solved.__file__)
    return mechatronics.compiled('peripherals_' + mechatronics.cache_id(), srcs, _solved.solved)


def bus():
    """Fieldbus wire timing, SEA observer bandwidth and wear window parameters."""
    return dict(_compiled()['bus'])


def thermal():
    """Board SOA derating and trip recovery envelope derived from inverter RC network."""
    return dict(_compiled()['thermal'])


def cooling():
    """Finned aluminium heatsink and fan parameters derived from flight thermal budget."""
    return dict(_compiled()['cooling'])


def harness():
    """Overhead pelvic safety harness stiffness and damping derived from sprung body inertia."""
    return tuple(_compiled()['harness'])


def eyes() -> dict[str, Any]:
    """Stereo camera resolution, optics, SGM penalties and gimbal geometry (`[eyes]`)."""
    return dict(_compiled()['eyes'])


def world() -> dict[str, Any]:
    """Contact solver parameters, HIL plant switches and virtual slew derived from body and bus."""
    return dict(_compiled()['world'])


def _service() -> dict[str, Any]:
    from machine.body import heat
    env, rbt, lib = mechatronics.environment(), mechatronics.robot(), mechatronics.library()
    stacks = tuple(rbt['stacks'].values())
    eff = min(float(lib['gearboxes'][s[1]]['efficiency']) for s in stacks)
    fatigue_cycles = min(float(lib['gearboxes'][s[1]]['l10_cycles']) for s in stacks)
    max_bl = max(float(lib['gearboxes'][s[1]]['backlash_deg']) for s in stacks)
    min_bl = min(float(lib['gearboxes'][s[1]]['backlash_deg']) for s in stacks)
    loss_band = round(_c.LOSS_BAND_X * (1.0 - eff), 2)
    mesh_arm = max(_c.MESH_ARM_MIN_NM, round(drives.mesh('left_shoulder'), 1))
    pose, origin = figure.stand(), (0.0, figure.standing(), 0.0)
    ext = figure.frames(dict(pose, left_shoulder=_c.ARM_TEST_DEG, left_elbow=0.0, left_wrist=0.0), origin, figure.IDENT)
    segs = build.segments()
    arm_names = ['left_upper_arm', 'left_forearm', 'left_hand', 'left_fingers']
    m_ar, r_ar, _ = _compile.crb(segs, ext, arm_names, ext['left_upper_arm'][0], (1.0, 0.0, 0.0))
    l_arm = figure.UPPER_ARM + figure.FOREARM + abs(figure.FIST_AT[1])
    tau_cont = heat.held('left_shoulder', drives.PACK_V)[0]
    load_kg = max(_c.LOAD_MIN_KG, float(round((tau_cont - m_ar * _compile.G_M_S2 * r_ar) / (_compile.G_M_S2 * l_arm))))
    walk_hz = _compile.gait()['twist']['walk_hz']
    win_s = float(math.ceil(_c.WEAR_WALK_CYCLES / walk_hz))
    trend_h = round(win_s * round(_c.SECONDS_PER_HOUR / win_s) / _c.SECONDS_PER_HOUR, 1)
    return {
        'friction': [loss_band, round(0.5 * mesh_arm, 2)],
        'viscous': [loss_band, float(env.get('joint_damping', drivetrain.joint_viscous(eff)))],
        'torque': round(_c.TORQUE_LOSS_X * (1.0 - eff), 2),
        'play': round(1.0 - drives.RIGID_PLAY_DEG / max_bl, 2),
        'wind_up': loss_band,
        'zero': round(math.radians(max_bl) + _compile.ENC_RAD, 2),
        'load_kg': load_kg,
        'hours': round(fatigue_cycles / (_c.SECONDS_PER_HOUR * walk_hz), -2),
        'trend_h': trend_h,
    }


def service(overrides=None) -> dict[str, Any]:
    """Service wear alarm bands and maintenance interval from gearbox, encoder and thermal limits."""
    srcs = mechatronics.body_sources() + (__file__, _c.__file__, _compile.__file__, _solved.__file__,
                                          _HEAT)
    out = dict(mechatronics.compiled('service_' + mechatronics.cache_id(), srcs, _service))
    if overrides:
        out.update(overrides)
    return out


def _units(mesh_arm, eff, torque):
    """What each identified parameter is counted in: kg, kg m, N m, N m s, a torque constant's share, kg m^2 - off the
    forearm's mass, the arm's mesh, the gearboxes' least efficiency and the service's `torque` band."""
    m_u = max(_c.UNIT_M_MIN, round(build.segments()['left_forearm'][0], 1))
    f_u = max(_c.UNIT_F_MIN, round(_c.UNIT_F_MESH_SHARE * mesh_arm, 2))
    return (m_u, max(_c.UNIT_H_MIN, round(m_u * 2.0 * (abs(figure.FIST_AT[1]) + figure.FIST_R), 3)), f_u,
            max(_c.UNIT_B_MIN, round(0.5 * f_u, 2)), max(_c.UNIT_KT_MIN, round(_c.UNIT_KT_LOSS_SHARE * (1.0 - eff), 3)),
            max(_c.UNIT_J_MIN, round(torque * drives.armature('neck'), 2)))


def _geared():
    """(the least efficiency, the least slip rad/s the mesh turns over in, the most backlash and the least, deg) of the
    build's gearboxes."""
    boxes = mechatronics.library()['gearboxes']
    of = [boxes[s[1]] for s in mechatronics.robot()['stacks'].values()]
    return (min(float(b['efficiency']) for b in of),
            min(float(b.get('mesh_rad_s', drives.wave_box(b).mesh_rad_s)) for b in of),
            max(float(b['backlash_deg']) for b in of), min(float(b['backlash_deg']) for b in of))


def _ankle_rings():
    """rad/s the ankle's drive turns at on its reversal through its play and its wound mesh, its leaf in series."""
    ks_a = drives.series('left_ankle')
    ka_eff = 1.0 / (1.0 / drives.wind('left_ankle') + 1.0 / ks_a) if ks_a > 0.0 else drives.wind('left_ankle')
    unhinged_a = ks_a > 0.0 and drives.series('left_ankle_roll') > 0.0
    rev_a = drives.play('left_ankle') + (0.0 if unhinged_a else drives.mesh('left_ankle') / ka_eff)
    return rev_a * math.sqrt(ka_eff / drives.armature('left_ankle'))


def _tones(every, smooth_hz):
    """The campaign's excitation, Hz of each axis: primes of the least line a sample `every` ticks resolves."""
    df = round(1.0 / (every * smooth_hz), 4)
    return tuple(tuple(round(p * df, 4) for p in row) for row in _c.IDENT_TONE_PRIMES)


def _identify() -> dict[str, Any]:
    svc, b_cfg = service(), bus()
    eff, mesh_rad_s, max_bl, min_bl = _geared()
    zeta = drives.zeta('neck')
    bus_hz = round(1.0 / float(b_cfg['lockstep_s']), 1)
    law_div, win_s = int(b_cfg['law_div']), float(b_cfg['wear_window_s'])
    mesh_arm = max(_c.MESH_ARM_MIN_NM, round(drives.mesh('left_shoulder'), 1))

    m_u, h_u, f_u, b_u, kt_u, j_u = _units(mesh_arm, eff, float(svc['torque']))
    f_rotor = math.sqrt(drives.wind('neck') / drives.armature('neck')) / math.tau
    smooth_hz = max(_c.SMOOTH_HZ_MIN, float(round(zeta * f_rotor)))
    every = max(1, int(round(bus_hz / (_c.SAMPLE_SMOOTH_X * smooth_hz))))
    sample_hz = bus_hz / every
    rows_at = max(_c.ROWS_AT_MIN, int(round(sample_hz)))

    sigmas = _c.IDENT_SIGMAS
    prior = float(every)
    load_pace = round(0.5 * prior / math.sqrt(win_s), 2)
    drift_pace = round(sigmas / math.sqrt(law_div * win_s), 2)
    inside = round(1.0 - float(svc['torque']), 2)
    wound_rows = max(_c.WOUND_ROWS_MIN, int(round(_c.WOUND_SAMPLE_SHARE * sample_hz)))
    free_rad = max(_c.FREE_RAD_MIN, round(math.radians(abs(float(drives.TRAVEL['spine'][0]))), 1))
    margin = round(0.5 * (1.0 - eff), 3)
    ind_f = round(0.5 * math.radians(max_bl), 3)
    stick_v = round(_c.STICK_MESH_X * mesh_rad_s, 2)
    sprung_v = round(stick_v + _ankle_rings(), 2)
    swing = round(0.5 * (1.0 - float(svc['torque']) - _c.SWING_MARGIN_X * margin), 2)
    l_hem = max(_c.HEM_LEN_MIN_M, abs(figure.FIST_AT[1]) + _c.HEM_FIST_MARGIN_M)
    return {
        'wear': {
            'unit': {'m': m_u, 'hx': h_u, 'hy': h_u, 'hz': h_u, 'f': f_u, 'b': b_u, 'kt': kt_u},
            'pace': {'m': load_pace, 'hx': load_pace, 'hy': load_pace, 'hz': load_pace,
                     'f': drift_pace, 'b': drift_pace, 'kt': drift_pace},
            'prior': prior, 'noise': float(svc['friction'][1]), 'sigmas': sigmas,
            'every': every, 'window_s': win_s, 'box_windows': law_div,
            'hung_kg': round(0.5 * m_u, 3), 'alone_share': round(win_s / (win_s + 1.0), 2),
            'min_rows': _c.WEAR_MIN_ROWS,
            'ring_rad': round(_c.RING_PLAY_SHARE * math.radians(min_bl), 5),
            'smooth_guard_s': round(_c.SMOOTH_GUARD_TAU / (math.tau * smooth_hz), 4),
        },
        'identified': {
            'units': {'m': m_u, 'hx': h_u, 'hy': h_u, 'hz': h_u,
                      'Ixx': j_u, 'Ixy': j_u, 'Ixz': j_u, 'Iyy': j_u, 'Iyz': j_u, 'Izz': j_u,
                      'J': j_u, 'b': b_u, 'f': f_u},
            'ridge': zeta, 'kept': KEPT,
        },
        'campaign': {
            'wound_nm': mesh_arm, 'wound_rows': wound_rows, 'smooth_hz': smooth_hz,
            'inside': inside, 'rotor_rows': wound_rows, 'rotor_nm': round(0.5 * mesh_arm, 2),
            'tones': _tones(every, smooth_hz), 'swing': swing, 'margin': margin, 'free_rad': free_rad,
            'ramp_s': round(_c.RAMP_SMOOTH_CYCLES / smooth_hz, 2), 'pose': (('shoulder', 'flexion', _c.ARM_TEST_DEG),),
        },
        'sysid': {
            'rows_at': rows_at, 'independent': ind_f, 'none': _c.SYSID_NONE_EPS, 'tie': round(math.radians(max_bl), 2),
            'trust': round(1.0 - eff, 2), 'stick': stick_v,
            'sprung_stick': sprung_v, 'lever_m': max(_c.LEVER_MIN_M, round(0.5 * (figure.BALL + figure.HEEL), 1)),
            'stop_deg': round(_c.STOP_BACKLASH_X * max_bl, 1),
            'hem_acc_max': float(round(_compile.G_M_S2 / l_hem, -1)),
        },
    }


def identify() -> dict[str, Any]:
    """Compiled on-line wear, ridge correction, stand campaign and Newton-Euler sysid parameters."""
    srcs = mechatronics.body_sources() + (__file__, _c.__file__, _compile.__file__, _solved.__file__,
                                          _HEAT)
    return dict(mechatronics.compiled('identify_' + mechatronics.cache_id(), srcs, _identify))


def _pendulum_d(m: float, length: float, k: float, loss: float, g: float) -> float:
    d = loss * math.sqrt((k + m * g * length) * (round(0.5 * length * length, 4) + length * length) * m)
    return round(d, -int(math.floor(math.log10(d))) + 1)


def _by_joint() -> dict[str, Any]:
    """{what: a row of the joints' in `figure.JOINTS`' order}: each drive's and its box's, in the plant's units."""
    from machine.body import linkage, servos
    sv_of = {j: servos.SERVO[drives.kind(j)] for j in figure.JOINTS}
    rows = {
        'tracks': drives.track,
        'gains': lambda j: (float(sv_of[j][1]), float(sv_of[j][2])),
        'peak': lambda j: 0.0 if drives.passive(j) else min(sv_of[j][0], drives.peak(j)) if servos.CLAMPED else sv_of[j][0],
        'box_peak': lambda j: drives.peak(j) if drives.passive(j) is None else 0.0,
        'ctrl_peak': lambda j: max(sv_of[j][0], drives.peak(j)),
        'loss': lambda j: drives.motors(j) * drives.r_ohm(j) / (drives.kt(j) * drives.kt(j)),
        'kt': drives.kt, 'ohm': drives.r_ohm,
        'phase_ohm': lambda j: drives.of(j)[1].r,
        'emf': drives.emf, 'heat': thermals.heat,
        'driven': lambda j: drives.passive(j) is None,
        'armature': drives.armature,
        'servo_armature': lambda j: float(sv_of[j][3]),
        'passive_j': lambda j: round(0.5 * drives.of(j)[1].mass * (0.5 * drives.of(j)[1].diameter) ** 2, 4),
        'held_deg': lambda j: float(drives._box(j)['backlash_deg']),
        'backdrive_nm': drives.backdrive, 'series': drives.series, 'wind': drives.wind, 'play': drives.play,
        'zeta': drives.zeta, 'mesh': drives.mesh, 'shock': drives.shock,
    }
    names = figure.JOINTS
    return {**{what: tuple(of(j) for j in names) for what, of in rows.items()},
            'pairs': tuple((i, names.index(j[:-len(drives.kind(j))] + linkage.PAIRS[drives.kind(j)]))
                           for i, j in enumerate(names) if drives.kind(j) in linkage.PAIRS),
            'strokes': tuple((i, j, float(sv_of[j][3])) for i, j in enumerate(names)
                             if drives.kind(j) in linkage.RODS or drives.kind(j) in linkage.PLANAR)}


def _dressed(w_cfg) -> dict[str, Any]:
    """The plant's clothes, its soles and its lace off the build's garments and elastomers, at the figure's scale."""
    rbt, mat, s_f = mechatronics.robot(), mechatronics.materials(), figure.SCALE
    garm, sole_r, s_f2 = rbt['garments'], rbt['elastomers']['sole'], s_f * s_f
    s_f3, s_f4, lace_r = s_f2 * s_f, s_f2 * s_f2, garm['lace']

    def hung(piece, *stops):
        """A pendulum of cloth or hair: its length, weight, spring and damping, and its stops, deg."""
        r = garm[piece]
        m, kg, k = s_f * float(r['length_m']), s_f3 * float(r['kg']), s_f4 * float(r['k_nm_rad'])
        d = float(r['d_nms_rad']) if 'd_nms_rad' in r else _pendulum_d(kg, m, k, float(r['loss']), _compile.G_M_S2)
        return (m, kg, k, d) + tuple(float(r[stop]) for stop in stops)
    return {
        'cloth': {k: float(v) for k, v in garm['friction'].items()},
        'cloth_give_m': s_f * float(garm['give_m']),
        'hem': hung('hem', 'fore_deg', 'back_deg', 'side_deg'),
        'hair': hung('hair', 'back_deg', 'in_deg', 'side_deg'),
        'sole': (float(sole_r['friction']), figure.sole_torsion_m(), float(mat['min_wall_m'])),
        'lace': (tuple(s_f * float(v) for v in lace_r['at']), s_f * float(lace_r['length_m']),
                 float(w_cfg['lace_s']), s_f2 * float(lace_r['break_n'])),
    }


def _build_mujoco() -> dict[str, Any]:
    env, w_cfg, b_cfg = mechatronics.environment(), world(), bus()
    min_eff, mesh_rad_s, _most, _least = _geared()
    return {
        **w_cfg,
        **_compile.stiction(),
        'gravity': _compile.G_M_S2,
        'rotor_ff': _compile.ROTOR_FF,
        'joint_damping': float(env.get('joint_damping', drivetrain.joint_viscous(min_eff))),
        'load_s': float(env.get('load_s', round(2.0 * float(w_cfg['sole_s']), 2))),
        'play_nm': float(b_cfg['play_nm']),
        'track': float(drives.TRACK),
        'observe_x': float(b_cfg['observe_x']),
        'rate_s': float(b_cfg['rate_s']),
        'mesh_rad_s': mesh_rad_s,
        'rigid_play_rad': 0.5 * math.radians(drives.RIGID_PLAY_DEG),
        'held_deg_default': float(drives.BACKLASH_DEG),
        'pack_phase_v': drives.PACK_V / math.sqrt(3.0),
        **_by_joint(),
        **_dressed(w_cfg),
        'hoses': {k: tuple(float(q) for q in vals) + drivetrain.cable_waves(vals[0], vals[1], vals[2], vals[3])
                  for k, vals in mechatronics.materials()['hoses'].items()},
        'hose_table': mechatronics.hose_table(),
    }


#: The servos' table beside this file, one of the plant's sources.
SERVOS = 'servos.py'


def mujoco() -> dict[str, Any]:
    """Compiled MuJoCo dynamic-system plant, actuator, gearbox, contact, stiction and hose configuration."""
    here = os.path.dirname(__file__)
    srcs = mechatronics.body_sources() + (__file__, _c.__file__, _compile.__file__, _solved.__file__,
                                          os.path.join(here, SERVOS), _HEAT)
    return dict(mechatronics.compiled('mujoco_' + mechatronics.cache_id(), srcs, _build_mujoco))
