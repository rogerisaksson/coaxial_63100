"""The meta-compiler's peripherals: the bus, the boards' envelope and cooling, harness, eyes and world.

    compile_peripherals.solved()    # {'bus', 'thermal', 'cooling', 'harness', 'eyes', 'world'}, cached by `peripherals`
"""
import math

from machine.body import compile as _compile, drives, figure, hand, mechatronics, peripherals_cfg as _c
from machine.solver import loops
from motor.constants import AIR_GAS_CONSTANT, KELVIN_AT_ZERO_C


def _ambient():
    """The air's temperature, C."""
    return float(mechatronics.environment()['ambient_c'])


def _bus():
    """The fieldbus' timing, its observer and the window the wear is told over."""
    bus_raw, obs_f = mechatronics.robot()['bus'], float(mechatronics.control()['observer_factor'])
    bus_hz, law_div = drives.BUS_HZ, float(drives.LAW_DIV)
    eso_wo = loops.observer(bus_hz / (obs_f * obs_f), obs_f, bus_hz / obs_f)
    rate_s = (law_div + 2.0) / bus_hz
    thermal_s = round(_c.THERMAL_BUS_TICKS / bus_hz, 4)
    walk_hz = _compile.gait()['twist']['walk_hz']
    return {
        'baud': int(bus_raw['baud']), 'turn_s': float(bus_raw['turn_s']),
        'lockstep_s': 1.0 / bus_hz, 'law_div': int(law_div), 'eso_wo': round(eso_wo, 1),
        'max_sys_k': round(_c.MAX_SYS_K_SHARE * bus_hz * bus_hz, -3),
        'thermal_s': thermal_s,
        'spin_s': round(_c.SPIN_BUS_TICKS / bus_hz, 4), 'stall_s': round(_c.STALL_THERMAL_TICKS * thermal_s, 1),
        'threads_a_limb': _c.THREADS_A_LIMB, 'line_ber': float(bus_raw['line_ber']),
        'accel_s': rate_s, 'rate_s': rate_s,
        'observe_x': round(2.0 + 1.0 / law_div, 1),
        'play_nm': round(_c.PLAY_MESH_SHARE * drives.mesh('left_knee'), 1),
        'wear_window_s': float(math.ceil(_c.WEAR_WALK_CYCLES / walk_hz)),
        'char_us': max(1, int(round(_c.BUS_BITS_PER_CHAR * 1e6 / int(bus_raw['baud'])))),
        'native': dict(_c.NATIVE_SIL),
    }


def _thermal(thermal_s):
    """The boards' derating and trips from the switches' network, their model stepped each `thermal_s`."""
    rbt, lib, mat, amb = mechatronics.robot(), mechatronics.library(), mechatronics.materials(), _ambient()
    inv_k_name = mechatronics.primary_inverter(rbt, lib)
    inv_k = lib['inverters'][inv_k_name]
    t_sw, t_lam, tj_max = float(inv_k['ceiling_c'][0]), float(inv_k['ceiling_c'][1]), float(inv_k['tj_max_c'])
    sw_jk = float(inv_k['switch_j_k'])
    lam_jk, into_kw = mechatronics.laminate_j_k(inv_k, mat), mechatronics.into_k_w(inv_k, mat)
    tau_sw = sw_jk * into_kw
    tau_lam = lam_jk * drives.INVERTERS[inv_k_name][3]
    margin = round((t_lam - amb) / (t_sw - amb + (t_sw - t_lam) / math.sqrt(2.0)), 2)
    trip_rec_s = round(_c.TRIP_REC_TAU_X * math.sqrt(2.0) * tau_lam, -2)
    return {
        'haste': round(_c.HASTE_REF_S / thermal_s, 1),
        'throttle_at': round(1.0 - (t_sw - t_lam) / (tj_max + amb), 2),
        'lookahead_s': round(math.sqrt(2.0) * tau_sw, 1),
        'recover_per_s': round(1.0 / (lam_jk + into_kw), 2),
        'trip_margin': margin, 'trip_recover_per_s': (1.0 - margin) / trip_rec_s,
        **_c.THERMAL_CONVECTION,
    }


def _cooling():
    """The finned sink's and its fan's parameters."""
    lib, mat = mechatronics.library(), mechatronics.materials()
    inv_air = lib['inverters'][mechatronics.crafts()['shared']['inverter']]
    hs = inv_air['heatsink']
    sink_m = float(hs['sink_mass_kg'])
    sink_cap = round(sink_m * float(mat['aluminium_housing_j_k_kg']) + float(hs['spreader_j_k']), 1)
    fan_on, fan_full, fan_idle = mechatronics.fan_curve(inv_air, hs, _ambient())
    return {
        'sink_mass': sink_m, 'sink_capacity': sink_cap,
        'switch_pkg_j_k': float(hs['switch_pkg_j_k']), 'shunt_pkg_j_k': float(hs['shunt_pkg_j_k']),
        'r_switches_to_sink': float(hs['r_switches_to_sink']),
        'r_shunts_to_sink': float(hs['r_shunts_to_sink']),
        'r_sink_to_air_natural': float(hs['r_sink_to_air_natural']),
        'r_sink_to_air_forced': float(hs['r_sink_to_air_forced']),
        'fan_temp_on': fan_on, 'fan_temp_full': fan_full,
        'fan_idle_duty': fan_idle, 'fan_max_airflow': float(hs['fan_max_airflow']),
        'fan_max_rpm': float(hs['fan_max_rpm']), 'ram_air_share': float(hs['ram_air_share']),
    }


def _harness(st):
    """(kp, kd) of the pelvis' harness in translation, then in turn, off the robot's inertias `st`."""
    m_dressed = st['weight'] / _compile.G_M_S2
    j_sprung = st['trunk'][2] + 2.0 * st['leg'][2]
    zeta, w_h = round(math.sqrt(0.5), 1), math.sqrt(_c.HARNESS_W_SQ_RATIO) * st['omega']
    kp_p = float(round(m_dressed * w_h * w_h, -3))
    kd_p = float(round(2.0 * zeta * math.sqrt(kp_p * m_dressed), -2))
    kp_t = float(round(j_sprung * w_h * w_h, -2))
    kd_t = float(round(2.0 * zeta * math.sqrt(kp_t * j_sprung), -1))
    return kp_p, kd_p, kp_t, kd_t


def _eyes():
    """The stereo pair's optics, its matcher's penalties and its gimbal's geometry."""
    ey = mechatronics.robot()['eyes']
    w_px, h_px = int(ey['resolution'][0]), int(ey['resolution'][1])
    ch = 2 * int(math.sqrt(_c.CENSUS_BITS * h_px / w_px) // 2) + 1
    cw = 2 * int((_c.CENSUS_WINDOW_NUM // ch) // 2) + 1
    n_bits = cw * ch - 1
    p1 = int(round(n_bits / _c.SGM_P1_DIV, -1))
    return {
        'w': w_px, 'h': h_px,
        'fovy_deg': float(ey['fovy_deg']), 'baseline_m': float(ey['baseline_m']),
        'left_at': tuple(float(x) for x in ey['left_at']), 'down_deg': float(ey['down_deg']),
        'squint': {s: tuple(float(x) for x in v) for s, v in ey['squint_deg'].items()},
        'rods': {s: tuple(float(x) for x in v) for s, v in ey['rods'].items()},
        'play': {s: tuple(float(x) for x in v) for s, v in ey['play_deg'].items()},
        'lever': {s: float(v) for s, v in ey['lever_m'].items()},
        'church': {s: float(v) for s, v in ey['church'].items()},
        'census': (cw, ch), 'window': cw, 'quantum': _c.SGM_QUANTUM,
        'p1': p1, 'p2': _c.SGM_P2_RATIO * p1, 'texture': _c.SGM_TEXTURE_MIN,
        'unique': round(1.0 + _c.SGM_UNIQUE_NUM / p1, 2), **_c.SIGHT,
    }


def _world(st):
    """The plant's step, its contacts' give, its switches and its drills, off the robot's inertias `st`."""
    env, rbt, lib = mechatronics.environment(), mechatronics.robot(), mechatronics.library()
    amb, bus_hz, m_dressed = _ambient(), drives.BUS_HZ, st['weight'] / _compile.G_M_S2
    stacks = tuple(rbt['stacks'].values())
    pwm_hz = max(float(lib['inverters'][s[2]]['pwm_hz']) for s in stacks)
    min_eff = min(float(lib['gearboxes'][s[1]]['efficiency']) for s in stacks)
    min_ceil = min(float(lib['inverters'][s[2]]['ceiling_c'][0]) for s in stacks)
    p_air_mpa = float(env['air_kg_m3']) * AIR_GAS_CONSTANT * (amb + KELVIN_AT_ZERO_C) * 1e-6
    sole, pad, lace = rbt['elastomers']['sole'], rbt['elastomers']['pad'], rbt['garments']['lace']
    e_sole, h_sole = float(sole['modulus_mpa']), float(sole['thick_m'])
    a_sole = 2.0 * figure.CONTACTS[0][2][0] * (figure.BALL + figure.HEEL)
    k_sole = (e_sole * 1e6) * a_sole / h_sole
    e_pad, h_pad = float(pad['modulus_mpa']), figure.PAD_M
    r_pad = sum(p[4] for p in figure.PADS) / len(figure.PADS)
    k_pad = (e_pad * 1e6) * (1.0 + r_pad / h_pad) * (math.tau * r_pad * h_pad) / h_pad
    k_lace = float(lace['break_n']) * figure.SCALE / (float(lace['stretch']) * float(lace['length_m']))
    solref_floor = round(_c.SOLREF_BUS_TICKS / bus_hz, 4)
    return {
        'step_s': 1.0 / bus_hz / (math.ceil(round(1.0 / (bus_hz * hand.STEP_S), 6)) if 'hand' in rbt else 1),
        'substeps': max(1, int(round(pwm_hz / (_c.SUBSTEP_PWM_DIV * bus_hz)))),
        'cone': 'elliptic',
        'impratio': round(1.0 / (1.0 - min_eff), 1),
        'stand_m': round(_c.STAND_HEIGHT_X * figure.standing() / figure.SCALE, 1) * figure.SCALE,
        'stand_solref_s': solref_floor,
        'sole_s': max(solref_floor, round(math.tau * math.sqrt(m_dressed / k_sole), 2)),
        'sole_damp': round(2.0 * float(sole['loss']), 2),
        'sole_soft': round(e_sole / (e_sole + p_air_mpa), 1),
        'sole_width_m': h_sole,
        'pad_s': max(solref_floor, round(math.tau * math.sqrt((m_dressed / (2 * len(figure.PADS))) / k_pad), 2)),
        'pad_damp': round(2.0 * float(pad['loss']), 2),
        'pad_soft': round(e_pad / (e_pad + p_air_mpa), 1),
        'lace_s': max(solref_floor, round(math.tau * math.sqrt(0.5 * st['unsprung_kg'] / k_lace), 2)),
        'touched_n': float(round(st['foot'][0] * _compile.G_M_S2)),
        'reflected': 1.0, 'placed': 1.0, 'backdrive': 1.0, 'skeleton': 0.0, 'wound': 1.0,
        'boxed': 0.0, 'room': 0.0, 'camera': 0.0, 'sight': 0.0, 'envelope': 1.0,
        'soa_rds': float(round(pwm_hz / bus_hz)),
        'warm_c': round(amb + _c.WARM_SPAN_SHARE * (min_ceil - amb), 1),
        'virtual_span_deg': float(round(max(hi - lo for lo, hi in drives.TRAVEL.values()) * _c.VIRTUAL_SPAN_SHARE, -1)),
        'virtual_slew_deg_s': float(round(drives.speed('left_shoulder'), -2)),
        'ambient_c': amb, 'sprung': dict(_c.SPRUNG), 'tour': dict(_c.TOUR),
    }


def solved():
    """Every peripheral's parameters of the robot's build."""
    st, bus = _compile.subtrees(), _bus()
    return {'bus': bus, 'thermal': _thermal(bus['thermal_s']), 'cooling': _cooling(),
            'harness': _harness(st), 'eyes': _eyes(), 'world': _world(st)}
