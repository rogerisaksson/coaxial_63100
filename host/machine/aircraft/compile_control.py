"""The crafts' control as the compiler lays it: governors, envelopes, impedances, observers.

    laid = compile_control.blocks(crafts, inv, ar, hover, aero_blk, body_blk, step_s=s, amb=c, pull_cfg=p, ctl=k, env=e, lib=l)

`machine.aircraft.compile`'s blocks of what a craft is asked and how stiffly it follows, {name: (kind, dict)}: each craft's
rotors governed, the arena's heights and speeds, the hover's swing, a pitch and roll impedance solved of each craft's own
blocks (`solved.impedance`) and the observers' bandwidths off the quad's.
"""
import math
from typing import Any

from machine.aircraft import compile_heli700 as _big, design as _d, heliquad_blocks, polars, solved
from machine.body import mechatronics
from machine.solver import aero as solver_aero, drivetrain, loops
from motor.constants import AIR_GAMMA, AIR_GAS_CONSTANT, KELVIN_AT_ZERO_C

#: Each impedance's rigid body, the craft whose governor and swing it is solved with, and the airframe's blocks it flies on.
IMPEDANCES = {
    'base_attitude_impedance': ('base_airframe_2kg', 'quad', ('standard_airframe', 'quad_x_16x14')),
    'quad_attitude_impedance': ('quad_x_body', 'quad', ('standard_airframe', 'quad_x_16x14')),
    'heli_3d_impedance': ('heli_pod_boom_body', 'heli', ('standard_airframe', 'swashplate_550_3d', 'tail_110_antitorque',
                                                         'swashplate_tail_load')),
    'heli700_impedance': (_big.BODY, _big.CRAFT, ('standard_airframe', _big.HEAD, _big.TAIL, _big.LOAD)),
    'ornithopter_impedance': ('ornithopter_carapace_body', 'orni', ('standard_airframe', 'dune_4wing_flapper',
                                                                    'ornithopter_wing_load')),
    'heliquad_impedance': ('heliquad_body', 'heliquad', ('heliquad_airframe', 'heliquad_rotors')),
    'aerobat_3d_impedance': ('aerobat_monoplane_body', 'aero', ('monoplane_airframe', 'unlimited_3d_monoplane',
                                                                'aerobat_prop_load')),
}


def _rotor_speeds(crafts, amb, lib, orni):
    """(main, tail) rotor's governed speed, rad/s, of the helicopter, its drive's by its gear at its tip's Mach number, and of
    the ornithopter, its fore drive's `orni` and its aft one's as far out from the middle as its wings' pair."""
    he, or_ = crafts['helicopter'], crafts['ornithopter']
    a_sound = math.sqrt(AIR_GAMMA * AIR_GAS_CONSTANT * (amb + KELVIN_AT_ZERO_C))
    h_d: Any = polars.rotor_spec(he, lib, 'main_rotor')['diameter_m']
    heli = round(_d.HELI_TIP_MACH * a_sound / (0.5 * h_d) * float(he['main_gear']), 1)
    aft = float(round(orni * (1.0 - 0.5 * (float(or_['fore_z_m']) + float(or_['aft_z_m'])) / float(or_['wing_span_m']))))
    return (heli, heli), (orni, aft)


def _governors(crafts, inv, ar, hover, *, step_s, amb, ctl, lib, link):
    """{craft: its governor}: the idle, the rotors' speeds, the boost of a stunt and the turn rate it starts at, the tail's
    ratio; `base` the idle and the step alone. The ornithopter's drives boosted to `link`, rad/s, what an empty pack's
    link turns them unloaded: flat out to the last of the pack - three times the quad's hover's thrust held it at 4 g."""
    w_hover, spin_s = hover
    i_fl, i_wep = float(inv['flight_amps']), float(inv['wep_amps'])
    sub_boost = solver_aero.stunt_boost(i_fl, i_wep)
    (h_mw, h_tw), (o_mw, o_tw) = _rotor_speeds(crafts, amb, lib, round(link / sub_boost, 1))
    idle = float(round(w_hover / math.sqrt(_d.IDLE_HOVER_DIV_SQ)))
    yaw_thresh = round(float(ctl['motion_factor']) * (float(ar['orbit_m_s']) / float(ar['orbit_r_m'])), 1)
    h_tr, o_tr = h_tw / h_mw, o_tw / o_mw
    gov_3g = _d.GOV_3G_QUANTUM * round(w_hover * math.sqrt(3.0) / _d.GOV_3G_QUANTUM)    # the aerobat's: the quad's at 3 g
    heli = {'idle_speed': idle, 'step_time': step_s, 'main_speed': h_mw, 'tail_speed': h_tw,
            'stunt_boost': solver_aero.stunt_boost(i_fl, i_wep, _d.HELI_TIP_MACH), 'stunt_yaw_threshold': yaw_thresh,
            'tail_ratio': round(h_tr * h_tr, 2)}
    return {'base': {'idle_speed': idle, 'step_time': step_s},
            'quad': {'idle_speed': idle, 'step_time': step_s, 'spin_time': spin_s}, 'heli': heli,
            'orni': {**heli, 'main_speed': o_mw, 'tail_speed': o_tw,
                     'stunt_boost': sub_boost, 'tail_ratio': round(o_tr * o_tr, 2)},
            'aero': {**heli, 'main_speed': gov_3g, 'tail_speed': gov_3g,      # its one propeller's drive
                     'stunt_boost': sub_boost, 'tail_ratio': 1.0}}


def _arena(ae, inv, ar, spin_s):
    """The arena's kinematic blocks: its heights and leans and the aerobat's own heights, the climb and the aerobat's
    softer one, the orbit and the spot's hold, what a hold may be off by."""
    vf, orb_r, orb_v = mechatronics.v_frac(inv), float(ar['orbit_r_m']), float(ar['orbit_m_s'])
    settle_kp = round(0.5 / spin_s, 2)
    spot_kp = round(0.5 * (1.0 + vf) * float(ar['hover_lean_m_s2']) / (2.0 * orb_r), 2)
    std = {'floor_height': float(ar['floor_m']), 'hover_height': float(ar['hover_m']),
           'high_height': float(ar['high_m']), 'top_height': float(ar['top_m']),
           'least_pull': float(ar['least_pull']), 'hover_lean': float(ar['hover_lean_m_s2']),
           'sky_lean': float(ar['hover_lean_m_s2'])}
    vertical = {'climb_speed': float(ar['climb_m_s']), 'descent_speed': float(ar['descent_m_s']),
                'wake_floor': 2.0 * float(ar['climb_m_s']), 'settle_kp': settle_kp, 'settle_kd': 2.0 * settle_kp}
    ae_kd = float(ae.get('settle_kd', vertical['settle_kd']))
    return {'envelope': std,
            'ae_envelope': {**std, 'floor_height': ar['ae_floor_m'], 'hover_height': ar['ae_hover_m'],
                            'high_height': ar['ae_high_m'], 'top_height': ar['ae_top_m']},
            'vertical': vertical, 'ae_vertical': {**vertical, 'settle_kp': round(0.5 * ae_kd, 2), 'settle_kd': ae_kd},
            'horizontal': {'orbit_radius': orb_r, 'orbit_speed': orb_v, 'lap_duration': math.tau * orb_r / orb_v,
                           'spot_kp': spot_kp, 'spot_kd': round(2.0 * math.sqrt(spot_kp) / vf, 2)},
            'hold': {'height_tol': float(ar['height_tol_m']), 'speed_tol': float(ar['speed_tol_m_s']),
                     'spot_tol': float(ar['spot_tol_m']), 'tilt_tol': float(ar['tilt_tol_rad'])}}


def _oscillators(crafts, ar, o_cl):
    """{craft: its tic-toc's rate, Hz, and swing, rad}: the arena's, a craft's own pitch over it - the ornithopter's faster
    by its wing's lift `o_cl`."""
    tt_hz, tt_base = float(ar['tictoc_hz']), float(ar['tictoc_deg'])
    pitch = {'quad': 0.0, 'heli': 0.5 * float(crafts['helicopter']['collective_deg']),
             'heliquad': 0.5 * float(crafts['heliquad']['collective_deg']),
             'orni': _d.OSC_ORNI_PITCH_SHARE * float(crafts['ornithopter']['pitch_deg']),
             'aero': _d.OSC_AERO_STALL_SHARE * float(crafts['aerobat']['stall_deg'])}
    laid = {craft: {'tictoc_frequency': tt_hz, 'tictoc_amplitude': math.radians(tt_base + own)} for craft, own in pitch.items()}
    laid['orni']['tictoc_frequency'] = round(tt_hz * (1.0 + 0.5 * o_cl), 2)
    laid['heliquad']['tictoc_frequency'] = _d.HELIQUAD_TICTOC_HZ
    return laid


def _impedances(aero_blk, body_blk, governors, arena, swings, *, ctl, pull_cfg):
    """{name: ('impedance', its stiffness and damping)} of IMPEDANCES, each solved of its craft's own blocks."""
    ref_r, laid = aero_blk['quad_x_16x14'][1]['disc_radius'], {}
    for name, (body, craft, airframe) in IMPEDANCES.items():
        aerodynamic = {aero_blk[n][0]: aero_blk[n][1] for n in airframe}
        dynamic = {'rigid_body': body_blk[body][1], 'governor': governors[craft]}
        kinematic = {'envelope': arena['ae_envelope' if craft == 'aero' else 'envelope'], 'vertical': arena['vertical'],
                     'horizontal': arena['horizontal'], 'oscillator': swings[craft], 'hold': arena['hold']}
        laid[name] = ('impedance', solved.impedance(aerodynamic, dynamic, kinematic, ctl, pull_cfg, ref_r))
    return laid


def _observers(ar, tilt_k, *, step_s, ctl, env):
    """The observers' bandwidths, rad/s: the turn's over the quad's tilt of stiffness `tilt_k`, the pull's over the descent
    round the orbit, under what the loop's delay leaves; the wind's slower by the fall's factor."""
    obs_f = float(ctl['observer_factor'])
    eso_left = loops.margin(1.0) - math.radians(float(ctl['delay_phase_deg']))
    turn_ceil = loops.natural(2.0 * solved.DEAD_STEPS * step_s, 1.0, eso_left)
    pull_bw = round(loops.observer(float(ar['descent_m_s']) / float(ar['orbit_r_m']), obs_f, turn_ceil), 1)
    return {'turn_bandwidth': round(loops.observer(math.sqrt(tilt_k), obs_f, turn_ceil), 1), 'pull_bandwidth': pull_bw,
            'wind_bandwidth': round(pull_bw / float(ctl['fall_factor']), 1),
            'wind_regularization': round(2.0 * obs_f * step_s, 2),
            'min_air_speed': round(2.0 * float(env['weather']['kinds']['calm'][5]), 2)}


def blocks(crafts, inv, ar, hover, aero_blk, body_blk, *, step_s, amb, pull_cfg, ctl, env, lib):
    """Every craft's control blocks, {name: (kind, dict)}: its hover and spin-up (`hover`), the air `amb` C and the polars
    and frames already laid (`aero_blk`, `body_blk`)."""
    fp = env['flight_pack']
    link = pull_cfg['v_frac'] * drivetrain.noload_rad_s(float(fp['series']) * float(fp['cell_v'][0][1]), pull_cfg['pairs'],
                                                        pull_cfg['lam'])
    governors = _governors(crafts, inv, ar, hover, step_s=step_s, amb=amb, ctl=ctl, lib=lib, link=link)
    governors['heliquad'] = heliquad_blocks.governed(governors['heli'], aero_blk['heliquad_rotors'][1], body_blk['heliquad_body'][1], float(crafts['heliquad']['tip_m_s']))
    arena = _arena(crafts['aerobat'], inv, ar, hover[1])
    swings = _oscillators(crafts, ar, float(aero_blk['dune_4wing_flapper'][1]['k_lift']))
    big = crafts[_big.CRAFT]
    governors[_big.CRAFT] = _big.governor(big, governors['heli'], inv, fp, lib, amb=amb, v_frac=pull_cfg['v_frac'])
    swings[_big.CRAFT] = _big.beat(big, ar, aero_blk, body_blk, governors[_big.CRAFT])
    impedances = _impedances(aero_blk, body_blk, governors, arena, swings, ctl=ctl, pull_cfg=pull_cfg)
    tilt_k = impedances['quad_attitude_impedance'][1]['stiffness']['attitude_pitch']
    return {
        'base_governor': ('governor', governors['base']),
        'quad_direct_governor': ('governor', governors['quad']),
        'heli_3d_governor': ('governor', governors['heli']),
        'heli700_governor': ('governor', governors[_big.CRAFT]),
        'ornithopter_governor': ('governor', governors['orni']),
        'heliquad_governor': ('governor', governors['heliquad']),
        'aerobat_3d_governor': ('governor', governors['aero']),
        **impedances,
        'eso_3d_observers': ('observers', _observers(ar, tilt_k, step_s=step_s, ctl=ctl, env=env)),
        'standard_arena_envelope': ('envelope', arena['envelope']),
        'aerobat_envelope': ('envelope', arena['ae_envelope']),
        'vertical_climb_brake': ('vertical', arena['vertical']),
        'aerobat_vertical': ('vertical', arena['ae_vertical']),
        'orbit_circle': ('horizontal', arena['horizontal']),
        'base_tictoc_oscillator': ('oscillator', swings['quad']),
        'heli_tictoc_oscillator': ('oscillator', swings['heli']),
        'heli700_oscillator': ('oscillator', swings[_big.CRAFT]),
        'heliquad_tictoc_oscillator': ('oscillator', swings['heliquad']),
        'ornithopter_flap_oscillator': ('oscillator', swings['orni']),
        'aerobat_harrier_oscillator': ('oscillator', swings['aero']),
        'hold_tolerances': ('hold', arena['hold']),
    }
