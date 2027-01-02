"""The crafts' runtime parts as the compiler lays them: pack, laws, floor, instruments, weather.

    laid = compile_parts.parts(crafts, env, ar, aero_blk, ctrl_blk, step_s=s, inv=i, mat=m, lib=l, ctl=k, g=g, pull_cfg=p)

What `machine.aircraft.compile.part(name)` answers of, {name: dict}: the flight pack, the quad's handoff and the plane's
law on wheels and wing-borne, the planner's floor and the same floor as MuJoCo's contacts, the gimbal, the instruments'
noise, the servos and the weather.
"""
import math

from machine import libm
from machine.aircraft import airframes, compile_heli700 as _big, design as _d, heliquad_blocks, heliquad_form, polars, servoed, solved
from machine.body import mechatronics
from machine.solver import aero as solver_aero, contacts


def _orni_mjcf(or_, mat):
    """Derived MuJoCo collision geometry for the 4-wing ornithopter from its airframe dimensions."""
    ws, wc = float(or_['wing_span_m']), float(or_['wing_chord_m'])
    shx, shy = float(or_['shoulder_x_m']), float(or_['shoulder_y_m'])
    fz, az = float(or_['fore_z_m']), float(or_['aft_z_m'])
    saft, sfore = float(or_['strut_aft_m']), float(or_['strut_fore_m'])
    l_sk = sfore - saft
    wing_half = solver_aero.disc_half_height(_d.ORNI_WING_DISC_SHARE * ws)
    boom_r = round(polars.stock_tube_r(mat, _d.ORNI_BOOM_OD_MM), 4)
    return {
        'carapace_pos': (0.0, round(_d.ORNI_CARAPACE_Y_SHARE * shy, 3), fz),
        'carapace_size': (shx, shy, round(_d.ORNI_CARAPACE_L_SHARE * l_sk, 3)),
        'fore_pos': (0.0, shy, fz),
        'fore_size': (round(_d.ORNI_FORE_SPAN_SHARE * ws, 4), wing_half, round(0.5 * wc, 4)),
        'aft_pos': (0.0, round(_d.ORNI_AFT_Y_SHARE * shy, 3), az),
        'aft_size': (round(_d.ORNI_AFT_SPAN_SHARE * ws, 4), wing_half, round(_d.ORNI_AFT_CHORD_SHARE * wc, 4)),
        'boom_from': (0.0, round(_d.ORNI_BOOM_Y_SHARE * shy, 3), saft),
        'boom_to': (0.0, round(_d.ORNI_BOOM_Y_SHARE * shy, 3), round(saft - ws, 3)),
        'boom_r': boom_r,
        'vtail_pos': (0.0, round(_d.ORNI_VTAIL_Y_SHARE * shy, 3), round(saft - _d.ORNI_VTAIL_Z_SHARE * ws, 3)),
        'vtail_size': (round(_d.ORNI_VTAIL_SPAN_SHARE * ws, 3), shy, round(_d.ORNI_VTAIL_CHORD_SHARE * wc, 3)),
    }


def _pack(fp):
    """The flight pack `fp`: its cells in series, its charge and its resistance of its cells' and its leads'."""
    n_s, n_p = int(fp['series']), int(fp.get('parallel', 1))
    fp_ah = float(fp.get('ah', round(n_p * float(fp['cell_ah']), 4)))
    fp_ohm = float(fp.get('ohm', round(n_s * float(fp['cell_ohm']) / n_p + float(fp.get('lead_ohm', 0.0)), 6)))
    return {'cells': n_s, 'ah': fp_ah, 'ohm': fp_ohm,
            'reserve': float(fp['reserve']), 'cell_v': tuple((float(a), float(b)) for a, b in fp['cell_v'])}


def _aerokin(ar, inv, quad_imp, ctl):
    """The quad's handoff from a row in a vacuum to its attitude's stiffness and damping `quad_imp`."""
    kp_q, yaw_d_q = quad_imp['stiffness']['attitude_pitch'], quad_imp['damping']['attitude_yaw']
    force_a = float(round(_d.AEROKIN_FORCE_A_SHARE * kp_q, -2))
    force_k = float(round(math.sqrt(0.5 * force_a)))
    turn_a = round(_d.AEROKIN_FORCE_A_SHARE * yaw_d_q * yaw_d_q * math.radians(float(ctl['excursion_deg'])), 1)
    return {'nose_k': round(yaw_d_q / float(ctl['cascade_factor']), 1), 'turn_a': turn_a, 'pace_s': _d.AEROKIN_PACE_S,
            'home_k': round(float(ar['orbit_m_s']) / float(ar['orbit_r_m']), 2),
            'headroom': round(2.0 * mechatronics.v_frac(inv) - 1.0, 2), 'max_tilt_rad': math.pi / 3.0, 'keep': _d.AEROKIN_KEEP,
            'force_w': float(round(_d.AEROKIN_FORCE_W_X * force_k)), 'force_a': force_a, 'force_k': force_k,
            # the share of the force vector's turn rate the frame is fed while the vector is pushed down in a descent
            'force_share': _d.FORCE_SHARE, **solved.horizontal_lqr(kp_q, ctl, _d.HORIZ_LQR),
            **_d.QUAD_CORE}


def _mpc(ae, ar, gnss_hz, *, ctl, g, skim_m):
    """The planner's floor: the penalty that carries the aerobat `ae` at the sag it may take, at its points and its step, half
    a fix of `gnss_hz`; how near is touching and the cost's weights."""
    m_ae, points = float(ae['mass_kg']), _d.MPC_POINTS
    sag = round(0.5 * float(ar['floor_m']), 2)
    zeta = round(float(ctl['damping_ratio']) / math.sqrt(2.0), 1)
    dt = round(0.5 / float(gnss_hz), 3)
    kf = float(round(contacts.penalty(m_ae, g, sag, zeta, dt, points)[0], -1))
    _, cf_raw = contacts.penalty(m_ae, g, m_ae * g / kf, zeta, 0.0, points)
    weights = contacts.bryson_mpc(sag, _d.MPC_BRYSON_HALF, math.radians(float(ctl['excursion_deg'])), skim_m)
    return {'k_floor': kf, 'c_floor': float(round(cf_raw)), 'sag_m': sag, 'zeta': zeta, 'dt_s': dt, 'points': points,
            'skim_m': skim_m, 'touch_m': round(contacts.touch(m_ae, g, kf, _d.MPC_TOUCH_G), 2),
            'touch_g': _d.MPC_TOUCH_G, 'weights': weights, **_d.MPC_LAW}


def _wingborne(ae, ar, g, *, mu_dry, grip_s, rolls_s, sag_m):
    """The plane's law on its wheels and on its wing: the run, the climb and the flare, its wing's stall and its drag due to
    lift, the grip of its wheels."""
    a_span, a_chord, _a_area, _a_arm = polars.aerobat_geometry(ae)
    ar_wing = a_span / a_chord
    return {'alpha_rad': math.radians(ar['alpha_run_deg']), 'tail_up': _d.WING_TAIL_UP,
            'climb_rad': math.radians(ar['climb_deg']),
            'airborne_m': round(ar['ae_hover_m'] - 0.5 * float(ar['floor_m']), 2), 'run_g': _d.WING_RUN_G,
            'climb_v': _d.WING_CLIMB_V,
            'alpha_max': math.radians(float(ae['stall_deg'])),
            'stall_rad': math.radians(float(ae['stall_deg'])),
            'stall_blend': math.radians(float(ae['stall_blend_deg'])),
            'cd_lift': round(1.0 / (math.pi * solver_aero.oswald(ar_wing) * ar_wing), 2),
            'pitch_rest': math.radians(float(ae['pitch_rest_deg'])),
            'harrier_rad': math.radians(ar['harrier_deg']), 'run_ease': _d.WING_RUN_EASE,
            'whole': _d.WING_WHOLE_BAND, 'grip': mu_dry, 'grip_s': grip_s, 'rolls_s': rolls_s,
            'wheels_m': sag_m,
            'flare_s': round(4.0 * float(ar['descent_m_s']) / g, 1),
            'touch_m_s': round(float(ar['descent_m_s']) / _d.WING_TOUCH_DIV, 2), **_d.WING_LAW}


def _aerobat(ar, w, mujoco, *, skim_m, path_pole, hold, half):
    """The aerobat's approach and landing: its dive, when it is lined up and how much gust it counts on in the weather `w`,
    its wheels and its tail on the floor `mujoco` states, its place's `hold` on its prop, what `half` its wing weighs."""
    orb_v, step_s = float(ar['orbit_m_s']), mujoco['timestep']
    return {'dive_m_s': float(ar['climb_m_s']), 'roll_mu': mujoco['wheel_mu'],
            'tail_mu': mujoco['tail_mu'],
            'tail_s': mujoco['tail_solref_s'],
            'touch_m': round(skim_m + mujoco['leg_sag_m'] + _d.AEROBAT_ADRIFT_M, 4), 'fast_m_s': (orb_v, round(_d.AEROBAT_FAST_STALL_SHARE * ar['v_stall'], 1)),
            'lined_m': (float(ar['top_m']), float(ar['orbit_r_m'])),
            'lined_rad_s': math.radians(ar['alpha_run_deg']), 'lined_m_s': float(ar['nose_m_s']),
            'authority': round(math.sqrt(0.5), 1),
            'gust_slow_s': float(w['kinds']['gusty'][4]),
            'gust_rms_s': round(float(w['eddy_m']) / (2.0 * float(w['kinds']['gusty'][0])), 1),
            'gust_floor': round(_d.AEROBAT_GUST_FLOOR_X * float(w['kinds']['constant'][5]), 2),
            'path_pole': path_pole, **hold, 'half_kg': half[0], 'half_kg_m2': half[1],
            'push_s': round(_d.AEROBAT_PUSH_CYCLES / (_d.AEROBAT_PUSH_RATE_S / step_s), 1), **_d.AERO_LAW}


def _mujoco(crafts, aero_blk, floor_solref, *, mu_dry, step_s, mat, lib, g, rho, heli_rad_s, big_rad_s):
    """The simulator's world: its step, the skids', the tail's, the wheels' and the helicopter's blades' contacts, each as
    hard as it may sink under its craft's weight, the discs' thickness and the hulls of the crafts drawn by hand; the main
    rotor's drive governed at `heli_rad_s`, the 700 class helicopter's at `big_rad_s`, its hull its form's."""
    ae, foot_r = crafts['aerobat'], float(crafts['shared']['foot_r_m'])
    mr = aero_blk['swashplate_550_3d'][1]
    sag_m = contacts.blade_sag(float(crafts['shared']['mass_kg']) * g, mr['rotor_inertia'], heli_rad_s, mr['radius'])
    roll_mu = float(ae['roll_mu'])
    skid_arms = contacts.rolling_arms(foot_r, mu_dry, rolling=False)
    wheel_arms = contacts.rolling_arms(foot_r, roll_mu, rolling=True)
    a_pd = polars.rotor_spec(ae, lib, 'propeller', 'prop_diameter_m', 'prop_pitch_m')['diameter_m']
    big = _big.world(crafts[_big.CRAFT], aero_blk[_big.HEAD][1], g, foot_r, big_rad_s)
    return {'timestep': step_s, 'gravity': g,
            'skid_solref_s': contacts.solref_period(_d.SKID_PEN_SHARE * foot_r, g, floor_solref), 'skid_mu': mu_dry,
            'skid_torsion_m': skid_arms[0], 'skid_roll_m': skid_arms[1],
            'tail_solref_s': contacts.solref_period(_d.TAIL_PEN_SHARE * float(ae['tail_contact_m']), g, floor_solref),
            'tail_mu': round(0.5 * mu_dry, 2),
            'leg_sag_m': _d.AERO_LEG_SAG_M, 'leg_damp': _d.AERO_LEG_DAMP, 'wheel_mu': roll_mu,
            'wheel_torsion_m': wheel_arms[0], 'wheel_roll_m': wheel_arms[1],
            'blade_solref_s': contacts.solref_period(sag_m, g, floor_solref),
            'blade_graze_m': round(mr['radius'] * libm.sin(math.radians(_d.HELI_GRAZE_DEG)), 3), 'blade_skim_m': _d.HELI_SKIM_M,
            'blade_mu': _d.HELI_TIP_MU, 'blade_slips_m_s': _d.HELI_TIP_SLIPS_M_S,
            'prop_half_m': solver_aero.disc_half_height(a_pd),
            'rotor_half_m': aero_blk['quad_x_16x14'][1]['disc_half_height'],
            'helicopter': dict(_d.HELI_MJCF), 'heliquad': heliquad_blocks.grazed(crafts, lib, rho),
            _big.CRAFT: {**big, 'blade_solref_s': contacts.solref_period(big['sag_m'], g, floor_solref)},
            'ornithopter': _orni_mjcf(crafts['ornithopter'], mat)}


def _gimbal(gm, ar):
    """The camera's gimbal: where it hangs, how far it tilts and how fast it follows the nose."""
    return {'mount': tuple(float(x) for x in gm['mount']), 'follow': float(ar['climb_m_s']),
            'nose_m_s': float(ar['nose_m_s']), 'tilt': math.radians(float(gm['tilt_deg'])),
            'tilts': tuple(math.radians(float(x)) for x in gm['tilts_deg']),
            'look': _d.GIMBAL_LOOK_X, 'lean': _d.GIMBAL_LEAN_X,
            'most': math.radians(float(ar['gimbal_most_deg'])), 'lean_m_s': float(ar['orbit_m_s'])}


def _stereo(board):
    """The stereo board's optics: what a lens sees either side of its middle and over it, a share of how far off that is; how many px apart its two pictures have what is a
    metre off; how near a match of them is, px."""
    across, up = (libm.tan(math.radians(0.5 * float(v))) for v in board['sees_deg'])
    return {'sees': (across, up), 'apart': 0.5 * float(board['wide_px']) / across * float(board['base_m']), 'match': float(board['match_px'])}


def _seats(crafts, mounts):
    """{a craft: how its own camera is seated where it is not the crafts' shared one}."""
    return {name: {'mount': mounts[name], 'tilt': math.radians(float(gm['tilt_deg'])), 'bow': float(gm['bow_share']), 'paired': True,
                   'ends': tuple(tuple(math.radians(float(x)) for x in pair) for pair in gm['ends_deg']), 'rate': math.radians(float(gm['turn_deg_s']))}
            for name, gm in ((name, craft.get('gimbal') or {}) for name, craft in crafts.items()) if 'ends_deg' in gm}


def _instruments(ins, g):
    """The instruments' noise and their losses as the spec states them, its degrees in rad and its micro-g in m/s^2."""
    return {'att_rad': math.radians(float(ins['att_deg'])),
            'gyro': math.radians(float(ins['gyro_deg_s_rt_hz'])),
            'gyro_zro': tuple(math.radians(float(x)) for x in ins['gyro_zro_deg_s']),
            'gyro_scale': tuple(float(x) for x in ins['gyro_scale']),
            'gyro_cross': tuple(float(x) for x in ins['gyro_cross']), 'rest_s': float(ins['rest_s']),
            'mag': tuple(math.radians(float(x)) for x in ins['mag_deg']),
            'acc': float(ins['acc_ug_rt_hz']) * 1e-6 * g, 'gnss': tuple(float(x) for x in ins['gnss']),
            'star': (float(ins['star'][0]), float(ins['star'][1]),
                     math.radians(float(ins['star'][2]) / _d.ARCSEC_PER_DEG)),
            'lose_s': float(ins['lose_s']), 'lost_s': tuple(float(x) for x in ins['lost_s']),
            'keep_s': float(ins['keep_s']), 'gravity': g, **_d.INSTRUMENTS_LAW}


def _weather(w, discs):
    """The air the crafts fly in: each kind's wind and gusts, the boundary layer's shear, the eddies over `discs` rotors."""
    return {'air': {k: tuple(float(x) for x in v) for k, v in w['kinds'].items()},
            'kind_s': float(w['kind_s']), 'ease_s': float(w['ease_s']), 'turn_deg': float(w['turn_deg']),
            'gust_s': tuple(float(x) for x in w['gust_s']),
            'gust_share': tuple(float(x) for x in w['gust_share']), 'gust_deg': float(w['gust_deg']),
            'eddy_m': float(w['eddy_m']), 'eddy_disc_m': float(w['eddy_disc_m']),
            'eddy_v_min': _d.WEATHER_EDDY_V_MIN,
            'eddy_disc': float(w['eddy_disc']), 'eddy_up': float(w['eddy_up']),
            'ref_m': float(w['ref_m']), 'shear': float(w['shear']), 'shear_m': float(w['shear_m']),
            'shear_most': float(w['shear_most']), 'rise_m': float(w['rise_m']), 'discs': discs}


def parts(crafts, env, ar, aero_blk, ctrl_blk, *, step_s, inv, mat, lib, ctl, g, pull_cfg):
    """Every runtime part, {name: dict}: the arena `ar`, the polars' blocks `aero_blk` and the crafts' control's `ctrl_blk`
    already laid, the pull's table `pull_cfg` as it is."""
    quad_imp = ctrl_blk['quad_attitude_impedance'][1]
    sh, qc, ae = crafts['shared'], crafts['quadcopter'], crafts['aerobat']
    ins, w, mu_dry = env['instruments'], env['weather'], float(env['mu_dry'])
    skim_m, floor_solref = float(ae['tail_contact_m']), round(_d.CONTACT_SOLREF_STEPS * step_s, 4)
    mpc = _mpc(ae, ar, ins['gnss'][0], ctl=ctl, g=g, skim_m=skim_m)
    mujoco = _mujoco(crafts, aero_blk, floor_solref, mu_dry=mu_dry, step_s=step_s, mat=mat, lib=lib, g=g, rho=float(env['air_kg_m3']),
                     heli_rad_s=ctrl_blk['heli_3d_governor'][1]['main_speed'], big_rad_s=ctrl_blk['heli700_governor'][1]['main_speed'])
    return {
        'defaults': (float(qc['mass_kg']) * g, float(ar['orbit_m_s'])),
        'pack': dict(_pack(env['flight_pack']), own={name: {k: got[k] for k in ('cells', 'ah', 'ohm')} for name, got in (
            (name, _pack({**env['flight_pack'], **craft['flight_pack']})) for name, craft in crafts.items() if 'flight_pack' in craft)}),
        'pull': pull_cfg,
        'aerokin': _aerokin(ar, inv, quad_imp, ctl),
        'wingborne': _wingborne(ae, ar, g, mu_dry=mu_dry, sag_m=mpc['sag_m'],
                                grip_s=contacts.solref_period(_d.GRIP_PEN_SHARE * skim_m, g, floor_solref), rolls_s=floor_solref),
        'aerobat': _aerobat(ar, w, mujoco, skim_m=skim_m, path_pole=float(sh.get('inflow_floor', solver_aero.WAKE_INFLOW_FLOOR)),
                            hold=solved.horizontal_lqr(quad_imp['stiffness']['attitude_pitch'], ctl, _d.AEROBAT_LQR),
                            half=airframes.half_wing(ae, mat)),
        'so3': dict(_d.SO3_LAW),
        'mpc': mpc,
        'mujoco': mujoco,
        'gimbal': dict(_gimbal(sh['gimbal'], ar), stereo=_stereo(sh['stereo']), seats=_seats(crafts, {
            'heliquad': heliquad_form.looks_from(), _big.CRAFT: _big.eyes_at(crafts[_big.CRAFT], float(sh['foot_r_m']))})),
        'instruments': _instruments(ins, g),
        'servos': servoed.racks(crafts, lib['servos']),
        'blades': {'heliquad': heliquad_blocks.blades(crafts, lib, mat, float(env['air_kg_m3']))},
        'weather': _weather(w, int(qc['rotors'])),
    }
