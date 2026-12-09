"""Composite airframe inertia, rigid-body and heatsink blocks, and flight arena kinematics."""
import math

from machine.aircraft import design as _d, polars
from machine.body import mechatronics
from machine.solver import aero as solver_aero, inertia as solver_inertia


def _gyr(mass, gyr):
    m = float(mass)
    return tuple(round(m * float(r) * float(r), 6) for r in gyr)


def _craft_inertia(kind, cfg, mat, mot, lib=None):
    """Principal `(ixx, iyy, izz)` at `cfg['mass_kg']` from structural tubes, wings, skids, and drives."""
    if 'gyration_m' in cfg:
        return tuple(round(x, 3) for x in _gyr(cfg['mass_kg'], cfg['gyration_m']))
    lb = mechatronics.library() if lib is None else lib
    m = float(cfg['mass_kg'])
    rho_cf, wall = float(mat['cf_kg_m3']), float(mat['min_wall_m'])
    sx, sh = float(cfg['skid_span_m']), float(cfg['skid_h_m'])
    saft, sfore = float(cfg['strut_aft_m']), float(cfg['strut_fore_m'])
    l_sk, z_sk = sfore - saft, 0.5 * (sfore + saft)
    r_spar = polars.stock_tube_r(mat, _d.WING_SPAR_OD_MM)
    r_skid = polars.stock_tube_r(mat, _d.SKID_TUBE_OD_MM)
    r_boom = polars.stock_tube_r(mat, _d.TAIL_BOOM_OD_MM)
    if kind == 'helicopter':
        tr = polars.rotor_spec(cfg, lb, 'tail_rotor', 'tail_diameter_m')
        l_b, rt = float(cfg['tail_boom_m']), 0.5 * tr['diameter_m']
        h_can = float(mot['height_m'])
        m_tail = 2.0 * solver_aero.blade_inertia(
            2.0 * rt, rho_cf, wall, blades=tr['blades'], chord_m=tr['chord_m']) / max(1e-6, rt * rt) + _d.HELI_TAIL_HUB_KG
        parts = [
            solver_inertia.tube(r_boom, wall, l_b + saft, rho_cf, 'z', (0.0, 0.0, 0.5 * (saft - l_b))),
            solver_inertia.disc(m_tail, rt, 'x', (0.0, 0.0, -l_b)),
            solver_inertia.tube(r_skid, wall, l_sk, rho_cf, 'z', (sx, -sh, z_sk)),
            solver_inertia.tube(r_skid, wall, l_sk, rho_cf, 'z', (-sx, -sh, z_sk)),
            solver_inertia.tube(r_skid, wall, 2.0 * sx, rho_cf, 'x', (0.0, -0.5 * sh, sfore)),
            solver_inertia.tube(r_skid, wall, 2.0 * sx, rho_cf, 'x', (0.0, -0.5 * sh, saft)),
        ]
        bs = _d.HELI_BODY_SCALE
        ixx, iyy, izz = solver_inertia.composite(parts, m, (bs[0] * sx, bs[1] * h_can, bs[2] * l_sk), trim_axis=2)
    elif kind == 'ornithopter':
        ws, wc = float(cfg['wing_span_m']), float(cfg['wing_chord_m'])
        shx, shy = float(cfg['shoulder_x_m']), float(cfg['shoulder_y_m'])
        fz, az = float(cfg['fore_z_m']), float(cfg['aft_z_m'])
        m_wing = solver_inertia.tube(r_spar, wall, ws, rho_cf, 'x')[0] + _d.MEMBRANE_KG_M2 * ws * wc
        parts = [
            *(solver_inertia.box(m_wing, _d.ORNI_WING_SPAN_SHARE * ws, _d.ORNI_WING_THICK_M, wc,
                                 (s * (shx + _d.ORNI_WING_X_SHARE * ws), shy, zw))
              for s in (-1.0, 1.0) for zw in (fz, az)),
            solver_inertia.tube(r_boom, wall, ws, rho_cf, 'z', (0.0, 0.0, sfore - 0.5 * ws)),
            solver_inertia.tube(r_skid, wall, l_sk, rho_cf, 'z', (sx, -sh, z_sk)),
            solver_inertia.tube(r_skid, wall, l_sk, rho_cf, 'z', (-sx, -sh, z_sk)),
        ]
        os_ = _d.ORNI_BODY_SCALE
        ixx, iyy, izz = solver_inertia.composite(parts, m, (os_[0] * shx, os_[1] * sh, os_[2] * l_sk), trim_axis=2)
    else:
        ws, wc = float(cfg['wing_span_m']), float(cfg['wing_chord_m'])
        pz, ta = float(cfg['prop_z_m']), float(cfg['tail_arm_m'])
        sa, fa = float(cfg['stab_area_m2']), float(cfg['fin_area_m2'])
        stab_b, fin_h = math.sqrt(sa * ws / wc), math.sqrt(2.0 * fa)
        a_prop = polars.rotor_spec(cfg, lb, 'propeller', 'prop_diameter_m', 'prop_pitch_m')
        d_can, h_can, pd = float(mot['can_m']), float(mot['height_m']), a_prop['diameter_m']
        m_prop = (polars.prop_inertia(cfg, mat, lb, 'propeller', 'prop_diameter_m')
                  / max(1e-6, _d.AERO_PROP_GYR_SQ * pd * pd))
        gw, gl = _d.AERO_GEAR_BOX_M
        parts = [
            solver_inertia.box(float(mot['kg']) + m_prop, d_can, h_can, d_can, (0.0, _d.AERO_MOTOR_Y_SHARE * pz, 0.0)),
            solver_inertia.tube(r_skid, wall, ws, rho_cf, 'x', (0.0, 0.0, _d.AERO_WING_Z_M)),
            solver_inertia.box(_d.WING_SKIN_KG_M2 * ws * wc, _d.AERO_WING_SPAN_SHARE * ws, wc, _d.AERO_WING_THICK_M,
                               (0.0, 0.0, _d.AERO_WING_Z_M)),
            solver_inertia.tube(_d.FUSELAGE_TUBE_R_M, wall, abs(saft), rho_cf, 'y', (0.0, 0.5 * saft, 0.0)),
            solver_inertia.box(_d.WING_SKIN_KG_M2 * (sa + fa), stab_b, _d.AERO_TAIL_CHORD_M, fin_h,
                               (0.0, -ta, -_d.AERO_TAIL_Z_SHARE * fin_h)),
            solver_inertia.box(_d.AERO_GEAR_KG, gw, gl, sh, (sx, sfore, _d.AERO_GEAR_Z_SHARE * sh)),
            solver_inertia.box(_d.AERO_GEAR_KG, gw, gl, sh, (-sx, sfore, _d.AERO_GEAR_Z_SHARE * sh)),
        ]
        ixx, iyy, izz = solver_inertia.composite(parts, m, _d.AERO_BODY_BOX_M, trim_axis=1)
    return round(ixx, 3), round(iyy, 3), round(izz, 3)


def arena(crafts, rho, g, lib=None):
    """Flight arena heights, speeds, and maneuver envelopes derived from craft geometry and hover loading."""
    lb = mechatronics.library() if lib is None else lib
    sh, qc, ae = crafts['shared'], crafts['quadcopter'], crafts['aerobat']
    foot_r, q_skid = float(sh['foot_r_m']), float(qc['skid_h_m'])
    q_d = polars.rotor_spec(qc, lb)['diameter_m']
    q_arm, q_m = float(qc['arm_m']), float(qc['mass_kg'])
    r_q = 0.5 * q_d
    a_disc = float(qc['rotors']) * math.pi * r_q * r_q
    v_h = math.sqrt(q_m * g / (2.0 * rho * a_disc))
    floor_m = round(q_skid - foot_r, 1)
    hover_m = round(q_arm, 2)
    top_m = round(_d.ARENA_TOP_HOVER_X * hover_m, 2)
    climb_m_s = round(v_h, 1)
    gm = sh['gimbal']
    most_deg = float(round(float(gm['tilts_deg'][1]) + float(gm['tilt_deg']), -1))
    lean = float(round(g * math.tan(math.radians(most_deg))))
    nose_m_s = round(_d.ARENA_NOSE_VH_SHARE * v_h, 1)
    spot_tol = round(0.5 * q_arm, 2)
    stall = float(ae['stall_deg'])
    rest_rad = math.radians(float(ae['pitch_rest_deg']))
    ae_floor = round(abs(float(ae['strut_aft_m'])) * math.sin(rest_rad)
                     - (float(ae['skid_h_m']) + foot_r) * math.cos(rest_rad), 2)
    a_span, a_chord = float(ae['wing_span_m']), float(ae['wing_chord_m'])
    a_top = float(round(_d.ARENA_AERO_TOP_SPAN_X * a_span + _d.ARENA_AERO_TOP_CHORD_X * a_chord))
    v_stall = math.sqrt(2.0 * float(ae['mass_kg']) * g
                        / (rho * a_span * a_chord * polars.lift_slope(a_span, a_chord) * math.radians(stall)))
    return {
        'floor_m': floor_m, 'hover_m': hover_m, 'high_m': round(_d.ARENA_HIGH_HOVER_X * hover_m, 2), 'top_m': top_m,
        'least_pull': round(_d.ARENA_LEAST_PULL_G * g, 1), 'hover_lean_m_s2': lean,
        'gimbal_most_deg': most_deg, 'nose_m_s': nose_m_s,
        'climb_m_s': climb_m_s, 'descent_m_s': round(0.5 * v_h, 1),
        'orbit_r_m': round(_d.ARENA_ORBIT_R_D_X * q_d, 1), 'orbit_m_s': round(_d.ARENA_ORBIT_V_SHARE * v_h, 1),
        'tictoc_hz': round(0.5 * climb_m_s / (top_m + floor_m), 2), 'tictoc_deg': _d.ARENA_TICTOC_BASE_DEG,
        'height_tol_m': round(2.0 * foot_r, 3), 'speed_tol_m_s': spot_tol,
        'spot_tol_m': spot_tol, 'tilt_tol_rad': round(math.pi / 6.0, 1),
        'ae_floor_m': ae_floor, 'ae_hover_m': round(ae_floor + 0.5 * q_arm, 1),
        'ae_high_m': a_top, 'ae_top_m': a_top,
        'alpha_run_deg': round(_d.ARENA_ALPHA_RUN_SHARE * stall, 1),
        'climb_deg': round(_d.ARENA_CLIMB_STALL_SHARE * stall, 1),
        'harrier_deg': round(stall + _d.ARENA_HARRIER_BLEND_SHARE * float(ae['stall_blend_deg']), 1),
        'v_stall': v_stall,
    }


def body_and_cooling_blocks(crafts, mat, mot, inv, env, g, lib=None):
    """Rigid-body and inverter-heatsink AeroLisp blocks for every craft frame and heavy variant."""
    lb = mechatronics.library() if lib is None else lib
    sink = inv['heatsink']
    qc, he, or_, ae = crafts['quadcopter'], crafts['helicopter'], crafts['ornithopter'], crafts['aerobat']
    q_n, q_m, q_arm = float(qc['rotors']), float(qc['mass_kg']), float(qc['arm_m'])
    q_c = round(q_m / q_n * q_arm * q_arm, 6)
    qh_c = round(float(qc['heavy_kg']) / q_n * q_arm * q_arm, 6)
    base_rb = {'mass': q_m, 'gravity': g, 'inertia_xx': q_c, 'inertia_yy': 2.0 * q_c, 'inertia_zz': q_c,
               'skid_height': float(qc['skid_h_m']), 'foot_radius': float(crafts['shared']['foot_r_m'])}
    quad_rb = {**base_rb, 'hub_x': float(qc['hub_m'][0]), 'hub_y': float(qc['hub_m'][1]), 'hub_z': float(qc['hub_m'][2])}

    def pod(kind, cfg, frame='mass_kg'):
        """A craft's body on its frame, or on its heavy one (`heavy_kg`): its radii of gyration kept."""
        base_i = _craft_inertia(kind, cfg, mat, mot, lb)
        scale = 1.0 if frame == 'mass_kg' else float(cfg[frame]) / float(cfg['mass_kg'])
        ix, iy, iz = (x if frame == 'mass_kg' else round(x * scale, 6) for x in base_i)
        return {**base_rb, 'mass': float(cfg[frame]), 'inertia_xx': ix, 'inertia_yy': iy, 'inertia_zz': iz,
                'skid_height': float(cfg['skid_h_m']), 'skid_span': float(cfg['skid_span_m']),
                'strut_aft': float(cfg['strut_aft_m']), 'strut_fore': float(cfg['strut_fore_m'])}

    sink_m = float(sink['sink_mass_kg'])
    sink_cap = round(sink_m * float(mat['aluminium_housing_j_k_kg']) + float(sink['spreader_j_k']), 1)
    alu = {'sink_mass': sink_m, 'sink_capacity': sink_cap,
           **{k: float(sink[k]) for k in ('r_switches_to_sink', 'r_shunts_to_sink',
                                          'r_sink_to_air_natural', 'r_sink_to_air_forced')}}
    fan_on, fan_full, fan_idle = mechatronics.fan_curve(inv, sink, float(env['ambient_c']))
    fan = {'fan_temp_on': fan_on, 'fan_temp_full': fan_full, 'fan_idle_duty': fan_idle,
           'fan_max_airflow': float(sink['fan_max_airflow']), 'fan_max_rpm': float(sink['fan_max_rpm'])}
    return {
        'base_airframe_2kg': ('rigid_body', base_rb),
        'quad_x_body': ('rigid_body', quad_rb),
        'quad_x_body_heavy': ('rigid_body', {**quad_rb, 'mass': float(qc['heavy_kg']),
                                             'inertia_xx': qh_c, 'inertia_yy': 2.0 * qh_c, 'inertia_zz': qh_c}),
        'heli_pod_boom_body': ('rigid_body', pod('helicopter', he)),
        'heli_pod_boom_body_heavy': ('rigid_body', pod('helicopter', he, 'heavy_kg')),
        'ornithopter_carapace_body': ('rigid_body', pod('ornithopter', or_)),
        'ornithopter_carapace_body_heavy': ('rigid_body', pod('ornithopter', or_, 'heavy_kg')),
        'aerobat_monoplane_body': ('rigid_body', pod('aerobat', ae)),
        'aerobat_monoplane_body_heavy': ('rigid_body', pod('aerobat', ae, 'heavy_kg')),
        'aluminium_finned_block': ('cooling', alu),
        'temp_controlled_fan': ('cooling', fan),
        'finned_aluminium_fan_sink': ('cooling', {**alu, **fan}),
    }
