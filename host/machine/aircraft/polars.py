"""Static aerodynamic polars, rotor geometry, and drive-load shares."""
import math
from typing import Any

from machine import libm
from machine.aircraft import aerobat_form as _aerobat_form, design as _d, servoed
from machine.body import mechatronics
from machine.solver import aero as solver_aero

#: Helmbold 3D finite-wing lift-curve slope, re-exported from `machine.solver.aero`.
lift_slope = solver_aero.lift_slope


def stock_tube_r(mat, od_mm):
    """Outer radius (m) of the stock roll-wrapped carbon tube with outer diameter `od_mm` (`materials.toml`)."""
    for od, _wall in mat['tubes']['stock']:
        if float(od) == float(od_mm):
            return 0.5 * float(od) * 1e-3
    raise KeyError('no stock carbon tube of %.1f mm OD in materials.toml' % float(od_mm))


def kt(rho, ct, d):
    d_f = float(d)
    d2 = d_f * d_f
    return round(float(ct) * rho * (d2 * d2) / (math.tau * math.tau), 8)


def kq(rho, cp, d):
    d_f = float(d)
    d2 = d_f * d_f
    t = math.tau
    return round(float(cp) * rho * (d2 * d2 * d_f) / (t * t * t), 9)


def layout(rotors):
    """Where `rotors` rotors stand round a frame's middle, in arms: `(x right, z ahead)` each, a square's
    corners for four."""
    return tuple((round(math.sqrt(2.0) * math.sin((2 * k - 1) * math.pi / rotors), 12),
                  round(math.sqrt(2.0) * math.cos((2 * k - 1) * math.pi / rotors), 12))
                 for k in range(rotors))


def rotor_spec(cfg, lib, key='propeller', d_key='diameter_m', p_key='pitch_m') -> dict[str, Any]:
    """Resolve propeller or rotor datasheet `cfg[key]` from `lib['propellers']` with inline overrides."""
    base = dict(lib['propellers'][cfg[key]]) if key in cfg else {}
    d = float(cfg.get(d_key, base['diameter_m']))
    p = float(cfg[p_key]) if p_key in cfg else (float(base['pitch_m']) if 'pitch_m' in base else None)
    chord = float(cfg['chord_m']) if 'chord_m' in cfg else (float(base['chord_m']) if 'chord_m' in base else None)
    blades = int(cfg.get('blades', base.get('blades', 2)))
    return {'diameter_m': d, 'pitch_m': p, 'chord_m': chord, 'blades': blades}


def prop_inertia(cfg, mat, lib=None, key='propeller', d_key='diameter_m'):
    """Propeller rotational inertia, kg m^2: explicit override or thin carbon shell (`solver.aero`)."""
    if 'prop_kgm2' in cfg:
        return float(cfg['prop_kgm2'])
    lb = mechatronics.library() if lib is None else lib
    spec = rotor_spec(cfg, lb, key, d_key)
    digits = 5 if d_key == 'diameter_m' else 4
    return round(solver_aero.blade_inertia(
        spec['diameter_m'], mat['cf_kg_m3'], mat['min_wall_m'], blades=spec['blades'],
        chord_m=spec['chord_m']), digits)


def aerobat_geometry(ae):
    """Resolve `(wing_span, wing_chord, wing_area, tail_arm)` for an aerobat from `aerobat_form` unless overridden."""
    span = float(ae['wing_span_m'])
    k = span / (2.0 * _aerobat_form.HALF)
    if 'wing_chord_m' in ae:
        chord = float(ae['wing_chord_m'])
        area = round(span * chord, 6)
    else:
        area = round(_aerobat_form.wing_area(k), 6)
        chord = area / span
    arm = float(ae['tail_arm_m']) if 'tail_arm_m' in ae else round(_aerobat_form.tail_arm(k), 6)
    return span, chord, area, arm


def span_efficiency(ae):
    """Whole-airframe span efficiency `e`, derived via `solver.aero.airframe_oswald` unless overridden."""
    if 'span_efficiency' in ae:
        return float(ae['span_efficiency'])
    span, chord, _area, _arm = aerobat_geometry(ae)
    return solver_aero.airframe_oswald(span, chord, ae['cd0'])


def propwash(ae, prop_d):
    """Slipstream tail lift immersion share, derived via `solver.aero.propwash_share` unless overridden."""
    if 'propwash_share' in ae:
        return float(ae['propwash_share'])
    span, chord, _area, _arm = aerobat_geometry(ae)
    return solver_aero.propwash_share(prop_d, span, chord, ae['stab_area_m2'])


def cd_induced(ae):
    """A wing's drag due to lift by its lift coefficient squared, 1 / (pi e AR): `e` the airframe's own span
    efficiency (`span_efficiency`), its fuselage's and its viscous drag due to lift in it."""
    span, chord, _area, _arm = aerobat_geometry(ae)
    ar = span / chord
    return float(ae.get('cd_induced', round(1.0 / (math.pi * span_efficiency(ae) * ar), 3)))


def profile_share(rotor, pitch_deg, gear=1.0):
    """The share of `rotor`'s (`rotor_spec`) torque at `pitch_deg` that is its blades' own at none (`rotor_bemt`)."""
    full, none = (solver_aero.rotor_bemt(rotor['diameter_m'], pitch, gear, blades=rotor['blades'], chord_m=rotor['chord_m'])[1]
                  for pitch in (math.radians(float(pitch_deg)), 0.0))
    return round(none / full, 2)


def _heli_drag_shares(he, lb):
    """(profile, induced, cyclic) shares of the main rotor's torque at full collective, and the tail rotor's profile's at its
    whole pitch: a profile's its own blades' at none - the main's taken at the inflow's floor, 0.35, a hover's torque stood
    2.5 times a 550's and the tail's thrust against it leant the helicopter 12 degrees; the tail's taken as the main's, a
    hover took 10 W more for a tail pitched further."""
    prof = float(he.get('profile_drag_share', profile_share(
        rotor_spec(he, lb, 'main_rotor'), he['collective_deg'], float(he['main_gear']))))
    ind = float(he.get('induced_drag_share', round(2.0 - prof, 2)))
    ratio = float(he['cyclic_deg']) / float(he['collective_deg'])
    cyc = float(he.get('cyclic_drag_share', round(ratio * ratio, 1)))
    return prof, ind, cyc, profile_share(rotor_spec(he, lb, 'tail_rotor', 'tail_diameter_m'), he['tail_pitch_deg'])


def _drive_loads(shares, ae, inv, inf_fl, o_cl, o_pulse, a_pw):
    prof, ind, cyc, tail_prof = shares
    cd0, cdi = float(ae['cd0']), cd_induced(ae)
    wep_ratio = float(inv['wep_amps']) / float(inv['flight_amps'])
    ae_tp = round(1.0 + _d.AERO_LOAD_TAIL_PW_X * a_pw * (cd0 + cdi), 2)
    return {
        'swashplate_tail_load': ('drive_load', {
            'main_base': round(_d.HELI_LOAD_BASE_X * prof, 2), 'main_collective': ind,
            'main_cyclic': round(_d.HELI_LOAD_CYC_X * cyc, 2), 'main_ceiling': round(1.0 + 0.5 * cyc, 2),
            'tail_base': tail_prof, 'tail_pitch': round(1.0 + 0.5 * cyc, 2), 'tail_ceiling': 1.0,
        }),
        'ornithopter_wing_load': ('drive_load', {
            'main_base': round(inf_fl + 0.5 * o_cl, 2),
            'main_collective': round(1.0 + 2.0 * o_pulse + 0.5 * o_cl, 2),
            'main_cyclic': round(inf_fl + _d.ORNI_LOAD_CYC_SHARE * o_pulse, 2),
            'main_ceiling': round(1.0 + _d.ORNI_LOAD_CEIL_SHARE * o_pulse, 2),
            'tail_base': round(inf_fl + _d.ORNI_LOAD_TAIL_CL_SHARE * o_cl, 2),
            'tail_pitch': round(1.0 + o_pulse + _d.ORNI_LOAD_TAIL_CL_SHARE * o_cl, 2),
            'tail_ceiling': round(1.0 + _d.ORNI_LOAD_CYC_SHARE * o_pulse, 2),
        }),
        'aerobat_prop_load': ('drive_load', {
            'main_base': round(inf_fl - _d.AERO_LOAD_BASE_CD0_SHARE * cd0, 2),
            'main_collective': round(_d.AERO_LOAD_COLL_PW_SHARE * a_pw + _d.AERO_LOAD_COLL_CDI_SHARE * cdi, 2),
            'main_cyclic': round(a_pw - _d.AERO_LOAD_CYC_CDI_SHARE * cdi, 2),
            'main_ceiling': round(wep_ratio / _d.AERO_LOAD_WEP_DIV, 2),
            'tail_base': round(inf_fl - a_pw * cd0, 2), 'tail_pitch': ae_tp, 'tail_ceiling': ae_tp,
        }),
    }


def _helicopter_blocks(he, mat, lb, rho, j0, inf_fl, *, rack):
    """The helicopter's main and tail rotor's blocks: its blades' own momentum polars where it states none, its blades'
    inertia and its disc's drag's shares, its swashplate's `rack` of servos."""
    mr = rotor_spec(he, lb, 'main_rotor')
    tr = rotor_spec(he, lb, 'tail_rotor', 'tail_diameter_m')
    h_d, ht_d = mr['diameter_m'], tr['diameter_m']
    h_r, ht_r = 0.5 * h_d, 0.5 * ht_d
    h_gear = float(he['main_gear'])
    ht_gear = float(he['tail_belt']) / h_gear                 # the tail rotor's turns a motor turn, by its belt
    coll_lim, cyc_lim, tail_lim = (math.radians(float(he[k])) for k in ('collective_deg', 'cyclic_deg', 'tail_pitch_deg'))
    h_ct, h_cp = ((float(he['ct']), float(he['cp'])) if 'ct' in he
                  else solver_aero.rotor_bemt(h_d, coll_lim, h_gear, blades=mr['blades'], chord_m=mr['chord_m'], power=_d.HELI_POWER_SHARE))
    ht_ct_s, ht_cp = solver_aero.rotor_bemt(ht_d, tail_lim, ht_gear, step_up=True, blades=tr['blades'], chord_m=tr['chord_m'])
    ht_ct = float(he['tail_ct']) if 'tail_ct' in he else ht_ct_s
    h_kt, h_kq = round(kt(rho, h_ct, h_d), 7), kq(rho, h_cp, h_d)
    h_kcyc = round(h_kt * 0.5 * libm.tan(cyc_lim) * j0 * h_r, 6)
    ht_kt, ht_kq = round(kt(rho, ht_ct, ht_d), 6), kq(rho, ht_cp, ht_d)
    h_pitch = float(he.get('pitch_m', round(0.75 * math.pi * h_d * libm.tan(coll_lim), 4)))
    cf, wall = mat['cf_kg_m3'], mat['min_wall_m']
    h_j = round(solver_aero.blade_inertia(h_d, cf, wall, blades=mr['blades'], chord_m=mr['chord_m']) / (h_gear * h_gear), 6)
    ht_j = round(solver_aero.blade_inertia(ht_d, cf, wall, blades=tr['blades'], chord_m=tr['chord_m']) * (ht_gear * ht_gear), 6)
    h_prof, h_ind, h_cyc, _tail_prof = _heli_drag_shares(he, lb)
    h_sl, h_fr = servoed.slews(rack)
    return {
        'swashplate_550_3d': ('main_rotor', {
            'disc_height': float(he['disc_height_m']), 'radius': h_r, 'main_gear': h_gear,
            'collective_limit': coll_lim, 'cyclic_limit': cyc_lim, 'k_thrust': h_kt, 'k_cyclic': h_kcyc,
            'k_drag': h_kq, 'rotor_inertia': h_j, 'profile_drag_share': h_prof, 'induced_drag_share': h_ind,
            'cyclic_drag_share': h_cyc, 'inflow_j0': j0, 'blade_pitch': h_pitch, 'inflow_floor': inf_fl,
            'pitch_slew': h_sl['pitch'], 'roll_slew': h_sl['roll'], 'servo_frame': h_fr,
        }),
        'tail_110_antitorque': ('tail_rotor', {
            'boom_arm': float(he['tail_boom_m']), 'radius': ht_r, 'tail_gear': ht_gear,
            'pitch_limit': tail_lim, 'k_thrust': ht_kt, 'k_drag': ht_kq, 'rotor_inertia': ht_j,
            'yaw_slew': h_sl['yaw'], 'servo_frame': h_fr,
        }),
    }


def _flapper_block(or_, mat, rho, j0, inf_fl, *, rack):
    """(the ornithopter's wings' block, their glide's lift slope, their beat's pulse): their polars flapped where it states
    none, their spars' inertia geared to the motor, their arms folded and pitched, their `rack` of servos."""
    cf, wall = mat['cf_kg_m3'], mat['min_wall_m']
    o_span, o_chord, o_gear = float(or_['wing_span_m']), float(or_['wing_chord_m']), float(or_['gear_ratio'])
    o_stroke, o_pitch, o_sweep = (math.radians(float(or_[k])) for k in ('stroke_deg', 'pitch_deg', 'sweep_fold_deg'))
    o_arc = o_span * o_stroke
    o_dyn = rho * (4.0 * o_span * o_chord) * (o_arc * o_arc) / (o_gear * o_gear)
    o_ct, o_cp, o_cl = ((float(or_['ct_stroke']), float(or_['cp_stroke']), float(or_['cl_glide']))
                        if 'ct_stroke' in or_
                        else solver_aero.flapping_polar(o_span, o_chord, o_stroke, o_pitch, o_sweep, o_gear))
    o_kt, o_kq = round(o_ct * o_dyn, 7), round(o_cp * o_dyn * o_arc, 9)
    r_og = o_stroke / o_gear
    o_j = round(0.5 * solver_aero.blade_inertia(2.0 * o_span, cf, wall, blades=2, chord_m=o_chord) * (r_og * r_og), 6)
    o_pitch_m = round(math.tau * o_arc * libm.tan(o_pitch) / o_gear, 5)
    sh_x, fore_z, aft_z = float(or_['shoulder_x_m']), float(or_['fore_z_m']), float(or_['aft_z_m'])
    p_arm = 0.5 * (fore_z - aft_z) * libm.cos(o_sweep) * libm.cos(o_pitch)
    r_arm = sh_x * libm.cos(o_sweep)
    o_pulse = float(or_.get('beat_pulse', solver_aero.flapping_beat_pulse(o_stroke, o_pitch)))
    o_sl, o_fr = servoed.slews(rack)
    return {
        'dune_4wing_flapper': ('flapping_wings', {
            'wing_span': o_span, 'wing_chord': o_chord, 'shoulder_x': sh_x,
            'fore_z': fore_z, 'aft_z': aft_z, 'shoulder_y': float(or_['shoulder_y_m']),
            'stroke_limit': o_stroke, 'pitch_limit': o_pitch, 'sweep_fold_limit': o_sweep,
            'k_thrust': o_kt, 'k_lift': o_cl, 'k_pitch': round(o_kt * p_arm, 7), 'k_roll': round(o_kt * r_arm, 7),
            'k_yaw': round(o_kt * sh_x, 7), 'k_drag': o_kq, 'rotor_inertia': o_j,
            'blade_pitch': o_pitch_m, 'inflow_j0': j0, 'inflow_floor': inf_fl, 'gear_ratio': o_gear,
            'beat_pulse': o_pulse,
            'profile_drag_share': round(inf_fl - _d.ORNI_PROF_PULSE_SHARE * o_pulse, 2),
            'induced_drag_share': round(1.0 + _d.ORNI_IND_PULSE_SHARE * o_pulse + _d.ORNI_IND_CL_SHARE * o_cl, 2),
            'cyclic_drag_share': round(_d.ORNI_CYC_PULSE_SHARE * o_pulse, 2),
            'pitch_slew': o_sl['pitch'], 'roll_slew': o_sl['roll'], 'yaw_slew': o_sl['yaw'], 'servo_frame': o_fr,
        }),
    }, o_cl, o_pulse


def _quad_rotors(qc, q15, mat, lb, rho, j0):
    """(the quad's 16 in rotors, its 15 in ones): their blade elements' polars where the quad states none."""
    qp = rotor_spec(qc, lb)
    q_d, q_p, q_arm = qp['diameter_m'], qp['pitch_m'], float(qc['arm_m'])
    q_ct, q_cp = ((float(qc['ct']), float(qc['cp'])) if 'ct' in qc
                  else solver_aero.propeller_bemt(q_d, q_p, blades=qp['blades']))
    q_kt, q_kq = kt(rho, q_ct, q_d), kq(rho, q_cp, q_d)
    q_half = float(qc.get('disc_half_m', solver_aero.disc_half_height(q_d)))
    q_rot = {'rotors': int(qc['rotors']), 'arm_length': q_arm, 'disc_height': float(qc['disc_height_m']),
             'disc_radius': 0.5 * q_d, 'disc_half_height': q_half, 'k_thrust': q_kt,
             'k_drag': q_kq, 'inflow_j0': j0, 'blade_pitch': q_p,
             'prop_inertia': prop_inertia(qc, mat, lb)}

    qp15 = rotor_spec(q15, lb)
    q15_d, q15_p = qp15['diameter_m'], qp15['pitch_m']
    q15_ct, q15_cp = ((float(q15['ct']), float(q15['cp'])) if 'ct' in q15
                      else solver_aero.propeller_bemt(q15_d, q15_p, blades=qp15['blades']))
    q15_rot = {**q_rot, 'disc_radius': 0.5 * q15_d,
               'disc_half_height': solver_aero.disc_half_height(q15_d),
               'blade_pitch': q15_p, 'prop_inertia': prop_inertia(q15, mat, lb),
               'k_thrust': kt(rho, q15_ct, q15_d), 'k_drag': kq(rho, q15_cp, q15_d)}
    return q_rot, q15_rot


def _surface_gains(ae, qc, g, q_kt, a_pd, a_pw, limits):
    """(pitch, roll, yaw) N m a (m/s)^2 a radian of the aerobat's surfaces at their `limits` (rad): its stated coefficients',
    or its tail's in the propwash at the quad's 3 g governor's speed."""
    a_span, a_chord, a_area, a_arm = aerobat_geometry(ae)
    a_stab, a_fin = float(ae['stab_area_m2']), float(ae['fin_area_m2'])
    el_lim, ai_lim, ru_lim = limits
    if 'cm_elev' in ae:
        a_kp = round(float(ae['cm_elev']) * a_stab * a_arm, 8)
        a_kr = round(float(ae['cl_ail']) * a_area * 0.25 * a_span, 8)
        a_ky = round(float(ae['cn_rud']) * a_fin * a_arm, 8)
    else:
        w_hover = math.sqrt(float(qc['mass_kg']) * g / (float(qc['rotors']) * q_kt))
        a_mw = _d.GOV_3G_QUANTUM * round(w_hover * math.sqrt(3.0) / _d.GOV_3G_QUANTUM)
        a_kp, a_kr, a_ky = solver_aero.control_moments(
            a_span, a_chord, a_stab, a_fin, a_arm, a_pd, ae['prop_z_m'], elev_rad=el_lim, ail_rad=ai_lim, rud_rad=ru_lim,
            propwash_share=a_pw, flap_share=ae['flap_share'], aileron_share=float(ae.get('aileron_share', _aerobat_form.AILERON)),
            vector_rad=math.radians(float(ae.get('vector_deg', 0.0))), weight_n=float(ae['mass_kg']) * g, gov_rad_s=a_mw, vect_gov_rad_s=a_mw)
    return a_kp, a_kr, a_ky


def aero_blocks(crafts, mat, inv, rho, g=None, lib=None):
    """{name: (kind, fields)} the aerodynamics' blocks of the spec's `crafts` in air of `rho` kg/m^3: what a craft's text
    `use`s by name."""
    from machine.aircraft import heliquad_blocks
    if g is None:
        g = float(mechatronics.environment(None)['g_m_s2'])
    lb = mechatronics.library() if lib is None else lib
    sh = crafts['shared']
    qc, q15 = crafts['quadcopter'], crafts['quadcopter_15in']
    he, or_, ae = crafts['helicopter'], crafts['ornithopter'], crafts['aerobat']
    j0 = float(sh.get('inflow_j0', solver_aero.ZERO_THRUST_SLIP))
    inf_fl = float(sh.get('inflow_floor', solver_aero.WAKE_INFLOW_FLOOR))

    q_rot, q15_rot = _quad_rotors(qc, q15, mat, lb, rho, j0)
    rk = servoed.racks(crafts, lb['servos'])
    flapper, o_cl, o_pulse = _flapper_block(or_, mat, rho, j0, inf_fl, rack=rk['ornithopter'])
    a_sl, a_fr = servoed.slews(rk['aerobat'])

    ap = rotor_spec(ae, lb, 'propeller', 'prop_diameter_m', 'prop_pitch_m')
    a_span, a_chord, a_area, a_arm = aerobat_geometry(ae)
    a_pd, a_pp = ap['diameter_m'], ap['pitch_m']
    a_ct, a_cp = ((float(ae['ct']), float(ae['cp'])) if 'ct' in ae
                  else solver_aero.propeller_bemt(a_pd, a_pp, blades=ap['blades']))
    a_kt, a_kq = round(kt(rho, a_ct, a_pd), 7), kq(rho, a_cp, a_pd)
    a_stab, a_fin = float(ae['stab_area_m2']), float(ae['fin_area_m2'])
    a_span_eff, a_pw = span_efficiency(ae), propwash(ae, a_pd)
    el_lim = math.radians(float(ae['elevator_deg']))
    ai_lim = math.radians(float(ae['aileron_deg']))
    ru_lim = math.radians(float(ae['rudder_deg']))
    a_kp, a_kr, a_ky = _surface_gains(ae, qc, g, q_rot['k_thrust'], a_pd, a_pw, (el_lim, ai_lim, ru_lim))
    return {
        'standard_airframe': ('airframe', {'air_density': rho, 'parasite_cda': float(sh['parasite_cda'])}),
        'monoplane_airframe': ('airframe', {'air_density': rho, 'parasite_cda': float(ae['parasite_cda'])}),
        'heliquad_airframe': ('airframe', {'air_density': rho, 'parasite_cda': float(crafts['heliquad']['parasite_cda'])}),
        **heliquad_blocks.aero(crafts, lb, rho, (j0, inf_fl), servoed.slews(rk['heliquad'])),
        'quad_x_16x14': ('rotors', q_rot),
        'quad_x_15x13': ('rotors', q15_rot),
        **_helicopter_blocks(he, mat, lb, rho, j0, inf_fl, rack=rk['helicopter']),
        **flapper,
        'unlimited_3d_monoplane': ('aero_surfaces', {
            'wing_span': a_span, 'wing_chord': a_chord, 'wing_area': a_area,
            'prop_radius': 0.5 * a_pd, 'prop_z': float(ae['prop_z_m']),
            'tail_arm': a_arm, 'stab_area': a_stab, 'fin_area': a_fin,
            'k_thrust': a_kt, 'k_drag': a_kq, 'blade_pitch': a_pp,
            'inflow_j0': j0, 'prop_inertia': prop_inertia(ae, mat, lb, 'propeller', 'prop_diameter_m'),
            'cl_alpha': lift_slope(a_span, a_chord), 'cd0': float(ae['cd0']), 'cd_induced': cd_induced(ae),
            'span_efficiency': a_span_eff,
            'elevator_limit': el_lim, 'aileron_limit': ai_lim, 'rudder_limit': ru_lim,
            'k_pitch': a_kp, 'k_roll': a_kr, 'k_yaw': a_ky,
            'propwash_share': a_pw, 'inflow_floor': inf_fl,
            'pitch_slew': a_sl['pitch'], 'roll_slew': a_sl['roll'], 'yaw_slew': a_sl['yaw'], 'servo_frame': a_fr,
        }),
        **_drive_loads(_heli_drag_shares(he, lb), ae, inv, inf_fl, o_cl, o_pulse, a_pw),
    }
