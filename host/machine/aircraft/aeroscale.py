"""A craft's block resized by its text: what the stated fields lead to, scaled from the inherited.

    aeroscale.derived('main_rotor', out, inherited, {'radius'})     # thrust by radius^4, drag by radius^5, ...
"""
import math

from machine import libm
from machine.aircraft import polars


def _own(k, inherited, explicit):
    """Whether field `k` is to follow the inherited block: it has one and the text states none."""
    return k not in explicit and k in inherited


def _scale_pow(out, inherited, explicit, s, pairs):
    """Each field of `pairs` (field, power) not stated, its inherited value times `s` to its power."""
    for k, p in pairs:
        if _own(k, inherited, explicit):
            out[k] = inherited[k] * s ** p


def _beaten(out, inherited, explicit):
    """The wings' thrust, drag, inertia and advance as their span, chord, stroke and gear are resized: a beat's
    v^2 over its swept area."""
    sb, sc = out['wing_span'] / inherited['wing_span'], out['wing_chord'] / inherited['wing_chord']
    st, sg = out['stroke_limit'] / inherited['stroke_limit'], out['gear_ratio'] / inherited['gear_ratio']
    dyn = (sb ** 3) * sc * (st ** 2) / (sg ** 2)
    if _own('k_thrust', inherited, explicit):
        out['k_thrust'] = inherited['k_thrust'] * dyn
    if _own('k_drag', inherited, explicit):
        out['k_drag'] = inherited['k_drag'] * dyn * sb * st
    if _own('rotor_inertia', inherited, explicit):
        out['rotor_inertia'] = inherited['rotor_inertia'] * dyn
    if _own('blade_pitch', inherited, explicit):
        out['blade_pitch'] = inherited['blade_pitch'] * sb * st / sg


def _levered(out, inherited, explicit, kt_r):
    """The wings' torques' gains as their thrust grows `kt_r` times and their arms, fold and pitch move."""
    c_sw0 = math.cos(inherited.get('sweep_fold_limit', 0.0))
    c_sw1 = math.cos(out.get('sweep_fold_limit', 0.0))
    p0 = (inherited.get('fore_z', 0.0) - inherited.get('aft_z', 0.0)) * c_sw0 * math.cos(
        inherited.get('pitch_limit', 0.0))
    p1 = (out.get('fore_z', 0.0) - out.get('aft_z', 0.0)) * c_sw1 * math.cos(
        out.get('pitch_limit', 0.0))
    y0, y1 = inherited.get('shoulder_x', 0.0), out.get('shoulder_x', 0.0)
    for k, a0, a1 in (('k_pitch', p0, p1), ('k_roll', y0 * c_sw0, y1 * c_sw1), ('k_yaw', y0, y1)):
        if _own(k, inherited, explicit) and a0 != 0.0:
            out[k] = inherited[k] * kt_r * (a1 / a0)


def _blade_pitch_by(limit, out, inherited, explicit):
    """The blades' pitch by the tangent of their `limit`, where that one is told and the pitch is not."""
    tan0 = libm.tan(inherited.get(limit, 0.0))
    if limit in explicit and 'blade_pitch' not in explicit and 'blade_pitch' in out and tan0 > 0.0:
        out['blade_pitch'] = out['blade_pitch'] * libm.tan(out[limit]) / tan0


def _derive_flapping(out, inherited, explicit):
    """The ornithopter's beating wings."""
    dims = ('wing_span', 'wing_chord', 'stroke_limit', 'gear_ratio')
    if any(k in explicit for k in dims) and all(inherited.get(k, 0.0) > 0.0 for k in dims):
        _beaten(out, inherited, explicit)
    _blade_pitch_by('pitch_limit', out, inherited, explicit)
    if not (inherited.get('k_thrust', 0.0) > 0.0 and 'k_thrust' in out):
        return
    kt_r = out['k_thrust'] / inherited['k_thrust']
    arms = ('fore_z', 'aft_z', 'shoulder_x', 'sweep_fold_limit', 'pitch_limit')
    if kt_r != 1.0 or any(k in explicit for k in arms):
        _levered(out, inherited, explicit, kt_r)


#: Each of a wing's surfaces' gains: what resizes it, the two sizes it goes by, its surface's limit.
_SURFACES = (('k_pitch', ('stab_area', 'tail_arm', 'elevator_limit'), ('stab_area', 'tail_arm'), 'elevator_limit'),
             ('k_roll', ('wing_span', 'wing_chord', 'wing_area', 'aileron_limit'), ('wing_area', 'wing_span'),
              'aileron_limit'),
             ('k_yaw', ('fin_area', 'tail_arm', 'rudder_limit'), ('fin_area', 'tail_arm'), 'rudder_limit'))


def _steered(out, inherited, explicit):
    """The aerobat's surfaces' torques' gains, each by its area, its arm and its limit's sine (_SURFACES)."""
    for k, triggers, keys, lim in _SURFACES:
        if not any(t in explicit for t in triggers) or not _own(k, inherited, explicit):
            continue
        denom = inherited.get(keys[0], 0.0) * inherited.get(keys[1], 0.0) * math.sin(inherited.get(lim, 0.0))
        if denom > 0.0:
            out[k] = inherited[k] * (out[keys[0]] * out[keys[1]] * math.sin(out[lim])) / denom


def _derive_surfaces(out, inherited, explicit):
    """The aerobat's wing, its tail and its propeller."""
    if 'wing_area' not in explicit and 'wing_span' in out and 'wing_chord' in out:
        out['wing_area'] = out['wing_span'] * out['wing_chord']
    resized = ('wing_span' in explicit or 'wing_chord' in explicit) and out.get('wing_chord', 0.0) > 0.0
    if resized and 'cd_induced' not in explicit and 'span_efficiency' in out:
        out['cd_induced'] = polars.cd_induced({'wing_span_m': out['wing_span'], 'wing_chord_m': out['wing_chord'],
                                               'span_efficiency': out['span_efficiency']})
    if resized and _own('cl_alpha', inherited, explicit):
        out['cl_alpha'] = polars.lift_slope(out['wing_span'], out['wing_chord'])
    if 'prop_radius' in explicit and inherited.get('prop_radius', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['prop_radius'] / inherited['prop_radius'],
                   (('blade_pitch', 1), ('k_thrust', 4), ('k_drag', 5), ('prop_inertia', 5)))
    _steered(out, inherited, explicit)


def _derive_rotors(out, inherited, explicit):
    """The quad's propellers."""
    if 'disc_radius' in explicit and inherited.get('disc_radius', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['disc_radius'] / inherited['disc_radius'],
                   (('disc_half_height', 1), ('blade_pitch', 1), ('k_thrust', 4), ('k_drag', 5),
                    ('prop_inertia', 5)))


def _drag_share_scaled(inherited, out):
    """The cyclic's share of the drag by the square of its limit over the collective's, against the inherited
    craft's."""
    c_cy0, c_co0 = inherited.get('cyclic_limit', 0.0), inherited.get('collective_limit', 0.0)
    if c_cy0 > 0.0 and c_co0 > 0.0 and out.get('collective_limit', 0.0) > 0.0 and 'cyclic_drag_share' in inherited:
        out['cyclic_drag_share'] = (inherited['cyclic_drag_share']
                                    * ((out['cyclic_limit'] / out['collective_limit']) / (c_cy0 / c_co0)) ** 2)


def _cyclic_scaled(out, inherited, explicit):
    """The main rotor's cyclic: its drag's share by its limit over the collective's, its moment by its thrust's tilt on
    its hub's stiffness."""
    if ('cyclic_limit' in explicit or 'collective_limit' in explicit) and 'cyclic_drag_share' not in explicit:
        _drag_share_scaled(inherited, out)
    if (not any(k in explicit for k in ('radius', 'cyclic_limit', 'inflow_j0', 'k_thrust'))
            or not _own('k_cyclic', inherited, explicit)):
        return
    c0 = (inherited.get('k_thrust', 0.0) * math.tan(inherited.get('cyclic_limit', 0.0))
          * inherited.get('inflow_j0', 0.0) * inherited.get('radius', 0.0))
    if c0 > 0.0:
        c1 = out['k_thrust'] * math.tan(out['cyclic_limit']) * out['inflow_j0'] * out['radius']
        out['k_cyclic'] = inherited['k_cyclic'] * (c1 / c0)


def _derive_main_rotor(out, inherited, explicit):
    """The helicopter's main rotor."""
    if 'radius' in explicit and inherited.get('radius', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['radius'] / inherited['radius'],
                   (('blade_pitch', 1), ('k_thrust', 4), ('k_drag', 5), ('rotor_inertia', 5)))
    if ('main_gear' in explicit and inherited.get('main_gear', 0.0) > 0.0 and out.get('main_gear', 0.0) > 0.0
            and 'rotor_inertia' not in explicit and 'rotor_inertia' in out):
        r_mg = inherited['main_gear'] / out['main_gear']
        out['rotor_inertia'] = out['rotor_inertia'] * (r_mg * r_mg)
    _blade_pitch_by('collective_limit', out, inherited, explicit)
    _cyclic_scaled(out, inherited, explicit)


def _derive_tail_rotor(out, inherited, explicit):
    """The helicopter's tail rotor."""
    if 'radius' in explicit and inherited.get('radius', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['radius'] / inherited['radius'],
                   (('k_thrust', 4), ('k_drag', 5), ('rotor_inertia', 5)))
    if ('tail_gear' in explicit and inherited.get('tail_gear', 0.0) > 0.0 and out.get('tail_gear', 0.0) > 0.0
            and 'rotor_inertia' not in explicit and 'rotor_inertia' in out):
        out['rotor_inertia'] = out['rotor_inertia'] * (out['tail_gear'] / inherited['tail_gear']) ** 2


def _rigid_axes(d, planar_z):
    """(x, y, z) m the half axes the inertia of `d` goes by: its hull's, else its skids'; None where it states neither."""
    if all(d.get(k, 0.0) > 0.0 for k in ('hub_x', 'hub_y', 'hub_z')):
        return d['hub_x'], d['hub_y'], d['hub_z']
    span = 0.5 * abs(d.get('strut_fore', 0.0) - d.get('strut_aft', 0.0))
    h = d.get('skid_height', 0.0)
    if d.get('skid_span', 0.0) > 0.0 and h > 0.0 and span > 0.0:
        return (d['skid_span'], span, h) if planar_z else (d['skid_span'], h, span)
    return None


def _inertia_scaled(ax0, ax1, explicit, inherited, m_r, out):
    """The craft's moments by its mass and its square sizes across each axis, those not told."""
    (x0, y0, z0), (x1, y1, z1) = ax0, ax1
    for k, n0, n1 in (('inertia_xx', y0 * y0 + z0 * z0, y1 * y1 + z1 * z1),
                      ('inertia_yy', x0 * x0 + z0 * z0, x1 * x1 + z1 * z1),
                      ('inertia_zz', x0 * x0 + y0 * y0, x1 * x1 + y1 * y1)):
        if k not in explicit and k in inherited and n0 > 0.0:
            out[k] = inherited[k] * m_r * (n1 / n0)


def _derive_rigid_body(out, inherited, explicit):
    """A craft's mass and its inertia by it and by its form's axes."""
    m_r = (out['mass'] / inherited['mass']
           if 'mass' in explicit and inherited.get('mass', 0.0) > 0.0 else 1.0)
    geom = ('hub_x', 'hub_y', 'hub_z', 'skid_span', 'skid_height', 'strut_aft', 'strut_fore')
    planar_z = inherited.get('inertia_zz', 0.0) > inherited.get('inertia_yy', 0.0)
    ax0 = _rigid_axes(inherited, planar_z) if any(k in explicit for k in geom) else None
    ax1 = _rigid_axes(out, planar_z) if ax0 is not None else None
    if ax0 is not None and ax1 is not None:
        _inertia_scaled(ax0, ax1, explicit, inherited, m_r, out)
    elif m_r != 1.0:
        _scale_pow(out, inherited, explicit, m_r,
                   (('inertia_xx', 1), ('inertia_yy', 1), ('inertia_zz', 1)))


def _derive_cooling(out, inherited, explicit):
    """The drives' heat sink."""
    if 'sink_mass' in explicit and inherited.get('sink_mass', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['sink_mass'] / inherited['sink_mass'],
                   (('sink_capacity', 1),))


def _derive_governor(out, inherited, explicit):
    """The tail's speed over the main rotor's."""
    if not (('main_speed' in explicit or 'tail_speed' in explicit) and 'tail_ratio' not in explicit):
        return
    m0, t0 = inherited.get('main_speed', 0.0), inherited.get('tail_speed', 0.0)
    if m0 > 0.0 and t0 > 0.0 and out.get('main_speed', 0.0) > 0.0 and 'tail_ratio' in inherited:
        out['tail_ratio'] = inherited['tail_ratio'] * (out['tail_speed'] / out['main_speed']) / (t0 / m0)


def _derive_observers(out, inherited, explicit):
    """The observers' bandwidths."""
    if 'turn_bandwidth' in explicit and inherited.get('turn_bandwidth', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['turn_bandwidth'] / inherited['turn_bandwidth'],
                   (('pull_bandwidth', 1), ('wind_bandwidth', 1)))
    if not (('wind_bandwidth' in explicit or 'turn_bandwidth' in explicit) and 'wind_regularization' not in explicit):
        return
    w0, w1 = inherited.get('wind_bandwidth', 0.0), out.get('wind_bandwidth', 0.0)
    if w0 > 0.0 and w1 > 0.0 and 'wind_regularization' in inherited:
        out['wind_regularization'] = inherited['wind_regularization'] * w0 / w1


def _derive_envelope(out, inherited, explicit):
    """The heights and leans flown at."""
    if 'hover_height' in explicit and inherited.get('hover_height', 0.0) > 0.0:
        _scale_pow(out, inherited, explicit, out['hover_height'] / inherited['hover_height'],
                   (('high_height', 1), ('top_height', 1)))
    if ('hover_lean' in explicit and 'sky_lean' not in explicit and inherited.get('hover_lean', 0.0) > 0.0
            and 'sky_lean' in inherited):
        out['sky_lean'] = inherited['sky_lean'] * out['hover_lean'] / inherited['hover_lean']


def _derive_vertical(out, _inherited, explicit):
    """The climb's wake's floor and the settling's damping."""
    if 'settle_kd' not in explicit and 'settle_kp' in out:
        out['settle_kd'] = 2.0 * out['settle_kp']
    if 'wake_floor' not in explicit and 'climb_speed' in out:
        out['wake_floor'] = 2.0 * out['climb_speed']


def _spot_kp_scaled(inherited, out):
    """The place's stiffness by its orbit's radius, the pull at its edge the inherited craft's."""
    r0, r1 = inherited.get('orbit_radius', 0.0), out.get('orbit_radius', 0.0)
    if r0 > 0.0 and r1 > 0.0 and 'spot_kp' in inherited:
        out['spot_kp'] = inherited['spot_kp'] * r0 / r1


def _derive_horizontal(out, inherited, explicit):
    """The lap's time and the place's gains."""
    if 'lap_duration' not in explicit and 'orbit_radius' in out and out.get('orbit_speed', 0.0) > 0.0:
        out['lap_duration'] = math.tau * out['orbit_radius'] / out['orbit_speed']
    if 'orbit_radius' in explicit and 'spot_kp' not in explicit:
        _spot_kp_scaled(inherited, out)
    if not (('spot_kp' in explicit or 'orbit_radius' in explicit) and 'spot_kd' not in explicit):
        return
    k0, k1 = inherited.get('spot_kp', 0.0), out.get('spot_kp', 0.0)
    if k0 > 0.0 and k1 > 0.0 and 'spot_kd' in inherited:
        out['spot_kd'] = inherited['spot_kd'] * math.sqrt(k1 / k0)


_BLOCK_DERIVERS = {
    'rotors': _derive_rotors,
    'main_rotor': _derive_main_rotor,
    'tail_rotor': _derive_tail_rotor,
    'flapping_wings': _derive_flapping,
    'aero_surfaces': _derive_surfaces,
    'rigid_body': _derive_rigid_body,
    'cooling': _derive_cooling,
    'governor': _derive_governor,
    'observers': _derive_observers,
    'envelope': _derive_envelope,
    'vertical': _derive_vertical,
    'horizontal': _derive_horizontal,
}


def derived(kind, out, inherited, explicit):
    """Each field of block `kind`'s `out` that follows from what its text states, `explicit` its fields, laid in it: the
    `inherited` block's scaled by physics' own laws. Nothing where the kind has no such field."""
    fn = _BLOCK_DERIVERS.get(kind)
    if fn is not None:
        fn(out, inherited, explicit)
