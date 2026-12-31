"""Physical, dynamic and kinematic block schemas and static scaling for AeroLisp."""
import math

from machine.aircraft import aeroscale, compile as aircraft_compile, design, solved
from machine.body import mechatronics
from machine.solver import tumbles


def _sp(s):
    return tuple(s.split())


AERO_BLOCKS = {
    'main_rotor': _sp('disc_height radius main_gear collective_limit cyclic_limit k_thrust k_cyclic k_drag '
                      'rotor_inertia profile_drag_share induced_drag_share cyclic_drag_share inflow_j0 '
                      'blade_pitch inflow_floor pitch_slew roll_slew servo_frame flap_over lock_eighth'),
    'tail_rotor': _sp('boom_arm radius tail_gear pitch_limit k_thrust k_drag rotor_inertia yaw_slew servo_frame'),
    'rotors': _sp('rotors arm_length disc_height disc_radius disc_half_height k_thrust k_drag '
                  'inflow_j0 blade_pitch prop_inertia'),
    'collective_rotors': _sp('rotors hub_x hub_z cant disc_height radius gear collective_limit stall_limit linkage_limit pull_g k_thrust k_drag '
                             'k_pitch k_roll k_yaw turn_share tilt_share profile_drag_share induced_drag_share inflow_j0 '
                             'inflow_floor blade_pitch rotor_inertia drive_torque pitch_slew roll_slew yaw_slew servo_frame excursion'),
    'flapping_wings': _sp('wing_span wing_chord shoulder_x fore_z aft_z shoulder_y '
                          'stroke_limit pitch_limit sweep_fold_limit k_thrust k_lift '
                          'k_pitch k_roll k_yaw k_drag rotor_inertia blade_pitch inflow_j0 '
                          'inflow_floor gear_ratio beat_pulse '
                          'profile_drag_share induced_drag_share cyclic_drag_share '
                          'pitch_slew roll_slew yaw_slew servo_frame'),
    'aero_surfaces': _sp('wing_span wing_chord wing_area prop_radius prop_z k_thrust tail_arm stab_area fin_area '
                         'k_drag cl_alpha cd0 cd_induced elevator_limit aileron_limit '
                         'rudder_limit k_pitch k_roll k_yaw propwash_share inflow_floor blade_pitch '
                         'inflow_j0 prop_inertia span_efficiency pitch_slew roll_slew yaw_slew servo_frame'),
    'airframe': ('air_density', 'parasite_cda'),
    'drive_load': _sp('main_base main_collective main_cyclic main_ceiling tail_base '
                      'tail_pitch tail_ceiling'),
}
#: What a block of these kinds may lack: how a rotor's blades flap, told of a hingeless head alone; how many rotors a craft has.
AERO_REQUIRED = {'main_rotor': AERO_BLOCKS['main_rotor'][:-2], 'rotors': AERO_BLOCKS['rotors'][1:]}
#: The symbol a craft's rotor's radius, m, is named by: what a length told in its radii is multiplied with (`aerolisp.IN_RADII`).
RADIUS = 'ROTOR_RADIUS'
DYN_BLOCKS = {
    'rigid_body': _sp('mass gravity inertia_xx inertia_yy inertia_zz skid_height foot_radius '
                      'skid_span strut_aft strut_fore hub_x hub_y hub_z'),
    'cooling': _sp('sink_mass sink_capacity r_switches_to_sink r_shunts_to_sink '
                   'r_sink_to_air_natural r_sink_to_air_forced fan_temp_on fan_temp_full '
                   'fan_idle_duty fan_max_airflow fan_max_rpm'),
    'governor': _sp('idle_speed main_speed tail_speed stunt_boost stunt_yaw_threshold '
                    'tail_ratio spin_time step_time'),
    'observers': _sp('turn_bandwidth pull_bandwidth wind_bandwidth wind_regularization '
                     'min_air_speed'),
}
DYN_REQUIRED = {
    'rigid_body': _sp('mass gravity inertia_xx inertia_yy inertia_zz skid_height foot_radius'),
    'cooling': _sp('sink_capacity r_switches_to_sink r_shunts_to_sink r_sink_to_air_natural '
                   'r_sink_to_air_forced fan_temp_on fan_temp_full'),
    'governor': ('idle_speed',),
    'observers': ('turn_bandwidth', 'pull_bandwidth', 'wind_bandwidth'),
}
DYN_MODES = _sp('attitude_pitch attitude_roll attitude_yaw pitch_rate roll_rate')
KIN_BLOCKS = {
    'envelope': _sp('floor_height hover_height high_height top_height least_pull '
                    'hover_lean sky_lean'),
    'vertical': _sp('climb_speed descent_speed wake_floor settle_kp settle_kd'),
    'horizontal': _sp('orbit_radius orbit_speed lap_duration spot_kp spot_kd'),
    'oscillator': ('tictoc_frequency', 'tictoc_amplitude'),
    'hold': _sp('height_tol speed_tol spot_tol tilt_tol'),
}
ALL_BLOCK_KINDS = set(AERO_BLOCKS) | set(DYN_BLOCKS) | {'impedance'} | set(KIN_BLOCKS)
STUNT_FIELDS = _sp('height pace climb push speed slide surge sway turn nose x z home rail '
                   'lean roll flip light wing plan skim knife lined kept face facing way')
#: What a stage may wait for: its craft fit to fly, its rotors all turning on their loops, the craft held where asked.
GATES = ('', 'fit', 'turning', 'held')


def _used(name, blocks, kind, shown):
    """The fields of block `name` of `kind` a `(use ..)` names among `blocks`; refused, as `shown`, where there is none."""
    if not isinstance(name, str) or not blocks or name not in blocks or blocks[name][0] != kind:
        raise SyntaxError(f'unknown {kind} block {shown!r}')
    return blocks[name][1]


def kv_block(rows, allowed, c, req=None, base=None, blocks=None, kind=None):
    """Parse and statically derive `(field value)` and `(use block)` pairs for a vehicle block."""
    inherited = dict(base or {})
    out, explicit = dict(inherited), set()
    for r in rows:
        if not isinstance(r, list) or len(r) != 2 or not isinstance(r[0], str):
            raise SyntaxError(f'expected (field value), not {r!r}')
        k, v = r
        if k == 'use':
            used = _used(v, blocks, kind, v)
            inherited.update(used)
            out.update(used)
        elif k in allowed:
            out[k] = c._val(v)
            explicit.add(k)
        else:
            raise SyntaxError(f'no field {k!r}')
    aeroscale.derived(kind, out, inherited, explicit)
    needed = AERO_REQUIRED[kind] if kind in AERO_REQUIRED else allowed
    miss = [k for k in (needed if req is None else req) if k not in out]
    if miss:
        raise SyntaxError('missing fields: ' + ', '.join(miss))
    return out


def copy_base(form, base=None):
    """Copy `base` section dictionary under the manifest form's declared name."""
    if len(form) < 2 or not isinstance(form[1], str):
        raise SyntaxError(f'manifest form requires a name: {form!r}')
    return {**{k: (dict(v) if isinstance(v, dict) else v) for k, v in (base or {}).items()},
            'name': form[1]}


def _impedance_row(r, props):
    """(stiffness or damping, the modes, the value's text) of row `r`; refused where `props` or the modes have no such."""
    if not isinstance(r, list) or len(r) != 3 or not all(isinstance(x, str) for x in r[:2]):
        raise SyntaxError(f'expected (stiffness|damping mode value), not {r!r}')
    prop, mode, val = r
    if prop not in props or (mode != 'global' and mode not in DYN_MODES):
        raise SyntaxError(f'invalid dynamics impedance {r!r}')
    return prop, DYN_MODES if mode == 'global' else (mode,), val


def dyn_impedance(rows, c, base=None, blocks=None):
    """Parse `(stiffness|damping mode value)` and `(use block)` rows for attitude/rate impedance."""
    b = base or {}
    out = {'stiffness': dict(b.get('stiffness') or {m: 0.0 for m in DYN_MODES}),
           'damping': dict(b.get('damping') or {m: 0.0 for m in DYN_MODES})}
    for r in rows:
        if isinstance(r, list) and len(r) == 2 and r[0] == 'use':
            used = _used(r[1], blocks, 'impedance', r)
            for p in ('stiffness', 'damping'):
                out[p].update(used[p])
            continue
        prop, modes, val = _impedance_row(r, out)
        num = c._val(val)
        for m in modes:
            out[prop][m] = num
    return out


def _apply_used(b, blocks, sec, amap, c, out):
    """A section's named block (`use NAME`) laid into `out`."""
    if len(b) != 2 or not isinstance(b[1], str) or b[1] not in blocks:
        raise SyntaxError(f'unknown {sec} block {b!r}')
    k, val = blocks[b[1]]
    if k not in amap and (sec, k) != ('dynamics', 'impedance'):
        raise SyntaxError(f'unknown {sec} block {b[1]!r}')
    out[k] = (dyn_impedance([b], c, out.get('impedance'), blocks)
              if k == 'impedance' else {**(out.get(k) or {}), **val})
    return


def _apply_sec_block(b, out, amap, c, blocks, sec):
    h = b[0] if isinstance(b, list) and b else None
    if h == 'use':
        return _apply_used(b, blocks, sec, amap, c, out)
    if not isinstance(h, str) or (h not in amap and (sec, h) != ('dynamics', 'impedance')):
        raise SyntaxError(f'no {sec} block {h!r}')
    out[h] = (dyn_impedance(b[1:], c, out.get('impedance'), blocks) if h == 'impedance'
              else kv_block(b[1:], amap[h], c, (), out.get(h), blocks, h))


_ROTOR_MAX_NM = aircraft_compile.ROTOR_MAX_NM


def _whole(out, amap, rmap):
    """`out`'s blocks refused where one lacks a field `rmap` requires of it, or of all `amap` has where it names none."""
    for k, v in out.items():
        if k not in amap:
            continue
        miss = [f for f in rmap.get(k, amap[k]) if f not in v]
        if miss:
            raise SyntaxError('missing fields: ' + ', '.join(miss))


def _aerodynamics(out, c):
    """The aerodynamics' blocks whole for their kind of craft, and its most thrust named for what its text asks later."""
    many = ('rotors', 'collective_rotors')               # a motor a rotor, its torque the most its board's amps give
    kind = next((k for k in (*many, 'main_rotor', 'flapping_wings', 'aero_surfaces') if k in out), None)
    req = (('airframe',) if out['name'] == 'shared' and not kind else (kind, 'airframe')
           if kind in many else (kind, 'airframe', 'drive_load')
           if kind in ('flapping_wings', 'aero_surfaces')
           else ('main_rotor', 'tail_rotor', 'airframe', 'drive_load'))
    if any(b not in out for b in req):
        raise SyntaxError('missing aerodynamics blocks')
    if 'radius' in out.get(kind, {}):
        c.symbols[RADIUS] = out[kind]['radius']
    c.main_rotor = out.get('main_rotor')
    if kind:
        tau = out[kind].get('drive_torque', _ROTOR_MAX_NM) if kind in many else out['drive_load']['main_ceiling']
        w2 = tau / max(out[kind]['k_drag'], 1e-9)
        c.symbols['MAX_SYS_THRUST'] = (out[kind]['k_thrust']
                                       * (out[kind].get('rotors', 4.0) if kind in many else 1.0) * w2)


def _dynamics(out, c):
    """The dynamics' blocks whole, and the craft's weight named, upright and inverted."""
    if any(b not in out for b in ('rigid_body', 'governor', 'impedance', 'observers')):
        raise SyntaxError('missing dynamics blocks')
    w = out['rigid_body']['mass'] * out['rigid_body']['gravity']
    c.symbols.update(HOVER_THRUST=w, INVERTED_THRUST=-w)
    hingeless = c.main_rotor is not None and 'flap_over' in c.main_rotor
    c.tumbled = solved.tumbled(c.main_rotor, out['rigid_body'], out['governor']['main_speed']) if hingeless else None


def _kinematics(out, c):
    """The kinematics' blocks whole, and the craft's lap and its turn's rate named; a hingeless helicopter's figures too (`_tumbles`)."""
    if any(b not in out for b in KIN_BLOCKS):
        raise SyntaxError('missing kinematics blocks')
    h = out['horizontal']
    turn = math.degrees(h['orbit_speed'] / h['orbit_radius'])
    c.symbols.update(LAP_S=h['lap_duration'], ORBIT_SPEED=h['orbit_speed'],
                     FUNNEL_TURN_DEG_S=-turn, UNWIND_TURN_DEG_S=turn, PIRO_TURN_DEG_S=design.HELI_PIRO_DEG_S)
    if c.tumbled is not None:
        c.symbols.update(_tumbles(c.tumbled, out['oscillator']['tictoc_frequency']))


def _tumbles(tumbled, tictoc_hz):
    """The figures a helicopter turns itself over in on its cyclic (`solver.tumbles`), named: how long half a turn over takes it from rest to rest, s, once round and
    twice, and that back, turns a second, and over - and as it pirouettes besides; how long its tic-tocs in a row take, whole beats."""
    half_s, piro_s = (tumbles.over_s(tumbled, math.radians(deg_s), design.HELI_OVER_SHARE) for deg_s in (0.0, design.HELI_PIRO_DEG_S))
    return {'TOCS_S': design.HELI_TOCS / tictoc_hz, 'SNAP_S': half_s, 'SNAP_ONCE_S': 2.0 * half_s, 'SNAP_TWICE_S': 4.0 * half_s, 'SNAP_BACK': -0.5 / half_s, 'SNAP_OVER': 0.5 / half_s,
            'TUMBLE_S': piro_s, 'TUMBLE_ONCE_S': 2.0 * piro_s, 'TUMBLE_TWICE_S': 4.0 * piro_s, 'TUMBLE_BACK': -0.5 / piro_s}


def compile_section(form, c, base, blocks, sec):
    """Compile a `defaerodynamics`, `defdynamics`, or `defkinematics` section and update symbols."""
    out = copy_base(form, base)
    amap = AERO_BLOCKS if sec == 'aerodynamics' else DYN_BLOCKS if sec == 'dynamics' else KIN_BLOCKS
    rmap = {'dynamics': DYN_REQUIRED, 'aerodynamics': AERO_REQUIRED}.get(sec, {})
    for b in form[2:]:
        _apply_sec_block(b, out, amap, c, blocks, sec)
    _whole(out, amap, rmap)
    {'aerodynamics': _aerodynamics, 'dynamics': _dynamics}.get(sec, _kinematics)(out, c)
    return out


def _pinned(dyn_rows):
    """{(stiffness or damping, mode)} a vehicle's own `dyn_rows` state, its solved impedance kept off them."""
    rows = [r for b in dyn_rows if isinstance(b, list) and b and b[0] == 'impedance' for r in b[1:]]
    return {(r[0], m) for r in rows if isinstance(r, list) and len(r) == 3 and r[0] in ('stiffness', 'damping')
            for m in (DYN_MODES if r[1] == 'global' else (r[1],))}


def solve_vehicle_impedance(out, dyn_rows, pull_cfg=None):
    """Solve `out['dynamics']['impedance']` of a `defvehicle`'s own blocks, keeping explicit overrides."""
    aero, dyn, kin = out['aerodynamics'], out['dynamics'], out['kinematics']
    if not (aero and dyn and kin and 'quad_x_16x14' in out['blocks']):
        return
    pinned = _pinned(dyn_rows)
    ref_r = out['blocks']['quad_x_16x14'][1]['disc_radius']
    pcfg = aircraft_compile.part('pull') if pull_cfg is None else pull_cfg
    imp = solved.impedance(aero, dyn, kin, mechatronics.control(), pcfg, ref_r, out.get('stunts'))
    for prop in ('stiffness', 'damping'):
        for mode, val in imp[prop].items():
            if (prop, mode) not in pinned:
                dyn['impedance'][prop][mode] = val
