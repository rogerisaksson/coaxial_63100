"""Static physical, aerodynamic and cybernetic meta-compiler for aircraft and drones.

    blk = compile.blocks()          # {name: (kind, dict)} for AeroLisp `defvehicle` / `use`
    pk = compile.part('pack')       # 15S LiPo flight pack (`aircraft.flightpack`)
    pl = compile.part('pull')       # outrunner, propeller and inverter shell (`aircraft.pull`)
    ak = compile.part('aerokin')    # vacuum trajectory & attitude handoff (`aircraft.aerokin`)
    wb = compile.part('wingborne')  # stall, rotation and harrier transition (`aircraft.wingborne`)
    mj = compile.part('mujoco')     # MuJoCo contact impedances, friction arms and airframe geoms

Reads declarative craft geometry (`crafts.toml`), motor/inverter/propeller datasheets (`motors.toml`,
`inverters.toml`, `propellers.toml`), materials (`materials.toml`), control targets (`control.toml`)
and atmosphere/sensors (`world.toml`), solving polars, inertias, loops and dynamic MuJoCo solver
configs via `machine.solver` and caching in `.cache/compiled/`.
"""
import os

from machine.aircraft import (aerobat_form as _aerobat_form, airframes, compile_control, compile_drive as _drive, compile_heli700,
                              compile_parts, design as _d, heliquad_blocks, heliquad_form, polars, servoed)
from machine.aircraft.compile_drive import hovering, pull_config, world_step_s
from machine.aircraft.heli_form import form as _heli_form, weighed_rows as _heli_weighed
from machine.body import mechatronics
from machine.solver import drivetrain

_ENV = mechatronics.environment(None)
_mat = mechatronics.materials()
_LIB = mechatronics.library()
_CRAFTS = mechatronics.crafts()
_SHARED = _CRAFTS['shared']
#: The crafts' motor by its name: its datasheet's (`motors.toml`) and its board's profile's (`coaxial/profiles`).
MOTOR = _SHARED['motor']
_MOT = _LIB['motors'][MOTOR]
_INV = _LIB['inverters'][_SHARED['inverter']]
GRAVITY_M_S2 = float(_ENV['g_m_s2'])


def _rotor(mot, inv, mat):
    """The crafts' rotor as its motor and its inverter give it: its can's inertia (kg m^2), a ring of the
    motor's mass at its can's radius, and the torque (N m) its flight current holds."""
    r = 0.5 * float(mot['can_m'])
    can_j = round(float(mat['rotor_ring_share']) * float(mot['kg']) * r * r, 7)
    return can_j, drivetrain.peak_torque(mot['pole_pairs'], mot['flux_vs'], inv['flight_amps'])


ROTOR_CAN_J, ROTOR_MAX_NM = _rotor(_MOT, _INV, _mat)


def motor_of(craft):
    """The motor `craft` turns its rotors on, by its name: its own `motor` in `crafts.toml`, else the shared one."""
    return _CRAFTS[craft].get('motor', MOTOR)


def motor_rotor(name):
    """(ohm, H across its magnets, V s, pole pairs, its can's kg m^2, N m s) of motor `name` (`motors.toml`)."""
    mot = _LIB['motors'][name]
    return (float(mot['ohm']), float(mot['lq_h']), float(mot['flux_vs']), float(mot['pole_pairs']),
            _rotor(mot, _INV, _mat)[0], float(mot['viscous_nms']))
MAX_SYS_K = round(_d.MAX_SYS_K_PWM_SHARE * float(_INV['pwm_hz']), 1)
#: The compiler's own files beside the spec's and the solver's (`mechatronics.craft_sources`): a build's and a craft file's
#: cache is laid anew where one of them changes.
_LAID_BY = (os.path.abspath(__file__),) + tuple(os.path.abspath(str(m.__file__)) for m in (
    airframes, polars, _d, _aerobat_form, _heli_form, _heli_weighed, _drive, servoed, compile_control, compile_heli700, compile_parts, heliquad_blocks,
    heliquad_form))


def build_aircraft(crafts=None):
    """Every craft's blocks and parts compiled of the specs, or of `crafts` in the spec's place: a craft
    may also change the shared motor or inverter."""
    env, mat, lib = mechatronics.environment(None), mechatronics.materials(), mechatronics.library()
    ctl = mechatronics.control()
    crafts = mechatronics.crafts() if crafts is None else crafts
    sh = crafts['shared']
    mot, inv = lib['motors'][sh['motor']], lib['inverters'][sh['inverter']]
    can_j, rot_nm = _rotor(mot, inv, mat)
    rho, g, amb = float(env['air_kg_m3']), float(env['g_m_s2']), float(env['ambient_c'])
    ar = airframes.arena(crafts, rho, g, lib)
    aero_blk = {**polars.aero_blocks(crafts, mat, inv, rho, g, lib), **compile_heli700.rotors(crafts, mat, lib, rho)}
    body_blk = {**airframes.body_and_cooling_blocks(crafts, mat, mot, inv, env, g, lib),
                **compile_heli700.body(crafts[compile_heli700.CRAFT], g, float(sh['foot_r_m']))}
    prop_j = polars.prop_inertia(crafts['quadcopter'], mat, lib)
    hover = hovering(crafts['quadcopter'], can_j, prop_j, rot_nm, aero_blk['quad_x_16x14'][1]['k_thrust'], g)
    pull_cfg = pull_config(crafts['quadcopter'], mot, inv, env['flight_pack'], can_j, prop_j, hover[0])
    step_s = world_step_s(inv)
    ctrl_blk = compile_control.blocks(crafts, inv, ar, hover, aero_blk, body_blk, step_s=step_s, amb=amb, pull_cfg=pull_cfg,
                                      ctl=ctl, env=env, lib=lib)
    return {'blocks': {**aero_blk, **body_blk, **ctrl_blk}, **compile_parts.parts(
        crafts, env, ar, aero_blk, ctrl_blk, step_s=step_s, inv=inv, mat=mat, lib=lib, ctl=ctl, g=g, pull_cfg=pull_cfg)}


def compile_spec(spec: str | os.PathLike[str] | dict):
    """Compile an external `crafts.toml` path or resolved craft dict, caching file paths by content hash."""
    if isinstance(spec, dict):
        return build_aircraft(spec)
    p = os.path.abspath(spec)
    key = 'aircraft_' + mechatronics.cache_id(p)
    return mechatronics.compiled(key, mechatronics.craft_sources(p) + _LAID_BY, lambda: build_aircraft(mechatronics.crafts(p)))


def compiled():
    return mechatronics.compiled('aircraft', mechatronics.craft_sources() + _LAID_BY, build_aircraft)


def blocks():
    """Compiled `{block_name: (block_type, dict)}` registry for AeroLisp `defvehicle` / `use`."""
    return {k: (v[0], dict(v[1])) for k, v in compiled()['blocks'].items()}


def part(name: str):
    """Compiled runtime dictionary `name` (`pack`, `pull`, `aerokin`, `wingborne`, `aerobat`,
    `mpc`, `mujoco`, `gimbal`, `instruments`, `servos`)."""
    return dict(compiled()[name])


def weather():
    """Compiled atmospheric boundary-layer wind and gust configuration (`aircraft.weather`)."""
    return dict(compiled()['weather'])


def defaults():
    """`(hover_thrust_n, nominal_speed_m_s)` default scaling for `AeroLispCompiler`."""
    return tuple(compiled()['defaults'])
