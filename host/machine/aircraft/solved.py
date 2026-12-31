"""A craft's 3-axis attitude, heading and rate loops solved of its own blocks (`solver.loops`).

    solved_axes = solved.solve(aero, dynamics, kinematics, targets, pull_cfg, ref_radius, stunts)
    imp = solved.impedance(aero, dynamics, kinematics, targets, pull_cfg, ref_radius, stunts)

Rotors on arms turn a frame by what each can shed or add of its hover's thrust and drag, a main rotor
and tail rotor by cyclic and anti-torque spare thrust, flapping wings and a monoplane's surfaces by
their moments at the governed speeds less full-load drive reaction torque, each as fast as its
servos swing it (`servoed.slews`), a command held half their frame on them. Tilt (`pitch`, `roll`) is
one thrust-direction loop at the least of its physical ceilings (`loops.stiffest`); heading (`yaw`) is
a first-order rate loop on multirotors (`loops.rate`) and a second-order attitude loop at the softest
stiffness meeting its card's turn and course cascade needs (`loops.design`) on 3D attitude crafts.
"""
import math

from machine.aircraft import design, polars
from machine.solver import aero as solver_aero, drivetrain, loops, tumbles

#: A loop's dead time in its law's steps: one of transport and half a one of hold.
DEAD_STEPS = 1.5
#: A craft's rotational axes, each with its principal inertia's key in `rigid_body` (y is up: heading).
AXES = (('pitch', 'inertia_xx'), ('roll', 'inertia_zz'), ('yaw', 'inertia_yy'))
TILT_AXES = AXES[:2]


def _rotor_top_and_slew(ro, gov, pull_cfg, ref_radius, hover):
    sr = ro['disc_radius'] / ref_radius
    sr2 = sr * sr
    j_tot = pull_cfg['can_j'] + pull_cfg['prop_j'] * sr2 * sr2 * sr
    kt_mot = 1.5 * pull_cfg['pairs'] * pull_cfg['lam']
    b_visc, drag = pull_cfg['b'], ro['k_drag']
    w_held = drivetrain.held_top(drag, kt_mot, b_visc, pull_cfg['i_max'])
    base = 0.5 * kt_mot * pull_cfg['i_wep'] / j_tot
    least = 0.5 * kt_mot * min(pull_cfg['i_wep'], pull_cfg['i_max']) / j_tot
    frac = min(1.0, max(0.0, (hover - gov['idle_speed']) / max(1e-6, pull_cfg['w_slew_rad_s'] - gov['idle_speed'])))
    return w_held, least + frac * (base - least)


def _slewed(block, moments):
    return {axis: (m, m * block[axis + '_slew']) for axis, m in moments.items()}


def servo_hold(aero):
    """Half the longest frame of a craft's servos, s: the mean a command waits on them (0 on rotors)."""
    return 0.5 * max((b['servo_frame'] for b in aero.values() if isinstance(b, dict) and 'servo_frame' in b),
                     default=0.0)


def tumbled(main_rotor, body, main_speed):
    """What a helicopter turns itself over by (`solver.tumbles.On`): its `main_rotor`'s and its `body`'s blocks, its motor at `main_speed`, rad/s."""
    resists = solver_aero.hub_held(*(main_rotor[key] for key in ('k_cyclic', 'cyclic_limit', 'flap_over', 'lock_eighth', 'main_gear')))
    return tumbles.On(main_rotor['k_cyclic'] * main_speed * main_speed, math.hypot(*resists) * main_speed,
                      tuple(body[key] for key in ('inertia_xx', 'inertia_yy', 'inertia_zz')))


def disc_comes(aero, dynamics):
    """How long a hingeless main rotor's disc is on its way to where its cyclic puts it, a first-order lag, s (`solver.aero.disc_held`): none on a craft without."""
    mr = aero.get('main_rotor', {})
    if 'flap_over' not in mr:
        return 0.0
    return mr['main_gear'] / (solver_aero.disc_held(mr['flap_over'], mr['lock_eighth'])[0] * dynamics['governor']['main_speed'])


def drive(aero, dynamics, pull_cfg, ref_radius):
    """`{axis: (moment N m, slew_rate N m/s)}` available for control about `pitch`, `roll` and `yaw`."""
    body, gov = dynamics['rigid_body'], dynamics['governor']
    if 'rotors' in aero:
        ro = aero['rotors']
        hover = math.sqrt(body['mass'] * body['gravity'] / (ro['rotors'] * ro['k_thrust']))
        w_held, w_slew = _rotor_top_and_slew(ro, gov, pull_cfg, ref_radius, hover)
        idle = gov['idle_speed']
        spare = ro['k_thrust'] * min(hover * hover - idle * idle, w_held * w_held - hover * hover)
        turn = 2.0 * ro['k_thrust'] * hover * w_slew
        arms = [sum(abs(at[k]) for at in polars.layout(int(ro['rotors']))) * ro['arm_length'] for k in (1, 0)]
        yaw_arm = ro['rotors'] * ro['k_drag'] / ro['k_thrust']
        return {'pitch': (spare * arms[0], turn * arms[0]),
                'roll': (spare * arms[1], turn * arms[1]),
                'yaw': (spare * yaw_arm, turn * yaw_arm)}
    w_m2, w_t2 = gov['main_speed'] * gov['main_speed'], gov['tail_speed'] * gov['tail_speed']
    if 'main_rotor' in aero:
        mr, tr = aero['main_rotor'], aero['tail_rotor']
        cyclic = mr['k_cyclic'] * w_m2
        q_main = aero['drive_load']['main_ceiling'] * mr['k_drag'] * mr['main_gear'] * w_m2
        yaw = max(0.0, tr['boom_arm'] * tr['k_thrust'] * w_t2 - q_main)
        return {**_slewed(mr, {'pitch': cyclic, 'roll': cyclic}), **_slewed(tr, {'yaw': yaw})}
    if 'collective_rotors' in aero:
        cr = aero['collective_rotors']
        return _slewed(cr, {'pitch': cr['k_pitch'] * w_m2, 'roll': cr['k_roll'] * w_m2, 'yaw': cr['k_yaw'] * w_m2})
    if 'flapping_wings' in aero:
        fw = aero['flapping_wings']
        w_sq = 0.5 * (w_m2 + w_t2)
        q_main = (fw['profile_drag_share'] + fw['induced_drag_share']
                  * (1.0 + fw['cyclic_drag_share'])) * fw['k_drag'] * w_sq
        yaw = max(0.0, fw['k_yaw'] * w_t2 - q_main)
        return _slewed(fw, {'pitch': fw['k_pitch'] * w_m2, 'roll': fw['k_roll'] * w_m2, 'yaw': yaw})
    as_, dl = aero['aero_surfaces'], aero['drive_load']
    q_main = (dl['main_base'] + dl['main_collective'] + dl['main_cyclic']) * as_['k_drag'] * w_m2
    yaw = max(0.0, as_['k_roll'] * w_m2 - q_main)       # its ailerons about its thrust axis, less its propeller
    return _slewed(as_, {'pitch': as_['k_pitch'] * w_m2, 'roll': as_['k_yaw'] * w_m2, 'yaw': yaw})


def jerk(aero, dynamics):
    """`(x, y, z)` rad/s^3: the most each axis's angular acceleration changes in a second - its moment's
    slew (`drive`) over that axis's inertia (x `pitch`, y `yaw`, z `roll`)."""
    body, moved = dynamics['rigid_body'], drive(aero, dynamics, None, None)
    return tuple(moved[axis][1] / body[key] for axis, key in (AXES[0], AXES[2], AXES[1]))


def yaw_acc(aero, dynamics):
    """Peak yaw angular acceleration, rad/s^2 (`drive['yaw'][0] / inertia_yy`)."""
    return drive(aero, dynamics, None, None)['yaw'][0] / dynamics['rigid_body']['inertia_yy']


def _missed(aero, targets):
    """(the miss of its lean that a craft's whole tilt answers, its own block's or else the crafts'; the miss of its heading that a whole turn does, the crafts'), rad."""
    common = math.radians(float(targets['excursion_deg']))
    return next((block['excursion'] for block in aero.values() if isinstance(block, dict) and 'excursion' in block), common), common


def solve(aero, dynamics, kinematics, targets, pull_cfg, ref_radius, stunts=None):
    """`{axis: (Loop, needs, ceilings)}` for `pitch`, `roll` and `yaw` on unit inertia."""
    body, gov = dynamics['rigid_body'], dynamics['governor']
    zeta = max(float(targets['damping_ratio']), loops.lqr_zeta(design.ATT_LQR_VEL_W))
    mf, cf, ff = float(targets['motion_factor']), float(targets['cascade_factor']), float(targets['fall_factor'])
    delay_rad = math.radians(float(targets['delay_phase_deg']))
    excursion, turned = _missed(aero, targets)
    dead_s = DEAD_STEPS * gov['step_time'] + servo_hold(aero)
    slew = 'rotor slew' if 'rotors' in aero else 'servo slew'

    motion = math.tau * kinematics['oscillator']['tictoc_frequency']
    along = math.sqrt(kinematics['horizontal']['spot_kp'])
    left = loops.margin(zeta) - delay_rad
    dead_stiff = loops.stiffness(1.0, loops.natural(dead_s, zeta, left))
    comes_s = disc_comes(aero, dynamics)
    # a hingeless head's disc comes round after its cyclic, no loop round it stiffer than that lets it be: its law lays a figure's turn ahead
    # of the loop, by what the head resists that turn by (`solver.aero.hub_held`), and asks the loop for the rest alone
    tilt_needs = {**({} if comes_s > 0.0 else {'motion': loops.stiffness(1.0, mf * motion)}), 'cascade': loops.stiffness(1.0, cf * along)}
    tilt_ceilings = {'dead time': loops.stiffness(1.0, loops.natural(dead_s, zeta, left, (comes_s,))) if comes_s > 0.0 else dead_stiff}
    drv = drive(aero, dynamics, pull_cfg, ref_radius)
    for loop, key in TILT_AXES:
        moment, rate = drv[loop]
        tilt_ceilings[loop + ' authority'] = moment / body[key] / excursion
        if rate:
            tilt_ceilings[slew] = min(tilt_ceilings.get(slew, math.inf), loops.stiffness(1.0, rate / moment))
    tilt = loops.stiffest(1.0, zeta, tilt_needs, tilt_ceilings)

    horiz = kinematics['horizontal']
    orb_turn = horiz['orbit_speed'] / horiz['orbit_radius']
    card_turn = max((math.radians(abs(s.get('turn', 0.0))) for s in (stunts or {}).values()), default=orb_turn)
    yaw_turn = max(orb_turn, card_turn)
    yaw_moment, yaw_rate = drv['yaw']
    yaw_auth = yaw_moment / body['inertia_yy'] / turned
    # a rotor craft's yaw loop is a rate's, a winged one's a stiffness: what each is asked for, and what holds it down
    rotors = 'rotors' in aero
    if rotors:
        yaw_needs = {'motion': mf * yaw_turn, 'cascade': orb_turn}
        yaw_ceilings = {'dead time': loops.rate_natural(dead_s, 0.5 * math.pi - delay_rad),
                        'yaw authority': math.sqrt(yaw_auth)}
    else:
        yaw_needs = {'motion': loops.stiffness(1.0, mf * yaw_turn), 'cascade': loops.stiffness(1.0, cf * ff * along)}
        yaw_ceilings = {'dead time': dead_stiff, 'yaw authority': yaw_auth}
    if yaw_rate:
        yaw_ceilings[slew] = yaw_rate / yaw_moment if rotors else loops.stiffness(1.0, yaw_rate / yaw_moment)
    yaw = loops.rate(1.0, yaw_needs, yaw_ceilings) if rotors else loops.design(1.0, zeta, yaw_needs, yaw_ceilings)

    return {'pitch': (tilt, tilt_needs, tilt_ceilings),
            'roll': (tilt, tilt_needs, tilt_ceilings),
            'yaw': (yaw, yaw_needs, yaw_ceilings)}


def impedance(aero, dynamics, kinematics, targets, pull_cfg, ref_radius, stunts=None):
    """Compiled `{'stiffness': ..., 'damping': ...}` table solved of a vehicle's own blocks."""
    axes = solve(aero, dynamics, kinematics, targets, pull_cfg, ref_radius, stunts)
    kp_p, kd_p = round(axes['pitch'][0].kp, 1), round(axes['pitch'][0].kd, 1)
    kp_r, kd_r = round(axes['roll'][0].kp, 1), round(axes['roll'][0].kd, 1)
    kp_y, kd_y = round(axes['yaw'][0].kp, 1), round(axes['yaw'][0].kd, 1)
    kr, dr = (round(loops.bessel_rate(kd_p), 1), kd_p) if 'rotors' in aero else (0.0, 0.0)
    return {
        'stiffness': {'attitude_pitch': kp_p, 'attitude_roll': kp_r, 'attitude_yaw': kp_y,
                      'pitch_rate': kr, 'roll_rate': kr},
        'damping': {'attitude_pitch': kd_p, 'attitude_roll': kd_r, 'attitude_yaw': kd_y,
                    'pitch_rate': dr, 'roll_rate': dr},
    }


def horizontal_lqr(kp_tilt, targets, hold):
    """CARE-solved outer horizontal LQR gains cascaded beneath tilt stiffness `kp_tilt`: `hold` how far under it, of the
    cascade's factor, and the weight of the speed (`design.HORIZ_LQR`)."""
    cascade, speed = hold
    w_pos = math.sqrt(kp_tilt) / (cascade * float(targets['cascade_factor']))
    w2 = w_pos * w_pos
    kp, kd = loops.lqr(w2 * w2, speed * w2)
    return {'lqr_kp': round(kp, 2), 'lqr_kd': round(kd, 2), 'lqr_home_k': round(design.HORIZ_LQR_HOME_X * w_pos, 2)}
