"""The heliquad's blocks as the compiler lays them: its rotors, its frame, its governor and its servos.

    blocks = heliquad_blocks.aero(crafts, lib, rho, (j0, floor), slews)        # {name: (kind, fields)}: its rotors, their load
    body = heliquad_blocks.body(crafts, lib, mat, g)                         # ... its rigid body, and its heavy one's
    gov = heliquad_blocks.governed(base, rotors, body, tip_m_s)               # its governor's fields, `base` the helicopter's
    rack = heliquad_blocks.rack(crafts['heliquad'], lib['servos'], rack_of)    # its four pitch servos on their mix

Four rotors of variable pitch at one governed speed (`heliquad_form`): each blade's pitch is what all four share, the
collective, and what tilts the frame, rolls it and turns its nose, held at its linkage's ends where the section stalls. A rotor's thrust
and torque are its blade elements' (`solver.aero`) at the collective's whole pitch, told to its motor by the belt.
"""
import math

from machine import libm
from machine.aircraft import design, heliquad_form as form, polars
from machine.solver import aero as solver_aero, aero_flaps as flaps, contacts, drivetrain, inertia

#: The motors and the boards by their places are weighed; so are the rotors' heads: a case, a pulley, a hub, grips and
#: blades, kg each, how large a box that fills, m, and where its middle is, (in from the rotor's shaft, up from its arm's line), mm; the drawing's metres a millimetre.
HEAD_KG, HEAD_M, HEAD_AT, M = 0.544, 0.10, (9.6, 56.0), 1e-3
#: The rest - the hull and what is in it - fills a box: its width, its height and its length, m: so lumped the craft turns as its solids do
#: (`tools/render/heliquad_weighed.py`) to half a hundredth about every axis.
HULL_M = (0.137, 0.169, 0.795)
#: The share of what else the craft does that a tip on the floor holds back: next to nothing, a spring alone (MuJoCo's impedance).
GIVES = 0.1
#: What a bought blade's core weighs, kg/m^3, a closed foam as such blades have; a gigapascal in pascal.
FOAM_KG_M3, GPA = 75.0, 1e9


def mix(hq):
    """A row a rotor, the share of its blades' whole pitch - `stall_deg`, its linkage's end - that the collective, a pitch, a
    roll and a turn ask of it: a pitch lifts the rear, a roll the right; a turn the two whose lean and whose drag both
    turn the nose that way."""
    coll, tilt, turn = (float(hq[k]) / float(hq['linkage_deg']) for k in ('collective_deg', 'tilt_deg', 'turn_deg'))
    return [[coll, -end * tilt, side * tilt, side * end * turn] for _name, side, end, _ahead in form.ROTORS]


def rack(hq, servos, rack_of):
    """The four pitch servos on `mix` (`servoed._rack`, `rack_of`) and their own bus: each swings its blades whole by `servo_deg` of its travel."""
    out = rack_of(servos, [hq['pitch_servo']] * len(form.ROTORS), float(hq['servo_volts']), mix(hq))
    return dict(out, travel=[math.radians(float(hq['servo_deg']))] * len(form.ROTORS))


def _swung(blade):
    """What a rotor's blades hold back a turn of their shaft, kg m^2, of a blade's own weight, spread evenly from its bolt out."""
    tip, bolt = 0.5 * float(blade['diameter_m']), float(blade['bolt_m'])
    return int(blade['blades']) * float(blade['blade_kg']) * (tip * tip + tip * bolt + bolt * bolt) / 3.0


def grazed(crafts, lib, rho):
    """What a blade's tip on the floor is to the simulator: {'graze_m' how deep it goes before that is a strike, 'solref' and 'solimp'}. A tip bears as much as what its blade is flung
    out with gives it (`contacts.blade_borne`), 14 N at the deepest, the spring that `solref` is under the craft's own mass, damped as the air damps a blade that flaps: by a sixteenth of
    its Lock number. A tip holds back no more than GIVES of what else the craft does: a foot that held all of that stood the craft on its front blades, the law's own turning against
    them pushed it aside, and it fell over. known(Lock's number, the air's hold on a flapping blade over what it is flung out with, and a thin section's lift a radian)"""
    hq = crafts['heliquad']
    blade, radius = lib['propellers'][hq['rotor']], 0.5 * polars.rotor_spec(hq, lib, 'rotor')['diameter_m']
    deep = round(radius * libm.sin(math.radians(design.HELI_GRAZE_DEG)), 3)
    borne = contacts.blade_borne(deep, _swung(blade), float(hq['tip_m_s']) / radius, radius, libm.sin(math.radians(form.CANT_DEG)))
    damped = rho * 5.7 * float(blade['chord_m']) * radius * radius * radius * radius / (0.5 * _swung(blade)) / 16.0
    return {'graze_m': deep, 'solref': (round(math.sqrt(float(hq['mass_kg']) * deep / borne) / damped, 3), round(damped, 3)), 'solimp': GIVES}


def aero(crafts, lib, rho, inflow, slews):
    """{name: (kind, fields)}: the rotors as one block, a rotor's thrust and drag a (motor rad/s)^2 and all four's moments
    a unit of each control, and their drives' load by the pitch."""
    hq, (j0, floor), (slewed, frame) = crafts['heliquad'], inflow, slews
    ro, gear = polars.rotor_spec(hq, lib, 'rotor'), form.gear()
    d, coll = ro['diameter_m'], math.radians(float(hq['collective_deg']))
    ct, cp = solver_aero.rotor_bemt(d, coll, 1.0 / gear, step_up=True, blades=ro['blades'], chord_m=ro['chord_m'])
    _ct, none = solver_aero.rotor_bemt(d, 0.0, 1.0 / gear, step_up=True, blades=ro['blades'], chord_m=ro['chord_m'])
    k_t, cant = polars.kt(rho, ct, d), math.radians(form.CANT_DEG)
    tilt, turn = (float(hq[k]) / float(hq['collective_deg']) for k in ('tilt_deg', 'turn_deg'))
    c, s, disc = libm.cos(cant), libm.sin(cant), M * (form.BOOM_Y + form.DISC * libm.cos(cant))
    x, z = M * form.HUB_X, M * form.HUB_Z - M * form.DISC * s
    n, profile = len(form.ROTORS), round(none / cp, 3)
    mot = lib['motors'][hq['motor']]
    j_blades = _swung(lib['propellers'][hq['rotor']])
    return {
        'heliquad_rotors': ('collective_rotors', {
            'rotors': n, 'hub_x': x, 'hub_z': z, 'cant': cant, 'disc_height': disc, 'radius': 0.5 * d, 'gear': gear,
            'collective_limit': coll, 'stall_limit': math.radians(float(hq['stall_deg'])), 'linkage_limit': math.radians(float(hq['linkage_deg'])), 'pull_g': float(hq['pull_g']),
            'k_thrust': k_t, 'k_drag': polars.kq(rho, cp, d), 'k_pitch': n * k_t * tilt * (z * c + disc * s),
            'k_roll': n * k_t * tilt * x * c, 'k_yaw': n * k_t * turn * x * s, 'turn_share': turn, 'tilt_share': tilt,
            'profile_drag_share': profile, 'induced_drag_share': round(1.0 - profile, 3), 'inflow_j0': j0, 'inflow_floor': floor,
            'blade_pitch': round(0.75 * math.pi * d * libm.tan(coll), 4), 'rotor_inertia': j_blades / (gear * gear),
            'drive_torque': drivetrain.peak_torque(mot['pole_pairs'], mot['flux_vs'],
                                                   lib['inverters'][crafts['shared']['inverter']]['flight_amps']),
            'pitch_slew': slewed['pitch'], 'roll_slew': slewed['roll'], 'yaw_slew': slewed['yaw'], 'servo_frame': frame,
            'excursion': math.radians(float(hq['excursion_deg']))})}


def bladed(crafts, lib, mat):
    """(a rotor's blades as they are bought, `solver.aero_flaps.Blade`; what they are made of, as `flaps.stiffness` is told it: a skin of carbon round a core of foam, FOAM_KG_M3 of it)."""
    blade, mm = lib['propellers'][crafts['heliquad']['rotor']], 1e-3
    tip, chord = 0.5 * float(blade['diameter_m']), float(blade['chord_m'])
    one = flaps.Blade(chord, mm * form.DEEP, float(blade['bolt_m']), tip, float(blade['blade_kg']), int(blade['blades']), solver_aero.lift_slope(2.0 * tip, chord))
    return one, (GPA * float(mat['solids']['carbon'][0]), float(mat['cf_kg_m3']), FOAM_KG_M3)


def blades(crafts, lib, mat, rho):
    """What a rotor's blades bend by (`solver.aero_flaps.bent`) at the governed speed in air of `rho`."""
    one, made_of = bladed(crafts, lib, mat)
    return flaps.bent(one, float(crafts['heliquad']['tip_m_s']) / one.tip, (rho, *made_of))


def _parts(hq, lib, mat):
    """The weighed parts at their places: the drives in the hull, the heads on their arms, the arms, the pack."""
    mot, board = lib['motors'][hq['motor']], lib['inverters']['coaxial_63100']
    can, long, drive, tube = 2.0 * M * form.CAN_R, M * form.CAN_L, float(mot['kg']) + float(board['kg']), float(mat['cf_kg_m3'])
    behind = form.BULK[1] + 0.5 * form.CAN_L
    drives = [inertia.box(drive, can, can, long, (0.0, M * form.BOOM_Y, M * form.drive_z(end, ahead, behind))) for _name, _side, end, ahead in form.ROTORS]
    within, over = HEAD_AT
    heads = [inertia.box(HEAD_KG, HEAD_M, HEAD_M, HEAD_M, (side * M * (form.HUB_X - within), M * (form.BOOM_Y + over), M * form.hub_z(end, ahead)))
             for _name, side, end, ahead in form.ROTORS]
    near, far = form.ARM
    arms = [inertia.tube(M * form.BOOM_R, M * form.BOOM_WALL, M * (far - near), tube, 'x', (side * 0.5 * M * (near + far), M * form.BOOM_Y, M * form.hub_z(end, ahead)))
            for _name, side, end, ahead in form.ROTORS]
    across, up, along = (M * x for x in form.PACK)
    return drives + heads + arms + [inertia.box(float(hq['pack_kg']), across, up, along, (0.0, M * form.PACK_Y, 0.0))]


def body(crafts, lib, mat, g):
    """{name: ('rigid_body', fields)} of the frame and of its heavy one, its radii of gyration kept."""
    hq, (aft, fore) = crafts['heliquad'], form.FOOT_Z
    mass, heavy = float(hq['mass_kg']), float(hq['heavy_kg'])
    ix, iy, iz = (round(j, 4) for j in inertia.composite(_parts(hq, lib, mat), mass, HULL_M))

    def framed(kg):
        """The body at `kg`, spread as it is."""
        more = kg / mass
        return 'rigid_body', {'mass': kg, 'gravity': g, 'inertia_xx': ix * more, 'inertia_yy': iy * more, 'inertia_zz': iz * more,
                              'skid_height': -M * form.FOOT_Y, 'foot_radius': M * form.FOOT_R, 'skid_span': M * form.FOOT_X, 'strut_aft': M * aft, 'strut_fore': M * fore}
    return {'heliquad_body': framed(mass), 'heliquad_body_heavy': framed(heavy)}


def governed(base, rotors, body, tip_m_s):
    """The governor: all four motors at the one speed that takes the blades' tips to `tip_m_s`, no boost over it - the pack's volts leave the motor none. They
    idle by the crafts' rule, at root six under what they hover at, and that is where their blades' whole pitch bears the craft: at the crafts' own 87 rad/s this motor
    gives 1.9 V, and warm from a flight it lost its rotor as it was started again."""
    hover = math.sqrt(body['mass'] * body['gravity'] / (rotors['rotors'] * rotors['k_thrust']))
    speed = round(tip_m_s / rotors['radius'] * rotors['gear'], 1)
    return dict(base, idle_speed=float(round(hover / math.sqrt(design.IDLE_HOVER_DIV_SQ))), main_speed=speed, tail_speed=speed, stunt_boost=1.0, tail_ratio=1.0)
