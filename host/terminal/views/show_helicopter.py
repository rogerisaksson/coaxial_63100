"""HELICOPTER: one coaxial board flying a 3D helicopter in MuJoCo, its stunts and gates.

A 2 kg single-main-rotor 3D helicopter (`machine.aircraft.helicopter`) on one stand-in 63100 board (`MAIN`,
the mast's and, by its belt, the tail rotor's drive), armed on the master's pilot and running sensorless on
the 63100 outrunner's model; on a 63 V pack; its swashplate and tail pitch on servos; the airframe in MuJoCo
under signed collective pitch, cyclic swashplate hub moments, main-rotor reaction torque and tail-rotor
anti-torque
(`terminal.views.helicopter.flight`). The helicopter flies flight after flight: first its 3D aerobatics
routine - hover, fast pirouette, banked funnel, climbing spiral, half-flip to sustained negative-collective
inverted hover and inverted pirouette, elevator tic-tocs, 3D piro-flip, axial roll, full-tilt
skyrocket punch-out, and collective burn stop 10 cm over the floor -, viewed from a side RC-pilot
perspective that zooms slightly to follow while keeping contact with the horizon, and then two laps
of the shared 16-gate course (`machine.aircraft.course`) chased from behind.

    python terminal/views/show_helicopter.py
    python terminal/views/show_helicopter.py --frames 60
"""
import math
import sys

from rich.text import Text

from coaxial.graphics import helicopter as heli_gfx
from machine.aircraft import helicopter
from terminal.views.helicopter import flight as flown
from terminal.views.quad.craft_hud import compose_craft
from terminal.views.quad.page import run_craft_view
from terminal.views.show_quad import CHASE_M, look as quad_look

TITLE = 'HELICOPTER 3D FLYING'
ROTORS = flown.ROTORS
#: The camera's distance near, m, its yaw and the chase's pitch, degrees; chasing on the course as far as the quad's
#: (`show_quad.CHASE_M`): at 2.2 m the helicopter's 8 g laps filled the frame and the gates came out of nowhere.
NEAR_M, YAW, PITCH = 0.76, 52.0, 18.0
#: The collective's, and a stroke's, command under which the craft is pushed down, told as an alarm.
PUSH_DOWN = -0.15


def look(camera, law, row, frame, chased, dt):
    """The helicopter camera `dt` s on, `(reach, centre)`: the helicopter's spectator during its figures,
    behind its heading on the gate course (`show_quad.look`)."""
    return quad_look(camera, law, row, frame, chased, dt, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW,
                     chase_pitch=PITCH, build=heli_gfx.heli_mesh, sight=heli_gfx.SIGHT)


def thrusts(frame, rotors):
    """`(main_thrust_n, tail_thrust_n)` in N as the helicopter flies, signed with collective and
    tail pitch."""
    turn, vel = frame['turn'], frame['vel']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(vel))
    coll, _cyc_p, _cyc_r, tail_p = frame.get('controls', (0.0, 0.0, 0.0, 0.0))
    w_main, w_tail = (rotors[d]['w'] for d in helicopter.ROTOR_TURNS)      # each rotor's drive's speed
    main_n = helicopter.rotor_thrust(coll, along, math.hypot(float(vel[0]), float(vel[2])), w_main)
    tail_n = helicopter.K_TAIL * w_tail * w_tail * tail_p
    return main_n, tail_n


def compose(console, origin, rotors, frame, flight, trace, now, *, art, yaw=0.0, **dock):
    """One frame: the 3D helicopter in the viewport and the side HUD."""
    coll, cyc_p, cyc_r, tail_p = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))
    cyc_deg = math.hypot(cyc_p, cyc_r) * helicopter.CYC_DEG
    swash = ('SWASH/TAIL', Text('%+4.1f coll %4.1f cyc %+4.1f tail' % (
        coll * helicopter.COLL_DEG, cyc_deg, tail_p * helicopter.TAIL_DEG),
        style='alarm' if coll < PUSH_DOWN else 'value'))
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art=art, yaw=yaw,
                         title=TITLE, craft=helicopter, flown_mod=flown, extra_row=swash, **dock)


def main(argv=None):
    return run_craft_view(argv, __doc__, helicopter, heli_gfx, flown, compose, thrusts, look_fn=look,
                          base_yaw=YAW, near_m=NEAR_M)


if __name__ == '__main__':
    sys.exit(main())


