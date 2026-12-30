"""HELICOPTER: one coaxial board flying a 3D helicopter in MuJoCo, its stunts and gates.

A 6.4 kg 3D helicopter of the 700 class, our own (`machine.aircraft.heli_form`), on one stand-in 63100 board (`MAIN`,
the mast's and, by its belt, the tail rotor's drive), armed on the master's pilot and running sensorless on
a 4530 class motor's model; on a 50 V pack; its swashplate and tail pitch on servos; the airframe in MuJoCo
under signed collective pitch, cyclic swashplate hub moments, main-rotor reaction torque and tail-rotor
anti-torque
(`terminal.views.heli700.flight`). The helicopter flies flight after flight: first its 3D aerobatics
routine - hover, fast pirouette, banked funnel, climbing spiral, half-flip to sustained negative-collective
inverted hover and inverted pirouette, elevator tic-tocs, 3D piro-flip, axial roll, full-tilt
skyrocket punch-out, and collective burn stop 10 cm over the floor -, viewed from a side RC-pilot
perspective that zooms slightly to follow while keeping contact with the horizon, and then two laps
of the shared 16-gate course (`machine.aircraft.course`) chased from behind.

    python terminal/views/show_heli700.py
    python terminal/views/show_heli700.py --frames 60
"""
import functools
import math
import sys

from rich.text import Text

from coaxial.graphics import heli700 as heli_gfx
from machine.aircraft import heli700
from terminal.views import show_helicopter as base_view
from terminal.views.heli700 import flight as flown
from terminal.views.quad.craft_hud import compose_craft
from terminal.views.quad.page import run_craft_view
from terminal.views.show_quad import CHASE_M, look as quad_look

#: The camera's distance near, m, its yaw and the chase's pitch, degrees; chasing on the course as far as the quad's (`show_quad.CHASE_M`).
NEAR_M, YAW, PITCH = 0.95, 52.0, 18.0
#: The camera a pass on, `(reach, centre)`: the spectator's during the figures, behind the helicopter's heading on the gate course.
look = functools.partial(quad_look, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW, chase_pitch=PITCH, build=heli_gfx.heli_mesh, sight=heli_gfx.SIGHT)


def thrusts(frame, rotors):
    """`(main_thrust_n, tail_thrust_n)` in N as the helicopter flies, signed with collective and tail pitch."""
    turn, vel = frame['turn'], frame['vel']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(vel))
    coll, _pitch, _roll, tail = frame.get('controls', (0.0, 0.0, 0.0, 0.0))
    w = rotors[0]['w']                                                      # one drive turns both
    return heli700.rotor_thrust(coll, along, math.hypot(float(vel[0]), float(vel[2])), w), heli700.K_TAIL * w * w * tail


def compose(console, origin, rotors, frame, flight, trace, now, *, art, yaw=0.0, **dock):
    """One frame: the helicopter in the viewport and the side HUD."""
    coll, pitch, roll, tail = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))
    told = '%+4.1f coll %4.1f cyc %+4.1f tail' % (coll * heli700.COLL_DEG, math.hypot(pitch, roll) * heli700.CYC_DEG, tail * heli700.TAIL_DEG)
    swash = ('SWASH/TAIL', Text(told, style='alarm' if coll < base_view.PUSH_DOWN else 'value'))
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art=art, yaw=yaw,
                         title=base_view.TITLE, craft=heli700, flown_mod=flown, extra_row=swash, **dock)


def main(argv=None):
    return run_craft_view(argv, __doc__, heli700, heli_gfx, flown, compose, thrusts, look_fn=look,
                          base_yaw=YAW, near_m=NEAR_M)


if __name__ == '__main__':
    sys.exit(main())
