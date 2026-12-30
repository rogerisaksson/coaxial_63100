"""ORNITHOPTER: two coaxial boards flying a 4-wing Dune ornithopter in MuJoCo, stunts and gates.

A 2 kg Dune-style 4-wing flapping ornithopter (`machine.aircraft.ornithopter`) on two stand-in 63100 boards
(`FORE` and `AFT` driving the fore and aft articulated dragonfly wing pairs on finned aluminium
heatsinks with temperature-controlled cooling fans), each armed on the master's pilot and running
sensorless on the 63100 outrunner's model; the two on one 63 V pack; the airframe in MuJoCo under
signed wing-stroke amplitude, stroke-plane pitch tilt, differential roll stroke, and fore/aft wing
twist skew (`terminal.views.ornithopter.flight`). The ornithopter flies its Dune stunt routine - desert hover,
pirouette, ridge soar, thermal spiral, backward wing-fold dive entry, inverted sandstorm dive,
wing-rock and bank-rock oscillations, Coriolis storm, and stroke burn arrest 10 cm over the desert
floor -, and then two laps of the shared 16-gate course (`machine.aircraft.course`).

    python terminal/views/show_ornithopter.py
    python terminal/views/show_ornithopter.py --frames 60
"""
import math
import sys

from rich.text import Text

from coaxial.graphics import ornithopter as orni_gfx
from machine.aircraft import ornithopter
from terminal.views import show_helicopter as base_view
from terminal.views.ornithopter import flight as orni_flown
from terminal.views.quad.craft_hud import compose_craft
from terminal.views.quad.page import run_craft_view
from terminal.views.show_quad import CHASE_M, look as quad_look

TITLE, ROTORS = 'ORNITHOPTER DUNE FLYING', orni_flown.ROTORS
#: The camera's distance near, m, its yaw and the chase's pitch, degrees; chasing on the course as far as the quad's
#: and the helicopter's (`show_quad.CHASE_M`): at 2.2 m the ornithopter's laps filled the frame.
NEAR_M, YAW, PITCH = 0.76, 56.0, 16.0


def look(camera, law, row, frame, chased, dt):
    """The ornithopter camera `dt` s on, `(reach, centre)`: the ornithopter's spectator during its Dune
    figures, behind its heading on the gate course (`show_quad.look`)."""
    return quad_look(camera, law, row, frame, chased, dt, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW,
                     chase_pitch=PITCH, build=orni_gfx.orni_mesh, sight=orni_gfx.SIGHT)


def thrusts(frame, rotors):
    """`(fore_thrust_n, aft_thrust_n)` in N from the fore and aft flapping wing pairs."""
    turn, vel = frame['turn'], frame['vel']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(vel))
    stroke = frame.get('controls', (0.0, 0.0, 0.0, 0.0))[0]
    w_fore, w_aft = rotors[0]['w'], rotors[1]['w']
    w_sq = w_fore * w_fore + w_aft * w_aft
    w_eq = math.sqrt(0.5 * w_sq)
    total = ornithopter.flap_thrust(stroke, along, math.hypot(float(vel[0]), float(vel[2])), w_eq)
    share_f = (w_fore * w_fore / w_sq) if w_sq > 0.0 else 0.5
    return total * share_f, total * (1.0 - share_f)


def compose(console, origin, rotors, frame, flight, trace, now, *, art, yaw=0.0, **dock):
    """One frame: the 3D ornithopter in the viewport and the side HUD (with `WINGS` kinematics)."""
    controls = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))
    beat_hz, stroke_deg, fold_deg = ornithopter.wing_kinematics(
        controls, (rotors[0]['w'], rotors[1]['w']))
    wings = ('WINGS', Text('%4.1f Hz %+4.0f strk %3.0f fold' % (beat_hz, stroke_deg, fold_deg),
                           style='alarm' if controls[0] < base_view.PUSH_DOWN else 'value'))
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art=art, yaw=yaw,
                         title=TITLE, craft=ornithopter, flown_mod=orni_flown, extra_row=wings, **dock)


def main(argv=None):
    return run_craft_view(
        argv, __doc__, ornithopter, orni_gfx, orni_flown, compose, thrusts, look_fn=look, base_yaw=YAW)


if __name__ == '__main__':
    sys.exit(main())
