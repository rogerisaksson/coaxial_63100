"""HELIQUAD: a quad of variable pitch in MuJoCo, its four motors in one hull, a belt out to each rotor.

A 9 kg craft (`machine.aircraft.heliquad`) on four stand-in boards, each on a 3D helicopter's motor hung in the hull, armed
on the master's pilot; three packs of 63 V abreast; a servo a rotor swings its two blades' pitch by a rod in the boom. The rotors
hold one speed, and the two of a side one step, their blades passing through each other's disc: the pitch alone lifts the craft
either way up, tilts it, rolls it and turns its nose (`terminal.views.heliquad.flight`). The quad's show is one line along the
runway and over the pad, solved ahead for what its drives can follow (`machine.aircraft.heliquad.line`). S steps what is drawn,
the drives, the boards and the pack through the hull among them. B breaks a rotor as the craft flies, SHIFT+B chooses what of one. A drive, blades or a rod gone, nobody tells the
craft, that finds out by itself (`machine.aircraft.heliquad.watched`) and comes home on three. A belt gone, or Y pressed, that lets a side's two rotors out of step, their blades meet, and the
craft falls. A motor's position sensor stuck, the drive's own observer has counted its turns all along, and the rotors keep step.

    python terminal/views/show_heliquad.py
    python terminal/views/show_heliquad.py --frames 60
"""
import math
import sys

from rich.text import Text

from coaxial.graphics import heliquad as heliquad_gfx
from machine.aircraft import heliquad
from machine.aircraft.heliquad.airframe import COLL_RAD
from terminal.views import show_helicopter as base_view
from terminal.views.heliquad import flight as flown
from terminal.views.quad import blended, keys
from terminal.views.quad.craft_hud import compose_craft
from terminal.views.quad.page import run_craft_view
from terminal.views.show_quad import CHASE_M, look as quad_look

TITLE = 'QUAD 3D FLYING'
#: The camera's distance near, m, its yaw and the chase's pitch, degrees.
NEAR_M, YAW, PITCH = 1.0, 40.0, 18.0


def look(camera, law, row, frame, chased, dt):
    """The heliquad's camera `dt` s on, `(reach, centre)`: the spectator's during its figures (`show_quad.look`)."""
    return quad_look(camera, law, row, frame, chased, dt, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW,
                     chase_pitch=PITCH, build=heliquad_gfx.heliquad_mesh, sight=heliquad_gfx.SIGHT)


def thrusts(frame, rotors):
    """Each rotor's thrust, N, signed with its blades' pitch, the air through it the frame's own way."""
    turn, vel = frame['turn'], frame['vel']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(vel))
    across = math.hypot(float(vel[0]), float(vel[2]))
    pitch = [p / COLL_RAD for p in frame['pitch']] if 'pitch' in frame else heliquad.pitches(frame.get('controls', (0.0, 0.0, 0.0, 0.0)))
    return tuple(heliquad.rotor_thrust(p, along, across, blended.bladed(r)[1]) * (r.get('gone') != 'blades') for p, r in zip(pitch, rotors))


def compose(console, origin, rotors, frame, flight, trace, now, *, art, yaw=0.0, **dock):
    """One frame: the heliquad in the viewport and the side HUD."""
    controls = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))
    blades = [p * heliquad.COLL_DEG for p in heliquad.pitches(controls)]
    pitch = ('PITCH', Text(' '.join('%+5.1f' % b for b in blades) + ' deg', style='alarm' if controls[0] < base_view.PUSH_DOWN else 'value'))
    step = ('STEP', Text("let go: a side's blades meet", style='alarm'))
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art=art, yaw=yaw,
                         title=TITLE, craft=heliquad, flown_mod=flown, extra_row=pitch if flight.get('synced', True) else step, **dock)


def main(argv=None):
    return run_craft_view(argv, __doc__, heliquad, heliquad_gfx, flown, compose, thrusts, look_fn=look,
                          base_yaw=YAW, near_m=NEAR_M, pad=keys.BREAKS)


if __name__ == '__main__':
    sys.exit(main())
