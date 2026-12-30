"""QUAD: four coaxial boards flying a frame in MuJoCo, its routine, then gates among trees.

A 2 kg frame (machine.aircraft.quad) on four stand-in boards, each armed on the master's pilot, its
drive sensorless on the 63100 outrunner's model under a 16x14 propeller, its speed loop
on the drive's own estimate; the four on one pack, 63 V full, its bus drooping under what they
take; the frame in MuJoCo on the rotors' thrust and drag, gravity and the air
(terminal.views.quad.flight). The quad flies flight after flight: first its routine
(machine.aircraft.aerobatics' rows, machine.aircraft.aerokin's payloads on aero/) - 21 figures as one line, laid whole
for the least time its rotors fly it in (machine.aircraft.planned): flips, a roll, a split-S, orbits, two loops, a sprint,
full tilt into the sky, the fall burned to a stand half a metre over the pad -
its boards and their thermal observers warmed on it; then the course (machine.aircraft.raced): two laps
through sixteen gates - two slaloms, a climb, a dive, a hall's windows, an alley -, a line of its own
from the pad to the pad, a dive pushed down inverted. What stands is solid: struck, the
flight is over, the wreck lies where it falls and the flight is begun again. The quad's rows have the
pull the action space has for them (machine.aircraft.pull): the rotors' on what each board holds of
its clamp - WEP's at the most - and on the pack's charge; spent, it comes down for a charged
pack, or to cool. The quad is flown in the air's weather (machine.aircraft.quad): a wind, gusts over it and
eddies in it, a kind at a time or one kept (W), none of it told to the law - its way and size a pointer at
the side (terminal.views.quad.wind). The quad's routine is flown on the airfield, watched from beside its
runway, the course among its grounds, chased (machine.aircraft.grounds.world, coaxial.graphics.quadcopter,
scenery); the height and the power, the bus and the hottest
board over the last half minute are boxes at the side (terminal.views.quad.traces). In the
viewport's corner the picture of the camera the quad carries on a stabilised gimbal (machine.aircraft.gimbal,
coaxial.graphics.onboard), there or not (C).

    python terminal/views/show_quad.py
    python terminal/views/show_quad.py --frames 60
"""
import math
import sys

from coaxial.graphics import avionics_retro, engine, inset, onboard, quadcopter
from machine.aircraft import airfield, gimbal, grounds, quad
from terminal.views.quad import flight as flown, page
from terminal.views.quad.craft_hud import compose_craft
from terminal.views.quad.page import NEAR_M, PITCH, SIDE_PITCH, YAW

TITLE = 'QUAD ACRO FLYING'

#: The spectator of every page's figures: beside the runway's middle (`airfield.placed`),
#: SPOT_ACROSS off its line by the hangar, SPOT_Y up; gaze LEAD_S ahead, lens over LENS_S.
SPOT_ALONG, SPOT_ACROSS, SPOT_Y = -2.0, -10.0, 1.7
SPOT = airfield.placed(SPOT_ALONG, SPOT_ACROSS)
LEAD_S, LENS_S, FILL, FILL_MIN, HORIZON_RAD = 0.15, 0.6, 0.4, 0.3, 0.035
#: The lens frames the craft and the way it flies in TRAVEL_S: still, the craft FILL of the picture; at 20 m/s along the
#: runway's legs about half that, its figures seen in flight against the field - framed on the craft alone, the lens
#: closed on it 30 m out and its travel left the picture.
TRAVEL_S = 0.05
UP_FADE = (0.35, 0.79)
#: The reach framed comes to what it is to be in this long, s.
PULL_S = 1.5
TRAIL_S, TRAIL_SHARE = 0.12, 0.4

#: On the course: the reach framed, m; the camera comes round behind the frame's heading.
CHASE_M, CHASE_K, CHASE_S = 4.0, 2.0, 0.3

#: The drawing the spectator's lens is reckoned on, dots; the share of its half the craft may lie off the middle; how
#: low the chase looks, m.
LENS_VIEW, OFF_MIDDLE, CHASE_LEAST_Y = (400, 100), 0.9, 0.16
#: The flying page's own, the recording's rows and the notes of its end among them (quad/page.py).
FLIGHT, flown_row, recorded, wheeled, unlinked = (page.FLIGHT, page.flown_row, page.recorded, page.wheeled, page.unlinked)
drawn_radius, run_craft_view = page.drawn_radius, page.run_craft_view


def thrusts(frame, rotors):
    """Each rotor's thrust, N, as the frame flies: its speed's, less the air through its disc."""
    turn = frame['turn']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(frame['vel']))
    return [quad.K_THRUST * r['w'] * r['w'] * quad.inflow(along, r['w']) for r in rotors]


def compose(console, origin, rotors, frame, flight, trace, now, *, art, yaw=0.0, **dock):
    """One frame: the quad in the viewport and its side HUD (`compose_craft`)."""
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art=art, yaw=yaw,
                         title=TITLE, craft=quad, flown_mod=flown, **dock)


def carried(frame, aim, gate, line_, width, height, field=grounds, *, clock=None):
    """The carried camera's picture for `quadcopter.render`'s `inset`, with ESPER/REC OSD chrome."""
    eye = gimbal.lens(frame['at'], frame['turn'])
    dist = None if gate is None else math.dist(eye, field.GATES[gate % len(field.GATES)][:3])
    title, note = avionics_retro.gimbal_chrome(gate, dist, clock, onboard.FIELD_DEG)
    return inset.docked(onboard.picture(eye, aim, gate, line_, field, vel=frame.get('vel'), clock=clock),
                        width, height, title, note)


def watch(camera, frame, eye, build, sight, dt):
    """The spectator at `eye` `dt` s on after the craft at `frame` (`build`'s, `drawn_radius`),
    `(reach, centre)` for a render from SIGHT `sight`: its gaze filtered, its lens
    (`camera['lens']`, the wheel's zoom on it) framing the craft and its way in TRAVEL_S with the
    horizon below it, the eye where it stands."""
    x, y, z = (float(c) for c in frame['at'])
    vel = [float(c) for c in frame['vel']]
    radius = drawn_radius(build) + TRAVEL_S * math.hypot(math.hypot(vel[0], vel[1]), vel[2])
    aim = (x + LEAD_S * vel[0], y + LEAD_S * vel[1], z + LEAD_S * vel[2])
    k = min(1.0, dt / LEAD_S) if dt > 0.0 and 'gaze' in camera else 1.0
    gaze = camera['gaze'] = tuple(g + (a - g) * k for g, a in zip(camera.get('gaze', aim), aim))
    dx, dy, dz = (g - e for g, e in zip(gaze, eye))
    d = max(1e-6, math.hypot(math.hypot(dx, dz), dy))
    sight = max(1e-6, float(sight))
    up, rho = math.atan2(dy, max(0.5, math.hypot(dx, dz))), math.atan2(radius, d)
    cam = engine.camera(*LENS_VIEW, 1.0, distance=sight)
    half_tan = cam['height'] / cam['scale']
    framed = [half_tan / math.tan(min(1.5, max(1e-6, rho / share))) for share in (FILL, FILL_MIN)]
    horizon = half_tan / math.tan(min(1.5, max(1e-6, 0.5 * abs(up) + rho + HORIZON_RAD)))
    kept = max(0.0, min(1.0, (UP_FADE[1] - abs(up)) / (UP_FADE[1] - UP_FADE[0])))
    want = max(1e-6, framed[0] ** (1.0 - kept) * max(framed[1], min(framed[0], horizon)) ** kept * camera['zoom'])
    lens = max(1e-6, camera.get('lens', want))
    lens = camera['lens'] = lens * (want / lens) ** (min(1.0, dt / LENS_S) if dt > 0.0 else 1.0)
    half = math.atan(half_tan / lens)
    room = max(0.0, OFF_MIDDLE * half - rho)
    pitch = max(up - room, min(up + room, 0.5 * up))
    yaw = math.atan2(-dx, -dz)
    camera['yaw'], camera['pitch'] = math.degrees(yaw), -math.degrees(pitch)
    return d / sight, (eye[0] - d * math.cos(pitch) * math.sin(yaw), eye[1] + d * math.sin(pitch),
                       eye[2] - d * math.cos(pitch) * math.cos(yaw))


def look(camera, law, row, frame, chased, dt, *, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW,
         chase_pitch=PITCH, build=quadcopter.mesh, sight=quadcopter.SIGHT):
    """The camera `dt` s on, `(reach, centre)`: during a craft's figures (`not chased`) its
    spectator (`watch`) at SPOT; on the course (`chased`) the
    frame `chase_m` wide, come round behind the law's heading and framing ahead of it."""
    if not chased:
        return watch(camera, frame, (SPOT[0], SPOT_Y, SPOT[1]), build, sight, dt)
    camera['lens'] = 1.0
    camera.pop('gaze', None)
    x, y, z = (float(c) for c in frame['at'])
    want = chase_m if row['height'] > 0.0 else near_m
    camera['reach'] += (want - camera['reach']) * min(1.0, dt / PULL_S)
    reach = max(1e-3, camera['reach'] / max(1e-6, camera['zoom']))
    trail = max(-TRAIL_SHARE * reach, min(TRAIL_SHARE * reach, TRAIL_S * frame['v']))
    pitch = camera.get('pitch', SIDE_PITCH)
    heading = math.degrees(math.atan2(law['heading'][1], law['heading'][0]))
    behind = (heading + 180.0 - camera['yaw'] + 180.0) % 360.0 - 180.0
    camera['yaw'] += behind * min(1.0, CHASE_K * dt)
    camera['pitch'] = pitch + (chase_pitch - pitch) * (1.0 if dt <= 0.0 else min(1.0, CHASE_K * dt))
    ahead = [CHASE_S * float(frame['vel'][axis]) for axis in (0, 2)]
    far = max(1.0, math.hypot(ahead[0], ahead[1]) / (TRAIL_SHARE * reach))
    return reach, (x + ahead[0] / far, max(CHASE_LEAST_Y, y - trail), z + ahead[1] / far)


_EMU_STOP_WAIT_S = 10.0


def main(argv=None):
    return run_craft_view(
        argv, __doc__, quad, sys.modules[__name__].quadcopter, flown,
        lambda *args, **drawn: sys.modules[__name__].compose(*args, **drawn), thrusts, look_fn=look,
        banner='four stand-in boards on the pilot, sensorless on the 63100 under 16x14s')


if __name__ == '__main__':
    sys.exit(main())
