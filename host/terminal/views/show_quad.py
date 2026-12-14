"""QUAD: four coaxial boards flying a frame in MuJoCo, its routine, then gates among trees.

A 2 kg frame (machine.aircraft.quad) on four stand-in boards, each armed on the master's pilot, its
drive sensorless on the 63100 outrunner's model under a 16x14 propeller, its speed loop
on the drive's own estimate; the four on one pack, 63 V full, its bus drooping under what they
take; the frame in MuJoCo on the rotors' thrust and drag, gravity and the air
(terminal.views.quad.flight). The quad flies flight after flight: first its routine
(machine.aircraft.aerobatics' rows, machine.aircraft.aerokin's payloads on aero/) - a pirouette, an orbit and a corkscrew up, a roll
and a flip over a toss, full tilt into the sky, the fall burned to a stop 10 cm over the floor -
its boards and their thermal observers warmed on it; then the course (machine.aircraft.course): two laps
through sixteen gates - two slaloms, a climb, a dive, a hall's windows, an alley - raw, as fast
as its plan's sphere takes it, a dive pushed down inverted. What stands is solid: struck, the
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
import argparse
import collections
import functools
import itertools
import math
import sys

from coaxial.graphics import avionics_retro, engine, foc_panel, inset, onboard, quadcopter, rc_tx
from machine.aircraft import airfield, compile as aircraft_compile, gimbal, grounds, pull, quad
from terminal.loader import answer
from terminal.ui import ahead as _ahead, chrome, recorder, worlds as _worlds
from terminal.ui.console import WHEEL_STEP
from terminal.ui.marquee import Marquee
from terminal.views.quad import keys as craft_keys
from terminal.views.quad.craft_hud import ROTORS, compose_craft
from terminal.views.quad.keys import ZOOM_STEP
from terminal.ui.ahead import GRACE_S as _AHEAD_GRACE_S
from terminal.ui.screen import FPS_CAP, closing, drawn_next, run_view, say
from terminal.ui.stage import boot, stage
from terminal.ui.taskbar import room
from terminal.views.playback import Playback
from terminal.views.quad import flight as flown
from terminal.views.quad import cockpit, flying, traces

TITLE = 'QUAD ACRO FLYING'

#: The spectator of every page's figures: beside the runway's middle (`airfield.placed`),
#: SPOT_ACROSS off its line by the hangar, SPOT_Y up; gaze LEAD_S ahead, lens over LENS_S.
SPOT_ALONG, SPOT_ACROSS, SPOT_Y = -2.0, -10.0, 1.7
SPOT = airfield.placed(SPOT_ALONG, SPOT_ACROSS)
LEAD_S, LENS_S, FILL, FILL_MIN, HORIZON_RAD = 0.15, 0.6, 0.4, 0.3, 0.035
UP_FADE = (0.35, 0.79)
#: Before a flight and on the course: the reach framed on the floor, m, its pull over PULL_S;
#: the side the spectator stands on and the chase's pitch, deg.
NEAR_M, PULL_S, YAW, SIDE_PITCH, PITCH = 0.8, 1.5, 30.0, 18.0, 18.0
TRAIL_S, TRAIL_SHARE = 0.12, 0.4

#: On the course: the reach framed, m; the camera comes round behind the frame's heading.
CHASE_M, CHASE_K, CHASE_S = 4.0, 2.0, 0.3

#: A press of + or -, the reach framed over or times it, and the zoom's bounds.
ZOOM = (0.25, 4.0)
ASKED_STATES = 8


def _blank_art(width, height):
    return '\n'.join(' ' * width for _ in range(height))


def _compiled_craft(craft_name):
    """Compile `craft_name`'s C control cores on the boot strip if behind stamp."""
    from tools.sim import warmed
    if craft_name not in warmed.MACHINES or warmed.current(craft_name):
        return
    with boot('COMPILING CONTROL SYSTEM') as step:
        ok, told = warmed.ensure(step, machines=(craft_name,))
    say('ok' if ok else 'fail', 'control system', told)


def thrusts(frame, rotors):
    """Each rotor's thrust, N, as the frame flies: its speed's, less the air through its disc."""
    turn = frame['turn']
    along = sum(float(v) * float(turn[k][1]) for k, v in enumerate(frame['vel']))
    return [quad.K_THRUST * r['w'] * r['w'] * quad.inflow(along, r['w']) for r in rotors]


def compose(console, origin, rotors, frame, flight, trace, now, art, yaw=0.0):
    """One frame: the quad in the viewport and its side HUD (`compose_craft`)."""
    return compose_craft(console, origin, rotors, frame, flight, trace, now, art, yaw,
                         TITLE, quad, flown)


#: R's recording on a flying page: a row a pass of the flight, the keys typed since the row
#: before, then each rotor's rad/s.
FLIGHT = (('t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'height', 'speed')
          + tuple('turn_%d%d' % (i, j) for i in range(3) for j in range(3)) + ('volts', 'watts', 'keys'))


def flown_row(clock, frame, cells, rotors, keys=''):
    """A recording's row (FLIGHT, then each rotor's rad/s) of a pass at `clock`."""
    return ([round(clock, 4)] + [float(v) for v in frame['at']] + [float(v) for v in frame['vel']]
            + [frame['h'], frame['v']] + [float(v) for v in frame['turn'].ravel()]
            + [cells.get('volts'), cells.get('watts'), keys] + [float(r['w']) for r in rotors])


def recorded(held, name, rotors):
    """R: recording the flight from now; again: written to the recordings."""
    if held.get('recording') is None:
        held['recording'] = recorder.started(name, FLIGHT + tuple('w_%d' % k for k in range(len(rotors))))
        return
    rec, held['recording'] = held['recording'], None
    held.pop('keyed', None)
    held['recorded'] = recorder.saved(rec)


def carried(frame, aim, gate, line_, width, height, field=grounds, clock=None):
    """The carried camera's picture for `quadcopter.render`'s `inset`, with ESPER/REC OSD chrome."""
    eye = gimbal.lens(frame['at'], frame['turn'])
    dist = None if gate is None else math.dist(eye, field.GATES[gate % len(field.GATES)][:3])
    title, note = avionics_retro.gimbal_chrome(gate, dist, clock, onboard.FIELD_DEG)
    return inset.docked(onboard.picture(eye, aim, gate, line_, field, vel=frame.get('vel'), clock=clock),
                        width, height, title, note)


def wheeled(zoomed, moved):
    """The wheel's `moved` (WHEEL_STEP a notch) on the view's `zoomed`: a notch a ZOOM_STEP."""
    if moved:
        zoomed(ZOOM_STEP ** (moved / WHEEL_STEP))


@functools.lru_cache(maxsize=16)
def drawn_radius(build):
    """How far the craft `build('frame')` draws reaches from its middle, m: framed by its view's
    reach, the quad (0.46 m against 0.8) drew 51 braille cells and the others twice its size."""
    from coaxial.model.blocks import numpy as np
    return float(np.linalg.norm(build('frame').corners, axis=1).max())


def watch(camera, frame, eye, build, sight, dt):
    """The spectator at `eye` `dt` s on after the craft at `frame` (`build`'s, `drawn_radius`),
    `(reach, centre)` for a render from SIGHT `sight`: its gaze filtered, its lens
    (`camera['lens']`, the wheel's zoom on it) framing the craft with the horizon below it, the
    eye where it stands."""
    radius = drawn_radius(build)
    x, y, z = (float(c) for c in frame['at'])
    vel = [float(c) for c in frame['vel']]
    aim = (x + LEAD_S * vel[0], y + LEAD_S * vel[1], z + LEAD_S * vel[2])
    k = min(1.0, dt / LEAD_S) if dt > 0.0 and 'gaze' in camera else 1.0
    gaze = camera['gaze'] = tuple(g + (a - g) * k for g, a in zip(camera.get('gaze', aim), aim))
    dx, dy, dz = (g - e for g, e in zip(gaze, eye))
    d = max(1e-6, math.hypot(math.hypot(dx, dz), dy))
    sight = max(1e-6, float(sight))
    up, rho = math.atan2(dy, max(0.5, math.hypot(dx, dz))), math.atan2(radius, d)
    cam = engine.camera(400, 100, 1.0, distance=sight)
    half_tan = cam['height'] / cam['scale']
    framed = [half_tan / math.tan(min(1.5, max(1e-6, rho / share))) for share in (FILL, FILL_MIN)]
    horizon = half_tan / math.tan(min(1.5, max(1e-6, 0.5 * abs(up) + rho + HORIZON_RAD)))
    kept = max(0.0, min(1.0, (UP_FADE[1] - abs(up)) / (UP_FADE[1] - UP_FADE[0])))
    want = max(1e-6, framed[0] ** (1.0 - kept) * max(framed[1], min(framed[0], horizon)) ** kept * camera['zoom'])
    lens = max(1e-6, camera.get('lens', want))
    lens = camera['lens'] = lens * (want / lens) ** (min(1.0, dt / LENS_S) if dt > 0.0 else 1.0)
    half = math.atan(half_tan / lens)
    room = max(0.0, 0.9 * half - rho)
    pitch = max(up - room, min(up + room, 0.5 * up))
    yaw = math.atan2(-dx, -dz)
    camera['yaw'], camera['pitch'] = math.degrees(yaw), -math.degrees(pitch)
    return d / sight, (eye[0] - d * math.cos(pitch) * math.sin(yaw), eye[1] + d * math.sin(pitch),
                       eye[2] - d * math.cos(pitch) * math.cos(yaw))


def look(camera, law, row, frame, chased, dt, near_m=NEAR_M, chase_m=CHASE_M, base_yaw=YAW,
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
    return reach, (x + ahead[0] / far, max(0.16, y - trail), z + ahead[1] / far)


def size_of(console):
    """Cells for the drawing: what the viewport leaves beside the side column."""
    size = console.size if console.is_terminal else None
    return (max(24, room(size.width if size else 110)),
            max(12, (size.height if size else 44) - 6))


def _named(count, kind):
    """`count` of `kind`, its plural past one: 1 drive, 4 rotors."""
    return '%d %s%s' % (count, kind, '' if count == 1 else 's')


def _boot_craft(craft, gfx, flown_mod, labels, args, banner):
    """Boot flight and `Ahead` GPU renderer in parallel, the capsule told the flight's linking as it
    goes (`flying.Flight`); the boards its port asks for, said as the flight reached them: Renode's,
    or the stand-ins."""
    servos = len((aircraft_compile.part('servos').get(craft.__name__.rpartition('.')[2]) or {}).get('names', ()))
    linked = [_named(len(labels), flown_mod.KIND)] + [_named(servos, 'servo')] * bool(servos)
    with boot('LINKING %s' % ', '.join(linked).upper()) as ready:
        drawing = _ahead.take(gfx.__name__, 'render', waits=bool(args.frames), laid=True,
                              grace_s=0.0 if args.frames else _AHEAD_GRACE_S)
        apart = None
        try:
            spec = flying.flight_spec(craft.__name__, flown_mod.__name__, len(labels), args)
            apart = _worlds.take(craft.__name__.rpartition('.')[2], spec) or flying.made_flight(spec)
            build = (getattr(gfx, 'mesh', None) or getattr(gfx, 'heli_mesh', None)
                     or getattr(gfx, 'orni_mesh', None) or getattr(gfx, 'aero_mesh', None))
            if build is not None:
                drawn_radius(build)
            said, d_name = apart.first(told=ready), drawing.name
        except BaseException:
            # A flight that never said a state (`flying.Flight.first`) raised on to the loader's edge
            # (`loader.run_page`): the traceback shown, Enter, the front page back. Answered as 1 instead, the
            # craft's page left the terminal for the prompt, the fail's line wiped as the terminal closed.
            try:
                if apart is not None:
                    apart.close()
            finally:
                drawing.close()
            raise
        ready()
    origin = said[0]['origin']
    emu = origin.kind == 'emulator'
    say('ok' if emu else 'warn', 'rotors',
        ('%s on Renode (%s), %s on the 63100' % (_named(len(labels), 'STM32H753 board'), origin.port,
                                                 ', '.join(labels)))
        if emu else (banner or ('%s on the pilot, %s on the 63100' % (_named(len(labels), 'stand-in board'),
                                                                     ', '.join(labels)))))
    say('ok', 'drawing', d_name or 'a process apart, dots')
    return apart, drawing, said, origin, emu


def _craft_w_top(craft_name, craft):
    """Nominal full-throttle mechanical rotor speed (rad/s) for Futaba Mode 2 throttle scaling."""
    top = getattr(craft, 'W_TOP', None)
    if top is not None:
        return float(top)
    if craft_name == 'quad':
        return math.sqrt(quad.MASS_KG * pull.top(pull.FULL_VOLTS, 1.0) / (quad.ROTORS * quad.K_THRUST))
    return float(getattr(craft, 'GOV_RAD_S', 450.0))


def _reset_view_fx():
    """Clear trail, gimbal blur, FOC scope wave, and Futaba TX stick trails across cuts."""
    chrome._TRAIL.clear()
    onboard.reset_blur()
    foc_panel.reset_wave()
    rc_tx.reset_tx()


def _craft_inset_spec(now, rotors, flight, held, labels, width, chased, craft_name='quad', w_top=450.0):
    """Build compact `_craft_inset` worker tuple and trigger H-sync on FLIR toggles."""
    volts = float((flight.get('cells') or {}).get('volts', 58.0))
    peak_c = max((float(v) for r in rotors
                  for v in ((r.get('budget') or {}).get('winding_c'), r.get('board_c'),
                            (r.get('cooling') or {}).get('sink_c')) if v is not None), default=25.0)
    board_c = max((float(r['board_c']) for r in rotors if r.get('board_c') is not None), default=25.0)
    worst_soa = max((float((r.get('budget') or {}).get('worst') or 0.0) for r in rotors), default=0.0)
    if held.get('prev_flir') is not None and held['prev_flir'] != held['flir']:
        chrome.crt_fx.trigger_sync(burn=False)
        chrome.phosphor.log_event('OPT/IR: FLIR IRONBOW %s' % ('ENGAGED' if held['flir'] else 'STANDBY'))
    held['prev_flir'] = held['flir']
    tx_on = bool(held.get('tx', True))
    sticks = rc_tx.sticks_of(craft_name, now['frame'], rotors, w_top) if tx_on else None
    return {'_craft_inset': (
        now['aim'], bool(held['carried']), bool(held['foc']), bool(held['radar']),
        bool(held['horizon']), [(r['angle'], r['w'], r['amps']) for r in rotors],
        labels, pull.I_MAX, pull.I_WEP, recorder.corner(held.get('recording'), width),
        (now['epoch'], chased), bool(held['vu']), bool(held['hex_bus']),
        bool(held['flir']), volts, peak_c, board_c, worst_soa, tx_on, sticks, *cockpit.drawn(flight, rotors))}


def _unlinked(step, count, emu):
    """The closing's line off the flight's last step heard (`Flying.unlinked`): its `count` boards
    closed where the last of them said so - Renode's, `emu`, gone with the flight's process -, where
    it stopped where not, none said where its process ended first."""
    if step is None:
        return "the flight's process ended before closing the boards"
    if not step[1].startswith('BOARD %d OF %d' % (count, count)):
        return 'stopped at: %s' % step[1].lower()
    return '%s off, gates off, %s closed%s' % (_named(count, 'drive'), _named(count, 'Renode board' if emu
                                                                           else 'stand-in'),
                                               ', Renode stopped with the flight\'s process' if emu else '')


def run_craft_view(argv, doc, craft, gfx, flown_mod, compose_fn, thrusts_fn, look_fn,
                   base_yaw=YAW, near_m=NEAR_M, banner=None, close_note=None):
    """Interactive terminal view for any coaxial aircraft (`quad`, `helicopter`, `ornithopter`, `aerobat`)."""
    labels = getattr(flown_mod, 'ROTORS', ROTORS)
    p = argparse.ArgumentParser(description=(doc or '').splitlines()[0])
    p.add_argument('--port', help='%s fly' % _named(len(labels), 'stand-in board'))
    p.add_argument('--simulated', action='store_true')
    p.add_argument('--hz', type=float, default=FPS_CAP)
    p.add_argument('--frames', type=int, default=0)
    args = p.parse_args(argv)
    craft_name = craft.__name__.rpartition('.')[2]
    w_top = _craft_w_top(craft_name, craft)
    if not args.frames:
        _compiled_craft(craft_name)
    board_view = stage()
    apart, drawing, said, origin, emu = _boot_craft(craft, gfx, flown_mod, labels, args, banner)
    playback, trace = Playback.steady(flying.blend), collections.deque()
    asked = collections.deque(maxlen=ASKED_STATES)
    held = {'epoch': None, 'shown': None, 'arrows': True, 'line': True, 'carried': True,
            'foc': True, 'radar': True, 'vu': True, 'hex_bus': True, 'flir': False,
            'horizon': True, 'tx': True, 'see': 0}
    camera = {'reach': near_m, 'yaw': base_yaw, 'pitch': SIDE_PITCH, 't': None, 'zoom': 1.0}

    def zoomed(k):
        camera['zoom'] = max(ZOOM[0], min(ZOOM[1], camera['zoom'] * k))
    held.update(zoomed=zoomed, record=lambda: recorded(held, craft_name, labels),
                send=apart.send)

    def took(states):
        """The states the flight said since the last frame: the trace's rows and a recording's."""
        for state in states:
            if state['epoch'] != held['epoch']:
                held['epoch'] = state['epoch']
                trace.clear()
            frame, cells = state['frame'], state['flight']['cells']
            trace.append((state['t'], frame['h'], cells['volts'], cells['watts'],
                          max((r['board_c'] for r in state['rotors'] if r['board_c'] is not None),
                              default=None)))
            if held.get('recording') is not None:
                recorder.added(held['recording'], [flown_row(state['t'], frame, cells, state['rotors'],
                                                             held.pop('keyed', ''))])
        while trace and trace[-1][0] - trace[0][0] > traces.TRACE_S:
            trace.popleft()
        playback.push(states)

    took(said)
    terminal = board_view.is_terminal
    leaving = None

    def draw():
        took(apart.said())
        now = playback.at(drawn_next()) or said[-1]
        apart.shown(now['t'])
        if now['epoch'] != held['shown']:
            held['shown'] = now['epoch']
            camera.update(reach=near_m, yaw=base_yaw, pitch=SIDE_PITCH, t=None)
            _reset_view_fx()
        frame, rotors, flight = now['frame'], now['rotors'], now['flight']
        dt = 0.0 if camera['t'] is None else now['t'] - camera['t']
        camera['t'] = now['t']
        chased = now['lined']
        if held.get('prev_chased') is not None and held['prev_chased'] != chased:
            flying.snap_cut(camera, now, chased, near_m, base_yaw, PITCH, SIDE_PITCH)
            dt = 0.0
        held['prev_chased'] = chased
        reach, centre = look_fn(camera, {'heading': now['heading']}, flight['row'], frame, chased, dt)
        width, height = size_of(board_view)
        gate = (flight['lap'] or {}).get('gate', 1) if chased else None
        field = getattr(flown_mod, 'FIELD', grounds if chased else airfield)
        line_ = flown.ways(flown_mod.CARD) if chased and held['line'] else False
        lines = drawing.drawn(
            frame, [(r['angle'], r['w'], (r['budget'] or {}).get('winding_c'), r['board_c'],
                     (r.get('cooling') or {}).get('sink_c'))
                    for r in rotors], width, height, yaw=camera['yaw'], pitch=camera['pitch'],
            reach=reach, centre=centre, colour=terminal, lit=True, gate=gate, lens=camera.get('lens', 1.0),
            field=field, thrusts=thrusts_fn(frame, rotors) if held['arrows'] else None,
            line_=line_, see=quadcopter.LAYERS[held['see']],
            inset=_craft_inset_spec(now, rotors, flight, held, labels, width, chased, craft_name, w_top),
            wind=(flight.get('air') or {}).get('wind'), clock=now['t'])
        asked.append((now, camera['yaw']))
        if lines is None:
            art, (shown, yaw) = _blank_art(width, height), (now, camera['yaw'])
        else:
            art = Marquee.of(lines, centred=True)
            shown, yaw = asked[max(0, len(asked) - 1 - drawing.behind)]
        cut = (shown['epoch'], shown['lined'])
        if held.get('shown_cut') != cut:
            if held.get('shown_cut') is not None:
                chrome.crt_fx.trigger_sync(burn=True, hsync=False)
            held['shown_cut'] = cut
            _reset_view_fx()
        chrome.phosphor.track_flight(
            held, shown['flight'], rotors=shown['rotors'],
            over=any(r['amps'] > pull.I_MAX for r in shown['rotors']))
        shown_t = shown['t']
        if not trace or trace[-1][0] <= shown_t:
            tr_rows = list(trace)
        else:
            end = len(trace)
            while end > 0 and trace[end - 1][0] > shown_t:
                end -= 1
            tr_rows = list(itertools.islice(trace, end))
        return compose_fn(board_view, origin, shown['rotors'], shown['frame'], shown['flight'],
                          tr_rows, shown_t, art, yaw=yaw)

    try:
        with recorder.kept(lambda: recorder.ended(held)):
            leaving = run_view(board_view, terminal, 1.0 / max(args.hz, 0.5), args.frames, draw,
                               on_input=lambda _keys, moved: wheeled(zoomed, moved), pad=craft_keys.PAD, state=held,
                               mouse=True, select=frozenset(), scroll_keys=False)
    finally:     # a flight's fault (`flying.Flight.said`) on to the loader's edge, as at its linking
        try:     # a flight R left recording written as the page ends
            written = recorder.ended(held)
        except OSError as exc:
            written = 'not written: %s' % exc
        try:
            with boot('UNLINKING %s' % _named(len(labels), flown_mod.KIND).upper()) as step:
                apart.close(wait=3.0, told=step)
        finally:
            drawing.close()
        sys.stdout.write('\n')
        closing([('rotors', close_note or _unlinked(apart.unlinked, len(labels), emu))]
                + ([('recording', written)] if written else []), terminal, 0)
    return answer(leaving)


def main(argv=None):
    return run_craft_view(
        argv, __doc__, quad, sys.modules[__name__].quadcopter, flown,
        lambda c, o, r, f, fl, tr, cl, ar, yaw=0.0: sys.modules[__name__].compose(
            c, o, r, f, fl, tr, cl, ar, yaw=yaw),
        thrusts, look, YAW, NEAR_M,
        banner='four stand-in boards on the pilot, sensorless on the 63100 under 16x14s')


if __name__ == '__main__':
    sys.exit(main())

