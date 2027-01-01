"""A flying craft's page, the quad's as the others': its flight and its drawing, frame by frame.

The craft's flight (`flying.Flying`) and its drawing (`terminal.ui.ahead`) each in a process of its own: each frame the
flight's state played back (`terminal.views.playback`), the camera on it, its drawing asked ahead, the HUD of the state
the drawing shows, R's recording of every state said (`CraftPage`, `run_craft_view`).
"""
import argparse
import collections
import functools
import itertools
import math
import sys
from typing import Any

from coaxial.audio import heard, told
from coaxial.comm.session import Origin
from coaxial.graphics import craft_view, foc_panel, onboard, quadcopter, rc_tx
from machine.aircraft import airfield, compile as aircraft_compile, grounds, pull, quad, repertoire
from machine.body.heat import AMBIENT_C
from terminal.loader import answer
from terminal.ui import ahead as _ahead, bindings, chrome, recorder, renodes, worlds as _worlds
from terminal.ui.ahead import GRACE_S as _AHEAD_GRACE_S
from terminal.ui.beat import drawn_at, drawn_next
from terminal.ui.console_mouse import WHEEL_STEP
from terminal.ui.marquee import Marquee
from terminal.ui.screen import FPS_CAP, closing, run_view, say
from terminal.ui.stage import boot, stage
from terminal.ui.taskbar import room
from terminal.views.playback import Playback
from terminal.views.quad import blended, cockpit, flight as flown, flight_chat, flying, keys as craft_keys, traces
from terminal.views.quad.craft_hud import ROTORS
from terminal.views.quad.keys import ZOOM_STEP

#: Before a flight and on the course: the reach framed on the floor, m; the side the spectator stands on and his and the
#: chase's pitch, deg.
NEAR_M, YAW, SIDE_PITCH, PITCH = 0.8, 30.0, 18.0, 18.0
#: A press of + or -, the reach framed over or times it, and the zoom's bounds.
ZOOM = (0.25, 4.0)
#: The states whose drawings were last asked, the newest last: the one a drawing `behind` them shows.
ASKED_STATES = 8
#: The console's size where none is told: piped to a file.
PIPED_COLS, PIPED_ROWS = 110, 44
#: A craft's rotor at full throttle where its module says none, rad/s.
TOP_RAD_S = 450.0
#: A pack's volts where a state tells none, V.
PACK_V = 58.0
#: How long a page's end waits on its flight's, s: one with Renodes to stop, and one with none.
_EMU_STOP_WAIT_S, STOP_WAIT_S = 10.0, 3.0

#: R's recording on a flying page: a row a pass of the flight, the keys typed since the row
#: before, then each rotor's rad/s.
FLIGHT = (('t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'height', 'speed')
          + tuple('turn_%d%d' % (i, j) for i in range(3) for j in range(3)) + ('volts', 'watts', 'keys'))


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


def _made(gfx):
    """The solids `gfx` draws its craft of, where it draws one so (its `meshes_current`), made on the boot strip where they are not kept."""
    current = getattr(gfx, 'meshes_current', None)
    if current is None or current():
        return
    with boot('MAKING 3D PARTS') as step:
        gfx.warm_meshes(step)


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
    held.pop('keyed', None)
    held['recorded'] = recorder.ended(held)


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


def size_of(console, below=0):
    """Cells for the drawing: what the viewport leaves beside the side column, and `below` it the chat."""
    size = console.size if console.is_terminal else None
    return (max(24, room(size.width if size else PIPED_COLS)),
            max(12, (size.height if size else PIPED_ROWS) - 6 - below))


def _named(count, kind):
    """`count` of `kind`, its plural past one: 1 drive, 4 rotors."""
    return '%d %s%s' % (count, kind, '' if count == 1 else 's')


def _craft_flight(craft, flown_mod, labels, args):
    """Return local `Flying` or remote TCP+UDP `FuStaClient` adapter when `--fusta` points off-host."""
    fusta_target = getattr(args, 'fusta', None)
    spec = flying.flight_spec(craft.__name__, flown_mod.__name__, len(labels), args)
    if not fusta_target:
        return _worlds.take(craft.__name__.rpartition('.')[2], spec) or flying.made_flight(spec)
    from machine.process import fusta_net
    if not fusta_net.is_local(fusta_target):
        cli = fusta_net.FuStaClient(fusta_target, spec={'craft': craft.__name__, 'flown': flown_mod.__name__},
                                    spawn_local=False)
        return _RemoteFlight(cli)
    return _worlds.take(craft.__name__.rpartition('.')[2], spec) or flying.made_flight(spec)


class _RemoteFlight:
    """Adapter presenting a remote `FuStaClient` under the aircraft `Flying` interface."""

    unlinked = None

    def __init__(self, client):
        self._cli = client

    def said(self, told=None) -> list[Any]:
        """Every state said since the last asked, where its boards are made its own word of the wire's."""
        _ = told
        out: list = []
        self._cli.latest(into=out)
        return [dict(state, origin=Origin(*state['origin'])) for state in out if 'origin' in state]

    def first(self, wait_s=flying.FIRST_S, told=None):
        import time
        _ = told
        until = time.perf_counter() + wait_s
        while time.perf_counter() < until and self._cli.alive():
            out = self.said()
            if out:
                return out
            time.sleep(flying.LOOK_S)
        raise RuntimeError('remote FuSta flight did not answer within %.0f s' % wait_s)

    def shown(self, t):
        self._cli.shown(t)

    def send(self, **command):
        self._cli.send(**command)

    def alive(self):
        return self._cli.alive()

    def close(self, wait=1.0, told=None):
        _ = told
        self._cli.close(wait=wait)
        self.unlinked = (1.0, 'remote FuSta link closed')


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
            apart = _craft_flight(craft, flown_mod, labels, args)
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
    return float(getattr(craft, 'GOV_RAD_S', TOP_RAD_S))


def _reset_view_fx():
    """Clear trail, gimbal blur, FOC scope wave, and Futaba TX stick trails across cuts."""
    chrome.TRAIL.clear()
    onboard.reset_blur()
    foc_panel.reset_wave()
    rc_tx.reset_tx()


def _hottest(rotors):
    """(the hottest of the rotors' parts, their boards' hottest, the most any spends of its rating): C, C and a share."""
    parts = [v for r in rotors for v in ((r.get('budget') or {}).get('winding_c'), r.get('board_c'),
                                         (r.get('cooling') or {}).get('sink_c')) if v is not None]
    boards = [r['board_c'] for r in rotors if r.get('board_c') is not None]
    worst = [(r.get('budget') or {}).get('worst') or 0.0 for r in rotors]
    return (max(map(float, parts), default=AMBIENT_C), max(map(float, boards), default=AMBIENT_C),
            max(map(float, worst), default=0.0))


def _flir_told(held):
    """The carried camera's infrared turned on or off told on the teletype, the picture's sync lost and found."""
    if held.get('prev_flir') is not None and held['prev_flir'] != held['flir']:
        chrome.crt_fx.trigger_sync(burn=False)
        chrome.phosphor.log_event('OPT/IR: FLIR IRONBOW %s' % ('ENGAGED' if held['flir'] else 'STANDBY'))
    held['prev_flir'] = held['flir']


def _craft_inset_spec(now, held, labels, width, *, craft_name='quad', w_top=TOP_RAD_S):
    """Build compact `_craft_inset` worker tuple and trigger H-sync on FLIR toggles."""
    rotors, flight = now['rotors'], now['flight']
    volts = float((flight.get('cells') or {}).get('volts', PACK_V))
    peak_c, board_c, worst_soa = _hottest(rotors)
    _flir_told(held)
    tx_on = bool(held.get('tx', True))
    sticks = rc_tx.sticks_of(craft_name, now['frame'], rotors, w_top) if tx_on else None
    return {'_craft_inset': (
        now['aim'], bool(held['carried']), bool(held['foc']), bool(held['radar']),
        bool(held['horizon']), [(r['angle'], r['w'], r['amps']) for r in rotors],
        labels, pull.I_MAX, pull.I_WEP, recorder.corner(held.get('recording'), width),
        (now['epoch'], now['lined']), bool(held['vu']), bool(held['hex_bus']),
        bool(held['flir']), volts, peak_c, board_c, worst_soa, tx_on, sticks, *cockpit.drawn(flight, rotors))}


def unlinked(step, count, emu, renodes=0):
    """Format teardown status from `Flying.unlinked` (last share, text) for EMU Renode or SIM."""
    if step is None:
        return "the flight's process ended before closing the boards"
    if step[0] < 1.0:
        return 'stopped at: %s' % step[1].lower()
    tail = ', %d Renode stopped' % (renodes or count) if emu else ''
    return '%s off, gates off, %s closed%s' % (
        _named(count, 'drive'), _named(count, 'Renode board' if emu else 'stand-in'), tail)


class CraftPage:

    """A craft's flight as its page draws it: the states it has said played back, the camera on it, its trace, what its
    keys hold. `draws` the craft's own (compose, thrusts, look), `linked` (the flight apart, the drawing, the states
    first said, its origin), `home` (the reach framed, m, and the side stood on, deg) before its course."""

    def __init__(self, console, craft, flown_mod, draws, linked, home, *, loud=False, pad=craft_keys.PAD):
        self.console, self.flown, self.pad = console, flown_mod, pad
        self.compose, self.thrusts, self.look = draws
        self.apart, self.drawing, said, self.origin = linked
        self.near_m, self.base_yaw = home
        self.name = craft.__name__.rpartition('.')[2]
        self.labels, self.w_top = getattr(flown_mod, 'ROTORS', ROTORS), _craft_w_top(self.name, craft)
        self.sound = heard.begun(told, self.name, loud)
        self.playback, self.trace = Playback.steady(blended.blend), collections.deque()
        self.asked, self.first = collections.deque(maxlen=ASKED_STATES), said[-1]
        self.camera: dict[str, Any] = {'reach': self.near_m, 'yaw': self.base_yaw, 'pitch': SIDE_PITCH, 't': None, 'zoom': 1.0}
        self.held: dict[str, Any] = {'epoch': None, 'shown': None, 'arrows': True, 'line': True, 'carried': True,
                     'foc': True, 'radar': True, 'vu': True, 'hex_bus': True, 'flir': False,
                     'horizon': True, 'tx': True, 'sound': True, 'see': 0, 'zoomed': self.zoomed,
                     'record': lambda: recorded(self.held, self.name, self.labels), 'send': self.apart.send}
        self.dock = self.held['dock'] = flight_chat.dock(self.name, repertoire.of(flown_mod))
        self.held['chat_rows'] = [self.dock.greeting]
        self.took(said)

    def zoomed(self, k):
        """The reach framed `k` times nearer, within ZOOM."""
        self.camera['zoom'] = max(ZOOM[0], min(ZOOM[1], self.camera['zoom'] * k))

    def took(self, states):
        """The states the flight said since the last frame: the trace's rows and a recording's."""
        held, trace = self.held, self.trace
        for state in states:
            if state['epoch'] != held['epoch']:
                held['epoch'] = state['epoch']
                trace.clear()
            frame, cells = state['frame'], state['flight']['cells']
            flight_chat.heard(held, state.get('told', ()), state['flight']['stage'])
            trace.append((state['t'], frame['h'], cells['volts'], cells['watts'],
                          max((r['board_c'] for r in state['rotors'] if r['board_c'] is not None),
                              default=None)))
            if held.get('recording') is not None:
                recorder.added(held['recording'], [flown_row(state['t'], frame, cells, state['rotors'],
                                                             held.pop('keyed', ''))])
        while trace and trace[-1][0] - trace[0][0] > traces.TRACE_S:
            trace.popleft()
        self.playback.push(states)
        self.sound.took(states)

    def _next(self):
        """(the state to draw now, the s since the last drawn): the camera home on a new epoch, cut with no time passed
        between the figures and the course."""
        self.took(self.apart.said())
        held, camera, now = self.held, self.camera, self.playback.at(drawn_next()) or self.first
        self.apart.shown(now['t'])
        if now['epoch'] != held['shown']:
            held['shown'] = now['epoch']
            camera.update(reach=self.near_m, yaw=self.base_yaw, pitch=SIDE_PITCH, t=None)
            _reset_view_fx()
        dt = 0.0 if camera['t'] is None else now['t'] - camera['t']
        camera['t'], chased = now['t'], now['lined']
        if held.get('prev_chased') is not None and held['prev_chased'] != chased:
            blended.snap_cut(camera, now, chased, self.near_m, self.base_yaw, PITCH, SIDE_PITCH)
            dt = 0.0
        held['prev_chased'] = chased
        return now, dt

    def _asked(self, now, dt, width, height):
        """The state `now`'s drawing asked of its process, and from where it is seen kept: the newest one done, None before the
        first."""
        held, camera = self.held, self.camera
        frame, rotors, flight, chased = now['frame'], now['rotors'], now['flight'], now['lined']
        reach, centre = self.look(camera, {'heading': now['heading']}, flight['row'], frame, chased, dt)
        self.asked.append((now, camera['yaw'], heard.view_of(reach, centre, camera['yaw'], camera['pitch'], craft_view.SIGHT)))
        return self.drawing.drawn(
            frame, [(*blended.bladed(r), (r['budget'] or {}).get('winding_c'), r['board_c'],
                     (r.get('cooling') or {}).get('sink_c'))
                    for r in rotors], width, height, yaw=camera['yaw'], pitch=camera['pitch'],
            reach=reach, centre=centre, colour=self.console.is_terminal, lit=True,
            gate=(flight['lap'] or {}).get('gate', 1) if chased else None, lens=camera.get('lens', 1.0),
            field=getattr(self.flown, 'FIELD', grounds if chased else airfield),
            thrusts=self.thrusts(frame, rotors) if held['arrows'] else None,
            line_=flown.ways(self.flown.CARD) if chased and held['line'] else False, see=quadcopter.LAYERS[held['see']],
            inset=_craft_inset_spec(now, held, self.labels, width, craft_name=self.name, w_top=self.w_top),
            wind=(flight.get('air') or {}).get('wind'), clock=now['t'])

    def _cut(self, shown):
        """The screen's trails cleared and its sync lost where the state `shown` is past a cut from the last."""
        cut = (shown['epoch'], shown['lined'])
        if self.held.get('shown_cut') == cut:
            return
        if self.held.get('shown_cut') is not None:
            chrome.crt_fx.trigger_sync(burn=True, hsync=False)
        self.held['shown_cut'] = cut
        _reset_view_fx()

    def _traced(self, until):
        """The trace's rows up to the time `until`."""
        end = len(self.trace)
        while end > 0 and self.trace[end - 1][0] > until:
            end -= 1
        return list(itertools.islice(self.trace, end))

    def draw(self):
        """A frame: the next state's drawing asked, the newest done shown with the HUD of its own state."""
        shown: dict[str, Any]
        now, dt = self._next()
        self.dock.drain(self.held)
        below = self.dock.drawer(self.held, drawn_at())
        width, height = size_of(self.console, below)
        lines = self._asked(now, dt, width, height)
        art = _blank_art(width, height) if lines is None else Marquee.of(lines, centred=True)
        shown, yaw, view = self.asked[max(0, len(self.asked) - 1 - (0 if lines is None else self.drawing.behind))]
        self.sound.switched(self.held['sound'])
        self.sound.shows(shown, view, drawn_at())
        self._cut(shown)
        chrome.phosphor.track_flight(
            self.held, shown['flight'], rotors=shown['rotors'],
            over=any(r['amps'] > pull.I_MAX for r in shown['rotors']))
        return self.compose(self.console, self.origin, shown['rotors'], shown['frame'], shown['flight'],
                            self._traced(shown['t']), shown['t'], art=art, yaw=yaw, pad=self.dock.helped(self.held, bindings.shown(self.pad, self.held)),
                            under=self.dock.box(self.held, width) if below else None, under_rows=below)

    def close(self, emu, renode_n, note=None):
        """The flight and its drawing ended, the Renodes' stop told, a recording R left running written first; what each
        came to told, `note` in place of the boards'."""
        self.sound.close()
        self.dock.release(self.held)
        try:
            written = recorder.ended(self.held)
        except OSError as exc:
            written = 'not written: %s' % exc
        try:
            if emu and renode_n > 0:
                with boot('STOPPING %d RENODE' % renode_n) as step:
                    self.apart.close(wait=_EMU_STOP_WAIT_S, told=step)
                renodes.invalidate()
            else:
                self.apart.close(wait=STOP_WAIT_S)
        finally:
            self.drawing.close()
        sys.stdout.write('\n')
        closing([('rotors', note or unlinked(self.apart.unlinked, len(self.labels), emu, renode_n))]
                + ([('recording', written)] if written else []), self.console.is_terminal, 0)


def run_craft_view(argv, doc, craft, gfx, flown_mod, compose_fn, thrusts_fn, *, look_fn,
                   base_yaw=YAW, near_m=NEAR_M, banner=None, close_note=None, pad=craft_keys.PAD):
    """Interactive terminal view for any coaxial aircraft (`quad`, `helicopter`, `ornithopter`, `aerobat`)."""
    labels = getattr(flown_mod, 'ROTORS', ROTORS)
    p = argparse.ArgumentParser(description=(doc or '').splitlines()[0])
    p.add_argument('--port', help='%s fly' % _named(len(labels), 'stand-in board'))
    p.add_argument('--simulated', action='store_true')
    p.add_argument('--hz', type=float, default=FPS_CAP)
    p.add_argument('--fusta', default=None, help='Soft RT FuSta Ethernet host[:port]')
    p.add_argument('--frames', type=int, default=0)
    p.add_argument('--prompt', default='', help='what the craft is told as the page opens, in your own words')
    args = p.parse_args(argv)
    if not args.frames:
        _compiled_craft(craft.__name__.rpartition('.')[2])
    _made(gfx)
    board_view = stage()
    apart, drawing, said, origin, emu = _boot_craft(craft, gfx, flown_mod, labels, args, banner)
    renode_n = int((said[0].get('renodes') if said else None) or (len(labels) if emu else 0))
    page = CraftPage(board_view, craft, flown_mod, (compose_fn, thrusts_fn, look_fn), (apart, drawing, said, origin),
                     (near_m, base_yaw), loud=board_view.is_terminal and not args.frames, pad=pad)
    if args.prompt:
        page.dock.submit(page.held, args.prompt)
    leaving = None
    try:
        with recorder.kept(lambda: recorder.ended(page.held)):
            leaving = run_view(board_view, board_view.is_terminal, 1.0 / max(args.hz, 0.5), args.frames, page.draw,
                               on_input=lambda _keys, moved: wheeled(page.zoomed, moved), pad=pad,
                               state=page.held, mouse=True, select=frozenset(), scroll_keys=False)
    finally:     # a flight's fault (`flying.Flight.said`) on to the loader's edge, as at its linking
        page.close(emu, renode_n, close_note)
    return answer(leaving)
