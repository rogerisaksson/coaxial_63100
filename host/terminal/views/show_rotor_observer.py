#!/usr/bin/env python3
"""The rotor observer: the drive watched live, on the model or the converters.

    python terminal/views/show_rotor_observer.py --simulated
    python terminal/views/show_rotor_observer.py --port COM4 --source model --iq 0.5
    python terminal/views/show_rotor_observer.py --port COM4 --source model --switch

The drive (0x6E device 10) runs on the board at the PWM rate. This page sets
its setpoints and draws the estimated rotor on the dial, the model's rotor
beside it when the model is the source, the dq currents, the innovation and
the interrupt's cost.

    S       start / stop                 M   mode: sensorless, hold, volt
    V       source: model / adc          I   injection on / off
    + -     iq_ref                       [ ] step size
    O / L   I/f speed target up / down   R   reset the model's rotor
    E       demo cycle: hold, rock to 200 rpm, send at the clamp, brake
    W       load loop: d current up and down; the watts and thermometers follow
    B       heavy start: 1 s at the clamp, then 3 s at half the no-load speed
            against a load
    T       tare the rotor mark
    A       arm / disarm the stage - only with --switch
    Q / ESC close / menu

An ellipse is the terminal's font: `--cell-aspect` (round at 2.0, measured
25.16 cell-widths each way; 2.4 rounds it at this size).

The speed loop (iq, the shaft) and the load loop (id) are independent. A demo
board starts the speed loop on its own - the stand-in on its model, the emulated
MCU on its plant through the converters, on commissioning's gains; a bench board
starts neither unasked.

Every drive parameter is a switch, checked before it is written (`sane`):
trip <= the FETs' rating, clamp <= trip, injection <= a fifth of the link's
linear range, the stage armed only with --switch.
"""
from collections import deque
import math
import sys
import time
from contextlib import suppress
from typing import Any

from coaxial.comm.hostclock import Told, clock_of
from coaxial.comm.session import standing
from coaxial.draw import cross_section
from coaxial.draw.gauges import temp_share
from coaxial.errors import RigError
from coaxial.graphics import foc_panel
from coaxial.model import thermal as _thermal
from terminal.loader import answer
from terminal.ui import beat, bindings, screen as _screen, sto
from terminal.ui.screen import FEED_HZ, Feed, run_view
from terminal.ui.chips import mode_of as port_mode
from terminal.ui.stage import boot, frame_of, hud
from terminal.views.playback import LAG_S, Playback
from terminal.views.rotor import motions, setup as _setup
from terminal.views.rotor.keys import PAD
from terminal.views.rotor.layout import (BOARD_NODES, BOX, CAPTION_ROWS,
                                         HEADROOM_GAP, LEFT_COLUMNS, NTC_GAP, RIGHT_COLUMNS,
                                         SOA_NODES, fit)
from terminal.views.rotor.legend import foot_furniture, gutter_caption, legend_drops
from terminal.views.rotor.motions import turn_the_handle
from terminal.views.rotor.rows import (chain_rows, drive_rows, loop_rows,
                                       observer_rows, phase_amps, pointer_rate,
                                       status_rows, travel)
from terminal.views.rotor.thermal import (headrooms, held, ntc_bar,
                                          soa_bars, thermal_rows, watts_bar, winding)

_screen.CHATTER = False     # the boot bar replaced the scroll

BOARD_STEP, DEMO_B, DEMO_IQ = _setup.BOARD_STEP, _setup.DEMO_B, _setup.DEMO_IQ
DEMO_I_MAX, DEMO_I_TRIP = _setup.DEMO_I_MAX, _setup.DEMO_I_TRIP
DEMO_J, DEMO_STEP, DYNO, SHUTTER_S = _setup.DEMO_J, _setup.DEMO_STEP, _setup.DYNO, _setup.SHUTTER_S
aspect_of, demo_defaults, demo_stage = _setup.aspect_of, _setup.demo_defaults, _setup.demo_stage
eps_gain, parameters, preflight = _setup.eps_gain, _setup.parameters, _setup.preflight
rearm_after_trip, sane = _setup.rearm_after_trip, _setup.sane
_console_for, _link, _restore_view, _sized = (
    _setup.console_for, _setup.link, _setup.restore_view, _setup.sized)


def parse_args(argv):
    return _setup.parse_args(argv, (__doc__ or '').splitlines()[0])


#: How often the feed reads the gate drivers and the observers' chain, and the identification,
#: s: panels, where the drive's state is the loop's input and read every pass.
PANELS_S, IDENT_S = 0.5, 1.0
#: Playback lag on slow emulated links (s), time-scale threshold, and max buffered snapshots.
EMU_LAG_S, EMU_SCALE, SAMPLE_CAP = 0.12, 1.5, 64


def _lerp(a, b, key, k):
    """Linearly interpolate scalar field `key` between `a` and `b`."""
    va, vb = a.get(key), b.get(key)
    return va + (vb - va) * k if va is not None and vb is not None else vb


def blend_rotor(a, b, k):
    """Drive state `k` of the way from snapshot `a` to `b`, keeping `theta_hat` phase-locked to `travel`."""
    if a.get('mode') != b.get('mode') or 'travel' not in a or 'travel' not in b:
        return {}
    tr = a['travel'] + (b['travel'] - a['travel']) * k
    pairs, origin_deg = b.get('_pole_pairs', 1.0), b.get('_travel_from', 0.0)
    return {
        'omega_hat': _lerp(a, b, 'omega_hat', k), 'id': _lerp(a, b, 'id', k),
        'iq': _lerp(a, b, 'iq', k), 'vd': _lerp(a, b, 'vd', k),
        'vq': _lerp(a, b, 'vq', k), 'vdc': _lerp(a, b, 'vdc', k),
        'eps': _lerp(a, b, 'eps', k), 'ih': _lerp(a, b, 'ih', k),
        'e_bemf': _lerp(a, b, 'e_bemf', k), 'travel': tr,
        'theta_hat': math.radians((tr + origin_deg) * pairs) % math.tau,
    }


def _shown_state(view):
    """Interpolated drive state at `beat.drawn_at()` while live playback runs, else raw `view['state']`."""
    pb, samples = view.get('playback'), view.get('samples')
    if pb is None or samples is None or isinstance(view.get('clock'), Told):
        return view['state']
    batch = []
    while samples:
        batch.append(samples.popleft())
    if batch:
        pb.push(batch)
    return pb.at(beat.drawn_at()) or view['state']


def compose(rig, origin, console, view):
    s = _shown_state(view)
    drawn = view if s is view['state'] else {**view, 'state': s, 'travel': s.get('travel', view['travel'])}
    pole_pairs = max(1, int(drawn['params'].get('motor_pole_pairs') or 1))
    amps, full = phase_amps(drawn)
    heads = gutter_caption(drawn)
    caption, foot = list(heads[:CAPTION_ROWS]), list(heads[CAPTION_ROWS:])
    turned = math.degrees(s['theta_hat']) / pole_pairs
    blur = s['omega_hat'] * SHUTTER_S / math.pi          # a pitch is pi electrical
    mark = s.get('travel', drawn['travel']) - drawn['tare']
    gutters = cross_section.gutters(BOX.width, BOX.rows, LEFT_COLUMNS, RIGHT_COLUMNS)
    art = cross_section.render(
        turned, drawn['slots'], 2 * pole_pairs, BOX.width, BOX.rows,
        truth_deg=None, amps=amps, full=full, aspect=drawn['aspect'],
        pointer_deg=mark, sweep=pointer_rate(drawn) * SHUTTER_S, blur=blur,
        left=soa_bars(drawn, SOA_NODES) + [None] * NTC_GAP + ntc_bar(drawn),
        right=soa_bars(drawn, BOARD_NODES) + [None] * HEADROOM_GAP + headrooms(drawn),
        leaders=legend_drops(drawn, *gutters) + foot_furniture()[0],
        rules=foot_furniture()[1], top=None,
        bottom=held(view, [(temp_share(winding(drawn)), cross_section.SOA_WARN), watts_bar(drawn)]),
        colour=True)
    art = '\n'.join(caption + [art] + foot)
    clk = drawn['clock'].now() if 'clock' in drawn else 0.0
    foc = foc_panel.rotor_rows(s['id'], s['iq'], s['theta_hat'], s['omega_hat'], amps, full, clock=clk)
    panels = (('STATUS', status_rows(drawn)), ('DRIVE', drive_rows(drawn)),
              ('TEK-FOC  Id/Iq XY', foc), ('OBSERVER', observer_rows(drawn)),
              ('CHAIN', chain_rows(drawn)), ('LOOP', loop_rows(drawn)),
              ('THERMAL', thermal_rows(drawn)))
    if drawn is not view:
        view['winding'], view['winding_at'] = drawn['winding'], drawn['winding_at']
    boxes = [hud(*panel) for panel in panels]
    return frame_of(console, origin, 'ROTOR OBSERVER', art, boxes, bindings.shown(PAD, drawn, drawn.get('said') or ''))


def _viewed(args, rig, params, step, aspect) -> dict[str, Any]:
    """The page's state as it opens: what the command line asks, what the board says now, the demo's clocks."""
    origin, board, clock = rig.origin, rig.board, clock_of(rig)
    gate = board.gate_drivers.state()
    sto.note(gate)
    scale = getattr(getattr(board, 'transport', None), 'time_scale', 1.0)
    is_emu = origin.kind == 'emulator' and port_mode(origin.port) == 'EMU'
    lag = EMU_LAG_S if (is_emu or scale > EMU_SCALE) else LAG_S
    return {'source': args.source, 'mode': args.mode, 'iq': args.iq,
            'id': args.id, 'omega': args.omega, 'accel': args.accel,
            'vd': args.vd, 'v_inj': args.v_inj, 'inject': True,
            'inj_periods': int(params.get('drv_inj_periods') or 1),
            'step': step, 'slots': args.slots, 'switch': args.switch,
            'aspect': aspect[0], 'aspect_how': aspect[1],
            'spin': _screen.demo(origin), 'spin_at': clock.now(),
            'simulated': not origin.real, 'demo': _screen.demo(origin), 'clock': clock,
            'tare': 0.0, 'sweep_at': clock.now(),
            'j': args.j or DEMO_J, 'b': args.b or DEMO_B,
            'travel': 0.0,
            'world_drag': getattr(getattr(board.transport, 'serial', None), 'drag', None),
            'winding': _thermal.AMBIENT, 'winding_at': None,
            'burst_until': 0.0, 'driving': motions.UNDRIVEN, 'stage': None,
            'burst_at': clock.now(),
            'load': False, 'load_at': 0.0, 'load_rising': True,
            'load_amps': 0.0, 'load_written': 0.0,
            'interlock': args.interlock,
            'i_max': params['drv_i_max'], 'theta0': args.theta0 or 0.0,
            'params': params, 'said': '', 'state': board.drive.state(),
            'chain': board.drive.observers.read(),
            'gate': gate, 'model': None,
            'thermal': None, 'budget': None, 'ident': None, 'rig': rig,
            'samples': deque(maxlen=SAMPLE_CAP),
            'playback': Playback(blend=blend_rotor, lag_s=lag)}


class _Fed:

    """The board's side of the page's frames, on the feed's thread, no frame waiting for it: each round
    reads the drive, steps the handle, and interleaves at most one due slow panel read so the rotor
    feed never stalls behind stacked auxiliary round trips."""

    def __init__(self, rig, view, thermal_every):
        self.rig, self.view, self.thermal_every = rig, view, thermal_every
        self.feed: Feed | None = None
        self.gate_at = self.chain_at = self.thermal_at = self.budget_at = self.ident_at = 0.0
        self._aux_cursor = 0

    def _stopping(self):
        return self.feed is not None and self.feed.stopping

    def sample(self, all_due=False):
        """A round: the drive, the demo's hand on it, and one due slow read (or all when `all_due`)."""
        with suppress(RigError):
            now = time.time()
            for part in (self._driven, self._turned):
                if self._stopping():
                    return
                part(now)
            if not self._stopping():
                self._aux(now, all_due=all_due)

    def _driven(self, _now):
        board, view = self.rig.board, self.view
        t0 = time.perf_counter()
        state = board.drive.state()
        t1 = time.perf_counter()
        model = board.drive.model.read() if view['source'] == 'model' else None
        if self._stopping():
            return
        travel(view, state)
        view.update(state=state, model=model)
        samples = view.get('samples')
        if samples is not None and not isinstance(view.get('clock'), Told):
            pairs = max(1.0, view['params'].get('motor_pole_pairs') or 1.0)
            samples.append(dict(state, t=0.5 * (t0 + t1),
                                _pole_pairs=pairs,
                                _travel_from=view.get('travel_from', 0.0)))

    def _turned(self, _now):
        turn_the_handle(self.rig, self.view)

    def _read_gate(self, now):
        got = self.rig.board.gate_drivers.state()
        sto.note(got)
        self.view['gate'] = got
        self.gate_at = now

    def _read_chain(self, now):
        self.view['chain'] = self.rig.board.drive.observers.read()
        self.chain_at = now

    def _read_thermal(self, now):
        self.view['thermal'] = self.rig.board.thermal.state()
        self.thermal_at = now

    def _read_budget(self, now):
        self.view['budget'] = self.rig.board.thermal.budget()
        self.budget_at = now
        if not self._stopping():
            rearm_after_trip(self.rig, self.rig.origin, self.view)

    def _read_ident(self, now):
        self.view['ident'] = self.rig.board.thermal.identification()
        self.ident_at = now

    def _aux(self, now, all_due=False):
        slots = (
            (now - self.gate_at > PANELS_S, self._read_gate),
            (now - self.chain_at > PANELS_S, self._read_chain),
            (now - self.thermal_at > self.thermal_every, self._read_thermal),
            (now - self.budget_at > self.thermal_every, self._read_budget),
            (now - self.ident_at > max(IDENT_S, self.thermal_every), self._read_ident),
        )
        n = len(slots)
        start = 0 if all_due else self._aux_cursor
        for offset in range(n):
            idx = (start + offset) % n
            due, read = slots[idx]
            if not due:
                continue
            if self._stopping():
                return
            read(now)
            self._aux_cursor = (idx + 1) % n
            if not all_due:
                return


def _boot(args, board_view):
    """Link the rig, commission the drive, and prime the initial state inside one boot capsule."""
    with boot('LINKING ROTOR OBSERVER', console=board_view) as step:
        linked = _link(args, step=step)
        if linked is None:
            return None
        rig, params, was_on, view_step = linked
        origin = rig.origin
        try:
            step(_setup.READY_SHARE, 'READING DRIVE STATE')
            aspect = aspect_of(args)
            fit(aspect[0])
            view = _viewed(args, rig, params, view_step, aspect)
            if args.start or (view['demo'] and origin.real):
                PAD['keys']['s'](view, 's', 0.0)
            quick = standing(origin) == 'simulated' or port_mode(args.port) == 'SIM'
            fed = _Fed(rig, view, 0.25 if quick else 2.0)
            fed.sample(all_due=True)
            return rig, was_on, view, fed
        except BaseException:
            step()
            _restore_view(rig, rig.board, {}, was_on, board_view.is_terminal)
            raise


def main(argv=None):
    args = parse_args(argv)
    was_start_at = motions.START_AT
    if args.segment:
        motions.START_AT = args.segment
    try:
        sane(args)
    except BaseException:
        motions.START_AT = was_start_at
        raise

    board_view = _console_for(args)
    console = board_view.is_terminal
    started = _boot(args, board_view)
    if started is None:
        motions.START_AT = was_start_at
        return 1
    rig, was_on, view, fed = started
    origin, board = rig.origin, rig.board
    leaving, feed = None, None
    try:
        feed = fed.feed = Feed(fed.sample, period=1.0 / FEED_HZ)
        feed.start()

        def draw():
            kick = getattr(feed, 'kick', None)
            if kick is not None:
                kick()
            fit(view['aspect'], _sized(args, board_view))
            return compose(rig, origin, board_view, view)

        leaving = run_view(board_view, console, 1.0 / max(args.hz, 0.5),
                           args.frames, draw, mouse=True, pad=PAD, state=view)
    finally:
        motions.START_AT = was_start_at
        if feed is not None:
            feed.stop()
        _restore_view(rig, board, view, was_on, console)
    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
