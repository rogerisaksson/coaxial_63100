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
import math
import sys
import time
from contextlib import suppress

from coaxial.comm.hostclock import clock_of
from coaxial.comm.session import standing
from coaxial.draw import cross_section
from coaxial.draw.gauges import temp_share
from coaxial.errors import RigError
from coaxial.model import thermal as _thermal
from terminal.loader import answer
from terminal.ui import bindings, screen as _screen
from terminal.ui.screen import FEED_HZ, Feed, run_view
from terminal.ui.stage import frame_of, hud, mode_of as port_mode
from terminal.views.rotor import motions, setup as _setup
from terminal.views.rotor.keys import PAD
from terminal.views.rotor.layout import (BOARD_NODES, BOX, CAPTION_ROWS,
                                         HEADROOM_GAP, LEFT_COLUMNS, NTC_GAP, RIGHT_COLUMNS,
                                         SOA_NODES, fit)
from terminal.views.rotor.legend import foot_furniture, gutter_caption, legend_drops
from terminal.views.rotor.motions import turn_the_handle
from terminal.views.rotor.rows import (chain_rows, drive_rows, loop_rows,
                                       observer_rows, phase_amps, phase_rows, pointer_rate,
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
    _setup._console_for, _setup._link, _setup._restore_view, _setup._sized)


def parse_args(argv):
    return _setup.parse_args(argv, (__doc__ or '').splitlines()[0])


#: How often the feed reads the gate drivers and the observers' chain, and the identification,
#: s: panels, where the drive's state is the loop's input and read every pass.
PANELS_S, IDENT_S = 0.5, 1.0

def compose(rig, origin, console, view):

    s = view['state']
    # The dial is the motor (poles from the record), not a protractor.
    pole_pairs = max(1, int(view['params'].get('motor_pole_pairs') or 1))
    # The true rotor is a notch on the can: its gap to the magnet band is the
    # observer's error, in mechanical units.
    amps, full = phase_amps(view)
    # The thermometers are named on a row of their own above them.
    heads = gutter_caption(view)
    # The names in ash, the readings in their own inks already.
    caption = list(heads[:CAPTION_ROWS])
    foot = list(heads[CAPTION_ROWS:])          # FOOT_ROWS of them
    turned = math.degrees(s['theta_hat']) / pole_pairs
    # A can turning past half a magnet pitch a frame strobes at FPS_CAP - stands, or runs
    # backwards, as a wheel on film (43 rpm at 14 poles) - so the magnets blur with the turn
    # through a shutter, as far as they go in it: sharp at rest, streaks, a band. No threshold
    # to flip at - one flipped 7 times in a ramp - and no thin ring for magnets gone.
    # The mark is on the rotor: the magnets' travel since the tare, streaked
    # through the same shutter - on a pace of its own it drifted off them, and at the angle
    # over the pole pairs it skipped a pitch each electrical turn, 51.4 degrees.
    blur = s['omega_hat'] * SHUTTER_S / math.pi          # a pitch is pi electrical
    mark = s.get('travel', view['travel']) - view['tare']
    art = cross_section.render(turned, view['slots'], 2 * pole_pairs,
                         BOX.width, BOX.rows,
                         # The sensor's own stroke is not drawn.
                         truth_deg=None,
                         amps=amps, full=full, aspect=view['aspect'],
                         pointer_deg=mark, sweep=pointer_rate(view) * SHUTTER_S, blur=blur,
                         left=(soa_bars(view, SOA_NODES)
                               + [None] * NTC_GAP + ntc_bar(view)),
                         right=(soa_bars(view, BOARD_NODES)
                                + [None] * HEADROOM_GAP + headrooms(view)),
                         leaders=legend_drops(view, *cross_section.gutters(
                             BOX.width, BOX.rows,
                             LEFT_COLUMNS, RIGHT_COLUMNS))
                         + foot_furniture()[0],
                         rules=foot_furniture()[1],
                         top=None,
                         bottom=held(view, [(temp_share(winding(view)),
                                             cross_section.SOA_WARN),
                                            watts_bar(view)]),
                         colour=True)
    art = '\n'.join(caption + [art] + foot)
    panels = [('STATUS', status_rows(view)),
              ('DRIVE', drive_rows(view)),
              ('PHASES', phase_rows(view)),
              ('OBSERVER', observer_rows(view)),
              ('CHAIN', chain_rows(view)),
              ('LOOP', loop_rows(view)),
              ('THERMAL', thermal_rows(view))]
    # Paged by `frame_of`, which is every view's; this only says what the boxes
    # are.
    boxes = [hud(*panel) for panel in panels]
    return frame_of(console, origin, 'ROTOR OBSERVER', art, boxes, bindings.shown(PAD, view, view.get('said')))


def main(argv=None):
    args = parse_args(argv)
    if args.segment:
        motions.START_AT = args.segment
    sane(args)

    linked = _link(args)
    if linked is None:
        return 1
    rig, params, was_on, view_step = linked
    origin, board = rig.origin, rig.board

    # Measured once, at start-up: the cell's shape is the terminal's and cannot
    # change under a running view.
    aspect, aspect_how = aspect_of(args)
    fit(aspect)
    clock = clock_of(rig)
    view = {'source': args.source, 'mode': args.mode, 'iq': args.iq,
            'id': args.id, 'omega': args.omega, 'accel': args.accel,
            'vd': args.vd, 'v_inj': args.v_inj, 'inject': True,
            'inj_periods': int(params.get('drv_inj_periods') or 1),
            'step': view_step, 'slots': args.slots, 'switch': args.switch,
            'aspect': aspect, 'aspect_how': aspect_how,
            'spin': _screen.demo(origin), 'spin_at': clock.now(),
            'simulated': not origin.real, 'demo': _screen.demo(origin), 'clock': clock,
            'tare': 0.0, 'sweep_at': clock.now(),
            # The rotor the demo's speed loop is designed on: the model's where the page
            # set one, else the demo's flywheel, which an emulated board's world carries.
            'j': args.j or DEMO_J, 'b': args.b or DEMO_B,
            'travel': 0.0,
            # An emulated board's world takes the demo's loads (motions.world_load).
            'world_drag': getattr(getattr(board.transport, 'serial', None), 'drag', None),
            'winding': _thermal.AMBIENT, 'winding_at': None,
            'burst_until': 0.0, 'bursting': False, 'stage': None,
            'burst_at': clock.now(),
            'load': False, 'load_at': 0.0, 'load_rising': True,
            'load_amps': 0.0, 'load_written': 0.0,
            'interlock': args.interlock,
            'i_max': params['drv_i_max'], 'theta0': args.theta0 or 0.0,
            'params': params, 'said': '', 'state': board.drive.state(),
            'chain': board.drive.observers.read(),
            'gate': board.gate_drivers.state(), 'model': None,
            'thermal': None, 'budget': None, 'ident': None, 'rig': rig}
    # The emulated MCU's drive starts off, the stand-in's running: a demo starts it - its S.
    if args.start or (view['demo'] and origin.real):
        PAD['keys']['s'](view, 's', 0.0)

    board_view = _console_for(args)
    console = board_view.is_terminal
    # `console` is the flag the keys and the closing want; `compose` gets the
    # console itself.
    leaving = None
    thermal_at, panels_at, ident_at = [0.0], [0.0], [0.0]
    # Thermal observer read period, s: the stand-in and native answer out of memory - read every
    # 2 s native's looked slow beside the rotor, 0.47 a second - a link does
    # not. The three reads cost 18 ms of a 50 ms tick on the emulator, where the four every tick
    # already cost 23 ms - asked four times a second they blew the frame and the page froze and
    # raced.
    quick = standing(origin) == 'simulated' or port_mode(args.port) == 'NAT'
    thermal_every = 0.25 if quick else 2.0

    feed = None

    def sample():
        """The board's side of a frame, on the feed's thread, the frame not waiting for it: the
        drive's state every pass, the loop's input, and the model's beside it - a frame drawn
        between the two paired the new estimate with the last model's error; the gate drivers
        and the observers' chain, panels, twice a second; the thermal observer at its period,
        its identification once a second. A read costs 9-18 ms of native's line: all of them a
        pass, the loop stepped 8.8 times a second of its 20."""
        with suppress(RigError):
            if feed is not None and feed.stopping:
                return
            now = time.time()
            state = board.drive.state()
            model = board.drive.model.read() if view['source'] == 'model' else None
            if feed is not None and feed.stopping:
                return
            if now - panels_at[0] > PANELS_S:
                # The chain: a second answer to the angle, no shaft sensor behind it.
                view.update(gate=board.gate_drivers.state(), chain=board.drive.observers.read())
                panels_at[0] = now
            travel(view, state)
            view.update(state=state, model=model)
            if feed is not None and feed.stopping:
                return
            turn_the_handle(rig, view)
            if feed is not None and feed.stopping:
                return
            if now - thermal_at[0] > thermal_every:
                view['thermal'] = board.thermal.state()
                view['budget'] = board.thermal.budget()
                if now - ident_at[0] > IDENT_S and not (feed is not None and feed.stopping):
                    view['ident'] = board.thermal.identification()
                    ident_at[0] = now
                thermal_at[0] = now
                if not (feed is not None and feed.stopping):
                    rearm_after_trip(rig, origin, view)

    sample()
    feed = Feed(sample, period=1.0 / FEED_HZ).start()

    def draw():
        # The console itself: `frame_of` pages on its scroll state and size.
        fit(view['aspect'], _sized(args, board_view))
        return compose(rig, origin, board_view, view)

    try:
        leaving = run_view(board_view, console, 1.0 / max(args.hz, 0.5),
                           args.frames, draw, mouse=True, pad=PAD, state=view)
    finally:
        feed.stop()
        _restore_view(rig, board, view, was_on, console)
    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
