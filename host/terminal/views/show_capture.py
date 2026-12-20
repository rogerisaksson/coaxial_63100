#!/usr/bin/env python3
"""Buffered capture: the AFE, the digital pins and both SPI parts at once.

    python terminal/views/show_capture.py
    python terminal/views/show_capture.py --port COM4 --hz 10

Two buffers on the board feed this, and neither is polled per value. The
acquisition task (`0x6E` device 6) samples every analog channel and the
digital word into a ring; the event ring (device 5) takes what the angle
and IMU loops produce. This drains both and draws the newest of each,
with the rates the board actually managed.

Every name here comes off the wire. The analog fields and the digital bits
are named by the task's own layout, and the SPI rows by the ring's source
tags - a channel added to `board/src/board_adc.c` appears with nothing
here told.

Nothing judges a reading. Raw codes and the board's own units: no value
is expected of a capture, as none is of a meter.
"""
import argparse
import sys
import time

from coaxial.comm.session import standing
from coaxial.devices import scaling
from coaxial.errors import RigError
from terminal.loader import answer
from terminal.ui.screen import (PORT, FEED_HZ, FPS_CAP, Feed, closing, mode_of, open_rig, panel_width, run_view,
                                say)
from terminal.ui import bindings
from terminal.ui.stage import hud, panels_of, stage

ROTATION_VECTOR = 0x05
#: How many quiet looks in a row halve what the board accumulates.
QUIET_LOOKS = 20


class Rate:
    """Records per second, over a sliding window of wall time."""

    def __init__(self, window=2.0):
        self.window = window
        self.marks = []

    def add(self, n):
        now = time.time()
        self.marks.append((now, n))
        self.marks = [m for m in self.marks if now - m[0] <= self.window]

    def per_second(self):
        if len(self.marks) < 2:
            return 0.0
        span = self.marks[-1][0] - self.marks[0][0]
        return sum(n for _, n in self.marks[1:]) / span if span > 0 else 0.0


def start(rig, args):
    """Arm both buffers, and say what the board accepted."""
    board = rig.board
    rig.stop()
    layout = rig.configure(clock=args.clock, digital=True,
                           sample_time=args.sample_time,
                           decimate=args.decimate,
                               accumulate=args.accumulate,
                               sample_rate=args.rate)
    rig.start()
    say('ok', 'task', '%d channels + %d pins, stride %d, %s clock'
        % (len(layout['fields']), len(layout['pins']), layout['stride'],
           args.clock))

    # The IMU only produces when a report is enabled, so a capture that did not
    # ask for one would show a source that looks broken rather than idle.
    try:
        board.imu.settled()      # a feature before 'running' is refused
        board.imu.configure({ROTATION_VECTOR: args.interval_us})
        say('ok', 'rotation vector', 'every %d us' % args.interval_us)
    except RigError as exc:
        say('warn', 'rotation vector', '%s - the ring will show angle only'
            % exc)

    board.capture.start('angle', 'imu')
    say('ok', 'ring', 'angle and imu')
    return layout


def analog_rows(layout, record, width, params=None):
    """One line per analog field, named and united by the board."""
    out = []
    samples = max(1, (record or {}).get('samples', 1))
    for field in layout['fields']:
        value = record.get(field['signal']) if record else None
        if value is None:
            out.append(('  %-9s %12s' % (field['signal'], '-'))[:width])
            continue
        code = value // samples
        # signal= is what picks the right divider: without it every millivolt
        # channel fell back to the DC link's 23.68 and +5V read 60.4 V on this
        # view.
        convert = scaling.converter(field['unit'], field['differential'],
                                    signal=field['signal'], params=params)
        out.append('  %-9s %+7d  %+9.2f %s'
                   % (field['signal'], code, convert(code),
                      scaling.symbol(field['unit'],
                                     field['signal']))[:width])
    return out


def digital_rows(layout, record, width):
    """One line per digital bit, named by the board's own pin table."""
    bits = (record or {}).get('digital') or {}
    out = []
    for pin in layout['pins']:
        level = bits.get(pin['signal'])
        out.append('  %-12s %-4s %-5s'
                   % (pin['signal'], pin['direction'],
                      '-' if level is None else ('high' if level else 'low'))[:width])
    return out


def spi_rows(latest, rates, width):
    """The newest record from each SPI source, however the board tagged it."""
    shape = {
        'angle': lambda v: 'value %6d  crc %2d  reg %3d' % (v[0], v[1], v[2]),
        'imu': lambda v: 'i %6d  j %6d  k %6d  real %6d' % v,
    }
    out = []
    for source in ('angle', 'imu'):
        record = latest.get(source)
        body = shape[source](record['v']) if record else 'nothing yet'
        out.append('  %-7s %-46s %8.0f /s'
                   % (source, body, rates[source].per_second())[:width])
    return out


def compose(origin, console, layout, view, width):
    """One frame on the stage: the task, its records, and the ring."""

    daq, ring = view['daq'], view['ring']
    task = hud('TASK', [
        ('clock', str(daq['clock'])),
        ('dec / acc / st', '%d / %d%s / %d'
         % (daq['decimate'], daq['accumulate'],
            '*' if daq['accumulate'] > view['asked'] else '',
            daq['sample_time'])),
        ('rate', '%.0f rec/s' % view['daq_rate'].per_second()),
        ('buffered', '%d   dropped %d' % (daq['available'],
                                          daq['dropped']))])

    analog = hud('RECORD', analog_rows(layout, view['record'], width,
                                       view['scaling']))
    digital = hud('PINS', digital_rows(layout, view['record'], width))

    ring_box = hud('RING', [
        ('sources', ', '.join(ring['sources']) or 'nothing armed'),
        ('buffered', '%d of %d' % (ring['count'], ring['depth'])),
        ('dropped', '%d   thinned %d%s'
         % (ring['dropped'], ring.get('thinned', 0),
            '   missed %d' % view['missed'] if view['missed'] else ''))])
    spi = hud('SPI PARTS', spi_rows(view['latest'], view['rates'], width))

    return panels_of(console, origin, 'CAPTURE',
                     [[task, analog, digital], [ring_box, spi]],
                     bindings.FLAT)


def drain(rig, layout, view):
    """Take what both buffers hold, and keep the newest of each kind."""
    board = rig.board
    try:
        return _drain(rig, board, layout, view)
    except RigError:
        view['missed'] += 1
        return None


def _drain(rig, board, layout, view):
    batch = rig.acquire()
    view['daq_rate'].add(len(batch))
    if batch:
        view['record'] = batch[-1]

    for record in board.capture.read(90):
        view['latest'][record['source']] = record
        view['rates'][record['source']].add(1)
    for source in ('angle', 'imu'):
        view['rates'][source].add(0)

    view['daq'] = board.daq.state()
    view['ring'] = board.capture.state()


def adapt(rig, layout, args, view):
    """Accumulate harder when the link cannot carry what the board produces."""
    dropped = view['daq']['dropped']
    gained = dropped > view['dropped_was']
    view['dropped_was'] = dropped
    view['quiet'] = 0 if gained else view['quiet'] + 1

    want = view['accumulate']
    if gained and want < 1024:
        want = want * 2
    elif view['quiet'] >= QUIET_LOOKS and want > args.accumulate:
        want = want // 2

    if want == view['accumulate']:
        return layout

    view['accumulate'] = want
    try:
        rig.stop()
        fresh = rig.configure(clock=args.clock, digital=True,
                              sample_time=args.sample_time,
                              decimate=args.decimate, accumulate=want,
                                  sample_rate=args.rate)
        rig.start()
    except RigError:
        view['missed'] += 1
        return layout
    view['quiet'] = 0
    return fresh


def put_back(board):
    """Both buffers disarmed, and the supply as it was found."""
    done = []
    for name, what, undo in (
            ('acquisition', 'task stopped', board.daq.stop),
            ('capture ring', 'disarmed', board.capture.stop)):
        try:
            undo()
            done.append((name, what))
        except RigError as exc:
            done.append((name, 'FAILED: %s' % exc))
    try:
        board.imu.configure({ROTATION_VECTOR: 0})
        done.append(('rotation vector', 'disabled'))
    except RigError as exc:
        done.append(('rotation vector', 'FAILED: %s' % exc))
    return done


def _asked(argv):
    """The command line's arguments."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--hz', type=float, default=FPS_CAP)
    parser.add_argument('--clock', default='software', choices=('software',))
    parser.add_argument('--sample-time', type=int, default=0)
    parser.add_argument('--decimate', type=int, default=1)
    parser.add_argument('--accumulate', type=int, default=1,
                        help='samples summed per record. Raised automatically '
                             'when the board reports drops')
    parser.add_argument('--interval-us', type=int, default=20000,
                        help='what to ask the IMU to report at')
    parser.add_argument('--rate', type=float, default=2000.0,
                        help='software clock, in hertz. 0 is unlimited')
    parser.add_argument('--simulated', action='store_true')
    parser.add_argument('--frames', type=int, default=0)
    return parser.parse_args(argv)


def main(argv=None):
    args = _asked(argv)

    # power_afe given: both ring parts and the converter's reference are
    # behind AFE_ON; with the default False the daq refused, the view
    # returned 1 and the menu read that as quit.
    rig = open_rig('LINKING THE RING', port=args.port, power_afe=True,
                   execution_mode=mode_of(args))
    if rig is None:
        return 1
    origin, board = rig.origin, rig.board
    say('ok' if origin.real else 'warn', 'link',
        '%s - %s' % (origin.label, standing(origin)))
    say('ok', 'AFE_ON', 'on for this run, and put back as found')

    try:
        layout = start(rig, args)
    except RigError as exc:
        say('fail', 'task', str(exc))
        rig.close()
        return 1

    view = {'record': None, 'latest': {}, 'daq': board.daq.state(),
            'ring': board.capture.state(), 'daq_rate': Rate(),
            'rates': {'angle': Rate(), 'imu': Rate()},
            'accumulate': args.accumulate, 'asked': args.accumulate,
            'dropped_was': 0, 'quiet': 0, 'missed': 0,
            'scaling': board.analog.scaling()}

    board_view = stage()
    terminal = board_view.is_terminal
    leaving = None
    task = {'layout': layout}

    def take():
        """Both buffers drained and the task adapted, on the feed's thread: an emulated
        board's link is several times slower than a real one's, and a frame need not wait."""
        drain(rig, task['layout'], view)
        task['layout'] = adapt(rig, task['layout'], args, view)

    feed = None
    try:
        feed = Feed(take, period=1.0 / FEED_HZ).start()
        leaving = run_view(board_view, terminal, 1.0 / max(args.hz, 0.5), args.frames,
                           lambda: compose(origin, board_view, task['layout'], view,
                                           panel_width()), pad=bindings.FLAT)
    finally:
        if feed is not None:
            feed.stop()
        try:
            done = put_back(board)
        except RigError as exc:
            done = [('putting back', 'FAILED: %s' % exc)]
        rig.close()
        done.append(('AFE_ON', 'back as found'))
        sys.stdout.write('\n')
        closing(done, terminal, 0)

    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
