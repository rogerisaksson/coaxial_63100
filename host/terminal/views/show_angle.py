#!/usr/bin/env python3
"""The shaft angle, redrawn in this terminal until you close it.

    python terminal/views/show_angle.py
    python terminal/views/show_angle.py --port COM4 --hz 20

Reads the board's parts list for an A1335, powers what powers it, and then
reads the poll loop's shared record - the board reads the sensor, this reads
the board. The drawing itself is `coaxial.draw.dial`, which is pure and tested.

Nothing here judges an angle. The view shows the counts the part reported
and the degrees that follow from them - no value is expected of a shaft angle,
as none is of a voltage. The needle stands where the shaft is as its frame is
seen: read as each frame asks, and drawn between the two readings the frame
falls between (`Shaft`); the counts are the later of the two's own.
"""
import argparse
import math
import sys
import time
from collections import deque
from contextlib import suppress
from typing import Any

from coaxial.comm.session import standing
from coaxial.devices import angle
from coaxial.draw import dial
from coaxial.errors import RigError
from machine.rig import ansi
from motor.constants import KELVIN_AT_ZERO_C
from terminal.loader import answer
from terminal.ui import aspect as _aspect, screen as _screen
from terminal.ui.demo import stop_motor, sweep_motor
from terminal.ui.screen import (PORT, FEED_HZ, FPS_CAP, Feed, Freshness, closing, mode_of, open_rig, run_view,
                                say, steady)
from terminal.ui import beat, bindings, taskbar, window
from terminal.ui.stage import frame_of, hud, stage
from terminal.views.playback import Playback

_screen.CHATTER = False     # the boot bar replaced the scroll

#: The A1335's registers: the angle, the die's temperature, the field.
REG_ANG = 0x20
REG_TSEN = 0x28
REG_FIELD = 0x2A
#: The least field that says a magnet stands at the sensor, gauss.
FIELD_LEAST = 30

#: The face, in character cells, bounded by the height: a dot is square
#: and the circle round. The dot matrix has four times the rows and twice
#: the columns of the 52 by 21 character face, whose rim was thirteen
#: columns of full stops. Cut from 64 by 23 once the
#: face was drawn round on its terminal (`aspect.aspect_of`, the rotor
#: observer's probe): like the motor page, an instrument that fills its
#: box - sized to the terminal every frame; these where it does
#: not say, ART_LEAST the fewest rows it is drawn in.
ART_WIDTH, ART_HEIGHT = 58, 21
ART_LEAST = 12

#: The scales either side of the face - the die's temperature left, the
#: field right - and the face gives way to them: the viewport is what
#: the terminal leaves after the instrument column and the frames, and
#: the face is drawn as wide as the room left after two scales and their
#: air, down to FACE_MIN. A fixed 124-column gate showed SHAFT ANGLE
#: without them on the bench's narrower terminal. The
#: face is bounded by its height anyway: at 21 rows the rim is 33 dots
#: however wide the box, and at FACE_MIN it is 29 - an eighth smaller,
#: with the scales beside it. Under that the face stands alone;
#: `--scales` and `--no-scales` force either way.
FACE_MIN = 36
#: What the stage takes off a terminal's rows before the art: the band, the
#: key bar, the viewport's frame, the caption under the face, and one chrome
#: row top and bottom for FPS, badge, clock, and tags; off its columns, `taskbar.room`.
STAGE_ROWS = 7
#: How often TSEN and FIELD are read again while the page runs. Each read
#: is one register through `configuring()`, which stops the poll loop on
#: ANG and starts it again, so the angle loses a reading or two every
#: SIDE_EVERY - the price of a die temperature and a field that are live
#: rather than the ones the page opened with. Neither moves fast.
SIDE_EVERY = 5.0
#: The readings kept between two frames at the most.
SAMPLE_CAP = 64


def blend_angle(a, b, k):
    """The shaft `k` of the way from reading `a` to reading `b`, the short way round; `b`'s own where either
    holds no angle."""
    was, now = a.get('degrees'), b.get('degrees')
    if was is None or now is None:
        return {}
    return {'degrees': (was + math.remainder(now - was, 360.0) * k) % 360.0}


class Shaft:

    """The shaft where a frame is seen: each reading stamped as the feed takes it (`took`, the middle of its
    read), the one to draw `at` a frame's instant blended between the two it falls between
    (`playback.Playback`). Drawn as read, the newest on a feed of its own clock, a frame in three drew the
    reading before at 30 frames a second, and one in 40 where the two clocks ran 50 and 51 ms."""

    def __init__(self):
        self.samples, self.playback = deque(maxlen=SAMPLE_CAP), Playback(blend=blend_angle)

    def took(self, state, began, ended):
        """`state` read between `began` and `ended` (time.perf_counter), on the feed's thread; the state
        stamped."""
        stamped = dict(state, t=0.5 * (began + ended))
        self.samples.append(stamped)
        return stamped

    def at(self, wall, latest):
        """The reading to draw for the frame seen at `wall`; `latest` before the first is taken."""
        taken = []
        while self.samples:
            taken.append(self.samples.popleft())
        if taken:
            self.playback.push(taken)
        return self.playback.at(wall) or latest


def capability(board):
    """The board's own entry for its angle sensor, or None if it has none."""
    try:
        parts = board.system.channel_map()['parts']
    except (RigError, KeyError):
        return None

    for part in parts:
        if part['name'].startswith('A13') or 'angle' in part['what'].lower():
            return part
    return None


def preflight(board, part):
    """Power what the part needs, read what does not change, and start the
    loop on the angle register.
    """
    say('ok', 'capability', '%s - %s, on %s'
        % (part['name'], part['what'], part['where']))
    say('ok', part['power'] or 'supply',
        'on for this run, and put back as found')

    field = kelvin = None
    with board.angle.configuring():
        field = angle.gauss(board.angle.peek(REG_FIELD)['value'])
        kelvin = angle.kelvin(board.angle.peek(REG_TSEN)['value'])
        board.angle.configure(REG_ANG)

    say('ok', 'die temperature', '%.1f K, %.1f C' % (kelvin, kelvin - KELVIN_AT_ZERO_C))
    say('ok' if field >= FIELD_LEAST else 'warn', 'field', '%d gauss%s'
        % (field, '' if field >= FIELD_LEAST else ' - no magnet at the sensor'))
    say('ok', 'poll loop', 'ANG, read by the board; this reads the board')

    return field, kelvin


def fit(columns, lines=0, forced=None):
    """(scales, face width, face height) for a terminal `columns` wide and
    `lines` tall - 0 for one that would not say - and `forced` True or
    False from the command line, None to decide from the width."""
    room = taskbar.room(columns) if columns else 0
    tall = max(ART_LEAST, lines - STAGE_ROWS) if lines else ART_HEIGHT
    with_scales = room - 2 * (dial.SCALE_W + 1)
    scales = (with_scales >= FACE_MIN) if forced is None else forced
    if scales and room:
        return True, max(FACE_MIN, with_scales), tall
    if room:
        return scales, max(FACE_MIN, room), tall
    return scales, ART_WIDTH, tall


def reread(board, field, kelvin):
    """TSEN and FIELD again, the poll loop put back on ANG after; what
    was known before, if the board refuses."""
    with suppress(RigError):
        with board.angle.configuring():
            field = angle.gauss(board.angle.peek(REG_FIELD)['value'])
            kelvin = angle.kelvin(board.angle.peek(REG_TSEN)['value'])
            board.angle.configure(REG_ANG)
    return field, kelvin


def _foot(colour, degrees, field, width=ART_WIDTH):
    """The reading under the face, in the needle's own colour."""

    text = dial.caption(degrees, field)
    line = ' ' * max(0, (width - len(text)) // 2) + text
    return ansi.paint(line, dial.INK[dial.NEEDLE]) if colour else line


def _face(degrees, field, kelvin, width, height, aspect, colour, *, scales,
          trail=None):
    """The dial between its two scales, or alone with its caption
    under it. `trail` is the phosphor the frame loop keeps."""
    if scales:
        return dial.instrument(degrees, field, kelvin, width, height,
                               aspect, colour=colour, trail=trail)
    return '\n'.join([dial.render(degrees, width, height, field,
                                  aspect=aspect, colour=colour, kelvin=kelvin,
                                  trail=trail),
                      _foot(colour, degrees, field, width)])


def compose(origin, console, part, state, field, kelvin, rate, *, note,
            aspect=(dial.CELL_ASPECT, 'assumed'), scales=False,
            width=ART_WIDTH, height=ART_HEIGHT, trail=None):
    """One frame on the stage: the dial left, the target's numbers right."""

    if state is None or state.get('value') is None:
        # No reply, or one without a reading - the loop starting, or off without AFE_ON: its
        # own word, not a crash.
        art = ('no reading' if state is None else 'no reading - the loop %s, %s'
               % (state.get('loop', '?'), state.get('error') or 'none yet'))
        side = []
    else:
        counts = angle.counts(state['value'])
        degrees = state.get('degrees', counts * 360.0 / 4096.0)
        weak = field is not None and field < dial.WEAK_GAUSS

        # Coloured at the render, not after it: a braille cell carries dots
        # from up to eight places and its glyph does not say which, so there is
        # nothing for a `colourise(text)` to key on.
        art = _face(degrees, field, kelvin, width, height, aspect[0],
                    console.is_terminal, scales=scales, trail=trail)

        side = [hud(part['name'], [
                    ('angle', '--   (no magnet)' if weak
                     else '%8.2f deg' % degrees),
                    ('counts', '%4d of 4096   flags %X'
                     % (counts, state['value'] >> 12)),
                    ('field', '%d gauss' % (field or 0)),
                    ('die', '%.1f C' % ((kelvin or KELVIN_AT_ZERO_C) - KELVIN_AT_ZERO_C)),
                    ('cell', '%.2f tall %s' % aspect)]),
                hud('LOOP', [
                    ('state', str(state.get('loop', '?'))),
                    ('rate', '%.0f readings/s' % rate),
                    ('errors', '%d  last %s'
                     % (state.get('errors', 0),
                        state.get('error') or '-'))])]

    return frame_of(console, origin, 'SHAFT ANGLE', art, side, bindings.shown(bindings.BARE, note=note))


def _asked(argv):
    """The command line's arguments."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--hz', type=float, default=FPS_CAP,
                        help='screen refreshes per second, at most %.0f' % FPS_CAP)
    parser.add_argument('--simulated', action='store_true',
                        help='the stand-in, without probing for a board')
    parser.add_argument('--frames', type=int, default=0,
                        help='stop after this many, instead of running until '
                             'closed')
    parser.add_argument('--cell-aspect', type=float, default=None,
                        help='how tall this terminal\'s cell is against the cell\'s '
                             'width; asked of the terminal when not given')
    parser.add_argument('--scales', dest='scales', action='store_true',
                        default=None,
                        help='the die temperature and the field as scales '
                             'either side of the face, the face giving way '
                             'to them; the default is yes wherever the '
                             'terminal leaves the face %d columns or more'
                             % FACE_MIN)
    parser.add_argument('--no-scales', dest='scales', action='store_false')
    return parser.parse_args(argv)


class _Dial:

    """The page's dial: the part read (`sample`, the feed's) and drawn (`draw`), its field and die read again now and
    then where they have scales."""

    def __init__(self, rig, part, read, args, board_view):
        self.rig, self.part, self.forced, self.board_view = rig, part, args.scales, board_view
        self.tally, self.trail, self.aspect = Freshness(), dial.trail(), _aspect.aspect_of(args.cell_aspect)
        self.shaft = Shaft()
        (self.field, self.kelvin), self.read_at, self.scales = read, time.time(), True
        self.feed: Any = None
        say('ok', 'cell', '%.2f tall, %s' % self.aspect)
        try:
            columns = window.size().columns
        except OSError:
            columns = 0
        scales, width, _tall = fit(columns, 0, self.forced)
        say('ok', 'scales', 'die and field beside a face %d wide, read again '
            'every %.0f s' % (width, SIDE_EVERY) if scales
            else 'off - the face alone at %d, %d columns leave no room'
            % (width, columns))
        self.motor = sweep_motor(rig, rig.origin)

    def sample(self):
        """The board's side of a frame, on the feed's thread: the link need not hold a frame."""
        if self.scales and time.time() - self.read_at >= SIDE_EVERY:
            self.field, self.kelvin = reread(self.rig.board, self.field, self.kelvin)
            self.read_at = time.time()
        if self.motor is not None:
            self.motor()
        return steady(self._read)

    def _read(self):
        """The loop's record, stamped for the frames it is drawn in."""
        began = time.perf_counter()
        return self.shaft.took(self.rig.board.angle.state(), began, time.perf_counter())

    def draw(self):
        """The shaft as this frame is seen, on the face the window leaves room for; the next reading asked for the
        frame after (`Feed.kick`): one a frame, the needle being the picture."""
        latest = self.feed.latest
        self.feed.kick()
        self.tally.take(latest['updates'] if latest is not None else None)
        state = self.shaft.at(beat.drawn_at(), latest)
        size = self.board_view.size if self.board_view.is_terminal else None
        self.scales, width, tall = fit(size.width if size else 0, size.height if size else 0, self.forced)
        return compose(self.rig.origin, self.board_view, self.part, state, self.field, self.kelvin, self.tally.rate,
                       note=self.tally.note, aspect=self.aspect, scales=self.scales, width=width, height=tall,
                       trail=self.trail)


def _read_first(board):
    """(the angle sensor's part, its field and die as first read), None where the board has none or refuses: said."""
    part = capability(board)
    if part is None:
        say('fail', 'capability',
            'this board reports no angle sensor among the parts')
        return None, None
    try:
        return part, preflight(board, part)
    except RigError as exc:
        say('fail', part['power'] or 'supply',
            'could not set the sensor up: %s' % exc)
        return part, None


def main(argv=None):
    args = _asked(argv)

    # power_afe given: the default is False, as no connect flips the rail,
    # and the part this view shows is AFE-powered; rig.close() releases the
    # rail (`Coaxial63100._release_afe`).
    rig = open_rig('LINKING A1335', port=args.port, power_afe=True,
                   execution_mode=mode_of(args))
    if rig is None:
        return 1
    origin = rig.origin
    board_view = stage()
    terminal = board_view.is_terminal
    leaving = page = part = None
    try:
        say('ok' if origin.real else 'warn', 'link',
            '%s - %s' % (origin.label, standing(origin)))
        part, read = _read_first(rig.board)
        if read is None:
            return 1
        say('wait', 'drawing',
            'Q closes the page, ESC goes back to the menu, and both undo the above')
        page = _Dial(rig, part, read, args, board_view)
        page.feed = Feed(page.sample, period=1.0 / FEED_HZ).start()
        leaving = run_view(board_view, terminal, 1.0 / max(args.hz, 0.5), args.frames, page.draw)
    finally:
        if page is not None and page.feed is not None:
            page.feed.stop()
        done = [('poll loop', 'running, as the board left the loop'),
                ('registers', 'untouched - this view only reads')]
        if page is not None and page.motor is not None:
            try:
                done += stop_motor(rig)
            except RigError as exc:
                done.append(('motor', 'FAILED: %s' % exc))
        rig.close()
        if part is not None and leaving is not None:
            done.append((part['power'] or 'supply', 'back as found'))
            sys.stdout.write('\n')
            closing(done, terminal, 0)

    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
