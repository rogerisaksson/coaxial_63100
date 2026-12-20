#!/usr/bin/env python3
"""Every analog channel as a meter bridge, redrawn until you close it.

    python terminal/views/show_desk.py
    python terminal/views/show_desk.py --port COM4 --hz 10 --samples 32

The drawing itself is `coaxial.draw.desk`, which is pure and tested; this file is
the loop, the screen and the cable. Nothing here judges a reading: the face
is the converter's own scale.

AFE_ON is on for the run and put back the way it was found on
the way out. No demo motor: the drive's injected group locks the meter out of
eight of the ten channels, and the sweep waited on phase U for ever.
"""
import argparse
import collections
import sys
import time
from typing import Any

from coaxial.comm.session import standing
from coaxial.draw import desk
from coaxial.errors import RigError
from terminal.loader import answer
from terminal.ui import screen as _screen
from terminal.ui.screen import PORT, FEED_HZ, FPS_CAP, Feed, closing, mode_of, open_rig, run_view, say
from terminal.ui import bindings, window
from terminal.ui.stage import frame_of, stage
from terminal.ui.taskbar import room
from terminal.views.desk.boxes import (buffer_box, chain_box, digital_box, legend,
                                       scale)
from terminal.views.desk.load import (HOST_RING, clocked, drain, duties_from, plan,
                                      rows_from, take_link)

_screen.CHATTER = False     # the boot bar replaced the scroll
#: The bridge's shortest bar, cells, and what the pins' box has past the bar.
BAR_LEAST, PINS_PAST = 20, 30


def bar_in(columns):
    """The bridge's bar in a window `columns` across: the drawing's room (`taskbar.room`, the
    column as it stands) less a row's name, scale and reading (`desk.ROW`), 20 at the least."""
    return max(BAR_LEAST, room(columns) - desk.ROW)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--hz', type=float, default=FPS_CAP,
                        help='screen refreshes per second, at most %.0f' % FPS_CAP)
    parser.add_argument('--rate', type=float, default=0.0,
                        help='records a second the board produces. Default 0 '
                             'follows --hz, which is what a meter wants: one '
                             'reading a frame, averaged over the whole frame. '
                             'The converter is not slowed to the rate - the converter runs flat '
                             'out underneath and the board sums into each '
                             'record')
    parser.add_argument('--order', type=int, default=4,
                        help='Bessel order of the low-pass the board runs')
    parser.add_argument('--simulated', action='store_true',
                        help='the stand-in, without probing for a board')
    parser.add_argument('--frames', type=int, default=0,
                        help='stop after this many, instead of running until '
                             'closed')
    args = parser.parse_args(argv)

    # power_afe by name: with the rail down the board refuses
    # to start the task.
    rig = open_rig('LINKING CONVERTERS', port=args.port, power_afe=True,
                   execution_mode=mode_of(args))
    if rig is None:
        return 1
    origin = rig.origin
    say('ok' if origin.real else 'warn', 'link',
        '%s - %s' % (origin.label, standing(origin)))
    say('ok', 'AFE_ON', 'on for this run, and put back as found')

    # Every channel the board reports, summed and shaped on the board rather
    # than read one at a time: a meter face wants a low-pass, and one record a
    # frame is what it draws.
    try:
        layout, chain = plan(rig, args)
        params = rig.board.analog.scaling()
        rig.start()
    except RigError as exc:
        # The board's own sentence, said - not a traceback.
        say('fail', 'task', str(exc))
        rig.close()
        return 1
    except BaseException:
        rig.close()
        raise
    if chain is None:
        say('warn', 'low pass', 'none - the loop could not be measured, '
                                'so the window averages instead')
    else:
        say('ok', 'low pass', '%.2f Hz, order %d, %.1f dB of what would '
            'fold' % (chain['cutoff'], chain['order'],
                      chain['worst_alias_db']))

    say('wait', 'drawing',
        'Q closes the page, ESC goes back to the menu, and both undo the above')
    return watch(rig, args, layout, chain, params)


class _Bridge:

    """The page's meter bridge: the board's records read into the host's ring (`read`, the feed's), drawn (`draw`)."""

    def __init__(self, rig, layout, chain, params):
        self.rig, self.layout, self.chain, self.params = rig, layout, chain, params
        # The bar fills the window: at 38 columns the face floated in the frame.
        try:
            columns = window.size().columns
        except OSError:
            columns = 100
        self.bridge, self.board_view, self.held = desk.Desk(bar=bar_in(columns)), stage(), {}
        self.rows, self.pins = [], {}
        self.feed: Any = None
        # The link is this thread's alone.
        self.clock: dict[str, Any] = {'at': 0.0, 'state': None, 'triggers': None, 'sweeps': 0.0}
        # The library's own reader, sampled before the drain below empties it.
        self.link = {'host': 0, 'peak': 0, 'dropped': 0, 'backlog': None,
                     'rate': 0.0, 'reads': 0, 'records': 0, 'seen': 0, 'bits': 0.0,
                     'at': 0.0, 'stride': layout.get('stride') or 0,
                     'baud': rig.baud}
        # The host's own ring: `read` drops, and counts, the oldest first.
        self.inbox, self.host = collections.deque(maxlen=HOST_RING), {'held': 0, 'peak': 0, 'dropped': 0}

    def read(self):
        """The board's records drained into the host's ring, its clock read twice a second."""
        now = time.time()
        if self.clock['state'] is None or now - self.clock['at'] > 0.5:
            # The buffer gauge moves slowly by construction, and this is a
            # whole round trip spent on it.
            clocked(self.clock, self.rig, now)
        # The level before the drain: after it every queue is empty by
        # construction and the gauge would read nothing on a task that is only
        # just keeping up.
        take_link(self.link, self.rig.buffered, now)
        for record in drain(self.rig):
            if len(self.inbox) >= HOST_RING:
                # The host's own drop, counted.
                self.inbox.popleft()
                self.host['dropped'] += 1
            self.inbox.append(record)
        self.host['held'] = len(self.inbox)
        self.host['peak'] = max(self.host['peak'], self.host['held'])
        return self.clock['state']

    def draw(self):
        """The records since the last frame on the bridge, its boxes; why there is none yet."""
        self.bridge.bar = bar_in(self.board_view.size.width or 100)
        records = [self.inbox.popleft() for _ in range(len(self.inbox))]
        self.host['held'] = len(self.inbox)
        if records:
            self.rows = scale(rows_from(records, self.layout), self.params)
            self.pins = duties_from(records)
        rows, feed, origin = self.rows, self.feed, self.rig.origin
        if not rows:
            said = ('no reading: %s' % feed.error if feed.error
                    else 'waiting for the first block')
            return frame_of(self.board_view, origin, 'METER BRIDGE', said,
                            [buffer_box(feed.latest, self.host, self.link)],
                            bindings.BARE,
                            art_title='ANALOGUE')
        face = self.bridge.update(rows, colour=self.board_view.is_terminal)
        for row in rows:
            row['params'] = self.params
        return frame_of(self.board_view, origin, 'METER BRIDGE', face,
                        [legend(rows, self.held),
                         chain_box(self.chain, self.clock['sweeps'], len(rows)),
                         buffer_box(feed.latest, self.host, self.link)],
                        bindings.BARE,
                        art_title='ANALOGUE',
                        under=digital_box(self.pins, self.bridge.bar + PINS_PAST))


def watch(rig, args, layout, chain, params):
    """Draw it until Q, ESC or the frame count runs out."""
    page = _Bridge(rig, layout, chain, params)
    console, leaving = page.board_view.is_terminal, None
    try:
        # Not tied to the frame rate.
        page.feed = Feed(page.read, period=1.0 / FEED_HZ).start()
        leaving = run_view(page.board_view, console, 1.0 / max(args.hz, 0.5), args.frames, page.draw)
    finally:
        # Stopped before anything puts the board back: never two threads on
        # one serial transport.
        if page.feed is not None:
            page.feed.stop()
        done = [('acquisition', 'task stopped')]
        rig.close()
        done.append(('AFE_ON', 'back as found'))
        sys.stdout.write('\n')
        closing(done, console, 0)

    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
