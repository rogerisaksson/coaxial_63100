"""The front page's own work: its small pictures, and its rows' boards counted."""
import importlib
import subprocess
import sys
import time

from rich.text import Text

from machine.aircraft import BOARDS, CRAFTS
from terminal import menu_thumbs

#: A picture's size; how long one takes to draw here, s; how many may be drawn before the page asked for last has its own: what is under way of the first's fifteen;
#: how long both whole turns may take, s.
WIDE, HIGH, DRAWS_S, BEFORE, BOTH_S = 12, 4, 0.004, 16, 20.0


def _until(done, seconds):
    """Whether `done` came to be so within `seconds`."""
    end = time.monotonic() + seconds
    while not done() and time.monotonic() < end:
        time.sleep(0.001)
    return done()


def test_the_page_asked_for_last_has_its_picture_first(report):
    """A page asked for while another's turn is baked waits for no more than what is under way of that, and is shown from its first angle; both turn whole in the end."""
    drawn, real, had = [], menu_thumbs._render_frame, dict(menu_thumbs.CACHE)

    def draws(kind, width, height, _yaw):
        time.sleep(DRAWS_S)
        drawn.append(kind)
        return tuple(Text(' ' * width) for _ in range(height))
    menu_thumbs.stop(1.0)
    menu_thumbs.CACHE.clear()
    menu_thumbs._render_frame = draws
    first, last = (('first', WIDE, HIGH), ('last', WIDE, HIGH))
    try:
        menu_thumbs.reset_stop()
        menu_thumbs.frame(*first)
        _until(lambda: len(menu_thumbs.CACHE.get(first, ())) >= menu_thumbs.N_COARSE, BOTH_S)
        begun = len(drawn)
        menu_thumbs.frame(*last)
        there = _until(lambda: last in menu_thumbs.CACHE, BOTH_S)
        waited = len(drawn) - begun
        whole = _until(lambda: all(len(menu_thumbs.CACHE.get(key, ())) == menu_thumbs.N_FRAMES for key in (first, last)), BOTH_S)
    finally:
        menu_thumbs.stop(1.0)
        menu_thumbs._render_frame = real
        menu_thumbs.CACHE.clear()
        menu_thumbs.CACHE.update(had)
        menu_thumbs.reset_stop()
    report.check('the page asked for last has its picture first', there and waited <= BEFORE, '%d pictures drawn before its own' % waited)
    report.check('... and both turn whole in the end', whole and len(drawn) <= 3 * menu_thumbs.N_FRAMES, '%d drawn for %d' % (len(drawn), 2 * menu_thumbs.N_FRAMES))


#: What a process of its own prints that has planned every row of the front page: whether a craft's flight was loaded for it.
PLANNED = ("import sys; from terminal import menu_nodes; from machine.aircraft import BOARDS; "
           "[menu_nodes.boards_of(name) for name in ('session', 'atlas', *BOARDS)]; "
           "print(sorted(m for m in sys.modules if m.startswith(('terminal.views', 'machine.aircraft.'))))")


def test_the_rows_boards_are_counted_with_no_flight(report):
    """Each craft's boards are told as many as its airframe drives, and to count them no flight is loaded: the first frame stood still for that, 2.6 s."""
    airframes = {kind: importlib.import_module('machine.aircraft.quad' if kind == 'quad' else 'machine.aircraft.%s.airframe' % kind) for kind in CRAFTS}
    drives = {kind: len(getattr(craft, 'DRIVES', getattr(craft, 'ROTOR_AT', ()))) for kind, craft in airframes.items()}
    report.check('each craft has as many boards as its airframe drives', drives == BOARDS, drives)
    said = subprocess.run((sys.executable, '-X', 'utf8', '-c', PLANNED), capture_output=True, text=True, timeout=60.0, check=False)
    report.check('... and they are counted with no flight loaded', said.stdout.strip() == '[]', (said.stdout + said.stderr)[-200:])
