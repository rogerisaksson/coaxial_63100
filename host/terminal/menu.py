#!/usr/bin/env python3
"""The main terminal page: the chooser, drawn like the reference screens.

A list to the left under `// MAIN TERMINAL ACCESS`, the board itself to the
right, turning slowly - the toon mesh off the CAD export, so the first thing
the terminal shows is the hardware it is for - and in turn what it drives, the robot
and the quad (`terminal.stand`). No session is opened here:
the page has to be instant, so the only live datum is whether a broker is
serving, fetched by a background thread: probed inline it cost 2 029 ms a
frame (tools/render/uibench.py), 0.5 frames/s.

The choice leaves as `main()`'s return - the loader (`terminal.loader`)
runs this page in its own process and reads it - or as the exit code
when run as a script; stdout is the drawing's either way:
    0            quit
    101 + index  the picked entry, in ENTRIES order
"""
import argparse
import gc
import sys
import threading
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.layout import Layout
from rich.panel import Panel
from rich.text import Text

from terminal import compiling
from terminal.compiling import SPIN, SPIN_HZ
from terminal import loader
from terminal import readout
from terminal import stand
from terminal.ui import ahead, bindings, chrome_row, screen as _screen, tty_out
from terminal.ui.console import Keys
from terminal.ui.marquee import Marquee
from terminal.ui.rate import Corner, rate_of
from terminal.ui.screen import ENTER_KEYS, LIVE_GC_THRESHOLD, PORT, paced
from machine.rig import hud_locale
from terminal.ui.chrome import KANA, Chrome, hud_pack
from terminal.ui.stage import band_of, curtain, live, mode_of, modes, stage
from terminal.ui.taskbar import RAIL, bar_of, footer, help_panel, hint_tab, rail

_screen.CHATTER = False     # the boot bar replaced the scroll

#: The list, its second questions and the views the page reopens on
#: come off the pages under terminal/pages/ (`terminal.loader.listing`):
#: a new page is a file there and nothing here. The answer indexes
#: ENTRIES from 101; a second question's later options take codes past
#: the list, and the loader reads every one back.
ENTRIES, SUB, OPEN, _PICKS = loader.listing()
#: The list as drawn: the pages, then QUIT on Q (`bindings`' TERMINAL row).
LISTED = ENTRIES + (('Q', 'QUIT', 'leave the terminal'),)
#: Each entry's machine, its page's COMPILED (None for a page that lays none): its row greyed and not chosen while
#: its control system compiles (`terminal.compiling`).
MACHINES = tuple(getattr(page, 'COMPILED', None) for page in loader.pages())
NEEDS = tuple(compiling.needs_of(page) for page in loader.pages())
AHEADS = tuple(getattr(page, 'AHEAD', None) for page in loader.pages())
PAGE_NAMES = tuple(getattr(page, 'NAME', '') for page in loader.pages())
#: Teletype sweep speed (chars/s), menu hover pre-warm debounce (s), and Braille bar scanner frames.
TELETYPE_CPS = 280.0
HOVER_DELAY_S = 0.35
SWEEP_BAR = chrome_row.SWEEP_BAR
_PICK_STATE = {'at': -1, 't': -10.0}
_HOVER_LOCK = threading.Lock()


def _compiling(at, now=None):
    """What entry `at`'s row says while its machine or C11/mesh dependency compiles, None when ready."""
    if at >= len(NEEDS):
        return None
    for target in NEEDS[at]:
        said = compiling.said(target, now)
        if said is not None:
            return said
    return None


def spun(at, now):
    """Entry `at`'s spinner at `now` (time.monotonic)."""
    return SPIN[(int(now * SPIN_HZ) + at) % len(SPIN)]

#: What the masthead knows. `held` is how many sessions have the port,
#: `board` whether one answers anywhere at all - None until asked, 'emulated' where none does
#: and the pages open the emulator;
#: `identity` what the readout prints, off the bus once it is known.
_BROKER: dict = {'held': None, 'board': None, 'identity': None,
                 'said': None}


def _learn(port, simulated):
    """The readout's identity off the bus - the board's when one answers,
    the stand-in's when none does - read once through a short session and
    closed again, off the frame loop.
    """
    from coaxial.errors import LINK_FAULTS, RigError

    try:
        _BROKER['identity'] = readout.identity_of(port, simulated)
        _BROKER['said'] = None
    except LINK_FAULTS + (RigError, ValueError) as exc:
        _BROKER['identity'] = None
        _BROKER['said'] = str(exc)

#: How often the front page re-asks whether a board answers. The broker
#: question is a socket connect; this one probes every port and was
#: measured at 8.4 s with the board unpowered, so it is asked once on the
#: way up and sparingly after.
PROBE_EVERY = 30.0

#: The most a smoke run waits for a port's first identity, s: the probe's 8.4 s, and native's
#: build before its first answer.
FIRST_IDENTITY_S = 60.0


def _watch_broker(stop=None):
    """Keep the masthead's broker status fresh, off the frame loop."""
    from coaxial.comm import broker
    from coaxial.errors import LINK_FAULTS

    while stop is None or not stop.is_set():
        try:
            # Nobody serving means no connect: the file outlives a killed
            # broker, and a connect nothing answers takes its full 2 s.
            count = broker.clients() if broker.serving() else None
        except LINK_FAULTS + (ValueError,):   # the socket, the address file
            count = None
        # The broker holding the port is a session; its clients ride on it.
        _BROKER['held'] = count + 1 if count is not None else 0
        if stop is not None:
            if stop.wait(3.0):
                return
        else:
            time.sleep(3.0)


def _watch_link(port, stop=None):
    """Whether a board answers anywhere, on its own slow clock; where none does, whether the
    pages open the emulator (coaxial.comm.session.emulator_here). A board on an emulated URL is
    this process's own and never goes: asked once. Asked on, its session shared the line with
    the page's - a hand-off into binary between a page's request and its reply - and the
    attitude page stood still 5 s at a time."""
    from coaxial.comm.session import board_answers, emulator_here, url_kind
    from coaxial.errors import LINK_FAULTS

    while stop is None or not stop.is_set():
        if str(port).startswith('native:'):
            from tools.cores import native
            cold_board = not native.current()
            if cold_board:
                compiling.note('board', 'STM32H753 NATIVE FIRMWARE & WORLD C11')
            try:
                native.limb_for(str(port))
            except RuntimeError:
                pass
            finally:
                if cold_board:
                    compiling.done('board')
            if stop is not None and stop.is_set():
                return
        try:
            answered = board_answers(port)
        except LINK_FAULTS:
            answered = False
        _BROKER['board'] = answered or ('emulated' if emulator_here() else False)
        if stop is not None and stop.is_set():
            return
        # The readout follows the link: the board's own identity once one
        # answers, the stand-in's until then, and again if it moves.
        known = _BROKER.get('identity')
        if known is None or known['real'] != bool(_BROKER['board']):
            _learn(port, not _BROKER['board'])
        if url_kind(str(port)) == 'emulator':
            return
        if stop is not None:
            if stop.wait(PROBE_EVERY):
                return
        else:
            time.sleep(PROBE_EVERY)


def masthead(port):
    """The top strip: the views' band, and the chip a view would wear."""
    from coaxial.comm.session import url_kind

    held, board = _BROKER['held'], _BROKER['board']
    if board is False:
        tag = modes('SIM')
    elif board == 'emulated' or (board and url_kind(port) == 'emulator'):
        tag = modes('EMU' if board == 'emulated' else mode_of(port))
    elif board is None or held is None:
        tag = Text('LINK: PROBING', style='bar.dim')
    else:
        tag = live(held) if held else None
    return band_of('COAXIAL 63100', 'PORT: %s' % port, tag)


def roster(picked):
    """The access list."""
    # Every row is one line, picked or not: a framed highlight changed the
    # list's height and the page jumped on each keypress.
    lines, wide = [Text('')], max(18, *(len(name) + 1 for _key, name, _what in LISTED))
    now = time.monotonic()
    if _PICK_STATE['at'] == -1:
        _PICK_STATE['at'], _PICK_STATE['t'] = picked, now - 1.0
    elif _PICK_STATE['at'] != picked:
        _PICK_STATE['at'], _PICK_STATE['t'] = picked, now
    pages = hud_pack()['pages'] or KANA
    bar_glyph = SWEEP_BAR[int(now * chrome_row.SWEEP_BAR_HZ) % len(SWEEP_BAR)]
    sweep_u = (now % chrome_row.MENU_SWEEP_S) / chrome_row.MENU_SWEEP_S
    scan_row = (sweep_u / 0.72) * (len(LISTED) + 3.0) - 1.0 if sweep_u < 0.72 else -10.0
    for i, (key, name, what) in enumerate(LISTED):
        kana_raw = pages[name][0] if name in pages else ''
        kana = hud_locale.pad_cells(kana_raw, 12)
        busy = _compiling(i, now)
        beam_d = scan_row - i
        if busy is not None:
            # Greyed while its machine compiles, a spinner before it, what it does said as how far its compile has come.
            row = Text.assemble(('>' if i == picked else ' ', 'greyed'), (spun(i, now), 'value'), ' ',
                                (key, 'greyed'), ('  ', ''),
                                (name.ljust(wide), 'greyed'), (kana, 'greyed'), ('  COMPILING ' + busy, 'label'))
        elif i == picked:
            row = chrome_row.teletype_pick(bar_glyph, key, name, wide,
                                           kana_raw, 12, what.upper(), max(0.0, now - _PICK_STATE['t']), now)
        else:
            row = Text('   ')
            chrome_row.sweep_append(row, ((key, 'label'), ('  ', ''), (name.ljust(wide), 'label'),
                                          (kana, 'frame.hud'), ('  ' + what.upper(), 'label')),
                                    beam_d, 'menu.scan', 'frame.hud')
        # Cropped, never wrapped: on a narrow tty a wrapped row doubled the
        # list's height and the page scrolled.
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
        lines.append(Text(''))
    return Group(*lines)


def asking(sub):
    """An entry's second question: the same quiet rows, only the pick lit."""
    entry, who = sub
    caption, options = SUB[entry]
    lines = [Text(''),
             Text.assemble('   ', (ENTRIES[entry][1], 'name'),
                           ('   ' + caption, 'label')),
             Text('')]
    for i, (key, name, what, _code) in enumerate(options):
        style = 'value' if i == who else 'label'
        row = Text.assemble((' > ' if i == who else '   ', 'value'),
                            (key, style), ('  ', ''),
                            (name, style), ('   ' + what, 'label'))
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
        lines.append(Text(''))
    return Group(*lines)


#: The turntable's box: this many columns of the page, and the drawing
#: fills the box's inside, so a zoom past 1.0 clips into the frame.
BOX = 58


def readout_rows(tall):
    """Rows of the right column the readout takes, frame included: a
    third of the body, never under a status row and five lines, never
    over twelve lines - the model keeps the rest."""
    return max(8, min(14, tall // 3 + 2))


def compose(port, picked, view, size=None, who=None, rate=''):

    tall = max(8, (size.height if size else 24) - 4)
    # The stand never outgrows the menu: at most BOX columns, at most half the
    # terminal - on a small tty the board shrinks, the list does not.
    wide = min(BOX, max(26, (size.width if size else 100) // 2))
    # The right column is two boxes: the model turning above,
    # and under it the readout - what the board says it is, printed as a
    # console of the era printed it (terminal/readout.py).
    below = readout_rows(tall)
    above = max(6, tall - below)
    state = view.setdefault('readout', readout.fresh(time.monotonic()))
    # The column is every page's side column: folded to the rail on Tab (`bindings.UX`), drawn only out.
    shown, column = bindings.UX['column'], Layout()
    if shown:
        column.split_column(
            Layout(Panel(Corner(Chrome(Align(Marquee(stand.turntable(view, wide - 2, above)),
                                             align='center', vertical='middle'),
                                       'COAXIAL 63100', tags=False), rate),
                         title=Text(' COAXIAL 63100 ', style='name'),
                         title_align='left', box=box.HEAVY, border_style='frame',
                         padding=(0, 0), expand=True), name='model'),
            Layout(Panel(readout.draw(state, _BROKER.get('identity'), wide - 4,
                                      below - 2, note=_BROKER.get('said'),
                                      preload=_BROKER.get('preload')),
                         title=Text(' READOUT ', style='name'),
                         title_align='left', box=box.HEAVY, border_style='frame',
                         padding=(0, 1), expand=True), name='readout',
                   size=below))
    body = Layout()
    body.split_row(
        Layout(Panel(Chrome(asking(who) if who is not None else roster(picked),
                            'COAXIAL 63100', lock=False),
                     box=box.ROUNDED,
                     title=Text(' MAIN TERMINAL ACCESS ', style='name'),
                     title_align='left', border_style='frame.hud',
                     padding=(1, 1), expand=True),
               name='list'),
        Layout(column if shown else rail(), name='board', size=wide if shown else RAIL))

    now_f = time.monotonic()
    keys, help = bar_of(bindings.shown(FRONT, {'who': who}), now_f)
    panel, rows = help_panel(*help, width=size.width if size else 150) if help else (None, 0)
    bar = footer(keys, now=now_f)
    chromed = Group(panel, bar) if panel is not None else bar
    whole = Layout()
    whole.split_column(
        Layout(masthead(port), size=1),
        Layout(body, name='body'),
        Layout(chromed, size=bar.row_count + rows))
    return whole


#: The cursor's steps.
_STEPS = {'up': -1, 'down': 1}


def _blocking(at):
    """Whether entry `at` is actively compiling its own dependency right now (queued entries stay pickable)."""
    if at >= len(NEEDS):
        return False
    return any(compiling.blocking(target) for target in NEEDS[at])


def _chosen(nav, at):
    """The page at `at` chosen: its code, its second question opened (`nav['who']`), or QUIT's 'quit'; none while
    its own dependency actively compiles (`_blocking`), the cursor on it."""
    if at == len(ENTRIES):
        return 'quit'
    if _blocking(at):
        nav['picked'] = at
        return None
    nav['picked'], nav['who'] = at, _second_question(loader.FIRST + at)
    return None if nav['who'] else loader.FIRST + at


def _second(nav, key, _now):
    """A second question open (`nav['who']`), the front page's mode: the cursor, ENTER or an item's
    letter its answer, ESC out of it; the rest to their rows."""
    if nav['who'] is None:
        return bindings.PASS
    entry, at = nav['who']
    options = SUB[entry][1]
    by_key = {option[0].lower(): k for k, option in enumerate(options)}
    if key in _STEPS:
        nav['who'] = (entry, (at + _STEPS[key]) % len(options))
        return None
    if key == '\x1b':
        nav['who'] = None
        return None
    pick = at if key in ENTER_KEYS else by_key.get(str(key).lower())
    return bindings.PASS if pick is None else options[pick][3]


#: The front page's keys, rows of the terminal's one table (`terminal.ui.bindings`), on its `nav`
#: ({'picked', 'who'}): a page by the cursor, its letter or its place; ESC out of a second question,
#: none over this page, the start menu it is; F lends the mouse to the turntable.
ROWS = (
    ('PAGES', 'UP DOWN', 'the cursor up, down', (('UP DOWN', 'NAVIGATE'),),
     dict.fromkeys(_STEPS, lambda nav, key, _now: nav.update(picked=(nav['picked'] + _STEPS[key]) % len(LISTED)))),
    ('PAGES', 'ENTER', 'the page under the cursor', (('ENTER', 'SELECT'),),
     dict.fromkeys(ENTER_KEYS, lambda nav, _key, _now: _chosen(nav, nav['picked']))),
    ('PAGES', 'A LETTER / 1-%d' % len(ENTRIES), 'a page by its letter or its place',
     ((lambda nav: ' '.join(o[0] for o in (SUB[nav['who'][0]][1] if nav['who'] else ENTRIES)), 'DIRECT'),),
     {**{key: lambda nav, key, _now: _chosen(nav, int(key) - 1) for key in '123456789'[:len(ENTRIES)]},
      **{letter: lambda nav, key, _now: _chosen(nav, [e[0].lower() for e in ENTRIES].index(key.lower()))
         for entry in ENTRIES for letter in (entry[0].lower(), entry[0].upper())}}),
    ('PAGES', 'ESC', 'out of a second question', (('ESC', lambda nav: 'BACK' if nav['who'] else None),),
     {'\x1b': lambda nav, _key, _now: nav.update(who=None)}),
    ('PAGES', 'F', "the mouse the turntable's, or the terminal's", (('F', lambda nav: None if nav['who'] else 'MOUSE'),), {}),
)
FRONT = bindings.page(ROWS, take=_second)


def _typed_choice(line):
    """The chooser's answer to a line typed with no terminal to page on: an
    entry's number or key, or a second question's option by name - for a
    line that cannot be asked twice.
    """
    numbered = {str(i + 1): 101 + i for i in range(len(ENTRIES))}
    keyed = {key.lower(): 101 + i
             for i, (key, _name, _what) in enumerate(ENTRIES)}
    named = {name.lower(): code for _caption, options in SUB.values()
             for _key, name, _what, code in options}
    return numbered.get(line) or keyed.get(line) or named.get(line) or 0


def _second_question(chosen):
    """The second question an exit code opens - (entry, first option) -
    or None when the code is an answer in itself."""
    if chosen is None or (chosen - 101) not in SUB:
        return None
    return (chosen - 101, 0)


def main(argv=None, preload=None, warmup_tasks=None, on_warmed=None):
    """The page until a choice: its code - 0 to quit, 101 + the entry -
    returned to the loader that runs this page in its own process, or the
    exit code as a script.
    """
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--frames', type=int, default=0,
                        help='draw this many and exit 0 - the smoke test')
    parser.add_argument('--simulated', action='store_true',
                        help='say SIMULATED without probing for a board; '
                             'the page opens no session either way')
    parser.add_argument('--open', choices=sorted(OPEN), default=None,
                        help='open on the second question this view was '
                             'picked from, with it lit - the way back '
                             'from ESC in a view under one')
    args = parser.parse_args(argv)

    page = stage()
    console = page.is_terminal
    frame, began = 0, time.monotonic()
    who = OPEN.get(args.open)
    nav = {'picked': who[0] if who is not None else 0, 'who': who}
    view = stand.fresh(began)
    last = began

    if not console and not args.frames:
        # No terminal to page on: read the choice as a line.
        return _typed_choice(sys.stdin.readline().strip().lower())

    state = preload if preload is not None else loader.fresh()
    _BROKER['preload'] = state
    if warmup_tasks is None and preload is None and console and not args.frames:
        from terminal import warmup
        warmup_tasks = warmup.cold_tasks(args.port, args.simulated, state)

    stop = threading.Event()
    broker_thr = learn = link = warm = None

    def _start_watchers():
        nonlocal broker_thr, learn, link, warm
        broker_thr = threading.Thread(target=_watch_broker, args=(stop,), daemon=True)
        broker_thr.start()
        if args.simulated:
            _BROKER['board'] = False
            learn = threading.Thread(target=_learn, args=(args.port, True),
                                     daemon=True)
            learn.start()
        else:
            link = threading.Thread(target=_watch_link, args=(args.port, stop),
                                    daemon=True)
            link.start()
        warm = threading.Thread(target=stand.warm, args=(None if args.frames else stop,), daemon=True)
        warm.start()
        if preload is None and not args.frames and not any(
                k == 'mesh' for k, _l, _f in (warmup_tasks or ())):
            threading.Thread(target=loader.preload, args=(state,),
                             daemon=True).start()

    if not warmup_tasks:
        _start_watchers()
    if args.frames:
        if warm is not None:
            warm.join()  # the smoke test draws the board, not the wait
        if learn is not None:
            learn.join()     # and the readout with something to print
        else:
            # A port's readout comes off the link watcher's first probe.
            until = time.monotonic() + FIRST_IDENTITY_S
            while (_BROKER['identity'] is None and _BROKER['said'] is None
                   and time.monotonic() < until):
                time.sleep(0.05)
    prev_gc = gc.get_threshold()
    gc.collect()
    gc.freeze()
    gc.set_threshold(*LIVE_GC_THRESHOLD)
    hover_state = {'spec': None, 'gen': 0}

    def _hover_warm(spec, gen):
        with _HOVER_LOCK:
            if stop.is_set() or hover_state['gen'] != gen:
                return
            mod, fn, laid = spec
            ahead.let_go_except((mod, fn))
            if stop.is_set() or hover_state['gen'] != gen:
                return
            ahead.keep(mod, fn, laid=laid)

    try:
        with tty_out.high_res_timer(), curtain(page) as live, Keys(
                console, mouse=True, quits=frozenset(), menus=frozenset()) as keys:
            can_hold = hasattr(live, 'hold') and not page.legacy_windows
            if warmup_tasks:
                from terminal import warmup
                if not warmup.run_in_curtain(live, keys, page, args.port, warmup_tasks):
                    return 0
                _start_watchers()
                if on_warmed is not None:
                    on_warmed()
                last = view['opened'] = time.monotonic()
            hint_tab(last)
            while True:
                frame += 1
                now = time.monotonic()
                t_work = time.perf_counter()
                stand.idle(view, now, now - last)
                last = now
                if console and not args.frames and nav['picked'] < len(PAGE_NAMES):
                    spec = loader.HOVER_AHEAD.get(PAGE_NAMES[nav['picked']])
                    settled = (now - _PICK_STATE['t']) >= HOVER_DELAY_S
                    if spec is not None and settled and spec != hover_state['spec'] and not _blocking(nav['picked']):
                        hover_state['spec'] = spec
                        hover_state['gen'] += 1
                        threading.Thread(target=_hover_warm, args=(spec, hover_state['gen']),
                                         name='hover-ahead', daemon=True).start()
                shown = compose(args.port, nav['picked'], view, page.size, nav['who'], rate_of(page).label())
                if can_hold:
                    live.hold(True, sync=console, diff=console)
                    try:
                        live.update(shown, refresh=True)
                        live.emit()
                    finally:
                        live.hold(False, sync=console, diff=console)
                else:
                    live.update(shown, refresh=True)
                work_s = time.perf_counter() - t_work
                rate_of(page).tick(now, work_s=work_s)
                if args.frames and frame >= args.frames:
                    return 0

                # Crisp 22 Hz cadence during the brief 4-column teletype decode, calm 12.5 Hz when settled.
                period = 0.045 if (now - _PICK_STATE['t']) < chrome_row.DECODE_WINDOW_S else 0.08
                leave, moved, typed = paced(
                    keys, max(0.0, period - (time.monotonic() - now)))
                leave = leave or bindings.act_on(FRONT, typed, nav)[0]
                if leave:
                    return loader.answer(leave)
                stand.grab(view, keys, moved, time.monotonic())
    finally:
        stop.set()
        hover_state['gen'] += 1
        gc.set_threshold(*prev_gc)
        gc.unfreeze()
        deadline = time.monotonic() + 0.15
        for thr in (link, broker_thr, learn, warm):
            if thr is not None and thr.is_alive():
                thr.join(timeout=max(0.0, deadline - time.monotonic()))
        if preload is None:
            stand.close()


if __name__ == '__main__':
    sys.exit(main())
