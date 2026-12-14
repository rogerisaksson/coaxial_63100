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
import sys
import threading
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.panel import Panel
from rich.text import Text

from terminal import compiling
from terminal.compiling import SPIN, SPIN_HZ
from terminal import loader
from terminal import menu_diagram
from terminal import menu_hover
from terminal import menu_link
from terminal import menu_nodes
from terminal import menu_thumbs
from terminal import readout
from terminal import stand
from terminal import tier
from terminal.ui import bindings, chrome_row, refresh, screen as _screen, tty_out, worlds
from terminal.ui.laid import Laid
from terminal.ui.console import Keys
from terminal.ui.marquee import Marquee
from terminal.ui.rate import Corner, rate_of
from terminal.ui.screen import ENTER_KEYS, PORT, paced
from machine.process import collector
from machine.rig import hud_locale
from terminal.ui.chrome import KANA, Chrome, hud_pack
from terminal.ui.stage import curtain, stage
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
HOVER_DELAY_S = menu_hover.HOVER_DELAY_S
SWEEP_BAR = chrome_row.SWEEP_BAR
_PICK_STATE = {'at': -1, 't': -10.0}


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

#: Compact menu group separators (after bench tools, humanoid+aircraft, system tools) on shorter terminals.
_GROUP_GAPS = frozenset((5, 10, 12))


def _roster_rows(picked, port=PORT, simulated=False, now=None, compact=False):
    """Build the classic left-aligned menu rows (`list[Text]`) and the active page's `Plan`."""
    lines, wide = [Text('')], max(18, *(len(name) + 1 for _key, name, _what in LISTED))
    now = time.monotonic() if now is None else now
    if _PICK_STATE['at'] == -1:
        _PICK_STATE['at'], _PICK_STATE['t'] = picked, now - 1.0
    elif _PICK_STATE['at'] != picked:
        _PICK_STATE['at'], _PICK_STATE['t'] = picked, now
    pages = hud_pack()['pages'] or KANA
    bar_glyph = SWEEP_BAR[int(now * chrome_row.SWEEP_BAR_HZ) % len(SWEEP_BAR)]
    sweep_u = (now % chrome_row.MENU_SWEEP_S) / chrome_row.MENU_SWEEP_S
    scan_row = (sweep_u / 0.72) * (len(LISTED) + 3.0) - 1.0 if sweep_u < 0.72 else -10.0
    free, has_renode = menu_nodes.capacity(now)
    board = menu_link.BROKER['board']
    active_plan = None
    for i, (key, name, what) in enumerate(LISTED):
        page_name = PAGE_NAMES[i] if i < len(PAGE_NAMES) else ''
        kana_raw = pages[name][0] if name in pages else ''
        kana = hud_locale.pad_cells(kana_raw, 12)
        busy = _compiling(i, now)
        beam_d = scan_row - i
        plan = menu_nodes.plan_of(page_name, port, simulated, board=board, free=free, has_renode=has_renode)
        if i == picked:
            active_plan = plan
        if busy is not None:
            # Greyed while its machine compiles, a spinner before it, what it does said as how far its compile has come.
            row = Text.assemble(('>' if i == picked else ' ', 'greyed'), (spun(i, now), 'value'), ' ',
                                (key, 'greyed'), ('  ', ''),
                                (name.ljust(wide), 'greyed'), (kana, 'greyed'), ('  COMPILING ' + busy, 'label'))
        elif i == picked:
            row = chrome_row.teletype_pick(bar_glyph, key, name, wide,
                                           kana_raw, 12, what.upper(), max(0.0, now - _PICK_STATE['t']), now,
                                           rack=menu_nodes.row_rack(plan, picked=True))
        else:
            row = Text('   ')
            chrome_row.sweep_append(row, ((key, 'label'), ('  ', ''), (name.ljust(wide), 'label'),
                                          (kana, 'frame.hud')),
                                    beam_d, 'menu.scan', 'frame.hud')
            row.append(' ')
            row.append_text(menu_nodes.row_rack(plan, picked=False))
            row.append('  ' + what.upper(), style='label')
        # Cropped, never wrapped: on a narrow tty a wrapped row doubled the
        # list's height and the page scrolled.
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
        if i + 1 < len(LISTED) and (not compact or i in _GROUP_GAPS):
            lines.append(Text(''))
    return lines, active_plan, now


def roster(picked, port=PORT, simulated=False, inner_w=80, inner_h=30):
    """The access list, each row wearing its unified Braille node meter."""
    lines, _active_plan, _now = _roster_rows(picked, port, simulated)
    return Group(*lines)


def _topology_panel(plan, headline, inner_w, panel_h, now):
    """Dedicated rounded panel centring the Braille node matrix and 3D-object signal path."""
    inner_h = max(3, panel_h - 2)
    lines: list[Text] = list(menu_nodes.allocation_lines(plan, inner_w, headline=headline))
    art_h, use_hdr, gap = menu_diagram.panel_fit(inner_h)
    if art_h > 0:
        if gap:
            lines.append(Text(''))
        lines.extend(menu_diagram.diagram_lines(plan, inner_w, now=now, include_header=use_hdr, art_h=art_h))
    elif inner_h >= 5:
        lines.append(Text(''))
        lines.append(menu_diagram.compact_line(plan, inner_w, now=now))
    return Panel(Align.center(Group(*lines), vertical='middle'),
                 box=box.ROUNDED, title=Text(' NODE TOPOLOGY ', style='name'),
                 title_align='left', border_style='frame.hud', padding=(0, 1), expand=True)


def asking(sub):
    """An entry's second question: the same quiet rows, only the pick lit."""
    return menu_hover.asking(sub, ENTRIES, SUB)


#: The turntable's box: this many columns of the page, and the drawing
#: fills the box's inside, so a zoom past 1.0 clips into the frame.
BOX = 58


def readout_rows(tall):
    """Rows of the right column the readout takes, frame included."""
    return menu_hover.readout_rows(tall)


def compose(port, picked, view, size=None, who=None, rate='', simulated=False):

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
    shown, column = bindings.UX['column'], Laid()
    if shown:
        column.split_column(
            Laid(Panel(Corner(Chrome(Align(Marquee(stand.turntable(view, wide - 2, above)),
                                             align='center', vertical='middle'),
                                       'COAXIAL 63100', tags=False), rate),
                         title=Text(' COAXIAL 63100 ', style='name'),
                         title_align='left', box=box.HEAVY, border_style='frame',
                         padding=(0, 0), expand=True), name='model'),
            Laid(Panel(readout.draw(state, menu_link.BROKER.get('identity'), wide - 4,
                                      below - 2, note=menu_link.BROKER.get('said'),
                                      preload=menu_link.BROKER.get('preload')),
                         title=Text(' READOUT ', style='name'),
                         title_align='left', box=box.HEAVY, border_style='frame',
                         padding=(0, 1), expand=True), name='readout',
                   size=below))
    full_w = size.width if size else 100
    list_w = max(24, full_w - (wide if shown else RAIL) - 6)
    picked_name = PAGE_NAMES[picked] if 0 <= picked < len(PAGE_NAMES) else None
    compact = tall < 48
    rows, active_plan, now_m = _roster_rows(picked, port, simulated, compact=compact)
    menu_panel = Panel(Chrome(asking(who) if who is not None else Group(*rows), 'COAXIAL 63100', lock=False),
                       box=box.ROUNDED, title=Text(' MAIN TERMINAL ACCESS ', style='name'),
                       title_align='left', border_style='frame.hud', padding=(0, 1), expand=True)
    menu_min = len(rows) + (4 if compact else 2)
    if active_plan is not None and tall >= menu_min + 5:
        topo_h = min(below, tall - menu_min)
        left_col = Laid()
        left_col.split_column(
            Laid(menu_panel, name='access'),
            Laid(_topology_panel(active_plan, LISTED[picked][1], list_w, topo_h, now_m),
                 name='topology', size=topo_h))
    else:
        left_col = menu_panel
    body = Laid()
    body.split_row(
        Laid(left_col, name='list'),
        Laid(column if shown else rail(), name='board', size=wide if shown else RAIL))

    now_f = time.monotonic()
    keys, help = bar_of(bindings.shown(FRONT, {'who': who}), now_f)
    panel, rows = help_panel(*help, width=size.width if size else 150) if help else (None, 0)
    bar = footer(keys, now=now_f)
    chromed = Group(panel, bar) if panel is not None else bar
    whole = Laid()
    whole.split_column(
        Laid(menu_link.masthead(port, simulated, page=picked_name), size=1),
        Laid(body, name='body'),
        Laid(chromed, size=bar.row_count + rows))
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
    ('PAGES', 'A LETTER / 1-%d' % len(ENTRIES), 'a page by letter or by place',
     ((lambda nav: ' '.join(o[0] for o in (SUB[nav['who'][0]][1] if nav['who'] else ENTRIES)), 'DIRECT'),),
     {**{key: lambda nav, key, _now: _chosen(nav, int(key) - 1) for key in '123456789'[:len(ENTRIES)]},
      **{letter: lambda nav, key, _now: _chosen(nav, [e[0].lower() for e in ENTRIES].index(key.lower()))
         for entry in ENTRIES for letter in (entry[0].lower(), entry[0].upper())}}),
    ('PAGES', 'ESC', 'out of a second question', (('ESC', lambda nav: 'BACK' if nav['who'] else None),),
     {'\x1b': lambda nav, _key, _now: nav.update(who=None)}),
    ('PAGES', 'F', "the mouse the turntable's, or the terminal's", (('F', lambda nav: None if nav['who'] else 'MOUSE'),), {}),
    ('PAGES', 'L', 'the boards the pages run on: SIM, EMU, NAT, kept for the next run',
     (('L', lambda nav: None if nav['who'] else 'LINK'),),
     dict.fromkeys('lL', lambda nav, _key, _now: nav['retier']())),
)
FRONT = bindings.page(ROWS, take=_second)


def _typed_choice(line):
    """The chooser's answer to a line typed with no terminal to page on."""
    return menu_hover.typed_choice(line, ENTRIES, SUB)


def _second_question(chosen):
    """The second question an exit code opens - (entry, first option) - or None when final."""
    return menu_hover.second_question(chosen, SUB)


def _menu_loop(page, live, keys, args, nav, view, last, console, warmer):
    """Run the synchronized, GC-frozen front-page frame loop until a pick or `--frames` exit."""
    can_hold = hasattr(live, 'hold') and not page.legacy_windows
    frame = 0
    while True:
        frame += 1
        now = time.monotonic()
        t_work = time.perf_counter()
        # Crisp 22 Hz cadence during the brief 4-column teletype decode, calm 12.5 Hz when settled - each laid on
        # the screen's refresh, a whole number of its refreshes a frame (terminal.ui.refresh).
        period = refresh.laid(0.045 if (now - _PICK_STATE['t']) < chrome_row.DECODE_WINDOW_S else 0.08)
        stand.idle(view, now, now - last)
        last = now
        if console and not args.frames and nav['picked'] < len(PAGE_NAMES):
            spec = loader.HOVER_AHEAD.get(PAGE_NAMES[nav['picked']])
            if (now - _PICK_STATE['t']) >= HOVER_DELAY_S and not _blocking(nav['picked']):
                warmer.maybe_start(spec, PAGE_NAMES[nav['picked']])
        # a frame still waiting for the terminal (`tty_out.Writer`): none composed, the keys read
        if not can_hold or live.flushed():
            shown = compose(args.port, nav['picked'], view, page.size, nav['who'], rate_of(page).label(),
                            args.simulated)
            if can_hold:
                live.hold(True, sync=console, diff=console)
                try:
                    live.update(shown, refresh=True)
                    live.emit(period)
                finally:
                    live.hold(False, sync=console, diff=console)
            else:
                live.update(shown, refresh=True)
            work_s = time.perf_counter() - t_work + (live.writer.took if can_hold else 0.0)
            rate_of(page).tick(now, work_s=work_s, size=(page.width, page.height))
        if args.frames and frame >= args.frames:
            return 0
        leave, moved, typed = paced(keys, max(0.0, period - (time.monotonic() - now)))
        leave = leave or bindings.act_on(FRONT, typed, nav)[0]
        if leave:
            return loader.answer(leave)
        stand.grab(view, keys, moved, time.monotonic())


def _warm_initial_thumb(page, picked):
    """Pre-bake the initial picked entry's 3D thumbnail before frame 0 in `--frames` runs."""
    if not isinstance(picked, int):
        return
    sz = page.size
    tall_w = max(8, sz.height - 4)
    wide_w = min(BOX, max(26, sz.width // 2))
    list_w = max(24, sz.width - (wide_w if bindings.UX['column'] else RAIL) - 6)
    compact = tall_w < 48
    menu_min = (len(LISTED) + len(_GROUP_GAPS) + 5) if compact else (len(LISTED) * 2 + 2)
    topo_h = min(readout_rows(tall_w), max(0, tall_w - menu_min))
    if topo_h >= 5:
        p0 = PAGE_NAMES[picked] if 0 <= picked < len(PAGE_NAMES) else ''
        menu_diagram.warm_for(p0, 0 if p0 in menu_nodes.NO_BOARD_PAGES else 1, list_w, max(3, topo_h - 2))


def main(argv=None, preload=None, warmup_tasks=None, on_warmed=None, retier=None):
    """The page until a choice: its code - 0 to quit, 101 + the entry -
    returned to the loader that runs this page in its own process, or the
    exit code as a script. L moves the pages to the next tier (`terminal.tier`), kept for
    the next run, and tells `retier` its port.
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
                             'picked from, with the view lit - the way back '
                             'from ESC in a view under one')
    args = parser.parse_args(argv)

    page = stage()
    console = page.is_terminal
    began = time.monotonic()
    who = OPEN.get(args.open)
    nav = {'picked': who[0] if who is not None else 0, 'who': who}
    view = stand.fresh(began)
    last = began

    if not console and not args.frames:
        # No terminal to page on: read the choice as a line.
        return _typed_choice(sys.stdin.readline().strip().lower())

    state = preload if preload is not None else loader.fresh()
    menu_link.BROKER['preload'] = state
    if warmup_tasks is None and preload is None and console and not args.frames:
        from terminal import warmup
        warmup_tasks = warmup.cold_tasks(args.port, args.simulated, state)

    stop, linked = threading.Event(), threading.Event()
    broker_thr = learn = link = warm = warmer = None

    def _link_up():
        nonlocal learn, link
        if args.simulated:
            menu_link.BROKER['board'] = False
            learn = threading.Thread(target=menu_link.learn, args=(args.port, True), daemon=True)
            learn.start()
        else:
            link = threading.Thread(target=menu_link.watch_link, args=(args.port, linked), daemon=True)
            link.start()

    def _retier():
        """L: the pages' next tier on its port, kept; the link asked again there, what the last
        port's watcher learns after this not kept."""
        nonlocal linked
        name = tier.next_of(None if args.simulated else tier.of(args.port))
        port = tier.port_of(name)
        with menu_link.BROKER_LOCK:
            linked.set()
            linked = threading.Event()
            menu_link.BROKER.update(board=None, identity=None, said=None)
        args.port, args.simulated = port, False
        tier.keep(name, port)
        if warmer is not None:
            warmer.cancel()
        worlds.let_go()
        menu_nodes.invalidate_capacity()
        if retier is not None:
            retier(port)
        _link_up()
    nav['retier'] = _retier

    def _start_watchers():
        nonlocal broker_thr, warm
        menu_thumbs.reset_stop()
        broker_thr = threading.Thread(target=menu_link.watch_broker, args=(stop,), daemon=True)
        broker_thr.start()
        _link_up()
        warm = threading.Thread(target=stand.warm, args=(None if args.frames else stop,), daemon=True)
        warm.start()
        if preload is None and not args.frames and not any(
                k == 'mesh' for k, _l, _f in (warmup_tasks or ())):
            threading.Thread(target=loader.preload, args=(state,), daemon=True).start()

    if not warmup_tasks:
        _start_watchers()
    if args.frames:
        if warm is not None:
            warm.join()  # the smoke test draws the board, not the wait
        _warm_initial_thumb(page, nav['picked'])
        if learn is not None:
            learn.join()     # and the readout with something to print
        else:
            # A port's readout comes off the link watcher's first probe.
            until = time.monotonic() + menu_link.FIRST_IDENTITY_S
            while (menu_link.BROKER['identity'] is None and menu_link.BROKER['said'] is None
                   and time.monotonic() < until):
                time.sleep(0.05)
    warmer = menu_hover.HoverWarmer(stop, args)

    try:
        with collector.Held(), tty_out.high_res_timer(), curtain(page) as live, Keys(
                console, mouse=True, quits=frozenset(), menus=frozenset()) as keys:
            if warmup_tasks:
                from terminal import warmup
                if not warmup.run_in_curtain(live, keys, page, args.port, warmup_tasks):
                    return 0
                _start_watchers()
                if on_warmed is not None:
                    on_warmed()
                last = view['opened'] = time.monotonic()
            hint_tab(last)
            return _menu_loop(page, live, keys, args, nav, view, last, console, warmer)
    finally:
        stop.set()
        linked.set()
        warmer.cancel()
        menu_thumbs.stop()
        deadline = time.monotonic() + 0.15
        for thr in (link, broker_thr, learn, warm):
            if thr is not None and thr.is_alive():
                thr.join(timeout=max(0.0, deadline - time.monotonic()))
        if preload is None:
            stand.close()


if __name__ == '__main__':
    sys.exit(main())
