#!/usr/bin/env python3
"""The main terminal page: the page chooser, 3D hardware readout, and node topology."""
import argparse
import sys
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.panel import Panel
from rich.text import Text

from machine.rig import links
from terminal import code_loaded
from terminal import compiling
from terminal import fusta_link
from terminal import loader
from terminal import menu_diagram
from terminal import menu_hover
from terminal import menu_link
from terminal import menu_nodes
from terminal import menu_watch
from terminal import readout
from terminal import stand
from terminal.ui import bindings, crt_fx, phosphor, refresh, screen as _screen, tty_out
from terminal.ui.laid import Laid
from terminal.ui.console import Keys
from terminal.ui.marquee import Marquee
from terminal.ui.rate import rate_of
from terminal.ui.screen import ENTER_KEYS, PORT, paced
from machine.process import collector
from terminal.ui.chrome import Chrome
from terminal.ui.stage import curtain, stage
from terminal.ui.taskbar import RAIL, bar_of, footer, help_panel, hint_tab, rail
from terminal.menu_roster import ENTRIES, GROUP_GAPS, LISTED, NEEDS, OPEN, PAGE_NAMES, PICK_STATE, SUB, roster_rows

_screen.CHATTER = False     # the boot bar replaced the scroll

#: Teletype sweep speed (chars/s), menu hover pre-warm debounce (s).
TELETYPE_CPS = 280.0
HOVER_DELAY_S = menu_hover.HOVER_DELAY_S


def topology_panel(plan, headline, inner_w, panel_h, now):
    """Dedicated rounded panel framing the 3D per-node diagram with top and bottom bezel telemetry."""
    inner_h = max(3, panel_h - 2)
    art_h = menu_diagram.panel_fit(inner_h)
    if art_h > 0:
        body_lines = menu_diagram.diagram_lines(plan, inner_w, now=now, include_header=False,
                                                art_h=art_h, include_caption=False, centre=False)
    else:
        body_lines = [menu_diagram.compact_line(plan, inner_w, now=now)]
    return Panel(Align.center(Group(*body_lines), vertical='middle'),
                 box=box.HEAVY, title=menu_nodes.bezel_title(plan, inner_w, headline=headline),
                 title_align='left', subtitle=menu_diagram.bezel_subtitle(plan), subtitle_align='center',
                 border_style='frame.hud', padding=(0, 1), expand=True)


def asking(sub):
    """An entry's second question: the same quiet rows, only the pick lit."""
    return menu_hover.asking(sub, ENTRIES, SUB)


#: The turntable's box: this many columns of the page, and the drawing
#: fills the box's inside, so a zoom past 1.0 clips into the frame;
#: BOX_LEAST columns on a narrow one.
BOX, BOX_LEAST = 58, 26
#: The page's rows from which the list keeps an empty line between every two entries.
ROOMY_ROWS = 58
#: The help panel's columns where the page's size is not told.
HELP_COLS = 150
#: The masthead's rows over the page's body, and the fewest the body is laid in.
MAST_ROWS, BODY_LEAST = 1, 8
#: The list's rows past its entries': its frame's two, and two its corners' marks stand on.
LIST_OVER = 4


def body_rows(full_h, foot_rows):
    """The rows between the masthead and the foot: the help up takes its own off the list and the topology."""
    return max(BODY_LEAST, full_h - MAST_ROWS - foot_rows)


def readout_rows(tall):
    """Rows of the right column the readout takes, frame included."""
    return menu_hover.readout_rows(tall)


def _board_column(view, wide, above, below, rate, now):
    """The right column, two boxes: the model turning above, and under it the readout - what the board says it is,
    printed as a console of the era printed it (terminal/readout.py)."""
    border = crt_fx.frame_style('frame', now, phosphor.profile())
    corner = (' ' + rate) if rate else ''
    column = Laid()
    column.split_column(
        Laid(Panel(Chrome(Align(Marquee(stand.turntable(view, wide - 2, above)),
                                align='center', vertical='middle'),
                          'COAXIAL 63100', tags=False, corner=corner, now=now),
                     title=Text(' COAXIAL 63100 ', style='name'),
                     title_align='left', box=box.HEAVY, border_style=border,
                     padding=(0, 0), expand=True), name='model'),
        Laid(Panel(readout.draw(view['readout'], menu_link.BROKER.get('identity'), wide - 4,
                                  below - 2, note=menu_link.BROKER.get('said'),
                                  preload=menu_link.BROKER.get('preload')),
                     title=Text(' READOUT ', style='name'),
                     title_align='left', box=box.HEAVY, border_style=border,
                     padding=(0, 1), expand=True), name='readout',
               size=below))
    return column


def _foot(who, dlg, width, air=None):
    """The page's keys, the help over them while `?` has it up, `width` cells: what to draw, and its rows."""
    now = time.monotonic()
    keys, help = bar_of(bindings.shown(FRONT, {'who': who, 'fusta': dlg, 'air': air}), now)
    panel, rows = help_panel(*help, width=width) if help else (None, 0)
    bar = footer(keys, now=now)
    return (Group(panel, bar) if panel is not None else bar), bar.row_count + rows


def compose(port, picked, view, size=None, who=None, rate='', simulated=False, *, fusta=None, dlg=None):
    """The front page drawn: the masthead, the list over the picked page's topology, the board's column, the keys."""
    full_w, full_h = (size.width, size.height) if size else (100, 24)
    foot, foot_rows = _foot(who, dlg, size.width if size else HELP_COLS, view.get('air'))
    tall = body_rows(full_h, foot_rows)
    # The stand never outgrows the menu: at most BOX columns, at most half the
    # terminal - on a small tty the board shrinks, the list does not.
    wide = min(BOX, max(BOX_LEAST, full_w // 2))
    below = readout_rows(tall)
    now_m = time.monotonic()
    view.setdefault('readout', readout.fresh(now_m))
    # The column is every page's side column: folded to the rail on Tab (`bindings.UX`), drawn only out.
    shown = bindings.UX['column']
    side = Laid(_board_column(view, wide, max(6, tall - below), below, rate, now_m) if shown else rail(), name='board',
                size=wide if shown else RAIL)
    list_w = max(24, full_w - (wide if shown else RAIL) - 4)
    picked_name = PAGE_NAMES[picked] if 0 <= picked < len(PAGE_NAMES) else None
    rows, active_plan, now_m = roster_rows(picked, port, simulated, now=now_m, compact=tall < ROOMY_ROWS)
    body_view = (fusta_link.draw_dialog(dlg) if dlg is not None
                 else (asking(who) if who is not None else Group(*rows)))
    left_col = Panel(Chrome(body_view, 'COAXIAL 63100', lock=False),
                     box=box.HEAVY, title=Text(' MAIN TERMINAL ACCESS ', style='name'),
                     title_align='left', border_style='frame.hud', padding=(0, 1), expand=True)
    menu_min = len(rows) + LIST_OVER
    if active_plan is not None and tall >= menu_min + 5:
        topo_h = min(below, tall - menu_min)
        menu_panel, left_col = left_col, Laid()
        left_col.split_column(
            Laid(menu_panel, name='access'),
            Laid(topology_panel(active_plan, LISTED[picked][1], list_w, topo_h, now_m),
                 name='topology', size=topo_h))
    body = Laid()
    body.split_row(Laid(left_col, name='list'), side)

    whole = Laid()
    whole.split_column(
        Laid(menu_link.masthead(port, simulated, page=picked_name, fusta=fusta), size=MAST_ROWS),
        Laid(body, name='body'),
        Laid(foot, size=foot_rows))
    return whole


#: The cursor's steps.
_STEPS = {'up': -1, 'down': 1}


def _waits(at):
    """What entry `at`'s page asks for that is not here yet (`compiling.busy`)."""
    return [target for target in (NEEDS[at] if at < len(NEEDS) else ()) if compiling.busy(target)]


def chosen(nav, at):
    """The page at `at` chosen: its code, its second question opened (`nav['who']`), or QUIT's 'quit'."""
    if at == len(ENTRIES):
        return 'quit'
    waits = _waits(at)
    for target in waits:
        compiling.sooner(target)
    if waits:
        nav['picked'] = at
        return None
    nav['picked'], nav['who'] = at, _second_question(loader.FIRST + at)
    return None if nav['who'] else loader.FIRST + at


def _open_fusta(nav):
    """Open the FuSta Ethernet IP chooser dialog from the front page."""
    if nav.get('who') is None:
        nav['fusta'] = fusta_link.open_dialog()


def _menu_take(nav, key, _now):
    """Route keys through the FuSta IP dialog or second-question modal before page shortcuts."""
    dlg = nav.get('fusta')
    if dlg is not None and fusta_link.act_dialog(dlg, key, nav.get('set_fusta')):
        nav['fusta'] = None
    if dlg is not None:
        return None
    if nav.get('who') is None:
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


#: The front page's keys (`terminal.ui.bindings`) on `nav` (`{'picked', 'who', 'fusta'}`).
ROWS = (
    ('PAGES', 'UP DOWN', 'the cursor up, down', (('UP DOWN', 'NAVIGATE'),),
     dict.fromkeys(_STEPS, lambda nav, key, _now: nav.update(picked=(nav['picked'] + _STEPS[key]) % len(LISTED)))),
    ('PAGES', 'ENTER', 'the page under the cursor', (('ENTER', 'SELECT'),),
     dict.fromkeys(ENTER_KEYS, lambda nav, _key, _now: chosen(nav, nav['picked']))),
    ('PAGES', 'A LETTER / 1-%d' % len(ENTRIES), 'a page by letter or by place',
     ((lambda nav: ' '.join(o[0] for o in (SUB[nav['who'][0]][1] if nav['who'] else ENTRIES)),
       lambda nav: None if nav.get('fusta') else 'DIRECT'),),
     {**{key: lambda nav, key, _now: chosen(nav, int(key) - 1) for key in '123456789'[:len(ENTRIES)]},
      **{letter: lambda nav, key, _now: chosen(nav, [e[0].lower() for e in ENTRIES].index(key.lower()))
         for entry in ENTRIES for letter in (entry[0].lower(), entry[0].upper())}}),
    ('PAGES', 'ESC', 'out of a second question', (('ESC', lambda nav: 'BACK' if nav['who'] or nav.get('fusta') else None),),
     {'\x1b': lambda nav, _key, _now: nav.update(who=None)}),
    ('PAGES', 'F', "the mouse the turntable's, or the terminal's",
     (('F', lambda nav: None if nav['who'] or nav.get('fusta') else 'MOUSE'),), {}),
    ('PAGES', 'L', 'the boards the pages run on: SIM, EMU, NAT, kept for the next run',
     (('L', lambda nav: None if nav.get('who') or nav.get('fusta') else 'LINK'),),
     dict.fromkeys('lL', lambda nav, _key, _now: nav['retier']())),
    ('PAGES', 'N', 'the far radio heard, or silent, kept for the next run',
     (('N', lambda nav: 'RADIO' if nav.get('air') and not nav.get('who') and not nav.get('fusta') else None),),
     dict.fromkeys('nN', lambda nav, _key, _now: nav.get('air') and nav['air'].muted())),
    ('PAGES', 'I', 'FuSta controller Ethernet IP (localhost or saved list)',
     (('I', lambda nav: None if nav.get('who') or nav.get('fusta') else 'FUSTA IP'),),
     dict.fromkeys('iI', lambda nav, _key, _now: _open_fusta(nav))),
)
FRONT = bindings.page(ROWS, take=_menu_take)


def _typed_choice(line):
    """The chooser's answer to a line typed with no terminal to page on."""
    return menu_hover.typed_choice(line, ENTRIES, SUB)


def _second_question(chosen):
    """The second question an exit code opens - (entry, first option) - or None when final."""
    return menu_hover.second_question(chosen, SUB)


#: The front page's frame, s, laid onto the monitor's refresh: ~22 Hz, at which the topology's 90 angles roll smoothly.
FRAME_S = 0.045


def _hovered(nav, now, warmer):
    """The page the cursor has rested on for HOVER_DELAY_S made ready ahead by `warmer`, unless it waits for a compile."""
    at = nav['picked']
    if at < len(PAGE_NAMES) and (now - PICK_STATE['t']) >= HOVER_DELAY_S and not _waits(at):
        warmer.maybe_start(loader.HOVER_AHEAD.get(PAGE_NAMES[at]), PAGE_NAMES[at])


def _shown(live, shown, held, console, period):
    """`shown` on the terminal, whole where it can be `held`, its beat told; the s its writer took."""
    if not held:
        live.update(shown, refresh=True)
        return 0.0
    live.hold(True, sync=console, diff=console)
    try:
        live.update(shown, refresh=True)
        live.emit(period)
    finally:
        live.hold(False, sync=console, diff=console)
    return live.writer.took


def _menu_loop(page, live, keys, args, nav, view, last, *, console, watch):
    """Run the synchronized, GC-frozen front-page frame loop until a pick or `--frames` exit."""
    can_hold = hasattr(live, 'hold') and not page.legacy_windows
    frame = 0
    while True:
        frame += 1
        now = time.monotonic()
        t_work = time.perf_counter()
        period = refresh.laid(FRAME_S)
        stand.idle(view, now, now - last)
        last = now
        if console and not args.frames:
            _hovered(nav, now, watch.warmer)
        # a frame still waiting for the terminal (`tty_out.Writer`): none composed, the keys read
        if not can_hold or live.flushed():
            shown = compose(args.port, nav['picked'], view, page.size, nav['who'], rate_of(page).label(),
                            args.simulated, fusta=args.fusta, dlg=nav.get('fusta'))
            took = _shown(live, shown, can_hold, console, period)
            rate_of(page).tick(now, work_s=time.perf_counter() - t_work + took, size=(page.width, page.height))
        if args.frames and frame >= args.frames:
            return 0
        leave, moved, typed = paced(keys, max(0.0, period - (time.monotonic() - now)))
        leave = leave or bindings.act_on(FRONT, typed, nav)[0]
        if leave:
            return loader.answer(leave)
        if watch.again.is_set():
            return code_loaded.AGAIN
        stand.grab(view, keys, moved, time.monotonic())


def _warm_initial_thumb(page, picked):
    """Pre-bake the initial picked entry's 3D thumbnail before frame 0 in `--frames` runs."""
    if not isinstance(picked, int):
        return
    sz = page.size
    tall_w = body_rows(sz.height, _foot(None, None, sz.width)[1])
    wide_w = min(BOX, max(BOX_LEAST, sz.width // 2))
    list_w = max(24, sz.width - (wide_w if bindings.UX['column'] else RAIL) - 4)
    compact = tall_w < ROOMY_ROWS
    menu_min = (len(LISTED) + len(GROUP_GAPS) + 1 if compact else len(LISTED) * 2) + LIST_OVER
    topo_h = min(readout_rows(tall_w), max(0, tall_w - menu_min))
    if topo_h >= 5:
        p0 = PAGE_NAMES[picked] if 0 <= picked < len(PAGE_NAMES) else ''
        menu_diagram.warm_for(p0, 0 if p0 in menu_nodes.NO_BOARD_PAGES else 1, list_w, max(3, topo_h - 2))


def _parse_args(argv):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--fusta', default=None)
    parser.add_argument('--frames', type=int, default=0, help='draw N frames and exit 0')
    parser.add_argument('--simulated', action='store_true', help='stand-in mode without probing')
    parser.add_argument('--open', choices=sorted(OPEN), default=None, help='open on a second question')
    args = parser.parse_args(argv)
    if args.fusta is None:
        args.fusta = links.LOCALHOST if args.frames else fusta_link.current()
    return args


def _beside(args, preload, warmup_tasks, moved, hosted):
    """What runs beside the page, none of it started: (the cold start's tasks, looked for where a terminal's page is given
    neither them nor a model's `preload`; the `menu_watch.Watch`, L and the FuSta dialog telling `moved`, `hosted`)."""
    state = preload if preload is not None else loader.fresh()
    menu_link.BROKER['preload'] = state
    alone = preload is None and not args.frames
    if warmup_tasks is None and alone:
        from terminal import cold
        warmup_tasks = cold.tasks(args.port, args.simulated, state)
    reads = alone and not any(k == 'mesh' for k, _l, _f in (warmup_tasks or ()))
    return warmup_tasks, menu_watch.Watch(args, state, reads, moved=moved, hosted=hosted)


def _warm_told(watch, on_warmed, view):
    """The warmup done: the watch begun, its asker told, the menu's clock begun anew."""
    watch.start()
    if on_warmed is not None:
        on_warmed()
    began = view['opened'] = time.monotonic()
    return began


def _curtained(live, keys, page, port, tasks):
    """The warmup run behind the menu's curtain: whether it came to its end."""
    from terminal import warmup
    return warmup.run_in_curtain(live, keys, page, port, tasks)


def main(argv=None, preload=None, warmup_tasks=None, on_warmed=None, retier=None, refusta=None, air=None):
    """The front page chooser until a selection or Q quit."""
    args = _parse_args(argv)

    page = stage()
    console = page.is_terminal
    began = time.monotonic()
    who = OPEN.get(args.open)
    nav = {'picked': who[0] if who is not None else 0, 'who': who, 'fusta': None}
    view = {**stand.fresh(began), 'air': air}

    if not console and not args.frames:
        # No terminal to page on: read the choice as a line.
        return _typed_choice(sys.stdin.readline().strip().lower())

    warmup_tasks, watch = _beside(args, preload, warmup_tasks, retier, refusta)
    nav.update(retier=watch.retier, set_fusta=watch.refusta, air=air)
    if not warmup_tasks:
        watch.start()
    if args.frames:
        watch.built()        # the smoke test draws the board, not the wait
        _warm_initial_thumb(page, nav['picked'])
        watch.told()         # and the readout with something to print

    try:
        with collector.Held(), tty_out.high_res_timer(), curtain(page) as live, Keys(
                console, mouse=True, quits=frozenset(), menus=frozenset()) as keys:
            if warmup_tasks and not _curtained(live, keys, page, args.port, warmup_tasks):
                return 0
            if warmup_tasks:
                began = _warm_told(watch, on_warmed, view)
            hint_tab(began)
            return _menu_loop(page, live, keys, args, nav, view, began, console=console, watch=watch)
    finally:
        watch.end()
        if preload is None:
            stand.close()


if __name__ == '__main__':
    sys.exit(main())
