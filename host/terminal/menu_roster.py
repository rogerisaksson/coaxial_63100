"""The menu's list: its pages, a row each, greyed while its machine compiles, swept by a light."""
import time

from rich.console import Group
from rich.text import Text

from terminal import compiling
from terminal.compiling import SPIN, SPIN_HZ
from terminal import loader
from terminal import menu_link
from terminal import menu_nodes
from terminal.ui import chrome_row
from terminal.ui.screen import PORT
from machine.rig import hud_locale
from terminal.ui.chrome import KANA, hud_pack

#: The list, second questions and open-back targets come off `terminal.loader.listing()`.
ENTRIES, SUB, OPEN, _PICKS = loader.listing()

#: The list as drawn: the pages, then QUIT on Q (`bindings`' TERMINAL row).
LISTED = ENTRIES + (('Q', 'QUIT', 'leave the terminal'),)

#: Each entry's machine, its page's COMPILED (None for a page that lays none): its row greyed and not chosen while
#: its control system compiles (`terminal.compiling`).
MACHINES = tuple(getattr(page, 'COMPILED', None) for page in loader.pages())
NEEDS = tuple(compiling.needs_of(page) for page in loader.pages())
AHEADS = tuple(getattr(page, 'AHEAD', None) for page in loader.pages())
PAGE_NAMES = tuple(getattr(page, 'NAME', '') for page in loader.pages())
#: The Braille bar scanner's frames.
SWEEP_BAR = chrome_row.SWEEP_BAR

#: The cells the entries' names take at least; the share of a sweep's period the light is on its way down the list.
NAMES_LEAST, SWEEP_SHARE = 18, 0.72
PICK_STATE = {'at': -1, 't': -10.0}


def _compiling(at, now=None):
    """What entry `at`'s row says while its machine or C11/mesh dependency compiles, None when ready."""
    if at >= len(NEEDS):
        return None
    for target in NEEDS[at]:
        said = compiling.said(target, now)
        if said is not None:
            return said
    return None


def _slow(at):
    """Why some of entry `at`'s machine runs in Python on this host, '' where none of it does."""
    return compiling.slow(MACHINES[at]) if at < len(MACHINES) else ''


def spun(at, now):
    """Entry `at`'s spinner at `now` (time.monotonic)."""
    return SPIN[(int(now * SPIN_HZ) + at) % len(SPIN)]

#: Compact menu group separators (after bench tools, humanoid+aircraft, system tools) on shorter terminals.
GROUP_GAPS = frozenset((5, 10, 12))


def _picked_at(picked, now):
    """When the cursor came onto entry `picked`: `now` where it has just moved there, a second ago as the page opens."""
    if PICK_STATE['at'] == -1:
        PICK_STATE['at'], PICK_STATE['t'] = picked, now - 1.0
    elif PICK_STATE['at'] != picked:
        PICK_STATE['at'], PICK_STATE['t'] = picked, now
    return PICK_STATE['t']


def _row(i, since, plan, wide, pages, now, beam_d):
    """Entry `i`'s row, its name in `wide` cells: greyed, what compiles said on it, while its page waits for that; typed
    out from `since`, where the cursor is on it, else None; else lit as the light passes, `beam_d` rows off."""
    key, name, what = LISTED[i]
    kana_raw = pages[name][0] if name in pages else ''
    kana = hud_locale.pad_cells(kana_raw, 12)
    busy = _compiling(i, now)
    if busy is not None:
        return Text.assemble((' ' if since is None else '>', 'greyed'), (spun(i, now), 'value'), ' ',
                             (key, 'greyed'), ('  ', ''), (name.ljust(wide), 'greyed'), (kana, 'greyed'),
                             ' ', menu_nodes.row_rack(plan, picked=False), ('  ' + busy, 'label'))
    slow = _slow(i)
    if since is not None:
        return chrome_row.teletype_pick(SWEEP_BAR[int(now * chrome_row.SWEEP_BAR_HZ) % len(SWEEP_BAR)], key, name, wide,
                                        kana_raw, 12, slow or what.upper(), age=max(0.0, now - since), now=now,
                                        rack=menu_nodes.row_rack(plan, picked=True))
    row = Text('   ')
    chrome_row.sweep_append(row, ((key, 'label'), ('  ', ''), (name.ljust(wide), 'label'), (kana, 'frame.hud')),
                            beam_d, 'menu.scan', 'frame.hud')
    row.append(' ')
    row.append_text(menu_nodes.row_rack(plan, picked=False))
    row.append('  ' + (slow or what.upper()), style='alarm' if slow else 'label')
    return row


def roster_rows(picked, port=PORT, simulated=False, now=None, compact=False):
    """Build the classic left-aligned menu rows (`list[Text]`) and the active page's `Plan`."""
    lines, wide = [Text('')], max(NAMES_LEAST, *(len(name) + 1 for _key, name, _what in LISTED))
    now = time.monotonic() if now is None else now
    since, pages = _picked_at(picked, now), hud_pack()['pages'] or KANA
    sweep_u = (now % chrome_row.MENU_SWEEP_S) / chrome_row.MENU_SWEEP_S
    scan_row = (sweep_u / SWEEP_SHARE) * (len(LISTED) + 3.0) - 1.0 if sweep_u < SWEEP_SHARE else -10.0
    free, has_renode = menu_nodes.capacity(now)
    board = menu_link.BROKER['board']
    active_plan = None
    for i in range(len(LISTED)):
        page_name = PAGE_NAMES[i] if i < len(PAGE_NAMES) else ''
        plan = menu_nodes.plan_of(page_name, port, simulated, board=board, free=free, has_renode=has_renode)
        if i == picked:
            active_plan = plan
        row = _row(i, since if i == picked else None, plan, wide, pages, now, scan_row - i)
        # Cropped, never wrapped: on a narrow tty a wrapped row doubled the
        # list's height and the page scrolled.
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
        if i + 1 < len(LISTED) and (not compact or i in GROUP_GAPS):
            lines.append(Text(''))
    return lines, active_plan, now


def roster(picked, port=PORT, simulated=False, inner_w=80, inner_h=30):
    """The access list, each row wearing its unified Braille node meter."""
    lines, _active_plan, _now = roster_rows(picked, port, simulated)
    return Group(*lines)
