"""Front-page Renode vs simulated node plans and unified Braille LED meters for the menu.

Computes each page's board demand and host Renode core capacity without starting any emulator
process, then renders colour-coded Braille LED meters for menu rows, the title band, and the footer.
"""
import importlib
from typing import NamedTuple

from rich.text import Text

#: Fixed cell width of each menu entry's inline Braille node meter (`row_rack`).
ROW_CELLS: int = 5
#: Nodes packed per Braille meter cell (matches one 4-board RS485 limb bus).
GROUP: int = 4

#: Unified 4-level Braille LED meter (1 horizontal dot-pair per node/core, full cell = 4-node bus).
METER_CELLS: tuple[str, ...] = ('', '\u28c0', '\u28e4', '\u28f6', '\u28ff')
#: Full 8-dot Braille block and single-pair dot used in legends, plus idle marker and hairline rule.
METER_FULL: str = '\u28ff'
METER_ONE: str = '\u28c0'
IDLE_GLYPH: str = '-'
RULE_GLYPH: str = '\u2500'
#: The node matrix's and the header's widest, cells; the matrix's column of labels, cells.
MATRIX_MOST, LABEL_W = 96, 11

#: Pages that need no MCU board at all.
NO_BOARD_PAGES: frozenset[str] = frozenset(('', 'atlas', 'quit'))

#: Cached `(valid, free_cores, has_renode)` from `capacity`, refreshed only on invalidation.
_CAP_CACHE: list[int] = [0, 0, 0]
#: Cached `{craft_name: board_count}` read once from `terminal.loader.pages()`.
_CRAFT_CACHE: dict[str, int] = {}
#: Cached `((bus_name, board_count), ...)` for the robot's RS485 buses.
_ROBOT_CACHE: list[tuple[str, int]] = []


class Plan(NamedTuple):
    """Planned node allocation for one menu page on the active tier without launching any Renode."""

    name: str
    total: int
    emu: int
    sim: int
    nat: int
    renodes: int
    free: int
    has_renode: bool
    mode: str
    buses: tuple[str, ...] = ()
    link: str = ''


def _craft_boards() -> dict[str, int]:
    """Board counts for craft pages (`quad`, `helicopter`, `ornithopter`, `aerobat`), cached."""
    if _CRAFT_CACHE:
        return _CRAFT_CACHE
    from terminal import loader
    from terminal.views.quad import craft_hud
    default_n = len(craft_hud.ROTORS)
    for page in loader.pages():
        flight = getattr(page, 'FLIGHT', None)
        if flight is None:
            continue
        flown_mod = importlib.import_module(flight[1])
        rotors = getattr(flown_mod, 'ROTORS', None)
        _CRAFT_CACHE[page.NAME] = len(rotors) if rotors is not None else default_n
    return _CRAFT_CACHE


def _robot_buses() -> tuple[tuple[str, int], ...]:
    """`(bus, boards)` tuples for the robot's RS485 buses in allocation order, cached."""
    if not _ROBOT_CACHE:
        from coaxial.simulated.link import SIMULATED_BUSES
        from terminal import boards
        _ROBOT_CACHE.extend((bus, len(SIMULATED_BUSES[bus][1])) for bus in boards.ORDER)
    return tuple(_ROBOT_CACHE)


def invalidate_capacity() -> None:
    """Clear the cached host capacity so the next menu frame re-probes free cores."""
    _CAP_CACHE[0] = 0


def capacity(now: float | None = None) -> tuple[int, bool]:
    """`(renode_cores, has_renode)` for this host (Windows + SIM reserved), probed once until invalidated."""
    _ = now
    if not _CAP_CACHE[0]:
        from tools.emu import probes
        free = max(0, int(probes.renode_cores()))
        has_renode = probes.find_renode() is not None
        _CAP_CACHE[0], _CAP_CACHE[1], _CAP_CACHE[2] = 1, free, 1 if has_renode else 0
    return _CAP_CACHE[1], bool(_CAP_CACHE[2])


def boards_of(name: str | None) -> int:
    """Total STM32H753 board nodes page `name` needs when opened (0 for non-board pages)."""
    key = name or ''
    if key in NO_BOARD_PAGES:
        return 0
    if key == 'humanoid':
        return sum(count for _bus, count in _robot_buses())
    crafts = _craft_boards()
    if key in crafts:
        return crafts[key]
    return 1


def _emulated(key: str, total: int, free: int, has_renode: bool) -> Plan:
    """The EMU tier's plan of page `key`: as many of its `total` boards on Renodes as `free` cores hold."""
    if not has_renode or free <= 0:
        return Plan(key, total, 0, total, 0, 0, free, has_renode, 'EMU')
    if key == 'humanoid':
        from terminal import boards
        chosen, emu, renodes = boards.renodes_of(free)
        emu = min(total, emu)
        return Plan(key, total, emu, total - emu, 0, renodes, free, has_renode, 'EMU', chosen)
    if key in _craft_boards():
        from tools.emu import probes
        return Plan(key, total, total, 0, 0, len(probes.split(total, free)), free, has_renode, 'EMU')
    return Plan(key, total, 1, 0, 0, 1, free, has_renode, 'EMU')


def plan_of(name: str | None, port: str | None, simulated: bool = False, *,
            board: object = None, free: int | None = None,
            has_renode: bool | None = None) -> Plan:
    """Planned `(emu, sim, nat, renodes)` split for page `name` on `port` without starting Renode."""
    from terminal import tier
    key = name or ''
    mode = 'STAND-IN' if simulated else tier.of(port)
    if free is None or has_renode is None:
        c_free, c_renode = capacity()
        free = c_free if free is None else free
        has_renode = c_renode if has_renode is None else has_renode
    free = max(0, int(free))
    has_renode = bool(has_renode)
    total = boards_of(key)
    if total == 0:
        return Plan(key, 0, 0, 0, 0, 0, free, has_renode, mode)
    if mode == 'EMU':
        return _emulated(key, total, free, has_renode)
    if mode == 'NAT':
        link = 'live' if board is True else ('none' if board in ('emulated', False) else '')
        return Plan(key, total, 0, 0, total, 0, free, has_renode, mode, link=link)
    return Plan(key, total, 0, total, 0, 0, free, has_renode, mode)


def meter(count: int) -> str:
    """Pack `count` nodes or cores into unified Braille LED meter cells (4 per full cell)."""
    if count <= 0:
        return ''
    full, rem = divmod(count, GROUP)
    return (METER_CELLS[GROUP] * full) + METER_CELLS[rem]


def meter_runs(runs: list[tuple[str, int]], space_style: str = '', gap: bool = True) -> Text:
    """Render `(style, count)` runs in the unified Braille meter, optionally spaced between buckets."""
    out = Text(no_wrap=True)
    for style, count in runs:
        if count <= 0:
            continue
        if gap and out.plain:
            out.append(' ', style=space_style)
        out.append(meter(count), style=style)
    return out


def row_rack(plan: Plan, picked: bool = False) -> Text:
    """Fixed `ROW_CELLS`-wide unified Braille LED meter for one menu row: EMU cyan, SIM amber, NAT blue."""
    sfx = '.pick' if picked else ''
    pad_style = 'menu.pick' if picked else ''
    out = Text(no_wrap=True)
    if plan.total == 0:
        out.append(' ' * ROW_CELLS, style=pad_style)
        return out
    if plan.emu:
        out.append(meter(plan.emu), style='node.emu' + sfx)
    if plan.nat:
        out.append(meter(plan.nat), style='node.nat' + sfx)
    if plan.sim:
        out.append(meter(plan.sim), style='node.sim' + sfx)
    left = ROW_CELLS - len(out.plain)
    if left > 0:
        out.append(' ' * left, style=pad_style)
    elif left < 0:
        out.truncate(ROW_CELLS)
    return out


def _band_software(plan, out):
    """The band where nothing can be emulated: the stand-ins alone."""
    if not plan.sim:
        return out
    out.append(' ', style='bar.dim')
    out.append(meter(plan.sim), style='node.sim.bar')
    out.append(' ', style='bar.dim')
    return out


def _band_emulated(plan, out):
    """The band of an emulated rack: the boards emulated, the room left for more, the stand-ins."""
    if not plan.has_renode or plan.free <= 0:
        return _band_software(plan, out)
    used = min(plan.emu, plan.free)
    idle = max(0, plan.free - used)
    out.append(' ', style='bar.dim')
    out.append_text(meter_runs([('node.emu.bar', used), ('node.cap.bar', idle),
                                ('node.sim.bar', plan.sim)], space_style='bar.dim', gap=True))
    out.append(' ', style='bar.dim')
    return out


def band_rack(plan: Plan) -> Text:
    """Compact unified Braille meter of planned nodes and host capacity for the title band."""
    out = Text(no_wrap=True)
    if plan.mode == 'EMU':
        return _band_emulated(plan, out)
    if plan.mode == 'NAT' and plan.nat:
        out.append(' ', style='bar.dim')
        out.append(meter(plan.nat), style='node.nat.bar')
        out.append(' ', style='bar.dim')
        return out
    if plan.sim:
        out.append(' ', style='bar.dim')
        out.append(meter(plan.sim), style='node.sim.bar')
        out.append(' ', style='bar.dim')
    return out


def _status_tag(plan: Plan) -> tuple[str, str]:
    """Short status words and theme style naming the selected page's node split."""
    if plan.total == 0:
        return 'NO BOARD', 'label'
    if plan.emu and plan.sim:
        return 'RENODE + SIM', 'node.emu'
    if plan.emu:
        return 'RENODE', 'node.emu'
    if plan.nat:
        tag = 'BOARD LIVE' if plan.link == 'live' else ('NO BOARD' if plan.link == 'none' else 'HW')
        return tag, 'node.nat'
    if plan.mode == 'EMU' and not plan.has_renode:
        return 'SIM FALLBACK', 'node.sim'
    return ('STAND-IN' if plan.mode == 'STAND-IN' else 'SIM'), 'node.sim'


def _key_rule(box_w: int) -> Text:
    """The centred hairline separator, `box_w` cells, with the unified Braille meter's colour key in its middle."""
    key_parts: list[tuple[str, str]] = [
        (' NODE MATRIX  ', 'frame.hud'),
        (METER_FULL, 'node.emu'), (' RENODE  ', 'label'),
        (METER_FULL, 'node.sim'), (' SW  ', 'label'),
        (METER_FULL, 'node.nat'), (' HW  ', 'label'),
        (METER_ONE, 'node.cap'), (' CAP ', 'label'),
    ]
    key_len = sum(len(t) for t, _s in key_parts)
    side = max(1, (box_w - key_len) // 2)
    hdr = Text(RULE_GLYPH * side, style='frame.hud', no_wrap=True, overflow='ellipsis')
    for text, sty in key_parts:
        hdr.append(text, style=sty)
    tail = max(0, box_w - side - key_len)
    if tail:
        hdr.append(RULE_GLYPH * tail, style='frame.hud')
    return hdr


def _capacity_tag(plan: Plan) -> tuple[str, str]:
    """The words and theme style at the host capacity row's end: the tier, or the Renode this host lacks."""
    if plan.mode == 'EMU':
        return ('EMU CAP', 'node.emu') if plan.has_renode else ('NO RENODE', 'node.sim')
    if plan.mode == 'NAT':
        return 'NAT TIER', 'node.nat'
    return plan.mode + ' TIER', 'node.sim'


def allocation_lines(plan: Plan, width: int, headline: str = '') -> list[Text]:
    """Three-line host capacity and selected-page unified Braille node matrix for the topology panel."""
    room = max(24, int(width))
    box_w = min(room, MATRIX_MOST)

    # Label column + right status column leave `bar_room` cells for the aligned Braille meters.
    lbl_w = LABEL_W
    status_txt, status_sty = _status_tag(plan)
    cap_tag, cap_sty = _capacity_tag(plan)
    tag_w = max(len(status_txt), len(cap_tag)) + 2
    bar_room = max(8, box_w - lbl_w - 2 - tag_w)

    # Line 2: Host Renode core capacity in the unified Braille meter.
    cap_row = Text(no_wrap=True, overflow='ellipsis')
    cap_row.append('HOST CAP'.ljust(lbl_w) + '  ', style='label')
    bar = _host_bar(plan)
    cap_row.append_text(bar)
    gap = max(2, bar_room - len(bar.plain) + 2)
    cap_row.append(' ' * gap)
    cap_row.append(cap_tag, style=cap_sty)

    # Line 3: Selected page's board array in the exact same Braille meter scale.
    short = (headline or plan.name or 'PAGE').split()[0][:lbl_w].upper()
    page_row = Text(no_wrap=True, overflow='ellipsis')
    page_row.append(short.ljust(lbl_w) + '  ', style='name')
    if plan.total == 0:
        pbar = Text(IDLE_GLYPH, style='label')
    else:
        pbar = meter_runs([('node.emu', plan.emu), ('node.nat', plan.nat), ('node.sim', plan.sim)], gap=True)
    page_row.append_text(pbar)
    pgap = max(2, bar_room - len(pbar.plain) + 2)
    page_row.append(' ' * pgap)
    page_row.append(status_txt, style=status_sty)

    return [_key_rule(box_w), cap_row, page_row]


def _host_bar(plan: Plan) -> Text:
    """Host Renode core capacity bar shared by the matrix and unified topology header."""
    if plan.mode == 'EMU' and plan.has_renode and plan.free > 0:
        used = min(plan.emu, plan.free)
        idle = max(0, plan.free - used)
        return meter_runs([('node.emu', used), ('node.cap', idle)], gap=True)
    if plan.free > 0:
        return meter_runs([('node.cap', plan.free)], gap=False)
    return Text(IDLE_GLYPH, style='label')


def _tier_chip(plan: Plan) -> list[tuple[str, str]]:
    """Main-page masthead chip (`chip.emu` / `chip.sim` / `chip.nat` / `chip.stand` / `chip.tree`) + note."""
    if plan.total == 0:
        return [(' TREE ', 'chip.tree'), (' LOCAL', 'label')]
    if plan.mode == 'STAND-IN':
        return [(' STAND-IN ', 'chip.stand'), (' SIMULATED', 'label')]
    if plan.mode == 'EMU':
        emulated = ' HYBRID RS485' if plan.sim else ' RENODE M7'
        return [(' EMU ', 'chip.emu'), (emulated if plan.emu else ' SW FALLBACK', 'label')]
    if plan.mode != 'NAT':
        return [(' SIM ', 'chip.sim'), (' NATIVE SIL', 'label')]
    if plan.link == 'live':
        return [(' NAT ', 'chip.nat'), (' ', ''), (' LIVE ', 'chip.live')]
    if plan.link == 'none':
        return [(' NAT ', 'chip.nat'), (' ', ''), ('NO BOARD', 'label')]
    return [(' NAT ', 'chip.nat'), (' USB-RS485', 'label')]


def header_lines(plan: Plan, width: int, headline: str = '') -> list[Text]:
    """Unified two-row telemetry bar and hairline matching the front page's masthead chips and palette."""
    room = max(24, int(width))
    box_w = min(room, MATRIX_MOST)
    short = (headline or plan.name or 'PAGE').split()[0][:10].upper()
    pbar = (Text(IDLE_GLYPH, style='label') if plan.total == 0
            else meter_runs([('node.emu', plan.emu), ('node.nat', plan.nat), ('node.sim', plan.sim)], gap=True))
    hbar = _host_bar(plan)

    left = Text(no_wrap=True, overflow='ellipsis')
    left.append(short + ' ', style='name')
    left.append_text(pbar)
    left.append('  \u2502  ', style='frame.hud')
    left.append('HOST ', style='label')
    left.append_text(hbar)

    right = Text(no_wrap=True, overflow='ellipsis')
    for text, sty in _tier_chip(plan):
        right.append(text, style=sty)

    key_wide: list[tuple[str, str]] = [
        (METER_FULL, 'node.emu'), (' RENODE  ', 'label'),
        (METER_FULL, 'node.sim'), (' SW  ', 'label'),
        (METER_FULL, 'node.nat'), (' HW  ', 'label'),
        (METER_ONE, 'node.cap'), (' CAP', 'label'),
    ]
    key_tight: list[tuple[str, str]] = [
        (METER_FULL, 'node.emu'), (' RENODE ', 'label'),
        (METER_FULL, 'node.sim'), (' SW ', 'label'),
        (METER_FULL, 'node.nat'), (' HW', 'label'),
    ]
    key_parts = key_wide if len(left.plain) + len(right.plain) + 31 <= box_w else key_tight
    mid = Text(no_wrap=True, overflow='ellipsis')
    for text, sty in key_parts:
        mid.append(text, style=sty)

    row = Text(no_wrap=True, overflow='ellipsis')
    spare = box_w - len(left.plain) - len(mid.plain) - len(right.plain)
    if spare >= 4:
        g1 = spare // 2
        g2 = spare - g1
        row.append_text(left)
        row.append(' ' * g1)
        row.append_text(mid)
        row.append(' ' * g2)
        row.append_text(right)
    else:
        # Narrow tty fallback: page + host on left, tier chip flush right.
        gap = max(2, box_w - len(left.plain) - len(right.plain))
        row.append_text(left)
        row.append(' ' * gap)
        row.append_text(right)

    rule = Text(RULE_GLYPH * box_w, style='frame.hud', no_wrap=True, overflow='ellipsis')
    return [row, rule]


def bezel_title(plan: Plan, width: int, headline: str = '') -> Text:
    """Single-line telemetry title embedded directly into the NODE TOPOLOGY panel's top border."""
    room = max(24, int(width))
    short = (headline or plan.name or 'PAGE').split()[0][:11].upper()
    pbar = (Text(IDLE_GLYPH, style='label') if plan.total == 0
            else meter_runs([('node.emu', plan.emu), ('node.nat', plan.nat), ('node.sim', plan.sim)], gap=True))
    hbar = _host_bar(plan)

    out = Text(no_wrap=True, overflow='ellipsis')
    out.append(' NODE TOPOLOGY ', style='name')
    out.append(RULE_GLYPH + ' ', style='frame.hud')
    out.append(short + ' ', style='name')
    out.append_text(pbar)
    out.append(' \u2502 ', style='frame.hud')
    out.append('HOST ', style='label')
    out.append_text(hbar)

    parts = _tier_chip(plan)
    chip = parts[0]
    extra = parts[2] if len(parts) >= 3 else None
    key_full: list[tuple[str, str]] = [
        (' \u2502 ', 'frame.hud'),
        (METER_FULL, 'node.emu'), (' RENODE ', 'label'),
        (METER_FULL, 'node.sim'), (' SW ', 'label'),
        (METER_FULL, 'node.nat'), (' HW ', 'label'),
        (METER_ONE, 'node.cap'), (' CAP', 'label'),
    ]
    key_short: list[tuple[str, str]] = [
        (' \u2502 ', 'frame.hud'),
        (METER_FULL, 'node.emu'), (' RENODE ', 'label'),
        (METER_FULL, 'node.sim'), (' SW ', 'label'),
        (METER_FULL, 'node.nat'), (' HW', 'label'),
    ]
    chip_len = len(chip[0]) + (len(extra[0]) + 1 if extra else 0) + 3
    if len(out.plain) + sum(len(t) for t, _s in key_full) + chip_len <= room:
        for text, sty in key_full:
            out.append(text, style=sty)
    elif len(out.plain) + sum(len(t) for t, _s in key_short) + chip_len <= room:
        for text, sty in key_short:
            out.append(text, style=sty)
    out.append('  ')
    out.append(chip[0], style=chip[1])
    if extra is not None:
        out.append(' ')
        out.append(extra[0], style=extra[1])
    out.append(' ')
    return out
