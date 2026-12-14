"""Front-page Renode vs simulated node plans and glowing LED rack graphics for the menu.

Computes each page's board demand and host Renode core capacity without starting any emulator
process, then renders colour-coded LED racks for menu rows, the title band, and the menu footer.
"""
import importlib
import time
from typing import NamedTuple

from rich.text import Text

#: Seconds between host free-core probes (`capacity`), keeping menu frames free of file I/O.
CAPACITY_EVERY_S: float = 2.0
#: Fixed cell width of each menu entry's inline LED node rack (`row_rack`).
ROW_CELLS: int = 5
#: Nodes per visual group in the allocation matrix (matches one 4-board RS485 limb bus).
GROUP: int = 4
#: Maximum combined slots drawn as individual pips in the title band before Braille quad packing.
BAND_PIP_MAX: int = 10

#: Semantic hardware glyphs (all ASCII escapes; colour carries the tier meaning via `theme.py`).
EMU_GLYPH: str = '\u25c6'      # solid diamond: STM32H753 board on Renode (matches humanoid_column)
SIM_GLYPH: str = '\u25a3'      # framed square chip: host-simulated (SIL / stand-in) board
CAP_GLYPH: str = '\u25c7'      # hollow diamond: spare host Renode core slot
NAT_GLYPH: str = '\u25c6'      # solid diamond (blue): physical board on serial port
IDLE_GLYPH: str = '\u00b7'     # middle dot: no board needed (SYSTEM ATLAS)
RULE_GLYPH: str = '\u2500'     # box-drawing hairline for the allocation header
#: Symmetric 2x2 Braille quad clusters packing 1..4 LEDs into one terminal cell (one dot a node).
QUAD_CELLS: tuple[str, ...] = ('', '\u2802', '\u2812', '\u2816', '\u2836')

#: Pages that need no MCU board at all.
NO_BOARD_PAGES: frozenset[str] = frozenset(('', 'atlas', 'quit'))

#: Cached `(timestamp, free_cores, has_renode)` from `capacity`.
_CAP_CACHE: list[float] = [-CAPACITY_EVERY_S, 0.0, 0.0]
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


def _craft_boards() -> dict[str, int]:
    """Board counts for craft pages (`quad`, `helicopter`, `ornithopter`, `aerobat`), cached."""
    if not _CRAFT_CACHE:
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


def capacity(now: float | None = None) -> tuple[int, bool]:
    """`(free_cores, has_renode)` for this host, cached for `CAPACITY_EVERY_S` seconds."""
    at = time.monotonic() if now is None else now
    if at - _CAP_CACHE[0] >= CAPACITY_EVERY_S:
        from tools.emu import probes
        free = max(0, int(probes.free_cores()))
        has_renode = probes.find_renode() is not None
        _CAP_CACHE[0], _CAP_CACHE[1], _CAP_CACHE[2] = at, float(free), 1.0 if has_renode else 0.0
    return int(_CAP_CACHE[1]), bool(_CAP_CACHE[2])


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
        if not has_renode or free <= 0:
            return Plan(key, total, 0, total, 0, 0, free, has_renode, mode)
        if key == 'humanoid':
            from terminal import boards
            bus_sizes = dict(_robot_buses())
            chosen = boards.granted(free)
            emu = min(total, sum(bus_sizes[b] for b in chosen))
            return Plan(key, total, emu, total - emu, 0, len(chosen), free, has_renode, mode)
        crafts = _craft_boards()
        if key in crafts:
            from tools.emu import probes
            renodes = len(probes.split(total, free))
            return Plan(key, total, total, 0, 0, renodes, free, has_renode, mode)
        return Plan(key, total, 1, 0, 0, 1, free, has_renode, mode)
    if mode == 'NAT' and total == 1 and board is True:
        return Plan(key, 1, 0, 0, 1, 0, free, has_renode, mode)
    return Plan(key, total, 0, total, 0, 0, free, has_renode, mode)


def _quads(count: int) -> str:
    """Pack `count` LEDs into 2x2 Braille quad cells (four dots per cell, remainder in one cell)."""
    if count <= 0:
        return ''
    full, rem = divmod(count, 4)
    return (QUAD_CELLS[4] * full) + QUAD_CELLS[rem]


def _grouped_runs(runs: list[tuple[str, str, int]], group: int = GROUP,
                  space_style: str = '') -> Text:
    """Render `(glyph, style, count)` runs as individual glyphs with a space every `group` slots."""
    out = Text(no_wrap=True)
    pos = 0
    for glyph, style, count in runs:
        for _ in range(count):
            if pos and pos % group == 0:
                out.append(' ', style=space_style)
            out.append(glyph, style=style)
            pos += 1
    return out


def _quad_runs(runs: list[tuple[str, int]], space_style: str = '') -> Text:
    """Render `(style, count)` runs as packed 4-LED Braille quads separated between distinct buckets."""
    out = Text(no_wrap=True)
    for style, count in runs:
        if count <= 0:
            continue
        if out.plain:
            out.append(' ', style=space_style)
        out.append(_quads(count), style=style)
    return out


def row_rack(plan: Plan, picked: bool = False) -> Text:
    """Fixed `ROW_CELLS`-wide inline LED rack for one menu row: EMU teal, SIM yellow, NAT blue."""
    sfx = '.pick' if picked else ''
    pad_style = 'menu.pick' if picked else ''
    out = Text(no_wrap=True)
    if plan.total == 0:
        out.append(' ' * ROW_CELLS, style=pad_style)
        return out
    if plan.total <= 4:
        if plan.emu:
            out.append(EMU_GLYPH * plan.emu, style='node.emu' + sfx)
        if plan.nat:
            out.append(NAT_GLYPH * plan.nat, style='node.nat' + sfx)
        if plan.sim:
            out.append(SIM_GLYPH * plan.sim, style='node.sim' + sfx)
    else:
        if plan.emu:
            out.append(_quads(plan.emu), style='node.emu' + sfx)
        if plan.nat:
            out.append(_quads(plan.nat), style='node.nat' + sfx)
        if plan.sim:
            out.append(_quads(plan.sim), style='node.sim' + sfx)
    left = ROW_CELLS - len(out.plain)
    if left > 0:
        out.append(' ' * left, style=pad_style)
    return out


def band_rack(plan: Plan) -> Text:
    """Compact colour-coded node and host-capacity graphic for the front page's title band."""
    out = Text(no_wrap=True)
    if plan.mode == 'EMU':
        if not plan.has_renode or plan.free <= 0:
            if not plan.sim:
                return out
            out.append(' ', style='bar.dim')
            glyphs = SIM_GLYPH * plan.sim if plan.sim <= 8 else _quads(plan.sim)
            out.append(glyphs, style='node.sim.bar')
            out.append(' ', style='bar.dim')
            return out
        used = min(plan.emu, plan.free)
        idle = max(0, plan.free - used)
        out.append(' ', style='bar.dim')
        if plan.free + plan.sim <= BAND_PIP_MAX:
            if used:
                out.append(EMU_GLYPH * used, style='node.emu.bar')
            if idle:
                out.append(CAP_GLYPH * idle, style='node.cap.bar')
            if plan.sim:
                out.append(' ', style='bar.dim')
                out.append(SIM_GLYPH * plan.sim, style='node.sim.bar')
        else:
            if used:
                out.append(_quads(used), style='node.emu.bar')
            if idle:
                out.append(_quads(idle), style='node.cap.bar')
            if plan.sim:
                out.append(' ', style='bar.dim')
                out.append(_quads(plan.sim), style='node.sim.bar')
        out.append(' ', style='bar.dim')
        return out
    if plan.mode == 'NAT' and plan.nat:
        out.append(' ', style='bar.dim')
        out.append(NAT_GLYPH * plan.nat, style='node.nat.bar')
        out.append(' ', style='bar.dim')
        return out
    if plan.sim:
        out.append(' ', style='bar.dim')
        glyphs = SIM_GLYPH * plan.sim if plan.sim <= 8 else _quads(plan.sim)
        out.append(glyphs, style='node.sim.bar')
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
        return 'BOARD', 'node.nat'
    if plan.mode == 'EMU' and not plan.has_renode:
        return 'SIM FALLBACK', 'node.sim'
    return 'SIM', 'node.sim'


def _grouped_width(slots: int) -> int:
    """Display cells needed by `slots` individual glyphs grouped in `GROUP`s."""
    return 0 if slots <= 0 else slots + (slots - 1) // GROUP


def allocation_lines(plan: Plan, width: int, headline: str = '') -> list[Text]:
    """Three-line host capacity and selected-page node matrix for the bottom of the menu panel."""
    room = max(24, int(width))
    # Line 1: hairline separator with colour-coded hardware key.
    hdr = Text(no_wrap=True, overflow='ellipsis')
    hdr.append('   ' + RULE_GLYPH * 2 + ' NODE MATRIX ' + RULE_GLYPH * 2 + ' ', style='frame.hud')
    hdr.append(EMU_GLYPH, style='node.emu')
    hdr.append(' EMU  ', style='label')
    hdr.append(SIM_GLYPH, style='node.sim')
    hdr.append(' SIM  ', style='label')
    hdr.append(CAP_GLYPH, style='node.cap')
    hdr.append(' CAP ', style='label')
    tail = max(0, room - len(hdr.plain) - 1)
    if tail:
        hdr.append(RULE_GLYPH * tail, style='frame.hud')

    # Label column + right status column leave `bar_room` cells for the aligned node bars.
    lbl_w = 10
    status_txt, status_sty = _status_tag(plan)
    cap_tag = ('EMU CAP' if plan.mode == 'EMU' and plan.has_renode
               else 'NO RENODE' if plan.mode == 'EMU'
               else plan.mode + ' TIER')
    tag_w = max(len(status_txt), len(cap_tag)) + 2
    bar_room = max(8, room - 3 - lbl_w - 2 - tag_w)
    use_quads = (_grouped_width(plan.free) > bar_room or _grouped_width(plan.total) > bar_room)

    # Line 2: Host Renode core capacity bar (lit cores claimed by EMU + spare capacity sockets).
    cap_row = Text(no_wrap=True, overflow='ellipsis')
    cap_row.append('   ' + 'HOST CAP'.ljust(lbl_w) + '  ', style='label')
    if plan.mode == 'EMU' and plan.has_renode and plan.free > 0:
        used = min(plan.emu, plan.free)
        idle = max(0, plan.free - used)
        if use_quads:
            bar = _quad_runs([('node.emu', used), ('node.cap', idle)])
        else:
            bar = _grouped_runs([(EMU_GLYPH, 'node.emu', used), (CAP_GLYPH, 'node.cap', idle)])
    elif plan.free > 0:
        if use_quads:
            bar = _quad_runs([('node.cap', plan.free)])
        else:
            bar = _grouped_runs([(CAP_GLYPH, 'node.cap', plan.free)])
    else:
        bar = Text(IDLE_GLYPH, style='label')
    cap_row.append_text(bar)
    gap = max(2, bar_room - len(bar.plain) + 2)
    cap_row.append(' ' * gap)
    cap_row.append(cap_tag, style='node.emu' if plan.mode == 'EMU' and plan.has_renode else 'label')

    # Line 3: Selected page's full board/node array aligned vertically under HOST CAP.
    short = (headline or plan.name or 'PAGE').split()[0][:lbl_w].upper()
    page_row = Text(no_wrap=True, overflow='ellipsis')
    page_row.append('   ' + short.ljust(lbl_w) + '  ', style='name')
    if plan.total == 0:
        pbar = Text(IDLE_GLYPH, style='label')
    elif use_quads:
        pbar = _quad_runs([('node.emu', plan.emu), ('node.nat', plan.nat), ('node.sim', plan.sim)])
    else:
        pbar = _grouped_runs([(EMU_GLYPH, 'node.emu', plan.emu),
                              (NAT_GLYPH, 'node.nat', plan.nat),
                              (SIM_GLYPH, 'node.sim', plan.sim)])
    page_row.append_text(pbar)
    pgap = max(2, bar_room - len(pbar.plain) + 2)
    page_row.append(' ' * pgap)
    page_row.append(status_txt, style=status_sty)

    return [hdr, cap_row, page_row]
