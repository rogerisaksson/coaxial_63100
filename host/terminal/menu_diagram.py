"""Symbolic HOST NODE -> RS485 -> per-node (RENODE/SW/HW) topology and 3D model schematic.

Draws the live signal path from the host controller through the RS485 bus manifold to every
individual STM32H753 node (colour-coded by RENODE, SW, or HW runtime) beside a scaled 3D model.
"""
from rich.text import Text

from terminal import menu_thumbs
from terminal.menu_nodes import Plan

#: Box-drawing and fast-path glyphs (all single-cell, HAS_WIDE=False).
_H: str = '\u2500'        # light horizontal rule
_V: str = '\u2502'        # light vertical rule
_TL: str = '\u250c'       # box top-left
_TR: str = '\u2510'       # box top-right
_BL: str = '\u2514'       # box bottom-left
_BR: str = '\u2518'       # box bottom-right
_D: str = '\u2550'        # double horizontal bus wire
_R_TL: str = '\u256d'     # rounded top-left
_R_TR: str = '\u256e'     # rounded top-right
_SL: str = '\u2571'       # diagonal up-right
_BS: str = '\u2572'       # diagonal down-right
_X: str = '\u2573'        # diagonal cross
_TEE_L: str = '\u251c'    # tee right
_TEE_R: str = '\u2524'    # tee left
_TEE_D: str = '\u252c'    # tee down
_TEE_U: str = '\u2534'    # tee up
_CROSS: str = '\u253c'    # four-way cross
_ROTOR: str = '\u2836'    # 4-dot Braille rotor disc
_PULSE: str = '\u2836'    # centre-aligned Braille packet pulse on the bus wire

#: Real humanoid RS485 bus manifold (`coaxial.simulated.link.SIMULATED_BUSES` order & joints).
_HUMANOID_BUSES: tuple[tuple[str, tuple[str, ...], tuple[str, ...]], ...] = (
    ('LA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
    ('LL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
    ('RL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
    ('RA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
    ('AX', ('PLV', 'WST', 'NCK', 'HED'), ('PL', 'WS', 'NK', 'HD')),
)
_QUAD_NODES: tuple[tuple[str, str], ...] = (('B1', 'FL'), ('B2', 'FR'), ('B3', 'RR'), ('B4', 'RL'))
_ORNI_NODES: tuple[tuple[str, str], ...] = (('B1', 'FORE'), ('B2', 'AFT '))
_CRAFT_PAGES: frozenset[str] = frozenset(('quad', 'helicopter', 'ornithopter', 'aerobat'))


def _tier_palette(plan: Plan) -> tuple[str, str, str, str]:
    """`(main, dim, pulse, badge)` theme styles and header tag for `plan`'s active tier."""
    if plan.total == 0:
        return 'label', 'frame.hud', 'name', 'HOST / LOCAL'
    if plan.mode == 'EMU':
        if plan.emu and plan.sim:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU+SW / HYBRID RS485'
        if plan.emu:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU / RENODE ARM M7'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'EMU->SW / FALLBACK'
    if plan.mode == 'NAT':
        if plan.nat:
            return 'node.nat', 'node.nat.dim', 'node.nat.pulse', 'HW / USB-RS485 LIVE'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'NAT->SW / NO HW PORT'
    return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'SW / NATIVE C11 SIL'


def _node_runtime(plan: Plan, wide: bool) -> tuple[str, str, str]:
    """`(label, style, dim_style)` naming whether a non-humanoid node runs RENODE, HW, or SW."""
    if plan.emu > 0:
        return ('RENODE' if wide else 'EMU'), 'node.emu', 'node.emu.dim'
    if plan.nat > 0:
        return 'HW', 'node.nat', 'node.nat.dim'
    return 'SW', 'node.sim', 'node.sim.dim'


def _host_subtitle(plan: Plan) -> tuple[str, str, str]:
    """`(role_line, controller_line, controller_style)` shown inside the HOST NODE box."""
    role = ('WBC+MuJoCo' if plan.name == 'humanoid'
            else 'AERO+MuJoCo' if plan.name in _CRAFT_PAGES
            else 'ATLAS+MAPS' if plan.total == 0
            else 'MODBUS+CLI')
    if plan.total == 0:
        return role, 'LOCAL ONLY', 'label'
    if plan.mode == 'EMU' and plan.emu and plan.sim:
        sw_buses = max(1, len(_HUMANOID_BUSES) - plan.renodes)
        return role, '%dxM7 + %dxSW' % (plan.renodes, sw_buses), 'node.emu'
    if plan.mode == 'EMU' and plan.emu:
        return role, '%dx ARM C-M7' % plan.renodes, 'node.emu'
    if plan.mode == 'NAT' and plan.nat:
        return role, 'USB-RS485', 'node.nat'
    if plan.mode == 'NAT':
        return role, 'NO HW -> SW', 'node.sim'
    return role, 'NATIVE SIL', 'node.sim'


def _bus_labels(plan: Plan) -> tuple[str, str]:
    """`(top_label, bot_label)` drawn above and below the RS485 stem wire."""
    if plan.total == 0:
        return 'LOCAL', 'FILES'
    if plan.name == 'humanoid':
        return 'RS485', '5x10M'
    if plan.name == 'quad':
        return 'RS485', '4xBUS'
    if plan.name == 'ornithopter':
        return 'RS485', '2xBUS'
    if plan.nat:
        return 'RS485', '10M'
    return 'RS485', 'MODBUS'


def _actuator_footer(plan: Plan) -> str:
    """Short caption centred underneath the right-hand 3D Braille model."""
    if plan.name == 'humanoid':
        return '20x BLDC SERVOS'
    if plan.name == 'quad':
        return '4x 63100 BLDC'
    if plan.name == 'helicopter':
        return 'MAIN + TAIL 63100'
    if plan.name == 'ornithopter':
        return '2x FLAP SERVOS'
    if plan.name == 'aerobat':
        return 'PROP 63100 + CTRL'
    if plan.total == 0:
        return '0 MCU BOARDS'
    return '3-PH 63100 BLDC'


def _box_top(title: str, inner: int, border: str, title_style: str) -> list[tuple[str, str]]:
    """Top border segments of an `inner + 2` wide box with centred `title`."""
    tag = ' ' + title[:max(1, inner - 2)] + ' '
    pad = max(0, inner - len(tag))
    left = pad // 2
    right = pad - left
    return [(_TL + _H * left, border), (tag, title_style), (_H * right + _TR, border)]


def _box_bot(inner: int, border: str) -> list[tuple[str, str]]:
    """Bottom border segments of an `inner + 2` wide box."""
    return [(_BL + _H * inner + _BR, border)]


def _box_row(parts: list[tuple[str, str]], inner: int, border: str) -> list[tuple[str, str]]:
    """Middle row segments padded to `inner` visible cells inside vertical borders."""
    used = sum(len(text) for text, _sty in parts)
    pad = max(0, inner - used)
    out: list[tuple[str, str]] = [(_V, border)]
    out.extend(parts)
    if pad:
        out.append((' ' * pad, ''))
    out.append((_V, border))
    return out


def _pad_segs(segs: list[tuple[str, str]], width: int) -> list[tuple[str, str]]:
    """Right-pad `segs` with plain spaces to exact `width` visible cells."""
    used = sum(len(text) for text, _sty in segs)
    if used < width:
        return segs + [(' ' * (width - used), '')]
    return segs


def _wire(length: int, now: float, wire_style: str, pulse_style: str,
          active: bool = True, offset: int = 0) -> list[tuple[str, str]]:
    """Animated double-line directional bus `====>` of `length` cells with a travelling Braille pulse."""
    span = max(1, length - 1)
    if not active:
        return [(_H * span + '>', wire_style)]
    pos = (int(now * 6.0) + offset) % span
    segs: list[tuple[str, str]] = []
    if pos > 0:
        segs.append((_D * pos, wire_style))
    segs.append((_PULSE, pulse_style))
    if pos + 1 < span:
        segs.append((_D * (span - pos - 1), wire_style))
    segs.append(('>', pulse_style))
    return segs


def _host_node_box(plan: Plan, inner: int, tall: bool) -> list[list[tuple[str, str]]]:
    """4- or 5-row HOST NODE box naming the host PC/wGPU and controller engine."""
    role, ctrl, ctrl_sty = _host_subtitle(plan)
    title = 'HOST NODE' if inner >= 13 else 'HOST'
    rows = [
        _box_top(title, inner, 'frame.hud', 'name'),
        _box_row([(' PC / wGPU'[:inner], 'label')], inner, 'frame.hud'),
        _box_row([(' ' + role[:inner - 1], 'value')], inner, 'frame.hud'),
    ]
    if tall:
        rows.append(_box_row([(' ' + ctrl[:inner - 1], ctrl_sty)], inner, 'frame.hud'))
    rows.append(_box_bot(inner, 'frame.hud'))
    return rows


def _humanoid_branch(bus: str, nodes: tuple[str, ...], on_emu: frozenset[str],
                     wide: bool) -> tuple[list[tuple[str, str]], str]:
    """One RS485 humanoid bus branch showing all 4 STM32H753 nodes and RENODE vs SW runtime."""
    is_emu = bus in on_emu
    sty = 'node.emu' if is_emu else 'node.sim'
    dim_s = 'node.emu.dim' if is_emu else 'node.sim.dim'
    tag = ('RENODE' if wide else 'EMU') if is_emu else 'SW'
    segs: list[tuple[str, str]] = [(_H + ' ', dim_s), (bus, sty), (' ' + _H + ' ' if wide else ' ', dim_s)]
    for idx, node in enumerate(nodes):
        if idx and wide:
            segs.append((_H, dim_s))
        segs.extend([('[', dim_s), (node, sty), (']', dim_s)])
    segs.extend([('  ' if wide else ' ', ''), (tag, sty)])
    return segs, dim_s


def _craft_branch(bus_id: str, node_name: str, plan: Plan, wide: bool) -> tuple[list[tuple[str, str]], str]:
    """One RS485 aircraft motor-node branch showing node chip, rotor disc, and RENODE/SW/HW."""
    tag, sty, dim_s = _node_runtime(plan, wide)
    if wide:
        nm = node_name.ljust(4) if len(node_name.strip()) > 2 else node_name.strip()
        segs: list[tuple[str, str]] = [
            (_H + ' ', dim_s), (bus_id, dim_s), (' ' + _H + ' [ ', dim_s),
            (nm, sty), (' 63100 ]', dim_s),
            (_H * 2 + '> ', dim_s), (_ROTOR, 'value'), ('  ', ''), (tag, sty),
        ]
    else:
        segs = [
            (_H, dim_s), (bus_id, dim_s), (' [', dim_s), (node_name.strip(), sty),
            (']', dim_s), (_H + '>', dim_s), (_ROTOR, 'value'), (' ', ''), (tag, sty),
        ]
    return segs, dim_s


def _manifold_rows(bus_map: dict[int, tuple[list[tuple[str, str]], str]],
                   h_rows: int, mid: int, mid_w: int, spine_sty: str) -> list[list[tuple[str, str]]]:
    """Join RS485 branches on `bus_map` rows with a vertical manifold spine centred at `mid`."""
    first_r, last_r = min(bus_map), max(bus_map)
    out: list[list[tuple[str, str]]] = []
    for r in range(h_rows):
        entry = bus_map.get(r)
        if r == mid and entry is not None:
            glyph = _CROSS
        elif r == mid:
            glyph = _TEE_R
        elif r == first_r:
            glyph = _TL
        elif r == last_r:
            glyph = _BL
        elif entry is not None:
            glyph = _TEE_L
        elif first_r < r < last_r:
            glyph = _V
        else:
            glyph = ' '
        if entry is not None:
            segs, b_sty = entry
            out.append(_pad_segs([(glyph, b_sty)] + segs, mid_w))
        elif glyph != ' ':
            out.append(_pad_segs([(glyph, spine_sty)], mid_w))
        else:
            out.append([(' ' * mid_w, '')])
    return out


def _single_node_rows(plan: Plan, h_rows: int, mid: int, mid_w: int, wide: bool) -> list[list[tuple[str, str]]]:
    """3-row boxed single-node target (bench 63100, heli, aerobat, or 0-MCU local) centred at `mid`."""
    out: list[list[tuple[str, str]]] = [[(' ' * mid_w, '')] for _ in range(h_rows)]
    box_in = 15 if wide else 13
    if plan.total == 0:
        box = [
            _box_top('HOST LOCAL', box_in, 'frame.hud', 'label'),
            _box_row([(' 0 MCU NODES'[:box_in], 'label')], box_in, 'frame.hud'),
            _box_bot(box_in, 'frame.hud'),
        ]
        tail: list[tuple[str, str]] = []
    else:
        tag, sty, dim_s = _node_runtime(plan, wide)
        title = ('MAIN 63100' if plan.name == 'helicopter'
                 else 'PROP 63100' if plan.name == 'aerobat'
                 else 'COAX 63100')
        sub = ' STM32H753 #1' if wide else ' H753 #1'
        box = [
            _box_top(title, box_in, dim_s, sty),
            _box_row([(sub[:box_in], sty)], box_in, dim_s),
            _box_bot(box_in, dim_s),
        ]
        tail = [(_H * 2 + '> ' if wide else _H + '>', dim_s), (_ROTOR, 'value'), ('  ' if wide else ' ', ''), (tag, sty)]
    top = max(0, min(h_rows - 3, mid - 1))
    for i in range(3):
        segs = box[i] + (tail if i == 1 else [])
        out[top + i] = _pad_segs(segs, mid_w)
    return out


def _fanout_rows(plan: Plan, h_rows: int, mid: int, mid_w: int, wide: bool) -> list[list[tuple[str, str]]]:
    """Per-bus / per-node RS485 fan-out rows naming every node and its RENODE / SW / HW runtime."""
    _main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.name == 'humanoid':
        on_emu = frozenset(plan.buses)
        if h_rows >= 9:
            slots = ((0, 3, 6, 9, 12) if h_rows >= 13
                     else (1, 3, 5, 7, 9) if h_rows >= 11
                     else (0, 2, 4, 6, 8))
            bus_map = {slots[i]: _humanoid_branch(b, ln if wide else sn, on_emu, wide)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
        elif h_rows >= 5:
            top = (h_rows - 5) // 2
            bus_map = {top + i: _humanoid_branch(b, ln if wide else sn, on_emu, wide)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
        else:
            bus_map = {i: _humanoid_branch(b, ln if wide else sn, on_emu, wide)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES[:3])}
            ra_emu, ax_emu = 'RA' in on_emu, 'AX' in on_emu
            ra_s, ax_s = ('node.emu' if ra_emu else 'node.sim'), ('node.emu' if ax_emu else 'node.sim')
            bus_map[3] = ([(_H + ' ', dim), ('RA', ra_s), ('(4) ' + ('EMU' if ra_emu else 'SW') + '  ', ra_s),
                           ('AX', ax_s), ('(4) ' + ('EMU' if ax_emu else 'SW'), ax_s)], dim)
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    if plan.name == 'quad':
        slots = ((1, 4, 8, 11) if h_rows >= 13 else (2, 4, 6, 8) if h_rows >= 11 else (1, 3, 5, 7) if h_rows >= 9
                 else (0, 2, 4, 6) if h_rows >= 7 else tuple(range((h_rows - 4) // 2, (h_rows - 4) // 2 + 4)))
        bus_map = {slots[i]: _craft_branch(bid, nm, plan, wide) for i, (bid, nm) in enumerate(_QUAD_NODES)}
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    if plan.name == 'ornithopter':
        off = 3 if h_rows >= 13 else (2 if h_rows >= 7 else 1)
        bus_map = {mid - off: _craft_branch(_ORNI_NODES[0][0], _ORNI_NODES[0][1], plan, wide),
                   mid + off: _craft_branch(_ORNI_NODES[1][0], _ORNI_NODES[1][1], plan, wide)}
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    return _single_node_rows(plan, h_rows, mid, mid_w, wide)


def _fallback_icon(plan: Plan) -> list[list[tuple[str, str]]]:
    """Minimalist 4-row 10-cell hairline icon shown instantly while the 3D thumbnail warms."""
    main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.name == 'humanoid':
        on_emu = frozenset(plan.buses)
        sty = lambda bus: 'node.emu' if bus in on_emu else 'node.sim'
        return [
            [('    ', ''), ('o', sty('AX')), ('     ', '')],
            [('   ', ''), (_SL, sty('LA')), (_CROSS, sty('AX')), (_BS, sty('RA')), ('    ', '')],
            [('    ', ''), (_V, sty('AX')), ('     ', '')],
            [('   ', ''), (_SL, sty('LL')), (' ', ''), (_BS, sty('RL')), ('    ', '')],
        ]
    if plan.name == 'quad':
        return [
            [('  ', ''), (_ROTOR, main), (_BS + ' ' + _SL, dim), (_ROTOR, main), ('   ', '')],
            [('    ', ''), (_X, main), ('     ', '')],
            [('  ', ''), (_ROTOR, main), (_SL + ' ' + _BS, dim), (_ROTOR, main), ('   ', '')],
            [('          ', '')],
        ]
    if plan.name == 'helicopter':
        return [
            [(' ', ''), (_H * 3 + _TEE_D + _H * 3, main), ('  ', '')],
            [('   ', ''), (_R_TL + _TEE_U + _R_TR + _H * 2, dim), (_CROSS, main), (' ', '')],
            [('   ', ''), (_H + _TEE_U + _H, dim), ('    ', '')],
            [('          ', '')],
        ]
    if plan.name == 'ornithopter':
        return [
            [('  ', ''), (_BS, main), (' ', ''), (_V, dim), (' ', ''), (_SL, main), ('   ', '')],
            [('   ', ''), (_H, main), (_CROSS, dim), (_H, main), ('    ', '')],
            [('  ', ''), (_SL, main), (' ', ''), (_V, dim), (' ', ''), (_BS, main), ('   ', '')],
            [('          ', '')],
        ]
    if plan.name == 'aerobat':
        return [
            [('    ', ''), ('^', main), ('     ', '')],
            [(' ', ''), (_H * 3 + _CROSS + _H * 3, main), ('  ', '')],
            [('    ', ''), (_V, dim), ('     ', '')],
            [('   ', ''), (_H + _TEE_U + _H, dim), ('    ', '')],
        ]
    if plan.total == 0:
        return [
            [('    ', ''), ('o', 'name'), ('     ', '')],
            [('   ', ''), (_SL + ' ' + _BS, 'frame.hud'), ('    ', '')],
            [('  ', ''), ('o', 'label'), ('   ', ''), ('o', 'label'), ('   ', '')],
            [('          ', '')],
        ]
    return [
        [('  ', ''), (_TL + _H * 2 + _TR, dim), ('    ', '')],
        [('  ', ''), (_V, dim), ('H7', main), (_TEE_L + _H + '>', dim), (_ROTOR, 'value'), (' ', '')],
        [('  ', ''), (_BL + _H * 2 + _BR, dim), ('    ', '')],
        [('          ', '')],
    ]


def _chain_caption(plan: Plan, box_w: int = 0) -> Text:
    """Single-line end-to-end summary naming HOST NODE -> RS485 -> node runtimes -> actuators."""
    main, _dim, _pulse, _badge = _tier_palette(plan)
    parts: list[tuple[str, str]] = [('HOST NODE', 'name')]
    if plan.total == 0:
        parts.extend([(' -> ', 'frame.hud'), ('HOST MAP & DOCS (0 MCU NODES)', 'label')])
    else:
        bus_top, bus_bot = _bus_labels(plan)
        parts.extend([(' -> ', 'frame.hud'), (bus_top + ' ' + bus_bot, main), (' -> ', 'frame.hud')])
        if plan.mode == 'EMU' and plan.emu and plan.sim:
            parts.extend([('%d RENODE (%s)' % (plan.emu, '+'.join(plan.buses)), 'node.emu'),
                          (' + ', 'label'), ('%d SW' % plan.sim, 'node.sim')])
        elif plan.mode == 'EMU' and plan.emu:
            parts.append(('%d RENODE' % plan.emu, 'node.emu'))
        elif plan.mode == 'NAT' and plan.nat:
            parts.append(('%d HW LIVE' % plan.nat, 'node.nat'))
        elif plan.mode == 'NAT':
            parts.append(('NO HW -> %d SW' % plan.sim, 'node.sim'))
        else:
            parts.append(('%d SW SIL' % plan.sim, 'node.sim'))
        parts.extend([(' -> ', 'frame.hud'), (_actuator_footer(plan), 'value')])
    plain_len = sum(len(t) for t, _s in parts)
    pad = max(0, (box_w - plain_len) // 2) if box_w else 0
    out = Text(' ' * pad, no_wrap=True, overflow='ellipsis')
    for text, sty in parts:
        out.append(text, style=sty)
    return out


def panel_fit(inner_h: int) -> tuple[int, bool, bool]:
    """`(art_h, include_header, blank_gap)` fitting the per-node topology inside `inner_h` rows."""
    if inner_h >= 20:
        return 13, True, True
    if inner_h >= 17:
        return 11, True, True
    if inner_h >= 15:
        return 9, True, True
    if inner_h >= 13:
        return 7, True, True
    if inner_h >= 12:
        return 7, True, False
    if inner_h >= 10:
        return 5, True, False
    if inner_h >= 9:
        return 5, False, False
    if inner_h >= 8:
        return 4, False, False
    return 0, False, False


def _stage_dims(box_w: int, art_h: int = 9) -> tuple[bool, int, int, int, int, int]:
    """`(wide, host_inner, stem_w, mid_w, thumb_w, thumb_h)` scaled to `(box_w, art_h)`."""
    wide = box_w >= 82
    thumb_h = max(4, art_h - 1) if art_h >= 6 else max(4, art_h)
    cap = max(12, thumb_h * 3 + 2)
    if wide:
        tw = min(26 if box_w >= 92 else (22 if box_w >= 87 else 20), cap)
        return True, 13, 7, 39, tw, thumb_h
    return False, 11, 4, 27, min(12, cap), thumb_h


def warm_for(page_name: str, total: int, inner_w: int, inner_h: int) -> None:
    """Synchronously warm the 3D thumbnail matching `(inner_w, inner_h)` for smoke/frame renders."""
    art_h, _hdr, _gap = panel_fit(inner_h)
    if art_h <= 0:
        return
    box_w = min(max(24, int(inner_w)), 96)
    _wide, _hi, _sw, _mw, thumb_w, thumb_h = _stage_dims(box_w, art_h)
    menu_thumbs.warm_sync(menu_thumbs.kind_of(page_name, total), thumb_w, thumb_h)


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    """One-line fallback signal path when terminal height cannot fit the full schematic."""
    _ = now
    return _chain_caption(plan, min(max(24, int(width)), 96))


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True,
                  art_h: int = 9, allow_3d: bool = True) -> list[Text]:
    """Centred HOST NODE -> RS485 -> per-node (RENODE/SW/HW) diagram beside a scaled 3D model."""
    room = max(24, int(width))
    box_w = min(room, 96)
    h_rows = max(4, int(art_h))
    main, dim, pulse, badge = _tier_palette(plan)
    active = plan.total > 0

    rows: list[Text] = []
    if include_header:
        mid_hdr = ' SIGNAL PATH  ' + badge + ' '
        side = max(1, (box_w - len(mid_hdr)) // 2)
        hdr = Text(_H * side + ' SIGNAL PATH  ', style='frame.hud', no_wrap=True, overflow='ellipsis')
        hdr.append(badge, style=main)
        tail = max(0, box_w - side - len(mid_hdr))
        hdr.append(' ' + _H * tail, style='frame.hud')
        rows.append(hdr)

    wide, host_inner, stem_w, mid_w, thumb_w, thumb_h = _stage_dims(box_w, h_rows)
    tall_host = h_rows >= 5
    host_box = _host_node_box(plan, host_inner, tall_host)
    host_h = len(host_box)
    host_w = host_inner + 2
    mid_r = h_rows // 2
    host_top = max(0, min(h_rows - host_h, mid_r - host_h // 2))

    bus_top, bus_bot = _bus_labels(plan)
    fan_rows = _fanout_rows(plan, h_rows, mid_r, mid_w, wide)

    kind = menu_thumbs.kind_of(plan.name, plan.total)
    thumb_rows = (menu_thumbs.frame(kind, thumb_w, thumb_h, now=now, request_warm=True)
                  if allow_3d else None)
    icon_rows = None if thumb_rows is not None else _fallback_icon(plan)
    icon_top = max(0, (thumb_h - 4) // 2)
    footer_lbl = _actuator_footer(plan) if h_rows >= 6 else ''
    right_gap = '  ' if wide else ' '

    raw_rows: list[Text] = []
    for r in range(h_rows):
        line = Text(no_wrap=True, overflow='ellipsis')
        hi = r - host_top
        if 0 <= hi < host_h:
            for text, sty in host_box[hi]:
                line.append(text, style=sty)
        else:
            line.append(' ' * host_w)
        if r == mid_r - 1:
            line.append(bus_top[:stem_w].center(stem_w), style=main)
        elif r == mid_r:
            for text, sty in _wire(stem_w, now, dim, pulse, active=active, offset=0):
                line.append(text, style=sty)
        elif r == mid_r + 1:
            line.append(bus_bot[:stem_w].center(stem_w), style='label')
        else:
            line.append(' ' * stem_w)
        for text, sty in fan_rows[r]:
            line.append(text, style=sty)
        line.append(right_gap)
        if thumb_rows is not None:
            if r < thumb_h:
                line.append_text(thumb_rows[r])
            elif footer_lbl:
                line.append(footer_lbl[:thumb_w].center(thumb_w), style='value')
        elif icon_rows is not None:
            ii = r - icon_top
            if 0 <= ii < 4:
                pad_l = max(0, (thumb_w - 10) // 2)
                line.append(' ' * pad_l)
                for text, sty in icon_rows[ii]:
                    line.append(text, style=sty)
                line.append(' ' * max(0, thumb_w - pad_l - 10))
            elif r == h_rows - 1 and footer_lbl:
                line.append(footer_lbl[:thumb_w].center(thumb_w), style='value')
            else:
                line.append(' ' * thumb_w)
        raw_rows.append(line)

    art_w = max((len(r.plain) for r in raw_rows), default=0)
    art_pad = max(0, (box_w - art_w) // 2)
    for r in raw_rows:
        if art_pad:
            padded = Text(' ' * art_pad, no_wrap=True, overflow='ellipsis')
            padded.append_text(r)
            rows.append(padded)
        else:
            rows.append(r)
    rows.append(_chain_caption(plan, box_w))
    return rows
