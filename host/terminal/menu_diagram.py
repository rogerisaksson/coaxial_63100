"""Symbolic hardware topology and NAT/EMU/SIM signal-path diagram for the front-page menu.

Draws the live path from Host PC/GPU through the active tier (NAT, EMU Renode, or SIM stand-in)
and RS485 bus to the selected device's STM32H753 nodes, servos, and motors using single-cell glyphs.
"""
from rich.text import Text

from terminal import menu_nodes, menu_thumbs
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
_TEE_D: str = '\u252c'    # tee down
_TEE_U: str = '\u2534'    # tee up
_CROSS: str = '\u253c'    # four-way cross
_ROTOR: str = '\u2836'    # 4-dot Braille rotor disc
_PULSE: str = '\u2836'    # centre-aligned Braille packet pulse on the bus wire

#: Humanoid RS485 bus labels in display order for the silhouette bus footer.
_ROBOT_BUSES: tuple[str, ...] = ('LA', 'LL', 'RL', 'RA', 'AX')

#: Single-board bench pages driving one STM32H753 inverter on bench or hardware.
_CRAFT_PAGES: frozenset[str] = frozenset(('quad', 'helicopter', 'ornithopter', 'aerobat'))


def _tier_palette(plan: Plan) -> tuple[str, str, str, str]:
    """`(main, dim, pulse, badge)` theme styles and header tag for `plan`'s active tier."""
    if plan.total == 0:
        return 'label', 'frame.hud', 'name', 'HOST / LOCAL'
    if plan.mode == 'EMU':
        if plan.emu and plan.sim:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU+SIM / HYBRID BUS'
        if plan.emu:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU / RENODE ARM M7'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'EMU->SIM / FALLBACK'
    if plan.mode == 'NAT':
        if plan.nat:
            return 'node.nat', 'node.nat.dim', 'node.nat.pulse', 'NAT / USB-RS485 LIVE'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'NAT->SIM / NO BOARD'
    return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'SIM / NATIVE C11 SIL'


def _host_lines(plan: Plan) -> tuple[str, str]:
    """Two short content strings naming the host controller and GPU work for `plan.name`."""
    if plan.name == 'humanoid':
        return 'WBC + MuJoCo', 'wGPU  BRAILLE'
    if plan.name in _CRAFT_PAGES:
        return 'AERO + MuJoCo', 'wGPU  BRAILLE'
    if plan.total == 0:
        return 'ATLAS + MAPS', 'DOCS  NO MCU'
    return 'MODBUS + CLI', 'wGPU  CONSOLE'


def _bus_labels(plan: Plan) -> tuple[str, str]:
    """`(top_label, bot_label)` drawn above and below the RS485 bus wire."""
    if plan.total == 0:
        return 'LOCAL', 'FILES'
    if plan.name == 'humanoid':
        return '5x10M', 'RS485'
    if plan.name == 'quad':
        return '4xBUS', 'RS485'
    if plan.name == 'ornithopter':
        return '2xBUS', 'RS485'
    if plan.nat:
        return 'RS485', '10M'
    return 'RS485', 'MODBUS'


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


def _engine_box(plan: Plan, inner: int) -> list[list[tuple[str, str]]]:
    """4-row Stage 2 box showing the active NAT / EMU / SIM engine and unified Braille node meter."""
    main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.total == 0:
        return [
            _box_top('HOST LOCAL', inner, 'frame.hud', 'label'),
            _box_row([(' TOPOLOGY', 'label')], inner, 'frame.hud'),
            _box_row([(' 0 MCU NODES', 'label')], inner, 'frame.hud'),
            _box_bot(inner, 'frame.hud'),
        ]
    if plan.mode == 'EMU' and plan.emu and plan.sim:
        m_emu = menu_nodes.meter(plan.emu).ljust(5)
        m_sim = menu_nodes.meter(plan.sim).ljust(5)
        r1 = [(' ', ''), (m_emu, 'node.emu'), (' EMU M7', 'node.emu')]
        r2 = [(' ', ''), (m_sim, 'node.sim'), (' SIM SIL', 'node.sim')]
        return [
            _box_top('RENODE+SIL', inner, dim, main),
            _box_row(r1, inner, dim),
            _box_row(r2, inner, dim),
            _box_bot(inner, dim),
        ]
    if plan.mode == 'EMU' and plan.emu:
        sub = ' %dx ARM C-M7' % plan.renodes
        m_parts = [(' ', ''), (menu_nodes.meter(plan.emu).ljust(5), 'node.emu'), (' EMU', 'node.emu')]
        return [
            _box_top('RENODE M7', inner, dim, main),
            _box_row([(sub[:inner], 'value')], inner, dim),
            _box_row(m_parts, inner, dim),
            _box_bot(inner, dim),
        ]
    if plan.mode == 'NAT' and plan.nat:
        m_parts = [(' ', ''), (menu_nodes.meter(plan.nat).ljust(5), 'node.nat'), (' LIVE', 'node.nat')]
        return [
            _box_top('NAT LINK', inner, dim, main),
            _box_row([(' USB-RS485 TX', 'name')], inner, dim),
            _box_row(m_parts, inner, dim),
            _box_bot(inner, dim),
        ]
    if plan.mode == 'NAT':
        m_parts = [(' ', ''), (menu_nodes.meter(plan.sim).ljust(5), 'node.sim'), (' SIL', 'node.sim')]
        return [
            _box_top('NAT->SIL', inner, dim, main),
            _box_row([(' NO BOARD PORT', 'label')], inner, dim),
            _box_row(m_parts, inner, dim),
            _box_bot(inner, dim),
        ]
    title = 'EMU->SIL' if plan.mode == 'EMU' else 'NATIVE SIL'
    m_parts = [(' ', ''), (menu_nodes.meter(plan.sim).ljust(5), 'node.sim'), (' SIM', 'node.sim')]
    return [
        _box_top(title, inner, dim, main),
        _box_row([(' HOST C11/PY', 'label')], inner, dim),
        _box_row(m_parts, inner, dim),
        _box_bot(inner, dim),
    ]


def _device_specs(plan: Plan) -> list[list[tuple[str, str]]]:
    """4-row right-hand actuator and bus summary for the selected menu page."""
    if plan.name == 'humanoid':
        on_emu = frozenset(plan.buses)
        bus_row: list[tuple[str, str]] = []
        for idx, bus in enumerate(_ROBOT_BUSES):
            if idx:
                bus_row.append((' ', ''))
            bus_row.append((bus, 'node.emu' if bus in on_emu else 'node.sim'))
        return [
            [('20x STM32H753', 'name')],
            [('5x10M RS485', 'label')],
            [('20x BLDC SERVOS', 'value')],
            bus_row,
        ]
    if plan.name == 'quad':
        return [[('4x STM32H753', 'name')], [('4x 63100 BLDC', 'value')],
                [('4x 16x14 PROP', 'label')], [('63V PACK ESC', 'label')]]
    if plan.name == 'helicopter':
        return [[('1x STM32H753', 'name')], [('MAIN 63100', 'value')],
                [('SWASH + TAIL', 'label')], [('COLLECTIVE', 'label')]]
    if plan.name == 'ornithopter':
        return [[('2x STM32H753', 'name')], [('FORE + AFT', 'value')],
                [('FLAP SERVOS', 'label')], [('63100 DRIVE', 'label')]]
    if plan.name == 'aerobat':
        return [[('1x STM32H753', 'name')], [('PROP 63100', 'value')],
                [('AIL/ELV/RUD', 'label')], [('FIXED WING', 'label')]]
    if plan.total == 0:
        return [[('HOST TOPOLOGY', 'name')], [('0 MCU BOARDS', 'label')],
                [('DOCS + CORES', 'label')], [('LOCAL ONLY', 'label')]]
    return [[('1x STM32H753', 'name')], [('3-PH FET + STO', 'label')],
            [('63100 BLDC', 'value')], [('IMU+ENC+ADC', 'label')]]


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


def panel_fit(inner_h: int) -> tuple[int, bool, bool]:
    """`(art_h, include_header, blank_gap)` fitting the topology diagram inside `inner_h` rows."""
    if inner_h >= 16:
        return 8, True, True
    if inner_h >= 14:
        return 7, True, True
    if inner_h >= 12:
        return 6, True, True
    if inner_h >= 11:
        return 6, True, False
    if inner_h >= 10:
        return 5, True, False
    if inner_h >= 9:
        return 5, False, False
    if inner_h >= 8:
        return 4, False, False
    return 0, False, False


def _stage_dims(box_w: int, art_h: int = 7) -> tuple[int, int, int, int, int]:
    """`(host_inner, eng_inner, w1_len, w2_len, thumb_w)` scaled to `box_w` and `art_h`."""
    cap = max(12, art_h * 3 + 2)
    if box_w >= 82:
        return 15, 15, 5, 7, min(20, cap)
    if box_w >= 70:
        return 13, 15, 4, 6, min(16, cap)
    return 11, 13, 3, 4, min(12, cap)


def warm_for(page_name: str, total: int, inner_w: int, inner_h: int) -> None:
    """Synchronously warm the 3D thumbnail matching `(inner_w, inner_h)` for smoke/frame renders."""
    art_h, _hdr, _gap = panel_fit(inner_h)
    if art_h <= 0:
        return
    box_w = min(max(24, int(inner_w)), 88)
    thumb_w = _stage_dims(box_w, art_h)[4]
    menu_thumbs.warm_sync(menu_thumbs.kind_of(page_name, total), thumb_w, art_h)


def _chain_caption(plan: Plan, box_w: int = 0) -> Text:
    """Single-line end-to-end chain naming PC/GPU -> tier engine -> RS485 -> nodes -> actuators."""
    main, _dim, _pulse, _badge = _tier_palette(plan)
    parts: list[tuple[str, str]] = [('PC/GPU', 'name')]
    if plan.total == 0:
        parts.extend([(' -> ', 'frame.hud'), ('HOST MAP & DOCS (NO MCU LINK)', 'label')])
    else:
        parts.append((' -> ', 'frame.hud'))
        if plan.mode == 'EMU' and plan.emu and plan.sim:
            parts.extend([('%d RENODE (%s)' % (plan.renodes, '+'.join(plan.buses)), 'node.emu'),
                          (' + ', 'label'), ('%d SIL' % plan.sim, 'node.sim')])
        elif plan.mode == 'EMU' and plan.emu:
            parts.append(('RENODE %dx M7' % plan.renodes, 'node.emu'))
        elif plan.mode == 'NAT' and plan.nat:
            parts.append(('USB/RS485 LIVE', 'node.nat'))
        elif plan.mode == 'NAT':
            parts.append(('NO BOARD -> SIL', 'node.sim'))
        else:
            parts.append(('NATIVE C11 SIL', 'node.sim'))
        bus_top, bus_bot = _bus_labels(plan)
        parts.extend([(' -> ', 'frame.hud'),
                      (bus_top + ' ' + bus_bot if bus_top != bus_bot else bus_top, main),
                      (' -> ', 'frame.hud'), ('%dx H753' % plan.total, 'name'), (' -> ', 'frame.hud')])
        tail = ('BLDC SERVOS' if plan.name == 'humanoid'
                else '63100 MOTORS' if plan.name in _CRAFT_PAGES
                else '3-PH BLDC MOTOR')
        parts.append((tail, 'value'))
    plain_len = sum(len(t) for t, _s in parts)
    pad = max(0, (box_w - plain_len) // 2) if box_w else 0
    out = Text(' ' * pad, no_wrap=True, overflow='ellipsis')
    for text, sty in parts:
        out.append(text, style=sty)
    return out


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    """One-line fallback signal path when terminal height cannot fit the full schematic."""
    _ = now
    return _chain_caption(plan, min(max(24, int(width)), 88))


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True,
                  art_h: int = 4, allow_3d: bool = True) -> list[Text]:
    """Centred signal-path schematic pairing host/bus boxes with a scaled-down 3D Braille model."""
    room = max(24, int(width))
    box_w = min(room, 88)
    h_rows = max(4, int(art_h))
    main, dim, pulse, badge = _tier_palette(plan)
    active = plan.total > 0

    rows: list[Text] = []
    if include_header:
        mid = ' SIGNAL PATH  ' + badge + ' '
        side = max(1, (box_w - len(mid)) // 2)
        hdr = Text(_H * side + ' SIGNAL PATH  ', style='frame.hud', no_wrap=True, overflow='ellipsis')
        hdr.append(badge, style=main)
        tail = max(0, box_w - side - len(mid))
        hdr.append(' ' + _H * tail, style='frame.hud')
        rows.append(hdr)

    host_inner, eng_inner, w1_len, w2_len, thumb_w = _stage_dims(box_w, h_rows)
    wide_title = host_inner >= 15

    h1, h2 = _host_lines(plan)
    host_box = [
        _box_top('HOST PC/GPU' if wide_title else 'PC/GPU', host_inner, 'frame.hud', 'name'),
        _box_row([(' ' + h1[:host_inner - 1], 'label')], host_inner, 'frame.hud'),
        _box_row([(' ' + h2[:host_inner - 1], 'value')], host_inner, 'frame.hud'),
        _box_bot(host_inner, 'frame.hud'),
    ]
    eng_box = _engine_box(plan, eng_inner)
    specs = _device_specs(plan)
    bus_top, bus_bot = _bus_labels(plan)

    w1_rows: list[list[tuple[str, str]]] = [
        [(' ' * w1_len, '')],
        _wire(w1_len, now, dim, pulse, active=active, offset=0),
        [((' IPC' if wide_title else 'IPC').center(w1_len), 'label')],
        [(' ' * w1_len, '')],
    ]
    w2_rows: list[list[tuple[str, str]]] = [
        [(bus_top[:w2_len].center(w2_len), main)],
        _wire(w2_len, now, dim, pulse, active=active, offset=2),
        [(bus_bot[:w2_len].center(w2_len), 'label')],
        [(' ' * w2_len, '')],
    ]

    kind = menu_thumbs.kind_of(plan.name, plan.total)
    thumb_rows = (menu_thumbs.frame(kind, thumb_w, h_rows, now=now, request_warm=True)
                  if allow_3d else None)
    icon_rows = None if thumb_rows is not None else _fallback_icon(plan)

    left_w = (host_inner + 2) + w1_len + (eng_inner + 2) + w2_len
    pad_top = (h_rows - 4) // 2
    raw_rows: list[Text] = []
    for k in range(h_rows):
        line = Text(no_wrap=True, overflow='ellipsis')
        bi = k - pad_top
        if 0 <= bi < 4:
            for seg_group in (host_box[bi], w1_rows[bi], eng_box[bi], w2_rows[bi]):
                for text, sty in seg_group:
                    line.append(text, style=sty)
        else:
            line.append(' ' * left_w)
        if thumb_rows is not None:
            line.append(' ')
            line.append_text(thumb_rows[k])
            line.append('  ')
        elif icon_rows is not None and 0 <= bi < 4:
            for text, sty in icon_rows[bi]:
                line.append(text, style=sty)
        else:
            line.append('          ')
        if 0 <= bi < 4:
            for text, sty in specs[bi]:
                line.append(text, style=sty)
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
