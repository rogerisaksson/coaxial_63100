"""Symbolic hardware topology and NAT/EMU/SIM signal-path diagram for the front-page menu.

Draws the live path from Host PC/GPU through the active tier (NAT, EMU Renode, or SIM stand-in)
and RS485 bus to the selected device's STM32H753 nodes, servos, and motors using single-cell glyphs.
"""
from rich.text import Text

from terminal import menu_nodes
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
_R_BR: str = '\u256f'     # rounded bottom-right
_R_BL: str = '\u2570'     # rounded bottom-left
_BLK: str = '\u2588'      # full block torso fill
_SL: str = '\u2571'       # diagonal up-right
_BS: str = '\u2572'       # diagonal down-right
_X: str = '\u2573'        # diagonal cross
_TEE_L: str = '\u251c'    # tee right
_TEE_R: str = '\u2524'    # tee left
_TEE_D: str = '\u252c'    # tee down
_TEE_U: str = '\u2534'    # tee up
_CROSS: str = '\u253c'    # four-way cross
_D_TEE_D: str = '\u2564'  # double-bar tee down
_D_CROSS: str = '\u256a'  # double-bar cross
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


def _humanoid_art(plan: Plan) -> list[list[tuple[str, str]]]:
    """4-row symbolic humanoid figure colouring each limb bus individually (EMU cyan vs SIM amber)."""
    on_emu = frozenset(plan.buses)

    def sty(bus: str) -> str:
        return 'node.emu' if bus in on_emu else 'node.sim'

    bus_row: list[tuple[str, str]] = []
    for idx, bus in enumerate(_ROBOT_BUSES):
        if idx:
            bus_row.append((' ', ''))
        bus_row.append((bus, sty(bus)))
    return [
        [('   ', ''), (_R_TL + _H + _R_TR, sty('AX')), ('    ', ''), ('20x STM32H753', 'name')],
        [('  ', ''), (_R_TL, sty('LA')), (_TEE_R + _BLK + _TEE_L, sty('AX')), (_R_TR, sty('RA')),
         ('   ', ''), ('5x10M RS485', 'label')],
        [('   ', ''), (_V + _BLK + _V, sty('AX')), ('    ', ''), ('20x BLDC SERVOS', 'value')],
        [('   ', ''), (_SL, sty('LL')), (' ', ''), (_BS, sty('RL')), ('    ', '')] + bus_row,
    ]


def _device_art(plan: Plan) -> list[list[tuple[str, str]]]:
    """4-row symbolic silhouette and actuator summary for the selected menu page."""
    main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.name == 'humanoid':
        return _humanoid_art(plan)
    if plan.name == 'quad':
        return [
            [(' ', ''), (_ROTOR, main), (_H + _BS + ' ' + _SL + _H, dim), (_ROTOR, main),
             ('  ', ''), ('4x STM32H753', 'name')],
            [('    ', ''), (_X, main), ('     ', ''), ('4x 63100 BLDC', 'value')],
            [(' ', ''), (_ROTOR, main), (_H + _SL + ' ' + _BS + _H, dim), (_ROTOR, main),
             ('  ', ''), ('4x 16x14 PROP', 'label')],
            [(' QUAD X4  ', dim), ('63V PACK ESC', 'label')],
        ]
    if plan.name == 'helicopter':
        return [
            [(' ', ''), (_D * 3 + _D_TEE_D + _D * 3, main), ('   ', ''), ('1x STM32H753', 'name')],
            [(' ', ''), (_R_TL + _H * 2 + _TEE_U + _H * 2 + _R_TR, dim), (_D + _D_CROSS, main),
             (' ', ''), ('MAIN 63100', 'value')],
            [(' ', ''), (_R_BL + _H * 2 + _TEE_D + _H * 2 + _R_BR, dim), ('   ', ''), ('SWASH + TAIL', 'label')],
            [(' HELI 3D   ', dim), ('COLLECTIVE', 'label')],
        ]
    if plan.name == 'ornithopter':
        return [
            [(' ', ''), (_BS * 2 + ' ' + _V + ' ' + _SL * 2, main), ('  ', ''), ('2x STM32H753', 'name')],
            [('  ', ''), (_H * 2 + _BLK + _H * 2, dim), ('   ', ''), ('FORE + AFT', 'value')],
            [(' ', ''), (_SL * 2 + ' ' + _V + ' ' + _BS * 2, main), ('  ', ''), ('FLAP SERVOS', 'label')],
            [(' ORNI 2X  ', dim), ('63100 DRIVE', 'label')],
        ]
    if plan.name == 'aerobat':
        return [
            [('   ', ''), (_SL + _V + _BS, main), ('    ', ''), ('1x STM32H753', 'name')],
            [(' ', ''), (_D * 3 + _D_CROSS + _D * 3, main), ('  ', ''), ('PROP 63100', 'value')],
            [('   ', ''), (_H + _TEE_U + _H, dim), ('    ', ''), ('AIL/ELV/RUD', 'label')],
            [(' XE AERO  ', dim), ('FIXED WING', 'label')],
        ]
    if plan.total == 0:
        return [
            [(' ', ''), (_TL + _H + 'DAG' + _H + _TR, 'frame.hud'), ('  ', ''), ('HOST TOPOLOGY', 'name')],
            [(' ', ''), (_V + ' MAP ' + _V, 'label'), ('  ', ''), ('0 MCU BOARDS', 'label')],
            [(' ', ''), (_BL + _H + 'DOC' + _H + _BR, 'frame.hud'), ('  ', ''), ('DOCS + CORES', 'label')],
            [(' ATLAS    ', 'label'), ('LOCAL ONLY', 'label')],
        ]
    return [
        [(' ', ''), (_TL + _H + 'H7' + _H + _TR, dim), ('    ', ''), ('1x STM32H753', 'name')],
        [(' ', ''), (_V + '3PH ' + _TEE_L, main), (_H + '>', dim), (_ROTOR, 'value'), (' ', ''), ('3-PH FET + STO', 'label')],
        [(' ', ''), (_BL + _H + 'FOC' + _BR, dim), ('    ', ''), ('63100 BLDC', 'value')],
        [(' BENCH 1  ', dim), ('IMU+ENC+ADC', 'label')],
    ]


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
    return _chain_caption(plan, min(max(24, int(width)), 82))


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True) -> list[Text]:
    """Centred symbolic device and NAT/EMU/SIM signal-path schematic for the topology panel."""
    room = max(24, int(width))
    box_w = min(room, 82)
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

    # Adaptive box widths: full 3-box schematic >= 74 cols, tighter boxes at 54..73 cols.
    wide = box_w >= 74
    host_inner = 15 if wide else 11
    eng_inner = 15 if wide else 13
    w1_len = 5 if wide else 3
    w2_len = 7 if wide else 4

    h1, h2 = _host_lines(plan)
    host_box = [
        _box_top('HOST PC/GPU' if wide else 'PC/GPU', host_inner, 'frame.hud', 'name'),
        _box_row([(' ' + h1[:host_inner - 1], 'label')], host_inner, 'frame.hud'),
        _box_row([(' ' + h2[:host_inner - 1], 'value')], host_inner, 'frame.hud'),
        _box_bot(host_inner, 'frame.hud'),
    ]
    eng_box = _engine_box(plan, eng_inner)
    art = _device_art(plan)
    bus_top, bus_bot = _bus_labels(plan)

    w1_rows: list[list[tuple[str, str]]] = [
        [(' ' * w1_len, '')],
        _wire(w1_len, now, dim, pulse, active=active, offset=0),
        [((' IPC' if wide else 'IPC').center(w1_len), 'label')],
        [(' ' * w1_len, '')],
    ]
    w2_rows: list[list[tuple[str, str]]] = [
        [(bus_top[:w2_len].center(w2_len), main)],
        _wire(w2_len, now, dim, pulse, active=active, offset=2),
        [(bus_bot[:w2_len].center(w2_len), 'label')],
        [(' ' * w2_len, '')],
    ]

    raw_rows: list[Text] = []
    for k in range(4):
        line = Text(no_wrap=True, overflow='ellipsis')
        for seg_group in (host_box[k], w1_rows[k], eng_box[k], w2_rows[k], art[k]):
            for text, sty in seg_group:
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
