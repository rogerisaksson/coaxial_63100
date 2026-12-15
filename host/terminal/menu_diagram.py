"""Symbolic HOST NODE -> RS485 -> per-node (RENODE/SW/HW) topology and 3D model schematic.

Draws the live signal path from the host controller through the RS485 bus manifold to every
individual STM32H753 node (colour-coded by RENODE, SW, or HW runtime) beside a scaled 3D model.
"""
from rich.text import Text

from terminal import menu_thumbs
from terminal.compiling import SPIN, SPIN_HZ
from terminal.menu_nodes import Plan

#: Box-drawing and fast-path glyphs (all single-cell, HAS_WIDE=False).
_H: str = '\u2500'        # light horizontal rule
_V: str = '\u2502'        # light vertical rule
_TL: str = '\u250c'       # box top-left
_TR: str = '\u2510'       # box top-right
_BL: str = '\u2514'       # box bottom-left
_BR: str = '\u2518'       # box bottom-right
_D: str = '\u2550'        # double horizontal bus wire
_TEE_L: str = '\u251c'    # tee right
_TEE_R: str = '\u2524'    # tee left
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
        badge = ('HW / USB-RS485 LIVE' if plan.link == 'live'
                 else 'HW / USB-RS485 (NO BOARD)' if plan.link == 'none'
                 else 'HW / USB-RS485')
        return 'node.nat', 'node.nat.dim', 'node.nat.pulse', badge
    if plan.mode == 'STAND-IN':
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'STAND-IN / SIMULATED'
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
    if plan.mode == 'EMU':
        return role, 'SW FALLBACK', 'node.sim'
    if plan.mode == 'NAT':
        return role, 'USB-RS485', 'node.nat'
    if plan.mode == 'STAND-IN':
        return role, 'STAND-IN', 'node.sim'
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


def _arrow_pad(segs: list[tuple[str, str]], width: int, wire_sty: str, gap: bool = True) -> list[tuple[str, str]]:
    """Extend `segs` with a block-diagram arrow flush to column `width`."""
    rem = width - sum(len(text) for text, _sty in segs)
    if rem <= 0:
        return segs
    if rem == 1:
        return segs + [('>', wire_sty)]
    return segs + [((' ' if gap else '') + _H * (rem - (2 if gap else 1)) + '>', wire_sty)]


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
        _box_row([(' ' + role[:inner - 1], 'label')], inner, 'frame.hud'),
    ]
    if tall:
        rows.append(_box_row([(' ' + ctrl[:inner - 1], ctrl_sty)], inner, 'frame.hud'))
    rows.append(_box_bot(inner, 'frame.hud'))
    return rows


def _humanoid_branch(bus: str, nodes: tuple[str, ...], on_emu: frozenset[str],
                     wide: bool, is_hw: bool = False) -> tuple[list[tuple[str, str]], str]:
    """One RS485 humanoid bus branch showing all 4 STM32H753 nodes and RENODE, HW, or SW runtime."""
    if is_hw:
        sty, dim_s, tag = 'node.nat', 'node.nat.dim', 'HW'
    elif bus in on_emu:
        sty, dim_s, tag = 'node.emu', 'node.emu.dim', ('RENODE' if wide else 'EMU')
    else:
        sty, dim_s, tag = 'node.sim', 'node.sim.dim', 'SW'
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
            (nm, sty), (' 63100 ] ', dim_s), (_H + ' ', dim_s), (_ROTOR, sty), ('  ', ''), (tag, sty),
        ]
    else:
        segs = [
            (_H, dim_s), (bus_id, dim_s), (' [', dim_s), (node_name.strip(), sty),
            ('] ', dim_s), (_ROTOR, sty), (' ', ''), (tag, sty),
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
            out.append(_arrow_pad([(glyph, b_sty)] + segs, mid_w, b_sty))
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
        wire_s, tail, gap = 'frame.hud', [], False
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
        wire_s, gap = dim_s, True
        tail = [(_H * 2 + ' ' if wide else _H + ' ', dim_s), (_ROTOR, sty), ('  ' if wide else ' ', ''), (tag, sty)]
    top = max(0, min(h_rows - 3, mid - 1))
    for i in range(3):
        if i == 1:
            out[top + i] = _arrow_pad(box[i] + tail, mid_w, wire_s, gap=gap)
        else:
            out[top + i] = _pad_segs(box[i], mid_w)
    return out


def _fanout_rows(plan: Plan, h_rows: int, mid: int, mid_w: int, wide: bool) -> list[list[tuple[str, str]]]:
    """Per-bus / per-node RS485 fan-out rows naming every node and its RENODE / SW / HW runtime."""
    _main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.name == 'humanoid':
        on_emu = frozenset(plan.buses)
        is_hw = plan.nat > 0
        if h_rows >= 9:
            slots = ((2, 5, 8, 11, 14) if h_rows >= 17
                     else (1, 4, 7, 10, 13) if h_rows >= 15
                     else (1, 3, 6, 9, 11) if h_rows >= 13
                     else (1, 3, 5, 7, 9) if h_rows >= 11
                     else (1, 2, 4, 6, 7))
            bus_map = {slots[i]: _humanoid_branch(b, ln if wide else sn, on_emu, wide, is_hw)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
        elif h_rows >= 5:
            top = (h_rows - 5) // 2
            bus_map = {top + i: _humanoid_branch(b, ln if wide else sn, on_emu, wide, is_hw)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
        else:
            bus_map = {i: _humanoid_branch(b, ln if wide else sn, on_emu, wide, is_hw)
                       for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES[:3])}
            ra_emu, ax_emu = 'RA' in on_emu, 'AX' in on_emu
            ra_s = 'node.nat' if is_hw else ('node.emu' if ra_emu else 'node.sim')
            ax_s = 'node.nat' if is_hw else ('node.emu' if ax_emu else 'node.sim')
            ra_t = 'HW' if is_hw else ('EMU' if ra_emu else 'SW')
            ax_t = 'HW' if is_hw else ('EMU' if ax_emu else 'SW')
            bus_map[3] = ([(_H + ' ', dim), ('RA', ra_s), ('(4) ' + ra_t + '  ', ra_s),
                           ('AX', ax_s), ('(4) ' + ax_t, ax_s)], dim)
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    if plan.name == 'quad':
        slots = ((3, 6, 10, 13) if h_rows >= 17 else (2, 5, 9, 12) if h_rows >= 15 else (1, 4, 8, 11) if h_rows >= 13
                 else (2, 4, 6, 8) if h_rows >= 11 else (1, 3, 5, 7) if h_rows >= 9 else (1, 2, 4, 5) if h_rows >= 7
                 else tuple(range((h_rows - 4) // 2, (h_rows - 4) // 2 + 4)))
        bus_map = {slots[i]: _craft_branch(bid, nm, plan, wide) for i, (bid, nm) in enumerate(_QUAD_NODES)}
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    if plan.name == 'ornithopter':
        off = 4 if h_rows >= 17 else (3 if h_rows >= 13 else (2 if h_rows >= 7 else 1))
        bus_map = {mid - off: _craft_branch(_ORNI_NODES[0][0], _ORNI_NODES[0][1], plan, wide),
                   mid + off: _craft_branch(_ORNI_NODES[1][0], _ORNI_NODES[1][1], plan, wide)}
        return _manifold_rows(bus_map, h_rows, mid, mid_w, dim)
    return _single_node_rows(plan, h_rows, mid, mid_w, wide)


def _loading_rows(width: int, height: int, now: float) -> list[list[tuple[str, str]]]:
    """Centred animated Braille loading spinner shown in the 3D slot while the model bakes."""
    glyph = SPIN[int(now * SPIN_HZ) % len(SPIN)]
    mid = height // 2
    out: list[list[tuple[str, str]]] = [[(' ' * width, '')] for _ in range(height)]
    msg = ' LOADING 3D' if width >= 14 else ' 3D...'
    full_len = 1 + len(msg)
    pad_l = max(0, (width - full_len) // 2)
    pad_r = max(0, width - pad_l - full_len)
    out[mid] = [(' ' * pad_l, ''), (glyph, 'name'), (msg[:max(0, width - pad_l - 1)], 'label'), (' ' * pad_r, '')]
    return out


def _chain_caption(plan: Plan, box_w: int = 0) -> Text:
    """Single-line end-to-end summary naming HOST NODE -> RS485 -> node runtimes -> actuators."""
    parts: list[tuple[str, str]] = [('HOST NODE', 'name')]
    if plan.total == 0:
        parts.extend([(' -> ', 'frame.hud'), ('HOST MAP & DOCS (0 MCU NODES)', 'label')])
    else:
        bus_top, bus_bot = _bus_labels(plan)
        parts.extend([(' -> ', 'frame.hud'), (bus_top + ' ' + bus_bot, 'label'), (' -> ', 'frame.hud')])
        if plan.mode == 'EMU' and plan.emu and plan.sim:
            parts.extend([('%d RENODE (%s)' % (plan.emu, '+'.join(plan.buses)), 'node.emu'),
                          (' + ', 'label'), ('%d SW' % plan.sim, 'node.sim')])
        elif plan.mode == 'EMU' and plan.emu:
            parts.append(('%d RENODE' % plan.emu, 'node.emu'))
        elif plan.mode == 'EMU':
            parts.append(('%d SW FALLBACK' % plan.sim, 'node.sim'))
        elif plan.mode == 'NAT':
            note = ('%d HW LIVE' % plan.nat if plan.link == 'live'
                    else '%d HW (NO BOARD)' % plan.nat if plan.link == 'none'
                    else '%d HW' % plan.nat)
            parts.append((note, 'node.nat'))
        elif plan.mode == 'STAND-IN':
            parts.append(('%d SW (STAND-IN)' % plan.sim, 'node.sim'))
        else:
            parts.append(('%d SW SIL' % plan.sim, 'node.sim'))
        parts.extend([(' -> ', 'frame.hud'), (_actuator_footer(plan), 'label')])
    plain_len = sum(len(t) for t, _s in parts)
    pad = max(0, (box_w - plain_len) // 2) if box_w else 0
    out = Text(' ' * pad, no_wrap=True, overflow='ellipsis')
    for text, sty in parts:
        out.append(text, style=sty)
    return out


def bezel_subtitle(plan: Plan) -> Text:
    """Bottom-border chain summary embedded into the NODE TOPOLOGY panel's lower bezel."""
    out = Text(' ', no_wrap=True, overflow='ellipsis')
    out.append_text(_chain_caption(plan, 0))
    out.append(' ')
    return out


def panel_fit(inner_h: int) -> int:
    """Diagram row count fitting cleanly inside the pure bezel-framed `inner_h` interior."""
    if inner_h >= 21:
        return 17
    if inner_h >= 17:
        return 15
    if inner_h >= 14:
        return 13
    if inner_h >= 12:
        return 11
    if inner_h >= 10:
        return 9
    if inner_h >= 7:
        return 7
    if inner_h >= 5:
        return 5
    if inner_h >= 4:
        return 4
    return 0


def _stage_dims(box_w: int, art_h: int = 9) -> tuple[bool, int, int, int, int, int]:
    """`(wide, host_inner, stem_w, mid_w, thumb_w, inner_h)` scaled to `(box_w, art_h)`."""
    wide = box_w >= 86
    inner_h = max(2, art_h - 2)
    cap = max(10, inner_h * 3 + 2)
    if wide:
        avail = max(12, box_w - 15 - 7 - 43 - 2)
        return True, 13, 7, 43, min(34, avail, cap), inner_h
    avail = max(8, box_w - 13 - 4 - 29 - 2)
    return False, 11, 4, 29, min(26, avail, cap), inner_h


def warm_for(page_name: str, total: int, inner_w: int, inner_h: int) -> None:
    """Synchronously warm the 3D thumbnail matching `(inner_w, inner_h)` for smoke/frame renders."""
    art_h = panel_fit(inner_h)
    if art_h <= 0:
        return
    box_w = min(max(24, int(inner_w)), 108)
    _wide, _hi, _sw, _mw, thumb_w, box_in_h = _stage_dims(box_w, art_h)
    menu_thumbs.warm_sync(menu_thumbs.kind_of(page_name, total), thumb_w, max(4, box_in_h))


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    """One-line fallback signal path when terminal height cannot fit the full schematic."""
    _ = now
    return _chain_caption(plan, min(max(24, int(width)), 108))


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True,
                  art_h: int = 9, allow_3d: bool = True, include_caption: bool = True) -> list[Text]:
    """Centred HOST NODE -> RS485 -> per-node (RENODE/SW/HW) diagram beside a scaled 3D model."""
    room = max(24, int(width))
    box_w = min(room, 108)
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

    wide, host_inner, stem_w, mid_w, thumb_w, inner_h = _stage_dims(box_w, h_rows)
    tall_host = h_rows >= 5
    host_box = _host_node_box(plan, host_inner, tall_host)
    host_h = len(host_box)
    host_w = host_inner + 2
    mid_r = h_rows // 2
    host_top = max(0, min(h_rows - host_h, mid_r - host_h // 2))

    bus_top, bus_bot = _bus_labels(plan)
    fan_rows = _fanout_rows(plan, h_rows, mid_r, mid_w, wide)

    kind = menu_thumbs.kind_of(plan.name, plan.total)
    thumb_rows = (menu_thumbs.frame(kind, thumb_w, max(4, inner_h), now=now, request_warm=True)
                  if allow_3d else None)
    if thumb_rows is not None and len(thumb_rows) > inner_h:
        cut = (len(thumb_rows) - inner_h) // 2
        thumb_rows = thumb_rows[cut:cut + inner_h]
    spin_rows = _loading_rows(thumb_w, inner_h, now) if thumb_rows is None else ()
    plant_top = _box_top(_actuator_footer(plan), thumb_w, 'frame.hud', 'name')
    plant_bot = _box_bot(thumb_w, 'frame.hud')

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
        if r == 0:
            for text, sty in plant_top:
                line.append(text, style=sty)
        elif r == h_rows - 1:
            for text, sty in plant_bot:
                line.append(text, style=sty)
        else:
            line.append(_V, style='frame.hud')
            if thumb_rows is not None:
                line.append_text(thumb_rows[r - 1])
            else:
                for text, sty in spin_rows[r - 1]:
                    line.append(text, style=sty)
            line.append(_V, style='frame.hud')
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
    if include_caption:
        rows.append(_chain_caption(plan, box_w))
    return rows
