"""Terminal -> Soft RT FuSta -> Hard RT FuSa -> RS485 -> 3D schematic."""
from rich.text import Text

from terminal import menu_thumbs
from terminal.compiling import SPIN, SPIN_HZ
from terminal.menu_boxes import (H, ROTOR, SPINE, TREE_IN, V, box_bot, box_row, box_top, make_box, node_runtime, pad_segs,
                                 tier_box_title, tier_palette, wire)
from terminal.menu_hosts import left_stage
from terminal.menu_nodes import Plan

#: The robot's buses, each with its boards' names, long and short; the quad's boards and the ornithopter's.
_HUMANOID_BUSES = (('LA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
                   ('LL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
                   ('RL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
                   ('RA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
                   ('AX', ('PLV', 'WST', 'NCK', 'HED'), ('PL', 'WS', 'NK', 'HD')))
_QUAD_NODES = (('B1', 'FL'), ('B2', 'FR'), ('B3', 'RR'), ('B4', 'RL'))
_ORNI_NODES = (('B1', 'FORE'), ('B2', 'AFT '))
#: The rows the humanoid's five buses and the quad's four stand on, by the rows there are.
_H_SLOTS = ((17, (2, 5, 8, 11, 14)), (15, (1, 4, 7, 10, 13)), (13, (1, 3, 6, 9, 11)),
            (11, (1, 3, 5, 7, 9)), (9, (1, 2, 4, 6, 7)), (7, (1, 2, 3, 4, 5)))
_Q_SLOTS = ((17, (3, 6, 10, 13)), (15, (2, 5, 9, 12)), (13, (1, 4, 8, 11)),
            (11, (2, 4, 6, 8)), (9, (1, 3, 5, 7)), (7, (1, 2, 4, 5)))
#: The schematic's most columns.
SPAN_MOST = 148
#: A lone board's box, its inside, cells; the rows the ornithopter's two boards stand furthest apart from; the columns
#: the plant's word takes while its picture is being made.
NODE_WIDE, NODE_SLIM, FAR_ROWS, LOADING_FROM = 17, 15, 17, 14
#: (the panel's rows from which, the schematic's rows).
FITS = ((21, 17), (17, 15), (14, 13), (12, 11), (10, 9), (7, 7), (5, 5), (4, 4))


def _bus_labels(plan: Plan):
    if plan.total == 0:
        return 'LOCAL', 'FILES'
    if plan.name in ('humanoid', 'quad', 'heliquad', 'ornithopter'):
        return 'RS485', {'humanoid': '5x10M', 'quad': '4xBUS', 'heliquad': '4xBUS', 'ornithopter': '2xBUS'}[plan.name]
    return 'RS485', '10M' if plan.nat else 'MODBUS'


def _actuator_footer(plan: Plan):
    return {'humanoid': '20x BLDC SERVOS', 'quad': '4x 63100 BLDC', 'helicopter': 'MAIN + TAIL 63100',
            'heliquad': '4x BLDC + PITCH', 'ornithopter': '2x FLAP SERVOS', 'aerobat': 'PROP 63100 + CTRL'}.get(
        plan.name, '0 MCU BOARDS' if plan.total == 0 else '3-PH 63100 BLDC')


def _bus_tag(n_emu, count, wide, is_hw):
    """What a bus's `count` boards run on, `n_emu` of them on Renodes, in a word, and its colour."""
    if is_hw:
        return 'HW', 'node.nat'
    if n_emu >= count:
        return ('RENODE' if wide else 'EMU'), 'node.emu'
    if n_emu <= 0:
        return 'SW', 'node.sim'
    return ('%dE+%dS' % (n_emu, count - n_emu) if wide else '%dE' % n_emu), 'node.emu'


def _humanoid_branch(bus, nodes, n_emu, wide, is_hw=False):
    """A bus of the robot's: its name, its boards in brackets, what they run on; and its lines' colour."""
    ds = 'node.nat.dim' if is_hw else ('node.emu.dim' if n_emu else 'node.sim.dim')
    bs = 'node.nat' if is_hw else ('node.emu' if n_emu else 'node.sim')
    segs = [(H + ' ' if wide else H, ds), (bus, bs), (' ' + H if wide else ' ', ds)]
    for idx, node in enumerate(nodes):
        if idx and wide:
            segs.append((H, ds))
        segs.extend([('[', ds), (node, 'node.nat' if is_hw else ('node.emu' if idx < n_emu else 'node.sim')), (']', ds)])
    return segs + [(' ', ''), _bus_tag(n_emu, len(nodes), wide, is_hw)], ds


def _compact_humanoid(buses, counts, is_hw, dim, wide):
    st = [('HW', 'node.nat') if is_hw else (('EMU', 'node.emu') if counts.get(b, 0) >= 4
          else ('HYB', 'node.emu') if counts.get(b, 0) > 0 else ('SW', 'node.sim')) for b in buses]
    if len(set(st)) == 1:
        tag, sty = st[0]
        lbl = ' '.join(b + '(4)' for b in buses) if len(buses) <= 2 else '/'.join(buses) + '(4)'
        return [(H + ' ', dim), (lbl, sty), (' ', ''), ('RENODE' if wide and tag == 'EMU' else tag, sty)], dim
    segs = [(H + ' ', dim)]
    for idx, (bus, (tag, sty)) in enumerate(zip(buses, st)):
        segs.extend(([(' ', '')] if idx else []) + [(f'{bus}:{counts.get(bus, 0)}E' if tag == 'HYB' else f'{bus}:{tag[0]}', sty)])
    return segs, dim


def _craft_branch(bus_id, nm, plan, wide):
    tag, sty, ds = node_runtime(plan, wide)
    s = nm.ljust(4) if wide and len(nm.strip()) > 2 else nm.strip()
    if wide:
        return [(H + ' ', ds), (bus_id, ds), (' ' + H + ' [ ', ds), (s, sty),
                (' 63100 ] ' + H + ' ', ds), (ROTOR, sty), ('  ', ''), (tag, sty)], ds
    return [(H, ds), (bus_id, ds), (' [', ds), (s, sty), ('] ', ds), (ROTOR, sty), (' ', ''), (tag, sty)], ds


def _manifold_rows(plan, bus_map, h_rows, in_row, mid_w, wide, spine_sty):
    top_s, bot_s = min(min(bus_map), in_row), max(max(bus_map), in_row)
    title, box_b, box_t = tier_box_title(plan)
    tree_in = TREE_IN['wide_nat' if plan.mode == 'NAT' else 'wide_std'] if wide else TREE_IN['narrow']
    out = []
    for r in range(h_rows):
        if r in (0, h_rows - 1):
            out.append(pad_segs(box_top(title, tree_in, box_b, box_t) if r == 0 else box_bot(tree_in, box_b), mid_w))
            continue
        entry = bus_map.get(r)
        glyph = (SPINE.get((top_s < r <= bot_s, top_s <= r < bot_s, r == in_row, entry is not None), ' ')
                 if top_s <= r <= bot_s else ' ')
        lead = [(H if r == in_row else ' ', spine_sty)] if wide else []
        if entry is not None:
            out.append(pad_segs(box_row(lead + [(glyph, entry[1])] + entry[0], tree_in, box_b), mid_w, True, entry[1]))
        else:
            row = box_row(lead + ([(glyph, spine_sty)] if glyph != ' ' else []), tree_in, box_b)
            out.append(pad_segs(row, mid_w))
    return out


def _node_lines(plan, wide, tall):
    """The one board's lines and the style of the wire to it."""
    tag, sty, wire_s = node_runtime(plan, wide)
    part = 'MAIN 63100' if plan.name == 'helicopter' else ('PROP 63100' if plan.name == 'aerobat' else 'COAX 63100')
    lines = [(' ' + part + ' ' + ROTOR, sty), (' STM32H753 #1' if wide else ' H753 #1', sty)]
    if tall:
        lines.append((' ' + tag, sty))
    return wire_s, lines


def _single_node_rows(plan, h_rows, in_row, mid_w, wide):
    out = [[(' ' * mid_w, '')] for _ in range(h_rows)]
    title, box_b, box_t = tier_box_title(plan)
    box_in, tall = (NODE_WIDE if wide else NODE_SLIM), h_rows >= 5
    if plan.total == 0:
        lines = [(' 0 MCU NODES', 'label'), (' LOCAL ONLY', 'label')] + ([(' FILES', 'label')] if tall else [])
        wire_s = 'frame.hud'
    else:
        wire_s, lines = _node_lines(plan, wide, tall)
    rows = make_box(title, box_in, box_b, box_t, lines, rows_n=len(lines) + 2)
    top = max(0, min(h_rows - len(rows), in_row - len(rows) // 2))
    for i, row in enumerate(rows):
        r = top + i
        out[r] = pad_segs(row, mid_w, arrow=(r == in_row), wire_sty=wire_s)
    return out


def _humanoid_fan(plan, h_rows, wide, dim):
    """The robot's buses on the rows they stand on, a row a bus where the rows hold them, the rest two or three a row."""
    counts, is_hw, left = {}, plan.nat > 0, plan.emu
    for b, ln, _sn in _HUMANOID_BUSES:
        counts[b] = min(len(ln), max(0, left))
        left -= counts[b]
    if h_rows >= 7:
        slots = next(s for k, s in _H_SLOTS if h_rows >= k)
        return {slots[i]: _humanoid_branch(b, ln if wide else sn, counts[b], wide, is_hw)
                for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
    if h_rows >= 5:
        return {1: _humanoid_branch('LA', _HUMANOID_BUSES[0][1 if wide else 2], counts['LA'], wide, is_hw),
                2: _compact_humanoid(('LL', 'RL'), counts, is_hw, dim, wide),
                3: _compact_humanoid(('RA', 'AX'), counts, is_hw, dim, wide)}
    return {1: _compact_humanoid(('LA', 'LL'), counts, is_hw, dim, wide),
            2: _compact_humanoid(('RL', 'RA', 'AX'), counts, is_hw, dim, wide)}


def _quad_fan(plan, h_rows, wide):
    """The quad's boards on the rows they stand on, a row each where the rows hold them, else two a row."""
    if h_rows >= 7:
        slots = next(s for k, s in _Q_SLOTS if h_rows >= k)
        return {slots[i]: _craft_branch(bid, nm, plan, wide) for i, (bid, nm) in enumerate(_QUAD_NODES)}
    tag, sty, ds = node_runtime(plan, wide)
    pairs = ((_QUAD_NODES[0], _QUAD_NODES[1]), (_QUAD_NODES[2], _QUAD_NODES[3]))
    return {r: ([(H + ' ', ds), (p[0][0], ds), (' ' + p[0][1], sty), (' ', ''), (ROTOR, sty),
                 ('  ', ''), (p[1][0], ds), (' ' + p[1][1], sty), (' ', ''), (ROTOR, sty),
                 (' ', ''), (tag, sty)], ds)
            for r, p in zip([1, 3] if h_rows >= 5 else [1, 2], pairs)}


def _ornithopter_fan(plan, h_rows, in_row, wide):
    """The ornithopter's two boards, as far over and under the wire's row `in_row` as the rows let them stand."""
    off = 4 if h_rows >= FAR_ROWS else (3 if h_rows >= 13 else (2 if h_rows >= 7 else 1))
    lo = max(1, min(h_rows - 2 - 2 * off, in_row - off))
    return {lo: _craft_branch(_ORNI_NODES[0][0], _ORNI_NODES[0][1], plan, wide),
            lo + 2 * off: _craft_branch(_ORNI_NODES[1][0], _ORNI_NODES[1][1], plan, wide)}


def _fanout_rows(plan, h_rows, in_row, mid_w, wide):
    """The page's boards as a tree off the wire on row `in_row`, or the one board there is: `h_rows` rows of runs."""
    dim = tier_palette(plan)[1]
    if plan.name == 'humanoid':
        bus_map = _humanoid_fan(plan, h_rows, wide, dim)
    elif plan.name in ('quad', 'heliquad'):
        bus_map = _quad_fan(plan, h_rows, wide)
    elif plan.name == 'ornithopter':
        bus_map = _ornithopter_fan(plan, h_rows, in_row, wide)
    else:
        return _single_node_rows(plan, h_rows, in_row, mid_w, wide)
    return _manifold_rows(plan, bus_map, h_rows, in_row, mid_w, wide, dim)


def _loading_rows(width, height, now):
    glyph, msg = SPIN[int(now * SPIN_HZ) % len(SPIN)], (' LOADING 3D' if width >= LOADING_FROM else ' 3D...')
    out = [[(' ' * width, '')] for _ in range(height)]
    pad_l = max(0, (width - 1 - len(msg)) // 2)
    out[height // 2] = [(' ' * pad_l, ''), (glyph, 'name'), (msg[:max(0, width - pad_l - 1)], 'label'),
                        (' ' * max(0, width - pad_l - 1 - len(msg)), '')]
    return out


def _emulated_told(parts, plan):
    """How many boards are emulated, and how many of the rest stand in."""
    parts.append(('%d RENODE' % plan.emu, 'node.emu'))
    if plan.sim:
        parts.extend([(' + ', 'label'), ('%d SW' % plan.sim, 'node.sim')])


def _chain_parts(plan, is_local, f_host):
    """The caption's words from the terminal to the drives, each with its style."""
    head = ([('Terminal (PC)', 'name'), (' -ETH:' + f_host + '-> ', 'frame.hud'), ('Soft RT FuSta', 'node.nat'),
             (' -> ', 'frame.hud'), ('Hard RT FuSa', 'name')] if (plan.mode == 'NAT' or not is_local)
            else [('Terminal+FuSta (PC)', 'name'), (' -> ', 'frame.hud'), ('Hard RT FuSa', 'name')])
    bus_top, bus_bot = _bus_labels(plan)
    parts = [*head, (' -> ', 'frame.hud'), (bus_top + ' ' + bus_bot, 'label'), (' -> ', 'frame.hud')]
    if plan.mode == 'EMU' and plan.emu:
        _emulated_told(parts, plan)
    elif plan.mode == 'NAT':
        note = ' LIVE' if plan.link == 'live' else (' (NO BOARD)' if plan.link == 'none' else '')
        parts.append(('%d HW%s' % (plan.nat, note), 'node.nat'))
    else:
        suf = 'FALLBACK' if plan.mode == 'EMU' else ('(STAND-IN)' if plan.mode == 'STAND-IN' else 'SIL')
        parts.append(('%d SW %s' % (plan.sim, suf), 'node.sim'))
    parts.extend([(' -> ', 'frame.hud'), (_actuator_footer(plan), 'label')])
    return parts


def _chain_caption(plan: Plan, box_w: int = 0) -> Text:
    from terminal import fusta_link
    f_host, is_local = fusta_link.active()
    if plan.total == 0:
        parts: list[tuple[str, str]] = [('Terminal (this PC)', 'name'), (' -> ', 'frame.hud'), ('HOST LOCAL (0 MCU NODES)', 'label')]
    else:
        parts = _chain_parts(plan, is_local, f_host)
    out = Text(' ' * (max(0, (box_w - sum(len(t) for t, _s in parts)) // 2) if box_w else 0),
               no_wrap=True, overflow='ellipsis')
    for text, sty in parts:
        out.append(text, style=sty)
    return out


def bezel_subtitle(plan: Plan) -> Text:
    out = Text(' ', no_wrap=True, overflow='ellipsis')
    out.append_text(_chain_caption(plan, 0))
    out.append(' ')
    return out


def panel_fit(inner_h: int) -> int:
    return next((r for lim, r in FITS if inner_h >= lim), 0)


def warm_for(page_name: str, total: int, inner_w: int, inner_h: int) -> None:
    art_h = panel_fit(inner_h)
    if art_h > 0:
        plan = Plan(page_name, total, 0, total, 0, 0, 0, False, 'SIM')
        thumb_w = left_stage(plan, min(max(24, int(inner_w)), SPAN_MOST), art_h, 0.0)[5]
        menu_thumbs.warm_sync(menu_thumbs.kind_of(page_name, total), thumb_w, max(4, art_h - 2))


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    _ = now
    return _chain_caption(plan, min(max(24, int(width)), SPAN_MOST))


def _signal_header(box_w, main, badge):
    """The line over the schematic: what the schematic is, and the tier's link in its colour."""
    title = ' SIGNAL PATH  '
    told = len(title) + len(badge) + 1
    side = max(1, (box_w - told) // 2)
    hdr = Text(H * side + title, style='frame.hud', no_wrap=True, overflow='ellipsis')
    hdr.append(badge, style=main)
    hdr.append(' ' + H * max(0, box_w - side - told), style='frame.hud')
    return hdr


def _stem_rows(plan, h_rows, in_row, stem_w, now):
    """The bus between the host and the boards: the wire on row `in_row`, the bus's name over it, its rate under."""
    main, dim, pulse, _badge = tier_palette(plan)
    bus_top, bus_bot = _bus_labels(plan)
    top_r = max(0, in_row - 1) if in_row < h_rows - 1 else max(0, in_row - 2)
    bot_r = min(h_rows - 1, in_row + 1) if in_row > 0 else min(h_rows - 1, in_row + 2)
    rows = [[(' ' * stem_w, '')] for _ in range(h_rows)]
    rows[bot_r] = [(bus_bot[:stem_w].center(stem_w), 'label')]
    rows[top_r] = [(bus_top[:stem_w].center(stem_w), main)]
    rows[in_row] = wire(stem_w, now, dim, pulse, active=plan.total > 0)
    return rows


def _plant_rows(plan, h_rows, thumb_w, now, allow_3d):
    """The plant in its box, its picture turning, a spinner while the picture is being made: `h_rows` rows of runs."""
    inner_h, side = max(2, h_rows - 2), (V, 'frame.hud')
    thumb_rows = menu_thumbs.frame(menu_thumbs.kind_of(plan.name, plan.total), thumb_w, max(4, inner_h),
                                   now=now, request_warm=True) if allow_3d else None
    if thumb_rows is None:
        inside = _loading_rows(thumb_w, inner_h, now)
    else:
        cut = max(0, (len(thumb_rows) - inner_h) // 2)
        inside = [[(row,)] for row in thumb_rows[cut:cut + inner_h]]
    return [box_top(_actuator_footer(plan), thumb_w, 'frame.hud', 'name'), *([side, *row, side] for row in inside),
            box_bot(thumb_w, 'frame.hud')]


def _joined(stages, r):
    """Row `r` of the `stages` as one line: their runs, each (text, colour), or a Text alone in its own colours."""
    line = Text(no_wrap=True, overflow='ellipsis')
    append = line.append
    for stage in stages:
        for run in stage[r]:
            append(*run)
    return line


def _centred(lines, box_w):
    """`lines` symmetrically centred in `box_w` cells with balanced left and right padding."""
    content_w = max((len(r.plain) for r in lines), default=0)
    pad = max(0, (box_w - content_w) // 2)
    out = []
    for r in lines:
        tail = max(0, box_w - pad - len(r.plain))
        if not pad and not tail:
            out.append(r)
            continue
        p = Text(' ' * pad, no_wrap=True, overflow='ellipsis')
        p.append_text(r)
        if tail:
            p.append(' ' * tail)
        out.append(p)
    return out


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True,
                  art_h: int = 9, allow_3d: bool = True, include_caption: bool = True,
                  *, centre: bool = True) -> list[Text]:
    """Centred PC -> Soft RT FuSta -> Hard RT FuSa -> RS485 -> Stage-2 -> 3D plant schematic."""
    box_w, h_rows = min(max(24, int(width)), SPAN_MOST), max(4, int(art_h))
    main, _dim, _pulse, badge = tier_palette(plan)
    left_rows, in_row, mid_w, tree_wide, stem_w, thumb_w = left_stage(plan, box_w, h_rows, now)
    stages = (left_rows, _stem_rows(plan, h_rows, in_row, stem_w, now), _fanout_rows(plan, h_rows, in_row, mid_w, tree_wide),
              _plant_rows(plan, h_rows, thumb_w, now, allow_3d))
    rows = [_joined(stages, r) for r in range(h_rows)]
    if centre:
        rows = _centred(rows, box_w)
    return ([_signal_header(box_w, main, badge)] if include_header else []) + rows + (
        [_chain_caption(plan, box_w)] if include_caption else [])
