"""Terminal -> Soft RT FuSta -> Hard RT FuSa -> RS485 -> 3D schematic."""
from rich.text import Text

from terminal import menu_thumbs
from terminal.compiling import SPIN, SPIN_HZ
from terminal.menu_nodes import Plan

_H, _V, _TL, _TR, _BL, _BR = '\u2500', '\u2502', '\u250c', '\u2510', '\u2514', '\u2518'
_D, _TEE_L, _TEE_R, _TEE_D, _TEE_U, _CROSS = '\u2550', '\u251c', '\u2524', '\u252c', '\u2534', '\u253c'
_ROTOR = _PULSE = '\u2836'
_SPINE = {(0, 1, 0, 1): _TL, (1, 0, 0, 1): _BL, (1, 1, 0, 1): _TEE_L, (1, 1, 1, 0): _TEE_R, (1, 1, 1, 1): _CROSS,
          (1, 1, 0, 0): _V, (0, 1, 1, 1): _TEE_D, (1, 0, 1, 1): _TEE_U, (0, 1, 1, 0): _TR, (1, 0, 1, 0): _BR,
          (0, 0, 1, 1): _H, (0, 0, 1, 0): _H, (0, 0, 0, 1): _H}
_HUMANOID_BUSES = (('LA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
                   ('LL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
                   ('RL', ('HIP', 'KNE', 'ANK', 'FOT'), ('HI', 'KN', 'AN', 'FO')),
                   ('RA', ('SHD', 'ELB', 'WRS', 'GRP'), ('SH', 'EL', 'WR', 'GR')),
                   ('AX', ('PLV', 'WST', 'NCK', 'HED'), ('PL', 'WS', 'NK', 'HD')))
_QUAD_NODES = (('B1', 'FL'), ('B2', 'FR'), ('B3', 'RR'), ('B4', 'RL'))
_ORNI_NODES = (('B1', 'FORE'), ('B2', 'AFT '))
#: The rows the humanoid's five buses and the quad's four stand on, by the rows there are; the tree's indent by the
#: page's width.
_H_SLOTS = ((17, (2, 5, 8, 11, 14)), (15, (1, 4, 7, 10, 13)), (13, (1, 3, 6, 9, 11)),
            (11, (1, 3, 5, 7, 9)), (9, (1, 2, 4, 6, 7)), (7, (1, 2, 3, 4, 5)))
_Q_SLOTS = ((17, (3, 6, 10, 13)), (15, (2, 5, 9, 12)), (13, (1, 4, 8, 11)),
            (11, (2, 4, 6, 8)), (9, (1, 3, 5, 7)), (7, (1, 2, 4, 5)))
_TREE_IN = {'wide_std': 39, 'wide_nat': 34, 'narrow': 26}
_PALS = {'emu': ('node.emu', 'node.emu.dim', 'node.emu.pulse'),
         'sim': ('node.sim', 'node.sim.dim', 'node.sim.pulse'),
         'nat': ('node.nat', 'node.nat.dim', 'node.nat.pulse')}


def _tier_palette(plan: Plan):
    if plan.total == 0:
        return 'label', 'frame.hud', 'name', 'HOST / LOCAL'
    if plan.mode == 'EMU':
        if plan.emu:
            return (*_PALS['emu'], 'EMU+SW / HYBRID RS485' if plan.sim else 'EMU / RENODE ARM M7')
        return (*_PALS['sim'], 'EMU->SW / FALLBACK')
    if plan.mode == 'NAT':
        tag = ' LIVE' if plan.link == 'live' else (' (NO BOARD)' if plan.link == 'none' else '')
        return (*_PALS['nat'], 'HW / USB-RS485' + tag)
    return (*_PALS['sim'], 'STAND-IN / SIMULATED' if plan.mode == 'STAND-IN' else 'SW / NATIVE C11 SIL')


def _tier_box_title(plan: Plan):
    if plan.total == 0:
        return 'HOST LOCAL', 'frame.hud', 'label'
    if plan.mode == 'NAT':
        return 'NAT', 'node.nat.dim', 'node.nat'
    if plan.mode == 'EMU' and plan.emu:
        return ('EMU / SIM' if plan.sim else 'EMU'), 'node.emu.dim', 'node.emu'
    return 'SIM', 'node.sim.dim', 'node.sim'


def _node_runtime(plan: Plan, wide: bool):
    if plan.emu > 0:
        return ('RENODE' if wide else 'EMU'), 'node.emu', 'node.emu.dim'
    if plan.nat > 0:
        return 'HW', 'node.nat', 'node.nat.dim'
    return 'SW', 'node.sim', 'node.sim.dim'


def _fusa_meta(plan: Plan):
    law = ('1kHz WBC + STO' if plan.name == 'humanoid'
           else '1kHz AERO + STO' if plan.name in ('quad', 'helicopter', 'ornithopter', 'aerobat')
           else 'MODBUS + STO')
    if plan.mode == 'EMU' and plan.emu:
        return law, ('%dxM7 + %dxSW' % (plan.renodes, plan.sim) if plan.sim else '%dx ARM C-M7' % plan.renodes), 'node.emu'
    if plan.mode == 'NAT':
        return law, 'USB-RS485', 'node.nat'
    tag = 'SW FALLBACK' if plan.mode == 'EMU' else ('STAND-IN' if plan.mode == 'STAND-IN' else 'NATIVE SIL')
    return law, tag, 'node.sim'


def _bus_labels(plan: Plan):
    if plan.total == 0:
        return 'LOCAL', 'FILES'
    if plan.name in ('humanoid', 'quad', 'ornithopter'):
        return 'RS485', {'humanoid': '5x10M', 'quad': '4xBUS', 'ornithopter': '2xBUS'}[plan.name]
    return 'RS485', '10M' if plan.nat else 'MODBUS'


def _actuator_footer(plan: Plan):
    return {'humanoid': '20x BLDC SERVOS', 'quad': '4x 63100 BLDC', 'helicopter': 'MAIN + TAIL 63100',
            'ornithopter': '2x FLAP SERVOS', 'aerobat': 'PROP 63100 + CTRL'}.get(
        plan.name, '0 MCU BOARDS' if plan.total == 0 else '3-PH 63100 BLDC')


def _box_top(title, inner, border, title_style):
    tag = ' ' + title[:max(1, inner - 2)] + ' '
    pad = max(0, inner - len(tag))
    left = pad // 2
    return [(_TL + _H * left, border), (tag, title_style), (_H * (pad - left) + _TR, border)]


def _box_bot(inner, border, port_ch=None):
    if port_ch is None or inner < 1:
        return [(_BL + _H * inner + _BR, border)]
    left = inner // 2
    return [(_BL + _H * left, border), (port_ch, border), (_H * (inner - left - 1) + _BR, border)]


def _box_row(parts, inner, border):
    used = sum(len(t) for t, _s in parts)
    return [(_V, border), *parts, *(([(' ' * (inner - used), '')]) if used < inner else ()), (_V, border)]


def _make_box(title, inner, border, title_sty, lines, rows_n=4, port_ch=None):
    rows = [_box_top(title, inner, border, title_sty)]
    for i in range(max(1, rows_n - 2)):
        rows.append(_box_row([(lines[i][0][:inner], lines[i][1])] if i < len(lines) else [], inner, border))
    return rows + [_box_bot(inner, border, port_ch=port_ch)]


def _pad_segs(segs, width, arrow=False, wire_sty=''):
    rem = width - sum(len(t) for t, _s in segs)
    if rem <= 0:
        return segs
    return segs + [(('>' if rem == 1 else _H * (rem - 1) + '>') if arrow else ' ' * rem, wire_sty if arrow else '')]


def _wire(length, now, wire_s, pulse_s, active=True, offset=0):
    if length <= 1:
        return [('>' if length == 1 else '', pulse_s if active else wire_s)]
    span = length - 1
    if not active:
        return [(_H * span + '>', wire_s)]
    pos = (int(now * 6.0) + offset) % span
    return [(_D * pos, wire_s)] * bool(pos) + [(_PULSE, pulse_s)] + [(_D * (span - pos - 1), wire_s)] * (pos + 1 < span) + [('>', pulse_s)]


def _left_specs(plan: Plan):
    from terminal import fusta_link
    f_host, is_local = fusta_link.active()
    if plan.total == 0:
        return (('Terminal (this PC)', 'frame.hud', 'name',
                 [(' ATLAS + DOCS', 'label'), (' LOCAL WORKSPACE', 'label'), (' 0 MCU NODES', 'label')]),)
    law, link_tag, link_sty = _fusa_meta(plan)
    fusa = ('Hard RT FuSa', 'frame.hud', 'name', [(' ISO 13849 Safety', 'label'), (' ' + law, 'label'), (' ' + link_tag, link_sty)])
    if plan.mode == 'NAT' or not is_local:
        main, dim, _p, _b = _tier_palette(plan)
        role = ('Vision/Gait/Map' if plan.name == 'humanoid' else
                'Flight/Nav/Map' if plan.name in ('quad', 'helicopter', 'ornithopter', 'aerobat') else 'Supervisor / CLI')
        return (('Terminal (this PC)', 'frame.hud', 'name', [(' Operator UX / wGPU', 'label'), (' ETH ' + f_host, main)]),
                ('Soft RT FuSta', dim, main, [(' ISO 25785-1', main), (' ' + role, 'label')]), fusa)
    return (('Terminal (this PC)', 'frame.hud', 'name',
             [(' + Soft RT FuSta', 'node.emu' if plan.mode == 'EMU' else 'node.sim'),
              (' ISO 25785-1 Host', 'label'), (' ETH ' + f_host, 'label')]), fusa)


def _left_stage(plan: Plan, box_w, h_rows, now):
    specs = _left_specs(plan)
    n, active, is_nat = len(specs), plan.total > 0, plan.mode == 'NAT'
    split_fusta = n == 3
    _m, dim, pulse, _ = _tier_palette(plan)
    cap_w = max(17, (h_rows - 2) * 3 + 2)
    if n == 1:
        b1_in, stem_w, mid_w = (20, 6, 21) if box_w >= 80 else (15, 4, 19)
        left_w = b1_in + 2
        thumb_w = min(34, max(12, box_w - left_w - stem_w - mid_w - 2), cap_w)
        sp = specs[0]
        box = _make_box(sp[0], b1_in, sp[1], sp[2], sp[3], min(h_rows, 5 if h_rows >= 5 else 4))
        top = max(0, (h_rows - len(box)) // 2)
        out = [[(' ' * left_w, '')] for _ in range(h_rows)]
        out[top:top + len(box)] = box
        return out, h_rows // 2, mid_w, True, stem_w, thumb_w

    mid_st = _TREE_IN['wide_nat' if is_nat else 'wide_std'] + (3 if box_w < 114 else 4)
    min_horiz = (127 if is_nat else 132) if split_fusta else 110
    if box_w >= min_horiz:
        widths, stem_w = ((20, 17, 17) if split_fusta else (20, 17)), 5
        left_w = sum(w + 2 for w in widths) + 3 * (n - 1)
        thumb_w = min(34, max(17, box_w - left_w - stem_w - mid_st - 2), cap_w)
        mid_r = h_rows // 2
        boxes = [_make_box(sp[0], w, sp[1], sp[2], sp[3], min(h_rows, 5 if h_rows >= 5 else 4))
                 for sp, w in zip(specs, widths)]
        tops = [max(0, min(h_rows - len(b), mid_r - len(b) // 2)) for b in boxes]
        out = []
        for r in range(h_rows):
            row = []
            for idx, (box, w, top) in enumerate(zip(boxes, widths, tops)):
                if idx:
                    row.extend(_wire(3, now, dim, pulse, active, idx) if r == mid_r else [('   ', '')])
                bi = r - top
                row.extend(box[bi] if 0 <= bi < len(box) else [(' ' * (w + 2), '')])
            out.append(row)
        return out, mid_r, mid_st, True, stem_w, thumb_w

    left_in = 20 if box_w >= 76 else 13
    left_w, stem_w = left_in + 2, 5 if box_w >= 74 else 4
    tree_wide = box_w >= left_w + stem_w + _TREE_IN['wide_std'] + 22
    mid_w = (_TREE_IN['wide_nat' if is_nat else 'wide_std'] + 3) if tree_wide else (_TREE_IN['narrow'] + 4)
    thumb_w = min(34, max(15, box_w - left_w - stem_w - mid_w - 2), cap_w)
    if h_rows >= 9:
        gaps = 1 if h_rows >= (11 if n == 3 else 9) else 0
        each, rem = divmod(h_rows - gaps * (n - 1), n)
        heights = [each + (i >= n - rem) for i in range(n)]
        out, row_idx, in_row, cx = [], 0, h_rows // 2, left_w // 2
        conn = [(' ' * cx, ''), ('v', pulse if active else dim), (' ' * (left_w - cx - 1), '')]
        for i, sp in enumerate(specs):
            nxt = i + 1 < n
            box = _make_box(sp[0], left_in, sp[1], sp[2], sp[3], heights[i],
                            'v' if nxt and not gaps else (_TEE_D if nxt else None))
            if not nxt:
                in_row = row_idx + heights[i] // 2
            out.extend(box)
            row_idx += len(box) + gaps
            if nxt and gaps:
                out.append(conn)
        return out[:h_rows], min(h_rows - 1, in_row), mid_w, tree_wide, stem_w, thumb_w

    lines = ([(' ISO 25785-1 FuSta', 'node.nat'), (' ISO 13849 FuSa', 'label')] if split_fusta
             else [(' +SoftRT ISO25785-1', 'label'), (' ->HardRT ISO13849', 'label')])
    title = ('PC->FuSta->FuSa' if split_fusta else 'PC+FuSta->FuSa') if left_in >= 17 else 'PC>FuSta>FuSa'
    box = _make_box(title, left_in, 'frame.hud', 'name', lines, min(h_rows, 4 if h_rows >= 5 else 3))
    top = max(0, (h_rows - len(box)) // 2)
    out = [[(' ' * left_w, '')] for _ in range(h_rows)]
    out[top:top + len(box)] = box
    return out, h_rows // 2, mid_w, tree_wide, stem_w, thumb_w


def _humanoid_branch(bus, nodes, n_emu, wide, is_hw=False):
    ds = 'node.nat.dim' if is_hw else ('node.emu.dim' if n_emu else 'node.sim.dim')
    bs = 'node.nat' if is_hw else ('node.emu' if n_emu else 'node.sim')
    tag, ts = (('HW', 'node.nat') if is_hw else
               (('RENODE' if wide else 'EMU'), 'node.emu') if n_emu >= len(nodes) else
               ('SW', 'node.sim') if n_emu <= 0 else
               (('%dE+%dS' % (n_emu, len(nodes) - n_emu) if wide else '%dE' % n_emu), 'node.emu'))
    segs = [(_H + ' ' if wide else _H, ds), (bus, bs), (' ' + _H if wide else ' ', ds)]
    for idx, node in enumerate(nodes):
        if idx and wide:
            segs.append((_H, ds))
        segs.extend([('[', ds), (node, 'node.nat' if is_hw else ('node.emu' if idx < n_emu else 'node.sim')), (']', ds)])
    return segs + [(' ', ''), (tag, ts)], ds


def _compact_humanoid(buses, counts, is_hw, dim, wide):
    st = [('HW', 'node.nat') if is_hw else (('EMU', 'node.emu') if counts.get(b, 0) >= 4
          else ('HYB', 'node.emu') if counts.get(b, 0) > 0 else ('SW', 'node.sim')) for b in buses]
    if len(set(st)) == 1:
        tag, sty = st[0]
        lbl = ' '.join(b + '(4)' for b in buses) if len(buses) <= 2 else '/'.join(buses) + '(4)'
        return [(_H + ' ', dim), (lbl, sty), (' ', ''), ('RENODE' if wide and tag == 'EMU' else tag, sty)], dim
    segs = [(_H + ' ', dim)]
    for idx, (bus, (tag, sty)) in enumerate(zip(buses, st)):
        segs.extend(([(' ', '')] if idx else []) + [(f'{bus}:{counts.get(bus, 0)}E' if tag == 'HYB' else f'{bus}:{tag[0]}', sty)])
    return segs, dim


def _craft_branch(bus_id, nm, plan, wide):
    tag, sty, ds = _node_runtime(plan, wide)
    s = nm.ljust(4) if wide and len(nm.strip()) > 2 else nm.strip()
    if wide:
        return [(_H + ' ', ds), (bus_id, ds), (' ' + _H + ' [ ', ds), (s, sty),
                (' 63100 ] ' + _H + ' ', ds), (_ROTOR, sty), ('  ', ''), (tag, sty)], ds
    return [(_H, ds), (bus_id, ds), (' [', ds), (s, sty), ('] ', ds), (_ROTOR, sty), (' ', ''), (tag, sty)], ds


def _manifold_rows(plan, bus_map, h_rows, in_row, mid_w, wide, spine_sty):
    top_s, bot_s = min(min(bus_map), in_row), max(max(bus_map), in_row)
    title, box_b, box_t = _tier_box_title(plan)
    tree_in = _TREE_IN['wide_nat' if plan.mode == 'NAT' else 'wide_std'] if wide else _TREE_IN['narrow']
    out = []
    for r in range(h_rows):
        if r in (0, h_rows - 1):
            out.append(_pad_segs(_box_top(title, tree_in, box_b, box_t) if r == 0 else _box_bot(tree_in, box_b), mid_w))
            continue
        entry = bus_map.get(r)
        glyph = (_SPINE.get((top_s < r <= bot_s, top_s <= r < bot_s, r == in_row, entry is not None), ' ')
                 if top_s <= r <= bot_s else ' ')
        lead = [(_H if r == in_row else ' ', spine_sty)] if wide else []
        if entry is not None:
            out.append(_pad_segs(_box_row(lead + [(glyph, entry[1])] + entry[0], tree_in, box_b), mid_w, True, entry[1]))
        else:
            row = _box_row(lead + ([(glyph, spine_sty)] if glyph != ' ' else []), tree_in, box_b)
            out.append(_pad_segs(row, mid_w))
    return out


def _single_node_rows(plan, h_rows, in_row, mid_w, wide):
    out = [[(' ' * mid_w, '')] for _ in range(h_rows)]
    title, box_b, box_t = _tier_box_title(plan)
    box_in, tall = (17 if wide else 15), h_rows >= 5
    if plan.total == 0:
        lines = [(' 0 MCU NODES', 'label'), (' LOCAL ONLY', 'label')] + ([(' FILES', 'label')] if tall else [])
        wire_s = 'frame.hud'
    else:
        tag, sty, wire_s = _node_runtime(plan, wide)
        part = 'MAIN 63100' if plan.name == 'helicopter' else ('PROP 63100' if plan.name == 'aerobat' else 'COAX 63100')
        lines = [(' ' + part + ' ' + _ROTOR, sty), (' STM32H753 #1' if wide else ' H753 #1', sty)]
        if tall:
            lines.append((' ' + tag, sty))
    rows = _make_box(title, box_in, box_b, box_t, lines, rows_n=len(lines) + 2)
    top = max(0, min(h_rows - len(rows), in_row - len(rows) // 2))
    for i, row in enumerate(rows):
        r = top + i
        out[r] = _pad_segs(row, mid_w, arrow=(r == in_row), wire_sty=wire_s)
    return out


def _fanout_rows(plan, h_rows, in_row, mid_w, wide):
    _main, dim, _pulse, _badge = _tier_palette(plan)
    if plan.name == 'humanoid':
        counts, is_hw, left = {}, plan.nat > 0, plan.emu
        for b, ln, _sn in _HUMANOID_BUSES:
            counts[b] = min(len(ln), max(0, left))
            left -= counts[b]
        if h_rows >= 7:
            slots = next(s for k, s in _H_SLOTS if h_rows >= k)
            bmap = {slots[i]: _humanoid_branch(b, ln if wide else sn, counts[b], wide, is_hw)
                    for i, (b, ln, sn) in enumerate(_HUMANOID_BUSES)}
        elif h_rows >= 5:
            bmap = {1: _humanoid_branch('LA', _HUMANOID_BUSES[0][1 if wide else 2], counts['LA'], wide, is_hw),
                    2: _compact_humanoid(('LL', 'RL'), counts, is_hw, dim, wide),
                    3: _compact_humanoid(('RA', 'AX'), counts, is_hw, dim, wide)}
        else:
            bmap = {1: _compact_humanoid(('LA', 'LL'), counts, is_hw, dim, wide),
                    2: _compact_humanoid(('RL', 'RA', 'AX'), counts, is_hw, dim, wide)}
        return _manifold_rows(plan, bmap, h_rows, in_row, mid_w, wide, dim)
    if plan.name == 'quad':
        if h_rows >= 7:
            slots = next(s for k, s in _Q_SLOTS if h_rows >= k)
            bmap = {slots[i]: _craft_branch(bid, nm, plan, wide) for i, (bid, nm) in enumerate(_QUAD_NODES)}
        else:
            tag, sty, ds = _node_runtime(plan, wide)
            pairs = ((_QUAD_NODES[0], _QUAD_NODES[1]), (_QUAD_NODES[2], _QUAD_NODES[3]))
            bmap = {r: ([(_H + ' ', ds), (p[0][0], ds), (' ' + p[0][1], sty), (' ', ''), (_ROTOR, sty),
                         ('  ', ''), (p[1][0], ds), (' ' + p[1][1], sty), (' ', ''), (_ROTOR, sty),
                         (' ', ''), (tag, sty)], ds)
                    for r, p in zip([1, 3] if h_rows >= 5 else [1, 2], pairs)}
        return _manifold_rows(plan, bmap, h_rows, in_row, mid_w, wide, dim)
    if plan.name == 'ornithopter':
        off = 4 if h_rows >= 17 else (3 if h_rows >= 13 else (2 if h_rows >= 7 else 1))
        lo = max(1, min(h_rows - 2 - 2 * off, in_row - off))
        bmap = {lo: _craft_branch(_ORNI_NODES[0][0], _ORNI_NODES[0][1], plan, wide),
                lo + 2 * off: _craft_branch(_ORNI_NODES[1][0], _ORNI_NODES[1][1], plan, wide)}
        return _manifold_rows(plan, bmap, h_rows, in_row, mid_w, wide, dim)
    return _single_node_rows(plan, h_rows, in_row, mid_w, wide)


def _loading_rows(width, height, now):
    glyph, msg = SPIN[int(now * SPIN_HZ) % len(SPIN)], (' LOADING 3D' if width >= 14 else ' 3D...')
    out = [[(' ' * width, '')] for _ in range(height)]
    pad_l = max(0, (width - 1 - len(msg)) // 2)
    out[height // 2] = [(' ' * pad_l, ''), (glyph, 'name'), (msg[:max(0, width - pad_l - 1)], 'label'),
                        (' ' * max(0, width - pad_l - 1 - len(msg)), '')]
    return out


def _chain_caption(plan: Plan, box_w: int = 0) -> Text:
    from terminal import fusta_link
    f_host, is_local = fusta_link.active()
    if plan.total == 0:
        parts: list[tuple[str, str]] = [('Terminal (this PC)', 'name'), (' -> ', 'frame.hud'), ('HOST LOCAL (0 MCU NODES)', 'label')]
    else:
        head = ([('Terminal (PC)', 'name'), (' -ETH:' + f_host + '-> ', 'frame.hud'), ('Soft RT FuSta', 'node.nat'),
                 (' -> ', 'frame.hud'), ('Hard RT FuSa', 'name')] if (plan.mode == 'NAT' or not is_local)
                else [('Terminal+FuSta (PC)', 'name'), (' -> ', 'frame.hud'), ('Hard RT FuSa', 'name')])
        bus_top, bus_bot = _bus_labels(plan)
        parts = [*head, (' -> ', 'frame.hud'), (bus_top + ' ' + bus_bot, 'label'), (' -> ', 'frame.hud')]
        if plan.mode == 'EMU' and plan.emu:
            parts.append(('%d RENODE' % plan.emu, 'node.emu'))
            if plan.sim:
                parts.extend([(' + ', 'label'), ('%d SW' % plan.sim, 'node.sim')])
        elif plan.mode == 'NAT':
            note = ' LIVE' if plan.link == 'live' else (' (NO BOARD)' if plan.link == 'none' else '')
            parts.append(('%d HW%s' % (plan.nat, note), 'node.nat'))
        else:
            suf = 'FALLBACK' if plan.mode == 'EMU' else ('(STAND-IN)' if plan.mode == 'STAND-IN' else 'SIL')
            parts.append(('%d SW %s' % (plan.sim, suf), 'node.sim'))
        parts.extend([(' -> ', 'frame.hud'), (_actuator_footer(plan), 'label')])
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
    return next((r for lim, r in ((21, 17), (17, 15), (14, 13), (12, 11), (10, 9), (7, 7), (5, 5), (4, 4))
                 if inner_h >= lim), 0)


def warm_for(page_name: str, total: int, inner_w: int, inner_h: int) -> None:
    art_h = panel_fit(inner_h)
    if art_h > 0:
        plan = Plan(page_name, total, 0, total, 0, 0, 0, False, 'SIM')
        thumb_w = _left_stage(plan, min(max(24, int(inner_w)), 148), art_h, 0.0)[5]
        menu_thumbs.warm_sync(menu_thumbs.kind_of(page_name, total), thumb_w, max(4, art_h - 2))


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    _ = now
    return _chain_caption(plan, min(max(24, int(width)), 148))


def diagram_lines(plan: Plan, width: int, now: float = 0.0, include_header: bool = True,
                  art_h: int = 9, allow_3d: bool = True, include_caption: bool = True) -> list[Text]:
    """Centred PC -> Soft RT FuSta -> Hard RT FuSa -> RS485 -> Stage-2 -> 3D plant schematic."""
    box_w, h_rows, active = min(max(24, int(width)), 148), max(4, int(art_h)), plan.total > 0
    main, dim, pulse, badge = _tier_palette(plan)
    rows: list[Text] = []
    if include_header:
        mid_hdr = ' SIGNAL PATH  ' + badge + ' '
        side = max(1, (box_w - len(mid_hdr)) // 2)
        hdr = Text(_H * side + ' SIGNAL PATH  ', style='frame.hud', no_wrap=True, overflow='ellipsis')
        hdr.append(badge, style=main)
        hdr.append(' ' + _H * max(0, box_w - side - len(mid_hdr)), style='frame.hud')
        rows.append(hdr)

    left_rows, in_row, mid_w, tree_wide, stem_w, thumb_w = _left_stage(plan, box_w, h_rows, now)
    bus_top, bus_bot = _bus_labels(plan)
    fan_rows, inner_h = _fanout_rows(plan, h_rows, in_row, mid_w, tree_wide), max(2, h_rows - 2)
    thumb_rows = menu_thumbs.frame(menu_thumbs.kind_of(plan.name, plan.total), thumb_w, max(4, inner_h),
                                   now=now, request_warm=True) if allow_3d else None
    if thumb_rows is not None and len(thumb_rows) > inner_h:
        cut = (len(thumb_rows) - inner_h) // 2
        thumb_rows = thumb_rows[cut:cut + inner_h]
    spin_rows = _loading_rows(thumb_w, inner_h, now) if thumb_rows is None else ()
    plant_top, plant_bot = _box_top(_actuator_footer(plan), thumb_w, 'frame.hud', 'name'), _box_bot(thumb_w, 'frame.hud')
    top_r = max(0, in_row - 1) if in_row < h_rows - 1 else max(0, in_row - 2)
    bot_r = min(h_rows - 1, in_row + 1) if in_row > 0 else min(h_rows - 1, in_row + 2)

    raw_rows: list[Text] = []
    for r in range(h_rows):
        line = Text(no_wrap=True, overflow='ellipsis')
        for text, sty in left_rows[r]:
            line.append(text, style=sty)
        if r == in_row:
            for text, sty in _wire(stem_w, now, dim, pulse, active=active):
                line.append(text, style=sty)
        elif r in (top_r, bot_r):
            line.append((bus_top if r == top_r else bus_bot)[:stem_w].center(stem_w),
                        style=main if r == top_r else 'label')
        else:
            line.append(' ' * stem_w)
        for text, sty in fan_rows[r]:
            line.append(text, style=sty)
        if r in (0, h_rows - 1):
            for text, sty in (plant_top if r == 0 else plant_bot):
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

    art_pad = max(0, (box_w - max((len(r.plain) for r in raw_rows), default=0)) // 2)
    for r in raw_rows:
        if art_pad:
            p = Text(' ' * art_pad, no_wrap=True, overflow='ellipsis')
            p.append_text(r)
            rows.append(p)
        else:
            rows.append(r)
    return rows + ([_chain_caption(plan, box_w)] if include_caption else [])
