"""The signal path's pieces: a tier's colours, boxes and their rows, the wire a pulse runs along."""
from terminal.menu_nodes import Plan

#: The lines boxes, wires and the tree's spine are drawn in; a rotor's mark, and a wire's pulse.
H, V, TL, TR, BL, BR = '\u2500', '\u2502', '\u250c', '\u2510', '\u2514', '\u2518'
D, TEE_L, TEE_R, TEE_D, TEE_U, CROSS = '\u2550', '\u251c', '\u2524', '\u252c', '\u2534', '\u253c'
ROTOR = PULSE = '\u2836'
#: The spine's glyph by what meets in its cell: the line from above, from below, from the left, to the right.
SPINE = {(0, 1, 0, 1): TL, (1, 0, 0, 1): BL, (1, 1, 0, 1): TEE_L, (1, 1, 1, 0): TEE_R, (1, 1, 1, 1): CROSS,
         (1, 1, 0, 0): V, (0, 1, 1, 1): TEE_D, (1, 0, 1, 1): TEE_U, (0, 1, 1, 0): TR, (1, 0, 1, 0): BR,
         (0, 0, 1, 1): H, (0, 0, 1, 0): H, (0, 0, 0, 1): H}
#: The insides of the tiers' tree, cells, by the page's width.
TREE_IN = {'wide_std': 39, 'wide_nat': 34, 'narrow': 26}
#: A tier's colour, its lines', its pulse's.
PALS = {'emu': ('node.emu', 'node.emu.dim', 'node.emu.pulse'),
        'sim': ('node.sim', 'node.sim.dim', 'node.sim.pulse'),
        'nat': ('node.nat', 'node.nat.dim', 'node.nat.pulse')}


def tier_palette(plan: Plan):
    """The colours of the plan's tier - its own, its lines', its pulse's - and the words its link goes by."""
    if plan.total == 0:
        return 'label', 'frame.hud', 'name', 'HOST / LOCAL'
    if plan.mode == 'EMU' and plan.emu:
        return (*PALS['emu'], 'EMU+SW / HYBRID RS485' if plan.sim else 'EMU / RENODE ARM M7')
    if plan.mode == 'EMU':
        return (*PALS['sim'], 'EMU->SW / FALLBACK')
    if plan.mode == 'NAT':
        tag = ' LIVE' if plan.link == 'live' else (' (NO BOARD)' if plan.link == 'none' else '')
        return (*PALS['nat'], 'HW / USB-RS485' + tag)
    return (*PALS['sim'], 'STAND-IN / SIMULATED' if plan.mode == 'STAND-IN' else 'SW / NATIVE C11 SIL')


def tier_box_title(plan: Plan):
    """The title of the box the boards stand in, its lines' colour and its own."""
    if plan.total == 0:
        return 'HOST LOCAL', 'frame.hud', 'label'
    if plan.mode == 'NAT':
        return 'NAT', 'node.nat.dim', 'node.nat'
    if plan.mode == 'EMU' and plan.emu:
        return ('EMU / SIM' if plan.sim else 'EMU'), 'node.emu.dim', 'node.emu'
    return 'SIM', 'node.sim.dim', 'node.sim'


def node_runtime(plan: Plan, wide: bool):
    """What a lone board of `plan` runs on, in a word, its colour and its lines'."""
    if plan.emu > 0:
        return ('RENODE' if wide else 'EMU'), 'node.emu', 'node.emu.dim'
    if plan.nat > 0:
        return 'HW', 'node.nat', 'node.nat.dim'
    return 'SW', 'node.sim', 'node.sim.dim'


def box_top(title, inner, border, title_style):
    """A box's top line, `title` in its middle, `inner` cells between its corners: (text, colour) runs."""
    tag = ' ' + title[:max(1, inner - 2)] + ' '
    pad = max(0, inner - len(tag))
    left = pad // 2
    return [(TL + H * left, border), (tag, title_style), (H * (pad - left) + TR, border)]


def box_bot(inner, border, port_ch=None):
    """A box's bottom line, the mark `port_ch` in its middle where a wire leaves there."""
    if port_ch is None or inner < 1:
        return [(BL + H * inner + BR, border)]
    left = inner // 2
    return [(BL + H * left, border), (port_ch, border), (H * (inner - left - 1) + BR, border)]


def box_row(parts, inner, border):
    """A box's row: the runs `parts` between its sides, filled to `inner` cells."""
    used = sum(len(t) for t, _s in parts)
    return [(V, border), *parts, *(([(' ' * (inner - used), '')]) if used < inner else ()), (V, border)]


def make_box(title, inner, border, title_sty, lines, rows_n=4, port_ch=None):
    """A box of `rows_n` rows about `lines` [(text, colour)], as many of them as fit."""
    rows = [box_top(title, inner, border, title_sty)]
    for i in range(max(1, rows_n - 2)):
        rows.append(box_row([(lines[i][0][:inner], lines[i][1])] if i < len(lines) else [], inner, border))
    return rows + [box_bot(inner, border, port_ch=port_ch)]


def pad_segs(segs, width, arrow=False, wire_sty=''):
    """The runs `segs` filled to `width` cells: with blanks, or with a wire to its `arrow`."""
    rem = width - sum(len(t) for t, _s in segs)
    if rem <= 0:
        return segs
    return segs + [(('>' if rem == 1 else H * (rem - 1) + '>') if arrow else ' ' * rem, wire_sty if arrow else '')]


def wire(length, now, wire_s, pulse_s, active=True, offset=0):
    """A wire of `length` cells to its arrow, its pulse where it runs at `now` while `active`."""
    if length <= 1:
        return [('>' if length == 1 else '', pulse_s if active else wire_s)]
    span = length - 1
    if not active:
        return [(H * span + '>', wire_s)]
    pos = (int(now * 6.0) + offset) % span
    return [(D * pos, wire_s)] * bool(pos) + [(PULSE, pulse_s)] + [(D * (span - pos - 1), wire_s)] * (pos + 1 < span) + [('>', pulse_s)]
