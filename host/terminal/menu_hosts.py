"""The signal path's left stage: the terminal's PC, the Soft RT FuSta and the Hard RT FuSa, boxed."""
from machine.aircraft import CRAFTS
from terminal.menu_boxes import TEE_D, TREE_IN, make_box, tier_palette, wire
from terminal.menu_nodes import Plan

#: The plant's picture: its most cells across, and the most for its rows, three a row and two, and no fewer than
#: PLANT_LEAST.
PLANT_MOST, PLANT_LEAST = 34, 17
#: The host's box alone, where the page needs no board: its inside, the wire and the box after it, cells, from LOCAL_FROM
#: columns up, and below.
LOCAL_FROM, LOCAL_WIDE, LOCAL_SLIM = 80, (20, 6, 21), (15, 4, 19)
#: Single-node box widths (matching `menu_diagram.NODE_WIDE` / `NODE_SLIM`) and multi-bus fan-out pages.
SINGLE_WIDE, SINGLE_SLIM = 17, 15
_FANOUT_NAMES = frozenset(('humanoid', 'quad', 'heliquad', 'ornithopter'))
#: The host's boxes side by side: the columns three take, or three before a real board, or two; their insides and the
#: wire after them, cells; the columns the tree takes a cell more from; the plant's least.
ABREAST_3, ABREAST_3_NAT, ABREAST_2 = 132, 127, 110
INSIDES_3, INSIDES_2, ABREAST_WIRE = (20, 17, 17), (20, 17), 5
TREE_MORE_FROM, ABREAST_PLANT = 114, 17
#: The host's boxes one over the other: their inside, and the columns a wide one takes; the wire's; what is left of the
#: columns for the wide tree; the plant's least; the rows three boxes stand apart from; the inside the long title takes.
STACK_WIDE, STACK_SLIM, STACK_FROM, STACK_WIRE_FROM, TREE_ROOM = 20, 13, 76, 74, 22
STACK_PLANT, APART_ROWS, TITLE_FROM = 15, 11, 17


def _stage_tree_in(plan: Plan, wide: bool) -> int:
    """Inside width of the node-tier box: multi-bus tree for fan-out pages, single-node box otherwise."""
    if plan.name in _FANOUT_NAMES:
        return TREE_IN[('wide_nat' if plan.mode == 'NAT' else 'wide_std') if wide else 'narrow']
    return SINGLE_WIDE if wide else SINGLE_SLIM


def _fusa_meta(plan: Plan):
    """The Hard RT FuSa's lines: its law, what its boards run on, that line's colour."""
    law = ('1kHz WBC + STO' if plan.name == 'humanoid'
           else '1kHz AERO + STO' if plan.name in CRAFTS
           else 'MODBUS + STO')
    if plan.mode == 'EMU' and plan.emu:
        return law, ('%dxM7 + %dxSW' % (plan.renodes, plan.sim) if plan.sim else '%dx ARM C-M7' % plan.renodes), 'node.emu'
    if plan.mode == 'NAT':
        return law, 'USB-RS485', 'node.nat'
    tag = 'SW FALLBACK' if plan.mode == 'EMU' else ('STAND-IN' if plan.mode == 'STAND-IN' else 'NATIVE SIL')
    return law, tag, 'node.sim'


def _left_specs(plan: Plan):
    """The host's boxes, left to right: each its title, its lines' colour, its title's, its lines."""
    from terminal import fusta_link
    f_host, is_local = fusta_link.active()
    if plan.total == 0:
        return (('Terminal (this PC)', 'frame.hud', 'name',
                 [(' ATLAS + DOCS', 'label'), (' LOCAL WORKSPACE', 'label'), (' 0 MCU NODES', 'label')]),)
    law, link_tag, link_sty = _fusa_meta(plan)
    fusa = ('Hard RT FuSa', 'frame.hud', 'name', [(' ISO 13849 Safety', 'label'), (' ' + law, 'label'), (' ' + link_tag, link_sty)])
    if plan.mode == 'NAT' or not is_local:
        main, dim, _p, _b = tier_palette(plan)
        role = ('Vision/Gait/Map' if plan.name == 'humanoid' else
                'Flight/Nav/Map' if plan.name in CRAFTS else 'Supervisor / CLI')
        return (('Terminal (this PC)', 'frame.hud', 'name', [(' Operator UX / wGPU', 'label'), (' ETH ' + f_host, main)]),
                ('Soft RT FuSta', dim, main, [(' ISO 25785-1', main), (' ' + role, 'label')]), fusa)
    return (('Terminal (this PC)', 'frame.hud', 'name',
             [(' + Soft RT FuSta', 'node.emu' if plan.mode == 'EMU' else 'node.sim'),
              (' ISO 25785-1 Host', 'label'), (' ETH ' + f_host, 'label')]), fusa)


def _floated(box, width, h_rows):
    """`box` in the middle of `h_rows` rows, blanks `width` cells wide over and under the box."""
    top = max(0, (h_rows - len(box)) // 2)
    out = [[(' ' * width, '')] for _ in range(h_rows)]
    out[top:top + len(box)] = box
    return out


def _local_stage(spec, box_w, h_rows, cap_w):
    """`left_stage` of a page that needs no board: the one box `spec`, the plant's picture no wider than `cap_w`."""
    inner, stem_w, mid_w = LOCAL_WIDE if box_w >= LOCAL_FROM else LOCAL_SLIM
    left_w = inner + 2
    thumb_w = min(PLANT_MOST, max(12, box_w - left_w - stem_w - mid_w - 2), cap_w)
    box = make_box(spec[0], inner, spec[1], spec[2], spec[3], min(h_rows, 5 if h_rows >= 5 else 4))
    return _floated(box, left_w, h_rows), h_rows // 2, mid_w, True, stem_w, thumb_w


def _abreast(plan: Plan, specs, widths, h_rows, now):
    """The boxes `specs` side by side, `widths` inside, in `h_rows` rows, the wire from each to the next on the middle one."""
    _main, dim, pulse, _badge = tier_palette(plan)
    mid_r = h_rows // 2
    boxes = [make_box(sp[0], w, sp[1], sp[2], sp[3], min(h_rows, 5 if h_rows >= 5 else 4))
             for sp, w in zip(specs, widths)]
    tops = [max(0, min(h_rows - len(b), mid_r - len(b) // 2)) for b in boxes]
    out = []
    for r in range(h_rows):
        row = []
        for idx, (box, w, top) in enumerate(zip(boxes, widths, tops)):
            if idx:
                row.extend(wire(3, now, dim, pulse, plan.total > 0, idx) if r == mid_r else [('   ', '')])
            bi = r - top
            row.extend(box[bi] if 0 <= bi < len(box) else [(' ' * (w + 2), '')])
        out.append(row)
    return out


def _stacked(plan: Plan, specs, inner, h_rows):
    """The boxes `specs` one over the other, `inner` cells inside, in `h_rows` rows, a wire down between them where the
    rows hold one: the rows, and the one the wire to the boards leaves on."""
    _main, dim, pulse, _badge = tier_palette(plan)
    n, width = len(specs), inner + 2
    gaps = 1 if h_rows >= (APART_ROWS if n == 3 else 9) else 0
    each, rem = divmod(h_rows - gaps * (n - 1), n)
    heights = [each + (i >= n - rem) for i in range(n)]
    out, row_idx, in_row, cx = [], 0, h_rows // 2, width // 2
    conn = [(' ' * cx, ''), ('v', pulse if plan.total > 0 else dim), (' ' * (width - cx - 1), '')]
    for i, sp in enumerate(specs):
        nxt = i + 1 < n
        box = make_box(sp[0], inner, sp[1], sp[2], sp[3], heights[i],
                       'v' if nxt and not gaps else (TEE_D if nxt else None))
        if not nxt:
            in_row = row_idx + heights[i] // 2
        out.extend(box)
        row_idx += len(box) + gaps
        if nxt and gaps:
            out.append(conn)
    return out[:h_rows], min(h_rows - 1, in_row)


def _in_one(split_fusta, inner, h_rows):
    """The host's stages in the one box, `inner` cells inside, that `h_rows` rows hold, the FuSta a machine of its own
    where `split_fusta`."""
    lines = ([(' ISO 25785-1 FuSta', 'node.nat'), (' ISO 13849 FuSa', 'label')] if split_fusta
             else [(' +SoftRT ISO25785-1', 'label'), (' ->HardRT ISO13849', 'label')])
    title = ('PC->FuSta->FuSa' if split_fusta else 'PC+FuSta->FuSa') if inner >= TITLE_FROM else 'PC>FuSta>FuSa'
    return make_box(title, inner, 'frame.hud', 'name', lines, min(h_rows, 4 if h_rows >= 5 else 3))


def _stage_stem(plan: Plan, box_w: int, abreast: bool) -> int:
    """Wire width between host and node boxes: 6 cells for MODBUS labels when space allows."""
    single = plan.name not in _FANOUT_NAMES and plan.mode != 'NAT'
    if abreast:
        return 6 if single else ABREAST_WIRE
    return (6 if single else 5) if box_w >= STACK_WIRE_FROM else 4


def _thumb_w(box_w: int, used: int, least: int, cap_w: int) -> int:
    """Plant preview width fitting inside `box_w` without exceeding `PLANT_MOST` or `cap_w`."""
    room_w = box_w - used
    width = min(PLANT_MOST, max(least, room_w), cap_w)
    return min(width, room_w) if room_w >= 12 else width


def left_stage(plan: Plan, box_w, h_rows, now):
    """The host's boxes in `h_rows` rows of a schematic `box_w` cells wide: (the rows' runs, the row the wire leaves on,
    the tree's cells, whether the tree is the wide one, the wire's cells, the plant's)."""
    specs = _left_specs(plan)
    n, tree = len(specs), _stage_tree_in(plan, True)
    cap_w = max(PLANT_LEAST, (h_rows - 2) * 3 + 2)
    if n == 1:
        return _local_stage(specs[0], box_w, h_rows, cap_w)

    wide_lim = (ABREAST_3_NAT if plan.mode == 'NAT' else ABREAST_3) if n == 3 else ABREAST_2
    if box_w >= wide_lim:
        stem_w = _stage_stem(plan, box_w, True)
        widths, mid_w = INSIDES_3 if n == 3 else INSIDES_2, tree + (3 if box_w < TREE_MORE_FROM else 4)
        left_w = sum(w + 2 for w in widths) + 3 * (n - 1)
        thumb_w = _thumb_w(box_w, left_w + stem_w + mid_w + 2, ABREAST_PLANT, cap_w)
        return _abreast(plan, specs, widths, h_rows, now), h_rows // 2, mid_w, True, stem_w, thumb_w

    inner = STACK_WIDE if box_w >= STACK_FROM else STACK_SLIM
    left_w, stem_w = inner + 2, _stage_stem(plan, box_w, False)
    tree_wide = box_w >= left_w + stem_w + tree + TREE_ROOM
    mid_w = (tree + 3) if tree_wide else (_stage_tree_in(plan, False) + 4)
    thumb_w = _thumb_w(box_w, left_w + stem_w + mid_w + 2, STACK_PLANT, cap_w)
    if h_rows >= 9:
        rows, in_row = _stacked(plan, specs, inner, h_rows)
    else:
        rows, in_row = _floated(_in_one(n == 3, inner, h_rows), left_w, h_rows), h_rows // 2
    return rows, in_row, mid_w, tree_wide, stem_w, thumb_w
