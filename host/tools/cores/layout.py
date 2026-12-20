"""A traced program's layout (`tools.cores.emit`): its elementwise temps folded, its buffers laid.

An elementwise temp written once and read by one later elementwise statement alone folded into its
reader (`fused`); each buffer's place in one workspace by when it lives (`lay`); the blocks its
inputs and outputs are laid in (`blocks`).
"""
import numpy as np

from tools.cores.trace import Ref


def blocks(shapes):
    """([(start, stop)] of each array of `shapes` in one block laid in order, the block's doubles)."""
    spans, at = [], 0
    for shape in shapes:
        size = int(np.prod(shape))
        spans.append((at, at + size))
        at += size
    return spans, at


def cstrides(shape):
    out, step = [], 1
    for n in reversed(shape):
        out.append(step)
        step *= n
    return list(reversed(out))


def leaves(node):
    """An elementwise tree's ('ref', Ref) leaves."""
    if node[0] == 'ref':
        yield node
    elif node[0] not in ('scalar', 'const'):
        for k in node[1:]:
            yield from leaves(k)


def same_ref(a, b):
    return (a.buffer is b.buffer and a.offset == b.offset and a.strides == b.strides and a.shape == b.shape)


def _put(node, target, tree):
    """`node` with each leaf reading `target` replaced by `tree`."""
    if node[0] == 'ref':
        return tree if same_ref(node[1], target) else node
    if node[0] in ('scalar', 'const'):
        return node
    return (node[0],) + tuple(_put(k, target, tree) for k in node[1:])


def _users(sts):
    """({a buffer's id: the statements that write it}, {... that read it}) of `sts`, by their places."""
    writers, readers = {}, {}
    for k, st in enumerate(sts):
        for b in writes(st):
            writers.setdefault(b.id, []).append(k)
        for b in reads(st):
            readers.setdefault(b.id, []).append(k)
    return writers, readers


def _read_by(k, st, outs, writers, readers):
    """The place of the one statement that reads what `st`, the `k`th, writes: an elementwise temp, whole, written there
    alone and none of the program's `outs`; None where it is not such a one."""
    if st.kind != 'ew':
        return None
    b = st.out.buffer
    if (b.role != 'temp' or b.id in outs or writers.get(b.id) != [k]
            or len(set(readers.get(b.id, []))) != 1 or st.out.offset != 0 or b.size != int(np.prod(st.out.shape))):
        return None
    return readers[b.id][0]


def _folds(prog, sts, k, j, gone):
    """Whether the `k`th statement's tree may stand in the `j`th's: that one elementwise and of its shape, reading it
    element for element, and nothing it read written between them, those `gone` aside."""
    st, use = sts[k], sts[j]
    if use.kind != 'ew' or use.out.shape != st.out.shape:
        return False
    hits = [leaf for leaf in leaves(use.args) if leaf[1].buffer is st.out.buffer]
    if not hits or any(not same_ref(leaf[1], st.out) for leaf in hits):
        return False
    read = {leaf[1].buffer.id for leaf in leaves(st.args)}
    theirs = any(prog.buffers[i].role == 'extern' for i in read)
    return not any((theirs and sts[i].kind == 'mj') or read & {x.id for x in writes(sts[i])}
                   for i in range(k + 1, j) if i not in gone)


def fused(prog):
    """`prog`'s statements with each elementwise temp written once and read by one later elementwise
    statement alone, element for element, folded into that statement's tree - none of what it read
    written between - a MuJoCo call writes every extern. The per-element arithmetic numpy's, its
    temps gone."""
    sts = list(prog.statements)
    writers, readers = _users(sts)
    outs = {r.buffer.id for r in prog.outs}
    gone = set()
    for k, st in enumerate(sts):
        j = _read_by(k, st, outs, writers, readers)
        if j is None or not _folds(prog, sts, k, j, gone):
            continue
        use = sts[j]
        sts[j] = type(use)(use.kind, use.out, _put(use.args, st.out, st.args), use.value, use.where)
        for leaf in leaves(st.args):
            readers.setdefault(leaf[1].buffer.id, []).append(j)
        gone.add(k)
    return [st for k, st in enumerate(sts) if k not in gone]


def _spans(prog, statements):
    """({a buffer's id: the first statement that touches it}, {... the last}, {an output that is its whole buffer in C
    order: its place among the program's}); an output lasts past the last statement."""
    last, first, outs = {}, {}, {}
    for k, st in enumerate(statements):
        for b in touched(st):
            first.setdefault(b.id, k)
            last[b.id] = k
    for k, r in enumerate(prog.outs):
        b = r.buffer
        last[b.id] = len(statements)
        if (b.role not in ('in', 'extern') and r.offset == 0 and r.strides == tuple(cstrides(r.shape))
                and b.size == int(np.prod(r.shape))):
            outs.setdefault(b.id, k)
    return first, last, outs


def _room(free, top, size):
    """(where `size` doubles go: the first place of `free` that holds them, else past `top`; what is free then; the top)."""
    spot = next((s for s in free if s[1] >= size), None)
    if spot is None:
        return top, free, top + size
    free.remove(spot)
    return spot[0], _merged(free + [(spot[0] + size, spot[1] - size)]) if spot[1] > size else free, top


def lay(prog, statements=None):
    """Each buffer's place: inputs by their order, externs by theirs; an output that is its whole
    buffer in C order the caller's own array; the rest in one workspace, a place free once the
    statement after its last has run; (places, the workspace's doubles)."""
    statements = prog.statements if statements is None else statements
    first, last, outs = _spans(prog, statements)
    starts = {}
    for bid, k in first.items():
        starts.setdefault(k, []).append(bid)
    at, free, top, ending = {}, [], 0, {}
    for k in range(len(statements) + 1):
        for bid in ending.pop(k, ()):
            free = _merged(free + [(at[bid], prog.buffers[bid].size)])
        for bid in starts.get(k, ()):
            b = prog.buffers[bid]
            if b.role in ('in', 'extern') or bid in outs:
                continue
            at[bid], free, top = _room(free, top, b.size)
            ending.setdefault(last[bid] + 1, []).append(bid)
    return {'at': at, 'in': {b.id: k for k, b in enumerate(prog.ins)}, 'out': outs,
            'ext': {b.id: k for k, b in enumerate(prog.externs)}}, top


def _merged(free):
    """Free places sorted, the touching ones one."""
    out = []
    for start, size in sorted(free):
        if out and out[-1][0] + out[-1][1] == start:
            out[-1] = (out[-1][0], out[-1][1] + size)
        else:
            out.append((start, size))
    return out


def _called(st, written=False):
    """The buffers a MuJoCo call is handed, those not const alone where `written`."""
    return [k[1].buffer for k in st.args[1] if k[0] == 'buf' and not (written and k[2])]


def writes(st):
    """The buffers a statement writes: its own, a MuJoCo call's buffers not const, a solve's scratch."""
    if st.kind == 'mj':
        return _called(st, written=True)
    if st.kind == 'solve':
        return [st.out.buffer, st.args[4].buffer]
    return [st.out.buffer]


def reads(st):
    """The buffers a statement reads."""
    if st.kind == 'ew':
        return [leaf[1].buffer for leaf in leaves(st.args)]
    if st.kind == 'einsum':
        return [r.buffer for r in st.args[1] if not isinstance(r, tuple)]
    if st.kind in ('matmul', 'solve'):
        return [side[0].buffer for side in st.args[:2] if side is not None and isinstance(side[0], Ref)]
    if st.kind == 'reduce':
        return [st.args[1].buffer]
    if st.kind == 'mj':
        return _called(st)
    at = {'gather': 0, 'scatter': 1}.get(st.kind)
    return [] if at is None or st.args[at] is None else [st.args[at]]


def touched(st):
    return writes(st) + reads(st)
