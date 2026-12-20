"""A traced reduction in C11 (`tools.cores.emit`): its axes in numpy's order, its sums pairwise."""
import numpy as np


def lit(x):
    """A double's exact C literal."""
    if x != x:
        return '(0.0 / 0.0)'
    if x in (float('inf'), float('-inf')):
        return '(%s1.0 / 0.0)' % ('-' if x < 0 else '')
    return '%s' % float.hex(x) if x != 0.0 or np.signbit(x) is False else ('-0.0' if np.signbit(x) else '0.0')


def _spread(src, out, axes):
    """(the result's own axes among the source's, the result's step along each of the source's, 0 along a reduced one)."""
    nd = len(src.shape)
    oaxes = [d for d in range(nd) if d not in axes] if len(out.shape) < nd else list(range(nd))
    ostride = [0] * nd
    for d, step in zip(oaxes, out.strides):
        ostride[d] = 0 if d in axes else step
    return oaxes, ostride


def _coalesced(src, ostride, axes):
    """[[length, the source's step, the result's, whether it is reduced]] of the source's axes outer to inner by stride,
    neighbours numpy's iterator coalesces one."""
    groups: list = []
    for d in sorted((d for d in range(len(src.shape)) if src.shape[d] > 1), key=lambda d: (-src.strides[d], d)):
        n, step, ostep, cut = src.shape[d], src.strides[d], ostride[d], d in axes
        if groups and groups[-1][3] == cut and groups[-1][1] == step * n and groups[-1][2] == ostep * n:
            groups[-1] = [groups[-1][0] * n, step, ostep, cut]
        else:
            groups.append([n, step, ostep, cut])
    return groups or [[1, 0, 0, True]]


def _started(w, st, oaxes):
    """Each element of the result at its start: a sum's 0, a product's 1 (or `initial`), min's and max's first."""
    op, src, axes, initial = st.args

    def first(idx):
        if op in ('add', 'multiply') or initial is not None:
            start = {'add': 0.0, 'multiply': 1.0}.get(op) if initial is None else float(initial)
            return ['%s = %s;' % (w.ref(st.out, idx), lit(start))]
        at = ['0'] * len(src.shape)
        for d, i in zip(oaxes, idx):
            at[d] = '0' if d in axes else i
        return ['%s = %s;' % (w.ref(st.out, idx), w.ref(src, at))]
    return w.loops(st.out.shape, first)


def reduced(w, _prog, st):
    """numpy's reduction in its own order: the source's axes outer to inner by stride, neighbours its
    iterator coalesces one; along an innermost reduced run a sum pairwise (npsum_s), else each in
    turn; a sum from zero, a product from one (or `initial`), min and max from the first; a source of
    none its start alone."""
    op, src, axes, _initial = st.args
    oaxes, ostride = _spread(src, st.out, axes)
    lines = _started(w, st, oaxes)
    if 0 in src.shape:
        return lines
    groups = _coalesced(src, ostride, axes)
    idx = ['g%d' % k for k in range(len(groups))]

    def place(r, k, which):
        return w.at(r.buffer, r.offset, [('stride', g[which]) for g in groups[:k]], idx[:k])
    pad, k = '  ', len(groups) - 1
    for j, (n, _s, _o, _c) in enumerate(groups[:-1]):
        lines.append(pad + 'for (long g%d = 0; g%d < %d; g%d++) {' % (j, j, n, j))
        pad += '  '
    n, step, _o, cut = groups[-1]
    if cut and op == 'add':
        o = place(st.out, k, 2)
        lines.append(pad + '%s = %s + npsum_s(&%s, %d, %d);' % (o, o, place(src, k, 1), n, step))
    else:
        o, x = place(st.out, k + 1, 2), place(src, k + 1, 1)
        rule = {'add': '%s + %s', 'multiply': '%s * %s', 'minimum': 'npminimum(%s, %s)',
                'maximum': 'npmaximum(%s, %s)'}[op]
        lines += [pad + 'for (long g%d = 0; g%d < %d; g%d++) {' % (k, k, n, k), pad + '  %s = %s;' % (o, rule % (o, x)),
                  pad + '}']
    for j in reversed(range(len(groups) - 1)):
        lines.append('  ' + '  ' * j + '}')
    return lines
