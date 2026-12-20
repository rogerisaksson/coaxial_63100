"""The QUAD page's traces: height and power, bus and peak temperature, over the last half minute.

    lines = heights(trace, now, width)      # the height, m up its left; the power, W down its right
    lines = buses(trace, now, width)        # the bus, V up its left; the hottest board, C down its right

`trace` is [(s, m, V, W, C)], the flight's clock first; a curve's scale stands on its own side in
its own ink. A column of dots is its samples' mean, the power's most a spike over it: what the
rotors took for a pass before the boards' envelopes had it back.
"""
import math

from coaxial.draw import braille
from machine.aircraft import flightpack, quad
from machine.body.heat import AMBIENT_C
from machine.rig.ansi import RESET

#: The traces' span, s; the height's top, m, the band drawn linear from the floor, m, and the
#: share of the plot it takes; the heights labelled up its left edge, m.
TRACE_S, TOP_M, LINEAR_M, LINEAR_SHARE = 30.0, 200.0, 2.0, 0.3
MARKS = (0.0, 0.1, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0)

#: The power's scale, W to at least this in steps of POWER_STEP_W; the bus's and the
#: temperature's, over at least these about what they were, V and K; each plot's rows.
POWER_W, POWER_STEP_W, BUS_V, TEMP_K, HEIGHT_ROWS, BUS_ROWS = 1000.0, 500.0, 6.0, 10.0, 7, 4

#: The inks, as the side column takes them: SGR over a string, not rich's styles. A plot's
#: left curve and its scale, its right one's: the height's and the bus's, the power's and the
#: temperature's (both plots alike).
LEFT, RIGHT = '\x1b[38;5;51m', '\x1b[38;5;207m'
LEFT_HEAD, RIGHT_HEAD = '\x1b[38;2;210;255;255m', '\x1b[38;2;255;210;255m'
#: Tektronix oscilloscope faint graticule dot and right-curve peak-hold marker inks.
GRATICULE_INK, PEAK_INK = '\x1b[38;2;24;54;60m', '\x1b[38;2;146;64;128m'
GRATICULE_STEP, PEAK_TAIL_COLS = 5, 4
GRATICULE_DOT, PEAK_BAR = 0x02, 0x09
_LOG_SPAN = math.log10(TOP_M / LINEAR_M)
_ARR_TAG = object()
VEC_MIN = 64


def height_y(h):
    """A height on the trace's scale, 0 at the floor to 1 at its top: linear to LINEAR_M, then
    logarithmic."""
    if h <= LINEAR_M:
        return LINEAR_SHARE * max(0.0, h) / LINEAR_M
    return min(1.0, LINEAR_SHARE + (1.0 - LINEAR_SHARE) * math.log10(h / LINEAR_M)
               / math.log10(TOP_M / LINEAR_M))


def _bin_arrays(ts, shares, now, dots_x):
    """Vectorized column binning for `(ts, shares)` NumPy arrays, matching scalar `_dots` exactly."""
    import numpy as np
    if not math.isfinite(now) or len(ts) == 0:
        return [0.0] * dots_x, [0] * dots_x, [-math.inf] * dots_x, {}
    fin = np.isfinite(ts) & np.isfinite(shares)
    if not fin.any():
        return [0.0] * dots_x, [0] * dots_x, [-math.inf] * dots_x, {}
    ts_f, sh_f = ts[fin], shares[fin]
    xs = np.rint((1.0 - (now - ts_f) / TRACE_S) * (dots_x - 1)).astype(np.int64)
    in_b = (xs >= 0) & (xs < dots_x)
    xi, si = xs[in_b], sh_f[in_b]
    counts = np.bincount(xi, minlength=dots_x)
    sums = np.bincount(xi, weights=si, minlength=dots_x)
    peaks = np.full(dots_x, -np.inf, dtype=np.float64)
    if len(xi):
        np.maximum.at(peaks, xi, si)
    extras = {}
    if not in_b.all():
        for x_o, s_o in zip(xs[~in_b].tolist(), sh_f[~in_b].tolist()):
            col = extras.setdefault(x_o, [0.0, 0, -math.inf])
            col[0] += s_o
            col[1] += 1
            if s_o > col[2]:
                col[2] = s_o
    return sums.tolist(), counts.tolist(), peaks.tolist(), extras


def _bin(points, now, dots_x):
    """`_bin_arrays` of `points` [(s, share)], one after the other: what is not finite left out."""
    sums, counts, peaks, extras = [0.0] * dots_x, [0] * dots_x, [-math.inf] * dots_x, {}
    base_x = dots_x - 1
    for t, share in points:
        if not (math.isfinite(t) and math.isfinite(share) and math.isfinite(now)):
            continue
        x = int(round((1.0 - (now - t) / TRACE_S) * base_x))
        if 0 <= x < dots_x:
            sums[x] += share
            counts[x] += 1
            if share > peaks[x]:
                peaks[x] = share
        else:
            col = extras.setdefault(x, [0.0, 0, -math.inf])
            col[0] += share
            col[1] += 1
            if share > col[2]:
                col[2] = share
    return sums, counts, peaks, extras


def _columns(points, now, dots_x):
    """[(a column of dots, its samples' mean, their most)] of `points` in order, those beside the plot too: a line from
    one enters it."""
    whole = isinstance(points, tuple) and len(points) == 3 and points[0] is _ARR_TAG
    sums, counts, peaks, extras = (_bin_arrays(points[1], points[2], now, dots_x) if whole else _bin(points, now, dots_x))
    beside = [(x, extras[x][0] / extras[x][1], extras[x][2]) for x in sorted(extras)]
    return ([c for c in beside if c[0] < 0]
            + [(x, sums[x] / counts[x], peaks[x]) for x in range(dots_x) if counts[x]]
            + [c for c in beside if c[0] >= dots_x])


def _dots(points, now, wide, rows, rule=None, spikes=False):
    """`points` [(s, share)] - 0 the foot, 1 the top - over the last TRACE_S as a grid of
    braille bits, `rows` by `wide` cells, a dotted `rule` across at that share; `spikes` each
    column's most drawn up from its mean."""
    dots_x, dots_y = wide * 2, rows * 4
    cells = [[0] * wide for _ in range(rows)]

    def dot(x, y):
        if 0 <= x < dots_x and 0 <= y < dots_y:
            cells[y // 4][x // 2] |= braille.BIT[x % 2][y % 4]

    def row_of(share):
        s_val = share if math.isfinite(share) else 0.0
        return dots_y - 1 - int(round(max(0.0, min(1.0, s_val)) * (dots_y - 1)))
    if rule is not None:
        for x in range(0, dots_x, 3):
            dot(x, row_of(rule))
    # A column of dots its samples' mean: every pass joined to the next, the power was a comb
    # of the rotors' loops at their clamp.
    was = None
    for x, mean_s, max_s in _columns(points, now, dots_x):
        y = row_of(mean_s)
        if was is not None:
            span_y = abs(y - was[1])
            step_y = 1 if y > was[1] else -1
            dx = x - was[0]
            denom = span_y if span_y > 1 else 1
            for k in range(1, span_y + 1):
                dot(was[0] + dx * k // denom, was[1] + step_y * k)
        dot(x, y)
        if spikes:
            for peak in range(row_of(max_s), y):
                dot(x, peak)
        was = (x, y)
    return cells


def _newest(cells):
    """The rightmost column of `cells` with a dot in it, -1 where none has: the newest sample's."""
    return max((c for row in cells for c, bits in enumerate(row) if bits), default=-1)


def _crossed(under, over, inks, heads, tail_from, mid):
    """A row of both curves in their inks, `inks` (the left's, the right's) and `heads` (each one's newest column, lit as a
    beam's): where neither runs, the right's peak held from column `tail_from`, the graticule's dots on the middle row
    (`mid`)."""
    (left, right), (head_l, head_r) = inks, heads
    row, ink = [], None
    for c, (a, b) in enumerate(zip(under, over)):
        bits, want = a | b, left
        if b:
            want = RIGHT_HEAD if c == head_r else right
        elif a:
            want = LEFT_HEAD if c == head_l else left
        elif c >= tail_from:
            bits, want = PEAK_BAR, PEAK_INK
        elif mid and c % GRATICULE_STEP == 2:
            bits, want = GRATICULE_DOT, GRATICULE_INK
        if want != ink:
            row.append(want)
            ink = want
        row.append(braille.ALL[bits])
    return ''.join(row)


def plot(now, width, rows, left, right, rule=None, spikes=False):
    """Two curves over the last TRACE_S as `rows` lines `width` cells wide: `left` and `right`
    each ([(s, share)], {row: label}, ink), its labels on its own side in its ink, `rule` the
    left's dotted line, `spikes` the right's most a column; a cell both cross is the right's."""
    wide = max(4, width - 15)
    under = _dots(left[0], now, wide, rows, rule)
    over = _dots(right[0], now, wide, rows, spikes=spikes)
    # Highlight the newest (rightmost) live sample column with incandescent oscilloscope beam bloom.
    heads = _newest(under) if left[2] == LEFT else -1, _newest(over) if right[2] == RIGHT else -1
    peak_r = min((r for r in range(rows) if any(over[r])), default=-1)
    peak_start = max(0, wide - PEAK_TAIL_COLS)
    lines = []
    for r in range(rows):
        row = _crossed(under[r], over[r], (left[2], right[2]), heads, peak_start if r == peak_r and r < rows - 1 else wide,
                       r == rows // 2)
        lines.append(left[2] + ('%5s \u2524' % left[1][r] if r in left[1] else '      \u2502') + RESET
                     + row + right[2]
                     + ('\u251c %s' % right[1][r] if r in right[1] else '\u2502') + RESET)
    return lines


def _range(values, least, steps=1):
    """(low, high) whole about `values`, `least` apart at least and a whole number a step of
    `steps`."""
    finite = [v for v in values if math.isfinite(v)] or [0.0]
    high = math.ceil(max(finite))
    low = min(high - least, math.floor(min(finite)))
    return high - steps * math.ceil((high - low) / steps), high


def _range_arr(vals, least, steps=1, default=0.0):
    """Vectorized `_range` for a float64 NumPy array `vals` with non-finite entries ignored."""
    import numpy as np
    fin = vals[np.isfinite(vals)]
    if len(fin) == 0:
        lo_v = hi_v = default
    else:
        lo_v, hi_v = float(fin.min()), float(fin.max())
    high = math.ceil(hi_v)
    low = min(high - least, math.floor(lo_v))
    return high - steps * math.ceil((high - low) / steps), high


def heights(trace, now, width):
    """The height, its marks up its left and the stop's line dotted; the four's power down
    its right, to the half kilowatt over its most, a pass's most a spike."""
    marks = {HEIGHT_ROWS - 1 - min(HEIGHT_ROWS - 1, int(height_y(m) * (HEIGHT_ROWS - 1) + 0.5)):
             '%g' % m for m in MARKS}
    n = len(trace)
    if n >= VEC_MIN:
        import numpy as np
        ts = np.fromiter((r[0] for r in trace), np.float64, count=n)
        hs = np.fromiter((r[1] for r in trace), np.float64, count=n)
        ws = np.fromiter((r[3] for r in trace), np.float64, count=n)
        fin_w = ws[np.isfinite(ws)]
        max_w = float(fin_w.max()) if len(fin_w) else 0.0
        top = max(POWER_W, POWER_STEP_W * math.ceil(max_w / POWER_STEP_W))
        safe_h = np.maximum(hs, LINEAR_M)
        hy = np.where(hs <= LINEAR_M, LINEAR_SHARE * np.maximum(0.0, hs) / LINEAR_M,
                      np.minimum(1.0, LINEAR_SHARE + (1.0 - LINEAR_SHARE) * np.log10(safe_h / LINEAR_M) / _LOG_SPAN))
        hy = np.where(np.isfinite(hs), hy, 1.0)
        return plot(now, width, HEIGHT_ROWS,
                    ((_ARR_TAG, ts, hy), marks, LEFT),
                    ((_ARR_TAG, ts, ws / top), {0: '%gkW' % (top / 1000.0), HEIGHT_ROWS - 1: '0'}, RIGHT),
                    rule=height_y(quad.FLOOR_M), spikes=True)
    max_w = max((w for _t, _h, _v, w, _c in trace if math.isfinite(w)), default=0.0)
    top = max(POWER_W, POWER_STEP_W * math.ceil(max_w / POWER_STEP_W))
    return plot(now, width, HEIGHT_ROWS,
                ([(t, height_y(h)) for t, h, _v, _w, _c in trace], marks, LEFT),
                ([(t, w / top) for t, _h, _v, w, _c in trace],
                 {0: '%gkW' % (top / 1000.0), HEIGHT_ROWS - 1: '0'}, RIGHT),
                rule=height_y(quad.FLOOR_M), spikes=True)


def _bus_arrays(trace, n):
    """(the bus's range, V, the hottest node's, C, each one's curve) of a trace of `n` samples, as arrays."""
    import numpy as np
    ts = np.fromiter((r[0] for r in trace), np.float64, count=n)
    vs = np.fromiter((r[2] for r in trace), np.float64, count=n)
    cs = np.fromiter((math.nan if r[4] is None else r[4] for r in trace), np.float64, count=n)
    low, high = _range_arr(vs, BUS_V, BUS_ROWS - 1, flightpack.open_volts(1.0))
    cool, hot = _range_arr(cs, TEMP_K, 1, AMBIENT_C)
    return (low, high), (cool, hot), (_ARR_TAG, ts, (vs - low) / (high - low)), (_ARR_TAG, ts, (cs - cool) / (hot - cool))


def _bus_points(trace):
    """`_bus_arrays` of a short trace, its points one after the other."""
    low, high = _range([v for _t, _h, v, _w, _c in trace] or [flightpack.open_volts(1.0)], BUS_V,
                       BUS_ROWS - 1)
    warm = [(t, c) for t, _h, _v, _w, c in trace if c is not None]
    cool, hot = _range([c for _t, c in warm] or [AMBIENT_C], TEMP_K)
    return ((low, high), (cool, hot), [(t, (v - low) / (high - low)) for t, _h, v, _w, _c in trace],
            [(t, (c - cool) / (hot - cool)) for t, c in warm])


def buses(trace, now, width):
    """The bus, V up its left - a mark a row - and the boards' hottest node, C down its
    right, each on the range it had; inked and marked as the height and the power are."""
    n = len(trace)
    (low, high), (cool, hot), volts, warmth = _bus_arrays(trace, n) if n >= VEC_MIN else _bus_points(trace)
    return plot(now, width, BUS_ROWS,
                (volts, {r: '%g' % (high - r * (high - low) / (BUS_ROWS - 1)) for r in range(BUS_ROWS)}, LEFT),
                (warmth, {0: '%gC' % hot, BUS_ROWS - 1: '%g' % cool}, RIGHT))
