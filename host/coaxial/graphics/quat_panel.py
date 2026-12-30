"""Tektronix P31 S3 quaternion sphere (FDAI) and 4-channel oscilloscope for Board Attitude."""
import collections
import math
import threading
import time
from typing import Any

from rich.text import Text

from coaxial.graphics import foc_panel
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y
from tools.cores import raster_retro as c_retro

#: The last of the four traces, its end marked.
LAST_TRACE = 3

#: Panel geometry matching `stage.hud` 36-cell inner width (14 sphere + 1 divider + 21 panel).
QUAT_H = 6
_WAKE_MAX = 12
_Q_HIST: dict[str, Any] = {
    't': -1.0,
    'prev_q': None,
    'omega_dps': 0.0,
    'i': collections.deque(maxlen=foc_panel.WAVE_DOTS),
    'j': collections.deque(maxlen=foc_panel.WAVE_DOTS),
    'k': collections.deque(maxlen=foc_panel.WAVE_DOTS),
    'w': collections.deque(maxlen=foc_panel.WAVE_DOTS),
    'wx': collections.deque(maxlen=_WAKE_MAX),
    'wy': collections.deque(maxlen=_WAKE_MAX),
}
_LOCK = threading.Lock()

#: C11 `rs_quat_sphere` kind -> Tektronix P31 RGB palette.
_SPHERE_INKS = (
    foc_panel.GRAT_INK,    # 0: unused
    foc_panel.GRAT_INK,    # 1: outer P31 rim
    foc_panel.AXIS_INK,    # 2: tilted equator / meridian
    foc_panel.WAKE_HI,     # 3: phosphor wake trail
    foc_panel.WAVE_B_INK,  # 4: rotated Y body axis (cyan)
    foc_panel.WARN_INK,    # 5: rotated X body axis (amber)
    foc_panel.VEC_INK,     # 6: rotated Z body axis (P31 green)
    foc_panel.TITLE_INK,   # 7: quaternion axis-angle vector
    foc_panel.TIP_INK,     # 8: hot beam tip
)

#: C11 `rs_quat_waves` kind -> Tektronix P31 4-channel RGB palette.
_WAVE_INKS = (
    foc_panel.AXIS_INK,    # 0: unused
    foc_panel.AXIS_INK,    # 1: zero axis & +-1 rails
    foc_panel.VAL_INK,     # 2: qw (real, bright P31 white-green)
    foc_panel.WARN_INK,    # 3: qk (amber)
    foc_panel.WAVE_B_INK,  # 4: qj (cyan)
    foc_panel.WAVE_A_INK,  # 5: qi (P31 green)
    foc_panel.TIP_INK,     # 6: beam head bloom
)


def _reset_unlocked():
    _Q_HIST['t'] = -1.0
    _Q_HIST['prev_q'] = None
    _Q_HIST['omega_dps'] = 0.0
    for key in ('i', 'j', 'k', 'w', 'wx', 'wy'):
        _Q_HIST[key].clear()


def reset_quat_scope():
    """Clear stored quaternion oscilloscope traces, sphere wake, and rate estimate."""
    with _LOCK:
        _reset_unlocked()


#: The sphere's, raster_retro.c's rs_quat_sphere's: the rim's room over and under, dots; how an axis is seen, the share of
#: z it stands up by and of y it stands down by - a circle's flattening too -; an axis's length and the rotation's, shares
#: of the rim; the least turn an axis is drawn for, its half angle's sine.
RIM_Y, TILT_Z, TILT_Y, AXIS_LONG, TURN_LONG, TURN_LEAST = 1.2, 0.94, 0.30, 0.72, 0.96, 0.02


def sphere_py(w_cells: int, h_cells: int, qi: float, qj: float, qk: float, qw: float,
               wake_x=(), *, wake_y=()):
    """Pure-Python fallback matching `rs_quat_sphere` bit-for-bit."""
    n = w_cells * h_cells
    bits, kind = [0] * n, [0] * n
    w_px, h_px = w_cells * DOTS_X, h_cells * DOTS_Y
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) * 0.5
    rx, ry = cx - 1.5, cy - RIM_Y

    def plot(ix, iy, k):
        if not (0 <= ix < w_px and 0 <= iy < h_px):
            return
        idx = (iy // DOTS_Y) * w_cells + (ix // DOTS_X)
        bits[idx] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
        if k >= kind[idx]:
            kind[idx] = k

    def seg(x0, y0, x1, y1, steps, k):
        inv = 1.0 / float(max(1, steps))
        for s in range(1, steps + 1):
            u = s * inv
            plot(int(math.floor(x0 + (x1 - x0) * u + 0.5)),
                 int(math.floor(y0 + (y1 - y0) * u + 0.5)), k)

    for s in range(36):
        a = s * (math.tau / 36.0)  # known(form: the rim's 36 dots)
        ca, sa = math.cos(a), math.sin(a)
        plot(int(math.floor(cx + rx * ca + 0.5)), int(math.floor(cy + ry * sa + 0.5)), 1)
        if (s & 1) == 0:
            plot(int(math.floor(cx + rx * ca + 0.5)), int(math.floor(cy + ry * TILT_Y * sa + 0.5)), 2)
            plot(int(math.floor(cx + rx * TILT_Y * ca + 0.5)), int(math.floor(cy + ry * sa + 0.5)), 2)
    for wx, wy in list(zip(wake_x, wake_y))[:16]:
        plot(int(math.floor(cx + rx * wx + 0.5)), int(math.floor(cy - ry * wy + 0.5)), 3)
    norm = math.sqrt(qi * qi + qj * qj + qk * qk + qw * qw)
    inv_n = (1.0 / norm) if norm > 1e-9 else 1.0
    x, y, z, w = qi * inv_n, qj * inv_n, qk * inv_n, qw * inv_n
    axes = (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w), 5),
        (2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w), 4),
        (2.0 * (x * z + y * w), 2.0 * (y * z - x * w), 1.0 - 2.0 * (x * x + y * y), 6),
    )
    for ax, ay, az, ak in axes:
        px = ax * AXIS_LONG
        py = (az * TILT_Z - ay * TILT_Y) * AXIS_LONG
        seg(cx, cy, cx + rx * px, cy - ry * py, 6, ak)
    sgn = 1.0 if w >= 0.0 else -1.0
    vx, vy, vz = sgn * x, sgn * y, sgn * z
    if math.sqrt(vx * vx + vy * vy + vz * vz) >= TURN_LEAST:
        tx = cx + rx * (vx * TURN_LONG)
        ty = cy - ry * ((vz * TILT_Z - vy * TILT_Y) * TURN_LONG)
        seg(cx, cy, tx, ty, 8, 7)
        plot(int(math.floor(tx + 0.5)), int(math.floor(ty + 0.5)), 8)
    else:
        plot(int(math.floor(cx + 0.5)), int(math.floor(cy + 0.5)), 8)
    return bits, kind


def waves_py(w_cells: int, h_cells: int, qi_h, qj_h, qk_h, qw_h):
    """Pure-Python fallback matching `rs_quat_waves` bit-for-bit."""
    n = w_cells * h_cells
    bits, kind = [0] * n, [0] * n
    w_px, h_px = w_cells * DOTS_X, h_cells * DOTS_Y
    mid = (h_px - 1) * 0.5

    def plot(ix, iy, k):
        if not (0 <= ix < w_px and 0 <= iy < h_px):
            return
        idx = (iy // DOTS_Y) * w_cells + (ix // DOTS_X)
        bits[idx] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
        if k >= kind[idx]:
            kind[idx] = k

    mid_i = int(math.floor(mid + 0.5))
    for x in range(0, w_px, 3):
        plot(x, mid_i, 1)
    for x in range(0, w_px, 6):
        plot(x, 0, 1)
        plot(x, h_px - 1, 1)
    n_draw = min(len(qi_h), len(qj_h), len(qk_h), len(qw_h), w_px)
    x_off = w_px - n_draw
    for c_idx, (src, k) in enumerate(((qw_h, 2), (qk_h, 3), (qj_h, 4), (qi_h, 5))):
        prev_y = -1
        for i in range(n_draw):
            vc = max(-1.0, min(1.0, float(src[i])))
            cl_y = max(0, min(h_px - 1, int(math.floor(mid - vc * mid + 0.5))))
            x = x_off + i
            if prev_y >= 0 and abs(cl_y - prev_y) > 1:
                step = 1 if cl_y > prev_y else -1
                for sy in range(prev_y + step, cl_y, step):
                    plot(x, sy, k)
            plot(x, cl_y, k)
            prev_y = cl_y
        if prev_y >= 0 and c_idx == LAST_TRACE:
            plot(w_px - 1, prev_y, 6)
    return bits, kind


def _norm_q(qi: float, qj: float, qk: float, qw: float):
    """Return `(x, y, z, w, norm, finite)` safely without overflow or NaN propagation."""
    if not (math.isfinite(qi) and math.isfinite(qj) and math.isfinite(qk) and math.isfinite(qw)):
        return 0.0, 0.0, 0.0, 1.0, 0.0, False
    peak = max(abs(qi), abs(qj), abs(qk), abs(qw))
    if peak <= 1e-12:
        return 0.0, 0.0, 0.0, 1.0, 0.0, True
    si, sj, sk, sw = qi / peak, qj / peak, qk / peak, qw / peak
    unit = math.sqrt(si * si + sj * sj + sk * sk + sw * sw)
    norm = peak * unit
    inv_u = 1.0 / unit
    return si * inv_u, sj * inv_u, sk * inv_u, sw * inv_u, norm, True


#: A component written as one whole from here up; the most its two decimals hold.
ONE_FROM, TWO_DIGITS = 0.995, 99
#: The turning rate's running mean, the share kept and the share a frame's own has; the most the column holds and the rate
#: it warns from, deg/s; how far off one the norm drifts.
RATE_KEPT, RATE_NEW, RATE_MOST, RATE_WARN, NORM_OFF = 0.65, 0.35, 999.0, 120.0, 0.02


def _fmt_q2(v: float) -> str:
    """Compact 4-char signed quaternion component (`+.04`, `-.98`, `+1.0`)."""
    if not math.isfinite(v):
        return ' ERR'
    s = '+' if v >= 0.0 else '-'
    av = abs(v)
    if av >= ONE_FROM:
        return '%s1.0' % s
    return '%s.%02d' % (s, min(TWO_DIGITS, int(round(av * 100.0))))


def _record(q, usable, t):
    """The unit quaternion `q` (i, j, k, w) onto the traces at the clock `t`, anew where the clock jumped; its turning's
    rate and its own place as the last kept where it is `usable`."""
    prev_t, (nx, ny, nz, nw) = _Q_HIST['t'], q
    if prev_t >= 0.0 and (t < prev_t - 0.5 or t - prev_t > foc_panel.STALE_S):
        _reset_unlocked()
        prev_t = -1.0
    if prev_t >= 0.0 and abs(t - prev_t) < 1e-6 and _Q_HIST['w']:
        return
    dt, pq = (t - prev_t) if prev_t >= 0.0 else 0.0, _Q_HIST['prev_q']
    if usable and pq is not None and dt > 1e-4:
        dot = min(1.0, abs(pq[0] * nx + pq[1] * ny + pq[2] * nz + pq[3] * nw))
        dps = math.degrees(2.0 * math.acos(dot)) / dt
        _Q_HIST['omega_dps'] = _Q_HIST['omega_dps'] * RATE_KEPT + min(RATE_MOST, dps) * RATE_NEW
    _Q_HIST['t'] = t
    if usable:
        _Q_HIST['prev_q'] = q
    for key, v in zip('ijkw', q):
        _Q_HIST[key].append(v)
    sgn = 1.0 if nw >= 0.0 else -1.0
    vx, vy, vz = sgn * nx, sgn * ny, sgn * nz
    if math.sqrt(vx * vx + vy * vy + vz * vz) >= TURN_LEAST:
        _Q_HIST['wx'].append(vx * TURN_LONG)
        _Q_HIST['wy'].append((vz * TILT_Z - vy * TILT_Y) * TURN_LONG)


def _inked(bits, kinds, inks, other, wide):
    """[(a row's bits, its inks)] of a C panel `wide` cells across: each cell's ink its kind's of `inks`, else `other`."""
    rgb = [inks[k] if k < len(inks) else other for k in kinds]
    return [(bits[at:at + wide], rgb[at:at + wide]) for at in range(0, len(bits), wide)]


def _readings(q, norm, finite, omega, nw):
    """The two rows over the waves: the rotation's part, angle and rate - DRIFT in red off the unit norm -, then the
    axis's three."""
    drift = (not finite) or abs(norm - 1.0) > NORM_OFF
    rate = 'DRIFT' if drift else ('%3.0fd/s' % min(RATE_MOST, omega))
    rate_ink = foc_panel.CRIT_INK if drift else (foc_panel.WARN_INK if omega > RATE_WARN else foc_panel.VEC_INK)
    w_str = ('%+6.3f' % max(-1.0, min(1.0, q[3]))) if math.isfinite(q[3]) else '   ERR'
    return (
        ((' w', foc_panel.LABEL_INK), (w_str, foc_panel.VAL_INK),
         (' %3.0fd ' % math.degrees(2.0 * math.acos(min(1.0, abs(nw)))), foc_panel.TITLE_INK), ('%-6s' % rate, rate_ink)),
        ((' i', foc_panel.WAVE_A_INK), (_fmt_q2(q[0]), foc_panel.VAL_INK),
         ('  j', foc_panel.WAVE_B_INK), (_fmt_q2(q[1]), foc_panel.VAL_INK),
         ('  k', foc_panel.WARN_INK), (_fmt_q2(q[2]), foc_panel.VAL_INK)),
    )


def quat_rows(q, clock=None) -> list:
    """Six 36-cell Tektronix P31 quaternion scope rows for `stage.hud` on Board Attitude."""
    told = [float(v) for v in q[:4]]
    t = time.monotonic() if clock is None else float(clock)
    nx, ny, nz, nw, norm, finite = _norm_q(*told)
    with _LOCK:
        _record((nx, ny, nz, nw), finite and norm > 1e-9, t if math.isfinite(t) else 0.0)
        traces = {key: list(_Q_HIST[key]) for key in ('wx', 'wy', 'i', 'j', 'k', 'w')}
        omega = _Q_HIST['omega_dps']

    tube_w, wave_w = foc_panel.TUBE_W, foc_panel.WAVE_W
    sphere = (tube_w, QUAT_H, nx, ny, nz, nw, traces['wx'][:-1])
    sp_c = c_retro.quat_sphere(*sphere, wake_y=traces['wy'][:-1])
    s_bits, s_kind = sphere_py(*sphere, wake_y=traces['wy'][:-1]) if sp_c is None else sp_c
    waves = (wave_w, QUAT_H - 2, traces['i'], traces['j'], traces['k'], traces['w'])
    wv_c = c_retro.quat_waves(*waves)
    w_bits, w_kind = waves_py(*waves) if wv_c is None else wv_c

    tube = _inked(s_bits, s_kind, _SPHERE_INKS, foc_panel.GRAT_INK, tube_w)
    wave = _inked(w_bits, w_kind, _WAVE_INKS, foc_panel.AXIS_INK, wave_w)
    readings = _readings(told, norm, finite, omega, nw)
    pad = foc_panel.cell_style(foc_panel.DIM_INK, foc_panel.SCOPE_BG)
    rows = []
    for r in range(QUAT_H):
        line = Text()
        foc_panel.append_cells(line, *tube[r])
        line.append('\u2502', style=foc_panel.cell_style(foc_panel.DIV_INK, foc_panel.SCOPE_BG))
        if r < len(readings):
            foc_panel.append_panel_spans(line, readings[r], foc_panel.PANEL_BG)
        else:
            line.append(' ', style=pad)
            foc_panel.append_cells(line, *wave[r - 2])
            line.append(' ', style=pad)
        rows.append(line)
    return rows
