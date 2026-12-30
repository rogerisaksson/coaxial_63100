"""The humanoid's Sync-Ratio scope: its two legs' torques as dual-phase Braille waves."""
import collections
import math
import threading

from rich.color import Color
from rich.style import Style
from rich.text import Text

from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y
from tools.cores import raster_retro as c_retro

#: Held over every meter's state, the VU's (`retro_meters`) and these waves'.
LOCK = threading.Lock()

#: Evangelion / MAGI dual-phase Sync-Ratio scope dimensions, history depth, and Rich styles.
SYNC_W, SYNC_H, SYNC_HIST = 10, 3, 20
SYNC_L = collections.deque(maxlen=SYNC_HIST)
SYNC_R = collections.deque(maxlen=SYNC_HIST)
SYNC_STYLES = (
    Style(color=Color.from_rgb(38, 76, 80)),    # 0: unused
    Style(color=Color.from_rgb(36, 82, 86)),    # 1: baseline
    Style(color=Color.from_rgb(76, 224, 186)),  # 2: left phase wave
    Style(color=Color.from_rgb(108, 198, 248)), # 3: right phase wave
    Style(color=Color.from_rgb(246, 184, 58)),  # 4: divergence warning
    Style(color=Color.from_rgb(248, 78, 62)),   # 5: divergence critical
)
_SYNC_LABEL_OK = Style(color=Color.from_rgb(102, 238, 168))
_SYNC_LABEL_WARN = Style(color=Color.from_rgb(250, 192, 64))
_SYNC_LABEL_CRIT = Style(color=Color.from_rgb(252, 84, 64))
_SYNC_META = Style(color=Color.from_rgb(82, 152, 156))

_LEFT_JOINTS = ('left_hip_pitch', 'left_knee', 'left_ankle_pitch')
_RIGHT_JOINTS = ('right_hip_pitch', 'right_knee', 'right_ankle_pitch')
#: A wave's swing, a share of the rows but one; how many times the warned difference is a critical one.
SYNC_SWING, SYNC_CRIT_OF = 0.46, 1.65
#: A leg's mean torque at the scale's end, N m; with no torques told, the load its middle is at and the load to its end, N.
SYNC_NM, SYNC_N, SYNC_SPAN_N = 45.0, 150.0, 160.0
#: The ratio: the most it reads, what the waves' mean difference takes off it, its share with no balance and what balance
#: adds; the difference warned of; the percent under which it is out of step and drifting; the most the torques' difference
#: reads, N m.
SYNC_MOST, SYNC_ERR, SYNC_LEAST, SYNC_MORE = 99.9, 0.55, 0.55, 0.45
SYNC_WARN, SYNC_OUT_PCT, SYNC_DRIFT_PCT, SYNC_NM_MOST = 0.34, 55.0, 80.0, 99.0


def sync_py(w_cells: int, h_cells: int, left_w, right_w, warn_thr: float):
    """Pure-Python fallback matching `rs_sync_waves`."""
    n = w_cells * h_cells
    bits, kind = [0] * n, [0] * n
    w_px, h_px = w_cells * DOTS_X, h_cells * DOTS_Y
    mid, amp = (h_px - 1) * 0.5, (h_px - 2) * SYNC_SWING

    def plot(ix, iy, k):
        if not (0 <= ix < w_px and 0 <= iy < h_px):
            return
        idx = (iy // DOTS_Y) * w_cells + (ix // DOTS_X)
        bits[idx] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
        if k >= kind[idx]:
            kind[idx] = k

    mid_i = int(math.floor(mid + 0.5))
    for x in range(0, w_px, 2):
        plot(x, mid_i, 1)
    n_draw = min(len(left_w), len(right_w), w_px)
    x_off = w_px - n_draw
    for i in range(n_draw):
        lc = max(-1.0, min(1.0, float(left_w[i])))
        rc = max(-1.0, min(1.0, float(right_w[i])))
        x = x_off + i
        yl = int(math.floor(mid - lc * amp + 0.5))
        yr = int(math.floor(mid - rc * amp + 0.5))
        diff = abs(lc - rc)
        dk = 5 if diff >= warn_thr * SYNC_CRIT_OF else (4 if diff >= warn_thr else 0)
        if dk:
            for y in range(min(yl, yr), max(yl, yr) + 1):
                plot(x, y, dk)
        plot(x, yl, dk or 2)
        plot(x, yr, dk or 3)
    return bits, kind


def _phases(now):
    """(the left leg's share of the scale, the right's, their difference, N m): by their joints' torques, else by the
    loads under them."""
    torq, loads = (now.get(key) if now else None for key in ('torque', 'loads'))
    if torq:
        sides = [sum(float(torq.get(j, 0.0)) for j in joints) / 3.0 for joints in (_LEFT_JOINTS, _RIGHT_JOINTS)]
        shares, apart = [nm / SYNC_NM for nm in sides], sides[0] - sides[1]
    else:
        sides = [float(v) for v in ((0.0, 0.0) if loads is None else loads)[:2]]
        shares, apart = [(n - SYNC_N) / SYNC_SPAN_N for n in sides], (sides[0] - sides[1]) * 0.1
    left, right = (max(-1.0, min(1.0, share)) for share in shares)
    return left, right, apart


def sync_scope(now, bal: float, stb: float, tag: str = 'NOMINAL') -> list:
    """Three single-width Evangelion/MAGI dual-phase Sync-Ratio Braille rows for the humanoid column."""
    l_val, r_val, delta_nm = _phases(now)
    with LOCK:
        SYNC_L.append(l_val)
        SYNC_R.append(r_val)
        lw, rw = list(SYNC_L), list(SYNC_R)
    mean_err = sum(abs(a - b) for a, b in zip(lw, rw)) / float(max(1, len(lw)))
    sync_pct = max(0.0, min(SYNC_MOST, 100.0 * (1.0 - SYNC_ERR * mean_err) * (SYNC_LEAST + SYNC_MORE * min(bal, stb))))
    got = c_retro.sync_waves(SYNC_W, SYNC_H, lw, rw, SYNC_WARN)
    bits, kind = sync_py(SYNC_W, SYNC_H, lw, rw, SYNC_WARN) if got is None else got
    if tag == 'CRITICAL' or sync_pct < SYNC_OUT_PCT:
        s_sty, status = _SYNC_LABEL_CRIT, 'DESYNC!'
    elif tag == 'ALERT' or sync_pct < SYNC_DRIFT_PCT:
        s_sty, status = _SYNC_LABEL_WARN, 'DRIFT'
    else:
        s_sty, status = _SYNC_LABEL_OK, 'LOCKED'
    meta = (
        ('  SYNC %4.1f%%' % sync_pct, s_sty),
        ('  L/R %+4.0fNm' % max(-SYNC_NM_MOST, min(SYNC_NM_MOST, delta_nm)), _SYNC_META),
        ('  MAGI %-6s' % status, s_sty if status != 'LOCKED' else _SYNC_META),
    )
    rows = []
    for r in range(SYNC_H):
        line, at = Text(), slice(r * SYNC_W, (r + 1) * SYNC_W)
        for b, k in zip(bits[at], kind[at]):
            line.append(chr(BRAILLE + b) if b else ' ', style=SYNC_STYLES[k] if b else None)
        line.append(meta[r][0], style=meta[r][1])
        rows.append(line)
    return rows
