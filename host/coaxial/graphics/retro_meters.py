"""C11-backed retro gauges: analog VU needle, MAGI Sync-Ratio scope, and hex telemetry strip."""
import collections
import math
import threading

from rich.color import Color
from rich.style import Style
from rich.text import Text

from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y
from tools.cores import raster_retro as c_retro

#: Analog Weston/Simpson mechanical VU dial geometry, spring-damper physics, and CRT inks.
VU_W, VU_H, VU_MIN_W, VU_MIN_H = 14, 4, 76, 26
VU_OMEGA, VU_ZETA, VU_REDLINE = 21.0, 0.52, 0.78
VU_BG = (8, 14, 18)
VU_TITLE_INK, VU_NOTE_INK, VU_CRIT_INK = (0, 215, 215), (255, 175, 0), (255, 86, 68)
VU_KIND_INKS = (
    (24, 52, 58),     # 0: unused
    (46, 114, 122),   # 1: scale arc
    (142, 198, 204),  # 2: major ticks
    (236, 74, 60),    # 3: redline danger zone
    (255, 206, 76),   # 4: mechanical needle (nominal)
    (255, 88, 66),    # 5: mechanical needle (redline / pegged)
    (220, 178, 86),   # 6: brass pivot jewel
)
_VU_STATE: dict = {}
_VU_STATE_MAX = 32
_LOCK = threading.Lock()

#: Evangelion / MAGI dual-phase Sync-Ratio scope dimensions, history depth, and Rich styles.
SYNC_W, SYNC_H, SYNC_HIST = 10, 3, 20
_SYNC_L = collections.deque(maxlen=SYNC_HIST)
_SYNC_R = collections.deque(maxlen=SYNC_HIST)
_SYNC_STYLES = (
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

#: MU/TH/UR raw hex telemetry bus strip palette and 63100 MOSFET (175 C Tj_max) thermal thresholds.
HEX_BG = (6, 12, 16)
HEX_OK_INK, HEX_HI_INK, HEX_FAULT_INK = (72, 162, 168), (228, 182, 68), (252, 84, 64)
MOSFET_WARN_C, MOSFET_CRIT_C = 135.0, 150.0
SOA_WARN_FRAC, SOA_CRIT_FRAC = 0.78, 0.88
_LEFT_JOINTS = ('left_hip_pitch', 'left_knee', 'left_ankle_pitch')
_RIGHT_JOINTS = ('right_hip_pitch', 'right_knee', 'right_ankle_pitch')


def reset_meters():
    """Reset VU spring-damper needle state and humanoid Sync-Ratio history across cuts."""
    with _LOCK:
        _VU_STATE.clear()
        _SYNC_L.clear()
        _SYNC_R.clear()


def _step_vu(channel: str, target: float, clock: float) -> float:
    """Integrate 2nd-order mechanical needle ODE (overshoot + pegged redline chatter)."""
    tgt = max(0.0, min(1.08, float(target)))
    t = float(clock)
    with _LOCK:
        st = _VU_STATE.get(channel)
        if st is None and len(_VU_STATE) >= _VU_STATE_MAX:
            _VU_STATE.pop(next(iter(_VU_STATE)), None)
        if st is None or t < st[2] - 0.05 or t - st[2] > 1.5:
            pos = max(0.0, min(1.0, tgt))
            _VU_STATE[channel] = [pos, 0.0, t]
            return pos
        dt = max(0.0, min(0.08, t - st[2]))
        pos, vel = st[0], st[1]
        if dt > 1e-4:
            # Sub-step twice for rock-solid spring-damper stability at 20-30 Hz.
            h = 0.5 * dt
            w2, two_zw = VU_OMEGA * VU_OMEGA, 2.0 * VU_ZETA * VU_OMEGA
            for _ in range(2):
                acc = w2 * (tgt - pos) - two_zw * vel
                vel += acc * h
                pos += vel * h
                if pos < 0.0:
                    pos, vel = 0.0, -0.25 * vel
                elif pos > 1.0:
                    pos, vel = 1.0, -0.30 * vel
        _VU_STATE[channel] = [pos, vel, t]
    chatter = (0.016 * math.sin(t * 74.0)) if (tgt >= 0.94 and pos >= 0.92) else 0.0
    return max(0.0, min(1.0, pos + chatter))


def _vu_py(w_cells: int, h_cells: int, frac: float, redline: float):
    """Pure-Python fallback matching `rs_vu_needle`."""
    n = w_cells * h_cells
    bits, kind = [0] * n, [0] * n
    w_px, h_px = w_cells * DOTS_X, h_cells * DOTS_Y
    cx, cy = (w_px - 1) * 0.5, (h_px - 1) + 0.6
    rx, ry = w_px * 0.46, h_px * 0.88
    a_lo, a_hi = -1.26, 1.26

    def plot(ix, iy, k):
        if 0 <= ix < w_px and 0 <= iy < h_px:
            idx = (iy // DOTS_Y) * w_cells + (ix // DOTS_X)
            bits[idx] |= BRAILLE_BITS[ix % DOTS_X][iy % DOTS_Y]
            if k >= kind[idx]:
                kind[idx] = k

    for s in range(41):
        u = s / 40.0
        ang = a_lo + (a_hi - a_lo) * u
        plot(int(math.floor(cx + rx * math.sin(ang) + 0.5)),
             int(math.floor(cy - ry * math.cos(ang) + 0.5)), 3 if u >= redline else 1)
    for t_i in range(5):
        u = t_i * 0.25
        ang = a_lo + (a_hi - a_lo) * u
        sa, ca = math.sin(ang), math.cos(ang)
        for d in range(2):
            sc = 0.82 + 0.14 * d
            plot(int(math.floor(cx + rx * sc * sa + 0.5)),
                 int(math.floor(cy - ry * sc * ca + 0.5)), 3 if u >= redline else 2)
    f_cl = max(0.0, min(1.0, frac))
    n_ang = a_lo + (a_hi - a_lo) * f_cl
    n_sa, n_ca = math.sin(n_ang), math.cos(n_ang)
    nk = 5 if f_cl >= redline else 4
    n_seg = max(w_px, h_px)
    for s in range(1, n_seg + 1):
        u = (s / float(n_seg)) * 0.92
        plot(int(math.floor(cx + rx * u * n_sa + 0.5)),
             int(math.floor(cy - ry * u * n_ca + 0.5)), nk)
    pcx = int(math.floor(cx + 0.5))
    for dx in (-1, 0, 1):
        plot(pcx + dx, h_px - 1, 6)
    return bits, kind


def vu_meter(target_frac: float, width: int, height: int, clock: float = 0.0,
             title: str = 'VU BUS A', note: str = '', channel: str = 'craft',
             redline: float = VU_REDLINE, taken=()) -> dict:
    """Compact framed analog Weston/Simpson mechanical VU needle meter docked at bottom-left."""
    if width < VU_MIN_W or height < VU_MIN_H:
        return {}
    left, box_w, box_h = 1, VU_W + 2, VU_H + 2
    # Stack directly above radar if radar occupies bottom-left, else sit near bottom-left.
    left_taken = [r for r, c in taken if left <= c < left + box_w and r >= height // 2]
    top = (min(left_taken) - box_h) if left_taken else (height - box_h - 3)
    if top < 2 or top + box_h >= height - 1:
        return {}
    if any((r, c) in taken for r in range(top, top + box_h) for c in range(left, left + box_w)):
        return {}
    pos = _step_vu(channel, target_frac, clock)
    got = c_retro.vu_needle(VU_W, VU_H, pos, redline)
    bits, kind = _vu_py(VU_W, VU_H, pos, redline) if got is None else got
    out, f_pk = {}, packed(FRAME_INK)
    hot = pos >= redline
    n_lbl = note or ('PEAK %3.0f%%' % (pos * 100.0))
    n_ink = VU_CRIT_INK if hot else VU_NOTE_INK
    for row_i, corners, lbl, ink in ((top, FRAME_CORNERS[:2], title, VU_TITLE_INK),
                                     (top + VU_H + 1, FRAME_CORNERS[2:], n_lbl, n_ink)):
        tag = ' %s ' % lbl[:VU_W - 2]
        at_c = 1 if row_i == top else max(1, VU_W - 1 - len(tag))
        edge = [(ord('\u2500'), f_pk)] * VU_W
        edge[at_c:at_c + len(tag)] = [(ord(ch), packed(ink)) for ch in tag]
        for ci, cell in enumerate([(ord(corners[0]), f_pk)] + edge[:VU_W] + [(ord(corners[1]), f_pk)]):
            out[(row_i, left + ci)] = cell
    for r in range(VU_H):
        out[(top + 1 + r, left)] = out[(top + 1 + r, left + VU_W + 1)] = (ord('\u2502'), f_pk)
        base = r * VU_W
        for c in range(VU_W):
            b = bits[base + c]
            k = kind[base + c]
            rgb = VU_KIND_INKS[k] if k < len(VU_KIND_INKS) else VU_KIND_INKS[1]
            out[(top + 1 + r, left + 1 + c)] = (BRAILLE + b if b else ord(' '), packed(rgb, VU_BG))
    return out


def _sync_py(w_cells: int, h_cells: int, left_w, right_w, warn_thr: float):
    """Pure-Python fallback matching `rs_sync_waves`."""
    n = w_cells * h_cells
    bits, kind = [0] * n, [0] * n
    w_px, h_px = w_cells * DOTS_X, h_cells * DOTS_Y
    mid, amp = (h_px - 1) * 0.5, (h_px - 2) * 0.46

    def plot(ix, iy, k):
        if 0 <= ix < w_px and 0 <= iy < h_px:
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
        dk = 5 if diff >= warn_thr * 1.65 else (4 if diff >= warn_thr else 0)
        if dk:
            for y in range(min(yl, yr), max(yl, yr) + 1):
                plot(x, y, dk)
        plot(x, yl, dk or 2)
        plot(x, yr, dk or 3)
    return bits, kind


def sync_scope(now, bal: float, stb: float, tag: str = 'NOMINAL') -> list:
    """Three single-width Evangelion/MAGI dual-phase Sync-Ratio Braille rows for the humanoid column."""
    raw_torq = now.get('torque') if now else None
    torq = {} if raw_torq is None else raw_torq
    raw_loads = now.get('loads') if now else None
    loads = (0.0, 0.0) if raw_loads is None else raw_loads
    if torq:
        l_nm = sum(float(torq.get(j, 0.0)) for j in _LEFT_JOINTS) / 3.0
        r_nm = sum(float(torq.get(j, 0.0)) for j in _RIGHT_JOINTS) / 3.0
        l_val = max(-1.0, min(1.0, l_nm / 45.0))
        r_val = max(-1.0, min(1.0, r_nm / 45.0))
        delta_nm = l_nm - r_nm
    else:
        l_val = max(-1.0, min(1.0, (float(loads[0]) - 150.0) / 160.0))
        r_val = max(-1.0, min(1.0, (float(loads[1]) - 150.0) / 160.0))
        delta_nm = (float(loads[0]) - float(loads[1])) * 0.1
    with _LOCK:
        _SYNC_L.append(l_val)
        _SYNC_R.append(r_val)
        lw, rw = list(_SYNC_L), list(_SYNC_R)
    mean_err = sum(abs(a - b) for a, b in zip(lw, rw)) / float(max(1, len(lw)))
    sync_pct = max(0.0, min(99.9, 100.0 * (1.0 - 0.55 * mean_err) * (0.55 + 0.45 * min(bal, stb))))
    got = c_retro.sync_waves(SYNC_W, SYNC_H, lw, rw, 0.34)
    bits, kind = _sync_py(SYNC_W, SYNC_H, lw, rw, 0.34) if got is None else got
    if tag == 'CRITICAL' or sync_pct < 55.0:
        s_sty, status = _SYNC_LABEL_CRIT, 'DESYNC!'
    elif tag == 'ALERT' or sync_pct < 80.0:
        s_sty, status = _SYNC_LABEL_WARN, 'DRIFT'
    else:
        s_sty, status = _SYNC_LABEL_OK, 'LOCKED'
    meta = (
        ('  SYNC %4.1f%%' % sync_pct, s_sty),
        ('  L/R %+4.0fNm' % max(-99.0, min(99.0, delta_nm)), _SYNC_META),
        ('  MAGI %-6s' % status, s_sty if status != 'LOCKED' else _SYNC_META),
    )
    rows = []
    for r in range(SYNC_H):
        line, base = Text(), r * SYNC_W
        for c in range(SYNC_W):
            b, k = bits[base + c], kind[base + c]
            line.append(chr(BRAILLE + b) if b else ' ', style=_SYNC_STYLES[k] if b else None)
        line.append(meta[r][0], style=meta[r][1])
        rows.append(line)
    return rows


def _top_center(width: int, taken, rows_chk: tuple) -> tuple:
    """`(left_lim, right_lim, mid)` shared top-center HUD anchor clearing right-docked insets."""
    left_lim = 12 if width >= 72 else 2
    right_lim = min((c for r, c in taken if r in rows_chk and c >= 20), default=width) - 2
    half_c = 14
    mid = (max(left_lim + half_c, min(right_lim - half_c, width // 2))
           if right_lim - left_lim + 1 >= 29 else width // 2)
    return left_lim, right_lim, mid


def hex_bus_strip(pose, rotors, volts: float, peak_c: float, width: int, height: int,
                  clock: float = 0.0, over: bool = False, taken=(), worst_soa: float = 0.0) -> dict:
    """Single-row MU/TH/UR DC bus & thermal telemetry strip centered on row 0 directly above the compass."""
    if width < 64 or height < 16 or not pose:
        return {}
    peak_a = max((abs(float(r['amps'])) for r in (() if rotors is None else rotors)), default=0.0)
    acc = pose.get('acc')
    g = (math.hypot(float(acc[0]), float(acc[1]) + 9.80665, float(acc[2])) / 9.80665
         if acc is not None else abs(float(pose.get('a', 0.0)) + 9.80665) / 9.80665)
    g_cl = min(9.9, g)
    soa = float(worst_soa)
    thm_crit = peak_c >= MOSFET_CRIT_C or soa >= SOA_CRIT_FRAC
    thm_warn = peak_c >= MOSFET_WARN_C or soa >= SOA_WARN_FRAC
    fault = over or thm_crit or (0.5 < volts < 49.0)
    word = (((int(peak_a * 16.0) & 0xFF) << 8) ^ ((int(volts * 10.0) & 0xFF) << 4)
            ^ (int(float(clock) * 15.0) & 0xFFFF)) & 0xFFFF
    if fault:
        tag = 'WEP_LIM' if over else ('THM_SOA' if thm_crit else 'BUS_SAG')
        cands = (
            ' !! 0x%04X  BUS %4.1fV  IQ %+5.1fA  T %2.0fC  G%3.1f  // %s ' % (
                word, volts, peak_a, peak_c, g_cl, tag),
            ' !0x%04X %4.1fV %+5.1fA %2.0fC G%3.1f %s ' % (word, volts, peak_a, peak_c, g_cl, tag),
            ' !%4.1fV %+4.0fA %2.0fC %s ' % (volts, peak_a, peak_c, tag),
        )
        blink = int(float(clock) * 4.0) % 2 == 0
        ink = HEX_FAULT_INK if blink else HEX_HI_INK
    elif thm_warn:
        cands = (
            ' 0x%04X  BUS %4.1fV  IQ %+5.1fA  T %2.0fC  G%3.1f  THM_HI ' % (
                word, volts, peak_a, peak_c, g_cl),
            ' 0x%04X %4.1fV %+5.1fA %2.0fC G%3.1f THM_HI ' % (word, volts, peak_a, peak_c, g_cl),
            ' %4.1fV %+4.0fA %2.0fC G%3.1f THM_HI ' % (volts, peak_a, peak_c, g_cl),
        )
        ink = HEX_HI_INK
    else:
        cands = (
            ' 0x%04X  BUS %4.1fV  IQ %+5.1fA  T %2.0fC  G%3.1f  CRC:OK ' % (
                word, volts, peak_a, peak_c, g_cl),
            ' 0x%04X %4.1fV %+5.1fA %2.0fC G%3.1f CRC:OK ' % (word, volts, peak_a, peak_c, g_cl),
            ' %4.1fV %+4.0fA %2.0fC G%3.1f CRC:OK ' % (volts, peak_a, peak_c, g_cl),
        )
        ink = HEX_OK_INK
    left_lim, right_lim, mid = _top_center(width, taken, (0, 1))
    pk = packed(ink, HEX_BG)
    for txt in cands:
        col0 = mid - len(txt) // 2
        if col0 >= left_lim and col0 + len(txt) - 1 <= right_lim:
            if not any((0, col0 + i) in taken for i in range(len(txt))):
                return {(0, col0 + i): (ord(ch), pk) for i, ch in enumerate(txt)}
    row = height - 2
    for txt in cands:
        if len(txt) <= width - 4:
            col0 = max(2, (width - len(txt)) // 2)
            if not any((row, col0 + i) in taken for i in range(len(txt))):
                return {(row, col0 + i): (ord(ch), pk) for i, ch in enumerate(txt)}
    return {}


def flir_badge(peak_c: float, width: int, height: int, taken=()) -> dict:
    """Compact top-center FLIR ironbow active indicator tag (row 0, or row 3 below compass)."""
    txt = ' [ FLIR // IRONBOW  PK %2.0fC ] ' % max(0.0, min(999.0, float(peak_c)))
    if width < len(txt) + 6 or height < 10:
        return {}
    _left_lim, _right_lim, mid = _top_center(width, taken, (1, 2, 3))
    col0 = max(2, min(width - len(txt) - 2, mid - len(txt) // 2))
    pk = packed((255, 198, 72), (18, 10, 34))
    for row in (0, 3):
        if row < height and not any((row, col0 + i) in taken for i in range(len(txt))):
            return {(row, col0 + i): (ord(ch), pk) for i, ch in enumerate(txt)}
    return {}
