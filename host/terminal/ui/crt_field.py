"""An old CRT's field over a whole screen's rows: its snow, its refresh sweep, its wake, its effects.

`chrome.Crt` lays it over every frame (`crt`): the blank cells found, the phosphor's trail and halation, what the
moment shakes it by (burn-in, jolt, degauss, tear), then the sweep's hairline, the snow and the sparkling wake, by
the C core or, where none is built, dot for dot in Python.
"""
import math
import random
import re

from terminal.ui import chrome_row, crt_fx, crt_retro, phosphor

#: The snow's share of cells at rest and swelled, its redraws a second; the swell's two periods, s, sharing no beat; the
#: inks; the sweep, s, its decay, rows, and the share of its band lit.
NOISE = 0.032
NOISE_SWELL = 0.028
NOISE_HZ = 15.0
PULSE_S, DRIFT_S = 11.0, 17.3
#: The drift's lead on the pulse, rad, and the power that keeps the swell's troughs calm.
DRIFT_RAD, PULSE_POWER = 1.1, 1.6
SWEEP_S = 5.0
DECAY_ROWS = 7.5
BAND_DENSITY = 0.14
#: Horizontal two-dot Braille scanline glyphs, one per sub-row (0..3) for 4x smoother sweep.
SCAN_PAIR = (0x09, 0x12, 0x24, 0xC0)
SCAN_SINGLE = ((0x01, 0x08), (0x02, 0x10), (0x04, 0x20), (0x40, 0x80))
#: How often the drawing's contours are sampled for a page-switch's burn-in, a second.
SNAP_HZ = 5.0
#: What a jolt, a degauss and stress or a tear add to the swell.
JOLT_SWELL, DEGAUSS_SWELL, STRESS_SWELL = 0.65, 0.35, 0.25
#: The hairline's roll a cell: under which its pair of dots, the sub-row before's with them, the bright ink, and up to
#: which a dot alone; the share of the sub-row before's cells lit.
HAIR_PAIR, HAIR_GHOST, HAIR_BRIGHT, HAIR_DOT, GHOST_LIT = 0.72, 0.14, 0.56, 0.90, 0.55
#: The snow a whole jolt adds, a share of the cells; the swell from which a flake may have two dots, and the share that do.
JOLT_NOISE, TWO_DOTS_FROM, TWO_DOTS = 0.03, 0.35, 0.14
#: The wake's light from which a sparkle may be a pair of dots, and the share that are.
BAND_PAIR_FROM, BAND_PAIR = 0.65, 0.28

#: The phosphor's trail of the last frame, the screen's one.
TRAIL = phosphor.PhosphorTrail()

_NONBLANK = re.compile(r'[^ \u2800]+')
_BG1 = re.compile(rb'\x01+')
_SNAP_TICK = [-1]


def _pulse(t):
    """Slow incommensurate CRT interference envelope in 0..1: calm troughs, gentle swells."""
    wave = 0.5 + 0.5 * math.sin(math.tau * t / PULSE_S)
    drift = 0.5 + 0.5 * math.sin(math.tau * t / DRIFT_S + DRIFT_RAD)
    return (wave * drift) ** PULSE_POWER


def _marked(rows, width, height):
    """The cells free of text and ground, a byte each in rows of `width` + 2 with a free border: the C core's
    (raster_braille.crt_mark_free) in Python."""
    stride = width + 2
    free = bytearray(b'\x01' * (stride * (height + 2)))
    zeros = chrome_row.zero_bg(width)
    for r, row in enumerate(rows):
        base = (r + 1) * stride + 1
        for m in _NONBLANK.finditer(row.text):
            a, b = m.span()
            free[base + a:base + b] = zeros[:b - a]
        if 1 in row.bg:
            for m in _BG1.finditer(row.bg):
                a, b = m.span()
                free[base + a:base + b] = zeros[:b - a]
        for c, cell in row.put.items():
            is_blank = bool(cell[0]) and cell[0] in chrome_row.BLANK and (cell[1] is None or cell[1].bgcolor is None)
            free[base + c] = 1 if is_blank else 0
    return free


def _clear_of(free, stride):
    """(row, column) -> whether the cell is off any text or line by a cell: a dot beside one reads as part of it."""
    def clear(r, c):
        o = (r + 1) * stride + c
        return bool(free[o + 1] and free[o] and free[o + 2]
                    and free[o - stride] and free[o - stride + 1] and free[o - stride + 2]
                    and free[o + stride] and free[o + stride + 1] and free[o + stride + 2])
    return clear


def _trailed(rows, t, free, stride, prof, *, trail):
    """Two frames' Braille phosphor persistence and soft 1-cell halation in a single fused scan - left out where the
    frame's budget asks (`trail` False), the trail let go so it does not come back stale."""
    if not trail:
        TRAIL.clear()
        return
    nxt = TRAIL.paint(rows, t, free, stride, prof)
    crt_fx.scan_trail_and_halo(rows, free, stride, prof, nxt, phosphor.MAX_TRAIL)
    if nxt is not None:
        TRAIL.keep(nxt)


def crt(rows, t, prof=None, trail=True):
    """The tube's field laid in `rows`' blank cells at `t`, in the phosphor's profile `prof`."""
    from tools.cores import raster_braille as c_braille
    height, width = len(rows), len(rows[0].text)
    prof = prof or phosphor.profile()
    pal = phosphor.palette(prof)
    stride = width + 2
    free = c_braille.crt_mark_free(rows, width, height)
    if free is None:
        free = _marked(rows, width, height)
    snap_tick = int(t * SNAP_HZ)
    if snap_tick != _SNAP_TICK[0]:
        _SNAP_TICK[0] = snap_tick
        crt_fx.snapshot_contours(rows)
    _trailed(rows, t, free, stride, prof, trail=trail)
    seed_i = int(t * NOISE_HZ)
    rng, pulse, clear = random.Random(seed_i), _pulse(t), _clear_of(free, stride)
    crt_fx.apply_burn_in(rows, t, clear, free, stride, prof)
    jolt_amp = phosphor.apply_jolt(rows, t, rng, clear, free, stride, pal, prof=prof)
    degauss_amp = crt_fx.apply_degauss(rows, t, rng, clear, free, stride, prof, pal=pal)
    tear_amp = crt_retro.apply_h_tear(rows, t, rng, clear, free, stride, pal, prof=prof)
    crt_retro.apply_corner_convergence(rows, free, stride, prof)
    stress_amp = crt_fx.stress_level(t)[0]
    pulse_eff = min(1.0, pulse + JOLT_SWELL * jolt_amp + DEGAUSS_SWELL * degauss_amp
                    + STRESS_SWELL * max(stress_amp, tear_amp))
    beam_dot = (t / SWEEP_S) % 1.0 * (height * 4 + int(DECAY_ROWS * 4) + 1) - 1.0
    s_idx = min(len(pal['scan']) - 1, int(pulse_eff * len(pal['scan'])))
    inks = (pal['scan'][s_idx], pal['ghost'][s_idx])
    # The sweeping scanline, ambient snow, and decaying sparkle wake: the fused C11 kernel where it is built.
    field_c = c_braille.crt_field(free, width, height, seed_i, pulse_eff, jolt_amp, beam_dot,
                                  decay_rows=DECAY_ROWS, noise_base=NOISE, noise_swell=NOISE_SWELL, band_density=BAND_DENSITY)
    if field_c is not None:
        styles16 = (*inks, *pal['snow'][:3], *pal['swell'][:3], *pal['band'][:8])
        rs_f, cs_f, bs_f, ks_f = field_c
        for rf, cf, bf, kf in zip(rs_f, cs_f, bs_f, ks_f):
            rows[rf].put[cf] = (chr(0x2800 + bf), styles16[kf])
        return
    _hairline(rows, rng, clear, free, stride, int(math.floor(beam_dot)), inks=inks)
    _snowed(rows, rng, clear, free, stride, NOISE + NOISE_SWELL * pulse_eff + JOLT_NOISE * jolt_amp, pal=pal, swell=pulse_eff)
    _wake(rows, rng, clear, free, stride, beam_dot / 4.0, inks=pal['band'], swell=pulse_eff)


def _hairline(rows, rng, clear, free, stride, lead, *, inks):
    """The sweep's crest on the sub-row `lead` and the sub-row before behind it, `inks` bright and faint: no snow nor wake
    over the hairline's cells."""
    height, width, lit = len(rows), len(rows[0].text), []
    for laid, (r, sub) in ((_crest, divmod(lead, 4)), (_ghost, divmod(lead - 1, 4))):
        if 0 <= r < height and r not in lit:
            laid(rows[r], r, sub, rng, clear, inks, width=width)
            lit.append(r)
    for r in lit:
        for c in rows[r].put:
            free[(r + 1) * stride + c + 1] = 0


def _crest(row, r, sub, rng, clear, inks, *, width):
    """Row `r`'s cells clear lit along the sub-row `sub`: subtle analog shimmer, mostly continuous whisper hairline,
    micro-modulated along x."""
    (even, odd), (bright, faint), put = SCAN_SINGLE[sub], inks, row.put
    pair_bit, ghost_bit = SCAN_PAIR[sub], SCAN_PAIR[sub - 1] if sub > 0 else 0
    for c in range(width):
        if not clear(r, c):
            continue
        roll = rng.random()
        if roll < HAIR_PAIR:
            bits = pair_bit | (ghost_bit if roll < HAIR_GHOST else 0)
            put[c] = (chr(0x2800 + bits), bright if roll < HAIR_BRIGHT else faint)
        elif roll < HAIR_DOT:
            put[c] = (chr(0x2800 + (odd if c & 1 else even)), faint)


def _ghost(row, r, sub, rng, clear, inks, *, width):
    """The sub-row `sub` the crest just left, in another row `r`: some of its clear cells still faint."""
    put, cell = row.put, (chr(0x2800 + SCAN_PAIR[sub]), inks[1])
    for c in range(width):
        if clear(r, c) and rng.random() < GHOST_LIT:
            put[c] = cell


def _snowed(rows, rng, clear, free, stride, share, *, pal, swell):
    """The snow: `share` of the cells tried, a dot each, two at times where the `swell` is high."""
    height, width = len(rows), len(rows[0].text)
    for _ in range(int(share * width * height)):
        r, c = rng.randrange(height), rng.randrange(width)
        if not clear(r, c):
            continue
        bits = 1 << rng.randrange(8)
        if swell > TWO_DOTS_FROM and rng.random() < TWO_DOTS * swell:
            bits |= 1 << rng.randrange(8)
        palette = pal['swell'] if rng.random() < swell else pal['snow']
        rows[r].put[c] = (chr(0x2800 + bits), rng.choice(palette))
        free[(r + 1) * stride + c + 1] = 0


def _wake(rows, rng, clear, free, stride, beam, *, inks, swell):
    """The sparkle behind the sweep at row `beam`, decaying over DECAY_ROWS, `inks` the faintest first."""
    width = len(rows[0].text)
    band_gain = 0.75 + 0.50 * swell
    for r in range(max(0, int(beam - DECAY_ROWS)), min(len(rows), int(beam) + 1)):
        level = 1.0 - (beam - r) / DECAY_ROWS
        if level <= 0.0:
            continue
        ink = inks[min(len(inks) - 1, int(level * (0.75 + 0.25 * swell) * len(inks)))]
        for _ in range(int(BAND_DENSITY * band_gain * level * level * width)):
            c = rng.randrange(width)
            if clear(r, c):
                bits = (rng.choice(SCAN_PAIR) if level > BAND_PAIR_FROM and rng.random() < BAND_PAIR
                        else 1 << rng.randrange(8))
                rows[r].put[c] = (chr(0x2800 + bits), ink)
                free[(r + 1) * stride + c + 1] = 0
