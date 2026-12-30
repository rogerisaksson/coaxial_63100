"""A CRT's jolt in a screen's rows: the sync's shear, the static's burst, the guns' fringe.

`phosphor.apply_jolt` lays it while a jolt decays (`apply_jolt_bands`), in clear cells and width-invariant
pure-Braille segments alone.
"""
from rich.segment import Segment

from terminal.ui import crt_fx

#: Jolt RGB convergence fringe floor, alarm-grade row-shear floor, and complementary CRT gun offsets.
FRINGE_AMP_MIN, JOLT_SHEAR_AMP = 0.14, 0.75
FRINGE_CY, FRINGE_RD = (46, 188, 206), (214, 74, 62)
#: A jolt's least strength that shows; in its band the share of cells lit, of those with a second dot at full strength,
#: of those in the tear's ink; the strength from which a fringe strays to the next row.
JOLT_QUIET, JOLT_LIT, JOLT_TWO_DOTS, JOLT_TEAR, FRINGE_STRAY_AMP = 0.05, 0.78, 0.35, 0.45, 0.35


def _burst(rows, r, c0, span, amp, rng, clear_fn, *, free, stride, inks):
    """The static in row `r` from `c0` on, `span` cells: most of the clear ones lit, some by a dot more, in `inks` (the
    tear's, the sweep's)."""
    sub = crt_fx.COIL_PAIRS[rng.randrange(4)]
    for c in range(c0, c0 + span):
        if clear_fn(r, c) and rng.random() < JOLT_LIT:
            bits = sub | ((1 << rng.randrange(8)) if rng.random() < JOLT_TWO_DOTS * amp else 0)
            rows[r].put[c] = (chr(0x2800 + bits), inks[0] if rng.random() < JOLT_TEAR else inks[1])
            free[(r + 1) * stride + c + 1] = 0


def sheared(segs, shift):
    """(`segs` with each pure-Braille run of four cells or more turned one cell round, right where `shift` is up; whether
    any was)."""
    out, turned = [], False
    for seg in segs:
        txt = seg.text
        if (len(txt) >= 4 and seg.style is not None and seg.style.bgcolor is None
                and all(0x2800 <= ord(ch) <= 0x28FF for ch in txt)):
            out.append(Segment((txt[-1] + txt[:-1]) if shift > 0 else (txt[1:] + txt[0]), seg.style))
            turned = True
        else:
            out.append(seg)
    return out, turned


def apply_jolt_bands(rows, amp: float, is_alarm: bool, rng, clear_fn,
                     free: bytearray, stride: int, *, pal: dict, prof: str) -> float:
    """Apply horizontal sync shear, static burst, and RGB convergence fringe for active CRT jolt."""
    height, width = len(rows), len(rows[0].text)
    if amp <= JOLT_QUIET or height < 6 or width < crt_fx.MIN_COLS:
        return amp
    inks = pal['jolt'] if is_alarm else pal['swell'][-1], pal['scan'][-1]
    for _ in range(1 + int(amp * 2.5)):
        r = rng.randrange(2, height - 2)
        c0 = rng.randrange(1, max(2, width - 12))
        span = min(width - 1 - c0, rng.randrange(6, max(8, int(24 * amp) + 8)))
        _burst(rows, r, c0, span, amp, rng, clear_fn, free=free, stride=stride, inks=inks)
        apply_jolt_fringe(rows, r, c0, span, amp, rng, clear_fn, free=free, stride=stride, prof=prof)
        if is_alarm or amp >= JOLT_SHEAR_AMP:
            rows[r].segs, _turned = sheared(rows[r].segs, 1 if rng.random() < 0.5 else -1)
    return amp


def apply_jolt_fringe(rows, r: int, c0: int, span: int, amp: float, rng, clear_fn,
                      *, free: bytearray, stride: int, prof: str):
    """Add delicate 1-cell cyan/crimson RGB convergence fringes at active CRT jolt tear edges."""
    if amp <= FRINGE_AMP_MIN:
        return
    width = len(rows[0].text)
    cy = crt_fx.profile_tint(FRINGE_CY, prof)
    rd = crt_fx.profile_tint(FRINGE_RD, prof)
    cy_sty = crt_fx.rgb_style(int(cy[0] * amp) & 0xF8, int(cy[1] * amp) & 0xF8, int(cy[2] * amp) & 0xF8)
    rd_sty = crt_fx.rgb_style(int(rd[0] * amp) & 0xF8, int(rd[1] * amp) & 0xF8, int(rd[2] * amp) & 0xF8)
    for col, dot, sty in ((c0 - 1, crt_fx.HUG_LEFT_DOT, cy_sty), (c0 + span, crt_fx.HUG_RIGHT_DOT, rd_sty)):
        if 0 <= col < width and clear_fn(r, col):
            rows[r].put[col] = (chr(0x2800 + dot), sty)
            free[(r + 1) * stride + col + 1] = 0
    if not (amp > FRINGE_STRAY_AMP and 1 <= r < len(rows) - 1):
        return
    nr = r + (1 if rng.random() < 0.5 else -1)
    mid = c0 + span // 2
    if 0 <= mid < width and clear_fn(nr, mid):
        rows[nr].put[mid] = (chr(0x2800 + crt_fx.COIL_PAIRS[rng.randrange(4)]), cy_sty if rng.random() < 0.5 else rd_sty)
        free[(nr + 1) * stride + mid + 1] = 0
