"""The house HUD: the attitude view's look on every page.

Over the whole screen (`Crt`, every frame `stage.curtain` shows): an old CRT's snow in
its blank cells, breathing gently between calm troughs and soft Nostromo phosphor swells
(`NOISE` + `NOISE_SWELL * _pulse(t)`, redrawn `NOISE_HZ` times a second); its refresh sweep,
a beam gliding down over `SWEEP_S` seconds and decaying behind over `DECAY_ROWS` as a
phosphor does, in faint braille dots with delicate horizontal scanline pairs along the
leading crest. No background: a glow a row at a time banded.
Over a page's drawing (`Chrome`): lock brackets round what the page draws, `\uff9b\uff6f\uff78 \uff75\uff9d` blinking on them; the page's clock bottom left; its status tag in red
kana, blinking, over a teal subtag bottom right. Chrome only fills blanks: nothing the
page draws is covered, and a piece with no room is left out whole. KANA names each page.
"""
import math
import random
import re
import time
import weakref

from rich import box
from rich.cells import cell_len
from rich.color import Color
from rich.segment import Segment
from rich.style import Style

from coaxial.graphics.approach import AMBER, DATA, RED
from machine.rig import hud_locale
from terminal.ui import chrome_row, crt_fx, crt_retro, phosphor
from terminal.ui.rate import rate_of

#: Active page HUD lettering (`{title: (name, status_tag, subtag)}`) and lock label from OS locale.
KANA = hud_locale.pack()['pages']
LOCKED = hud_locale.pack()['locked']
jolt, log_event, sync_lock = phosphor.jolt, phosphor.log_event, phosphor.sync_lock
TRAIL = phosphor.PhosphorTrail()


def hud_pack():
    """Active Asian/locale HUD pack (`COAXIAL_LOCALE` or OS locale, defaulting to Japanese)."""
    return hud_locale.pack()

#: The snow's share of cells at rest and swelled, its redraws a second; the swell's two periods, s, sharing no beat; the
#: inks; the sweep, s, its decay, rows, and the share of its band lit.
NOISE = 0.032
NOISE_SWELL = 0.028
NOISE_HZ = 15.0
PULSE_S, DRIFT_S = 11.0, 17.3
SNOW = tuple(Style(color=Color.from_rgb(*rgb))
             for rgb in ((22, 32, 35), (28, 41, 45), (36, 52, 57)))
SNOW_SWELL = tuple(Style(color=Color.from_rgb(*rgb))
                   for rgb in ((32, 46, 51), (42, 60, 66), (52, 75, 82)))
SWEEP_S = 5.0
DECAY_ROWS = 7.5
BAND_DENSITY = 0.14
#: Horizontal two-dot Braille scanline glyphs, one per sub-row (0..3) for 4x smoother sweep.
SCAN_PAIR = (0x09, 0x12, 0x24, 0xC0)
SCAN_SINGLE = ((0x01, 0x08), (0x02, 0x10), (0x04, 0x20), (0x40, 0x80))
#: Whisper-thin scanline crest and 1-sub-row trailing ghost inks (calm trough -> soft swell).
SCAN_INK = tuple(Style(color=Color.from_rgb(22 + 4 * i, 35 + 6 * i, 39 + 7 * i)) for i in range(4))
SCAN_GHOST = tuple(Style(color=Color.from_rgb(13 + 2 * i, 21 + 3 * i, 24 + 4 * i)) for i in range(4))
#: The wake's inks, faintest first: from the snow's edge up to a gentle phosphor-teal glow.
BAND_INK = tuple(Style(color=Color.from_rgb(32 + 5 * i, 46 + 7 * i, 51 + 8 * i))
                 for i in range(8))
INK = {
    'lock': Style(color=Color.from_rgb(*AMBER)),
    'tag': Style(color=Color.from_rgb(*RED)),
    'sub': Style(color=Color.from_rgb(*DATA)),
}

_BORN = time.monotonic()


def clock(now=None):
    """'T+mm:ss.s': the page's time since it opened."""
    minutes, seconds = divmod((time.monotonic() if now is None else now) - _BORN, 60.0)
    return 'T+%02d:%04.1f' % (minutes % 100, seconds)


BLANK, WIDE, Row, _zero_bg = chrome_row.BLANK, chrome_row.WIDE, chrome_row.Row, chrome_row.zero_bg
_NONBLANK = re.compile(r'[^ \u2800]+')
_BG1 = re.compile(rb'\x01+')
_FTR_CACHE: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()
_SNAP_TICK = [-1]


class Chrome:
    """`inner` with the house HUD in its blank cells: lock brackets round
    what it draws (`lock`), the clock and `title`'s tags (KANA, `tags`); `corner` (the frame
    rate, `rate.Corner`'s) over its first cells, over all of it."""

    def __init__(self, inner, title, lock=True, tags=True, corner='', now=None):
        self.inner, self.title, self.lock, self.tags, self.corner, self.now = inner, title, lock, tags, corner, now

    def __rich_console__(self, console, options):
        newline = Segment.line()
        if options.height is None:                     # piped: no region to dress
            lines = console.render_lines(self.inner, options, pad=True)
        else:
            t = time.monotonic() if self.now is None else self.now
            if (getattr(self.inner, 'plain', False) and getattr(self.inner, 'centred', False)
                    and hasattr(self.inner, 'rows')):
                raw_lines = self.inner.rows(options)
            else:
                raw_lines = console.render_lines(self.inner, options, pad=True)
            rows = [Row(line) for line in raw_lines]
            if rows:
                _dress(rows, self.title if self.tags else None, self.lock, t)
            lines = [row.segments() for row in rows]
        wide = cell_len(self.corner)
        if lines and 0 < wide < options.max_width:
            cut = list(Segment.divide(lines[0], [wide, options.max_width]))
            lines[0] = [Segment(self.corner, console.get_style(rate_of(console).style_name()))] + (
                cut[1] if len(cut) > 1 else [])
        for line in lines:
            yield from line
            yield newline


def _put(rows, r, c, text, style):
    """`text` at (r, c) if every display cell it takes is in the region and blank."""
    items = hud_locale.clusters(text)
    total_w = sum(w for _g, w in items)
    if not (0 <= r < len(rows) and c >= 0 and c + total_w <= len(rows[r].text)):
        return False
    row = rows[r]
    if not all(row.blank(c + i) for i in range(total_w)):
        return False
    at = c
    for g, w in items:
        row.put[at] = (g, style)
        if w == 2:
            row.put[at + 1] = ('', style)
        at += w
    return True


def _put_ticker(rows, r, c, prefix, body, id_style, body_style, *, room):
    """Write two-tone `MA/GN/ON` teletype line at `(r, c)` iff the entire visible span is blank."""
    if room < len(prefix) + 4 or not (0 <= r < len(rows)):
        return False
    clip = body[:room - len(prefix)]
    total = len(prefix) + len(clip)
    row = rows[r]
    if c < 0 or c + total > len(row.text) or not all(row.blank(c + i) for i in range(total)):
        return False
    _put(rows, r, c, prefix, id_style)
    if clip:
        _put(rows, r, c + len(prefix), clip, body_style)
    return True


def _dress(rows, title, lock, t):
    height, width = len(rows), len(rows[0].text)
    spans = [(r, span) for r, span in ((r, row.drawn()) for r, row in enumerate(rows)) if span]
    hp = hud_pack()
    kana = hp['pages'].get(title)
    prof = phosphor.profile()
    pal = phosphor.palette(prof)
    # Clock and tags sit in fixed bottom corners; lock brackets surround the drawing.
    if kana and height >= 6 and width >= 40:
        _put(rows, height - 1, 1, clock(t), INK['lock'])
        if int(t * 1.5) % 2 == 0:
            _put(rows, height - 1, width - hud_locale.display_width(kana[1]) - 1, kana[1], INK['tag'])
        _put(rows, height - 2, width - hud_locale.display_width(kana[2]) - 1, kana[2], INK['sub'])
    badge = phosphor.BADGES.get(prof, 'SPN').strip()
    prefix, body, is_alarm = phosphor.ticker_parts(t) if (kana and height >= 6 and width >= 40) else ('', '', False)
    j_amp, j_alarm = phosphor.jolt_level(t)
    alarm = is_alarm or j_alarm or crt_fx.stress_level(t)[1]
    lock_ink = crt_fx.lock_style(INK['lock'], t, prof)
    locked_box = None
    if lock and spans and height >= 8:
        top, bottom = spans[0][0] - 1, spans[-1][0] + 1
        left = min(span[0] for _r, span in spans) - 2
        right = max(span[1] for _r, span in spans) + 1
        corners = ((top, left, '\u250c\u2500'), (top, right, '\u2500\u2510'), (bottom, left, '\u2514\u2500'),
                   (bottom, right, '\u2500\u2518'))
        # All four or none: half a lock read as a broken one.
        if (top >= 0 and bottom < height and left >= 0 and right < width - 1
                and all(rows[r].blank(c + i) for r, c, text in corners
                        for i in range(len(text)))):
            locked_box = (top, bottom, left, right)
            for r, c, text in corners:
                _put(rows, r, c, text, lock_ink)
            if int(t * 2.0) % 2 == 0:
                _put(rows, top, left + 3, hp['locked'], lock_ink)
            if right - left > 18:
                _put(rows, top, right - len(badge) - 2, badge, pal['graticule'])
                if right - left > 22:
                    hb_ch, hb_sty = crt_fx.heartbeat(t, bool(prefix) or j_amp > 0.1, alarm, pal)
                    _put(rows, top, right - len(badge) - 4, hb_ch, hb_sty)
            for c in range(left + 10, right - 6, 10):
                _put(rows, top, c, '\u2575', pal['graticule'])
            for r in range(top + 4, bottom - 2, 6):
                _put(rows, r, left, '\u2574', pal['graticule'])
                _put(rows, r, right + 1, '\u2576', pal['graticule'])
    # Pin the MA/GN/ON teletype ticker to one deterministic row so it never wraps or hops rows.
    if kana and height >= 6 and width >= 40:
        if prefix:
            id_ink = pal['jolt'] if alarm else pal['ticker_id']
            body_ink = pal['jolt'] if alarm else pal['ticker']
            if locked_box is not None:
                _top, bottom, left, right = locked_box
                _put_ticker(rows, bottom, left + 3, prefix, body, id_ink, body_ink, room=right - left - 4)
            else:
                room_low = max(0, width - hud_locale.display_width(kana[1]) - 16)
                _put_ticker(rows, height - 1, 13, prefix, body, id_ink, body_ink, room=room_low)
    if locked_box is not None:
        _top, bottom, left, right = locked_box
        for c in range(left + 10, right - 6, 10):
            _put(rows, bottom, c, '\u2577', pal['graticule'])
    elif kana and height >= 6 and width >= 40:
        _put(rows, 0, width - len(badge) - 2, badge, pal['graticule'])
        if width >= 48:
            hb_ch, hb_sty = crt_fx.heartbeat(t, bool(prefix) or j_amp > 0.1, alarm, pal)
            _put(rows, 0, width - len(badge) - 4, hb_ch, hb_sty)
    # Subtle glass-bezel registration ticks in extreme blank corners.
    if kana and height >= 10 and width >= 50:
        for cr, cc in ((0, 0), (0, width - 1), (height - 1, 0), (height - 1, width - 1)):
            _put(rows, cr, cc, '\u00b7', pal['graticule'])
    if title == 'COAXIAL 63100' and not lock:
        crt_retro.apply_menu_bus(rows, t, _put, prof)


def compose_fast(console, options, fast, now=None):
    """Compose `stage.frame_of` directly into `Row` objects in a single pass (zero Panel/Layout/Row re-parse): the
    viewport's box over the drawer `under` it (`under_h` rows, none without one) on the left, the HUD on the right."""
    hdr, ftr, ftr_h, hud_r, hud_w, art, art_title, corner, page, under, under_h = fast
    width, height = options.max_width, options.height or console.height
    body_h = height - 1 - ftr_h
    vp_w, vp_h = width - hud_w, body_h - under_h
    if vp_h < 3 or vp_w < 8 or hud_w < 1:
        return None
    t_txt = '  %s  ' % art_title
    t_w = cell_len(t_txt)
    if t_w > vp_w - 4:
        return None
    hdr_rows = [Row(l) for l in console.render_lines(hdr, options.update(width=width, height=1), pad=True)]
    ftr_key = getattr(ftr, '_fast_key', None)
    if ftr_key is not None:
        by_con = _FTR_CACHE.get(console)
        if by_con is None:
            by_con = _FTR_CACHE[console] = {}
        ck = (width, ftr_h, ftr_key)
        cached = by_con.get(ck)
        if cached is None:
            if len(by_con) >= 16:
                by_con.clear()
            raw_f = console.render_lines(ftr, options.update(width=width, height=ftr_h), pad=True)
            cached = tuple((r.segs, r.text, r.bg, r.single) for r in (Row(l) for l in raw_f))
            by_con[ck] = cached
        ftr_rows = []
        for s_f, t_f, b_f, sg_f in cached:
            rf = Row.__new__(Row)
            rf.segs, rf.text, rf.bg, rf.put, rf.single = list(s_f), t_f, b_f, {}, sg_f
            ftr_rows.append(rf)
    else:
        ftr_rows = [Row(l) for l in console.render_lines(ftr, options.update(width=width, height=ftr_h), pad=True)]
    t_now = time.monotonic() if now is None else now
    if getattr(hud_r, '_is_rail', False):
        hud_rows = [Row.from_plain(s, tx, bg) for s, tx, bg in hud_r.row_specs(console, body_h, t_now)]
    else:
        hud_rows = chrome_row.hud_panel_rows(console, options, hud_r, hud_w, body_h)
        if hud_rows is None:
            hud_rows = [Row(l) for l in console.render_lines(hud_r, options.update(width=hud_w, height=body_h), pad=True)]
    in_w, in_h = vp_w - 4, vp_h - 2
    vp_raw = art.rows(options.update(width=in_w, height=in_h))
    v_rows = [Row(line) for line in vp_raw]
    if page is not None and v_rows:
        _dress(v_rows, page, True, t_now)
    wide = cell_len(corner) if corner else 0
    if v_rows and 0 < wide < in_w:
        r_sty = console.get_style(rate_of(console).style_name())
        r0 = v_rows[0]
        if r0.single and all(ord(ch) < 128 or 0x2800 <= ord(ch) <= 0x28FF for ch in corner):
            for ci, ch in enumerate(corner):
                r0.put[ci] = (ch, r_sty)
        else:
            cut = list(Segment.divide(r0.segments(), [wide, in_w]))
            v_rows[0] = Row([Segment(corner, r_sty)] + (cut[1] if len(cut) > 1 else []))
    b_sty = crt_fx.frame_style(console.get_style('frame'), t_now, phosphor.profile())
    n_sty = console.get_style('name')
    bx = box.HEAVY.substitute(options)
    rem = vp_w - 3 - t_w
    top_vp = [Segment(bx.top_left + bx.top, b_sty), Segment(t_txt, n_sty),
              Segment(bx.top * rem + bx.top_right, b_sty)]
    bot_vp = [Segment(bx.bottom_left + bx.bottom * (vp_w - 2) + bx.bottom_right, b_sty)]
    l_ch, r_ch = bx.mid_left + ' ', ' ' + bx.mid_right
    l_seg, r_seg = Segment(l_ch, b_sty), Segment(r_ch, b_sty)
    pad2 = b'\x00\x00'
    body = [Row(top_vp + hud_rows[0].segs)]
    for i in range(in_h):
        vr, hr = v_rows[i], hud_rows[i + 1]
        m = Row.__new__(Row)
        m.segs = [l_seg, *vr.segs, r_seg, *hr.segs]
        m.text = l_ch + vr.text + r_ch + hr.text
        m.bg = pad2 + vr.bg + pad2 + hr.bg
        m.put = {c + 2: v for c, v in vr.put.items()} if vr.put else {}
        m.single = vr.single and hr.single
        body.append(m)
    body.append(Row(bot_vp + hud_rows[vp_h - 1].segs))
    if under is not None and under_h:
        drawer = console.render_lines(under, options.update(width=vp_w, height=under_h), pad=True)
        for j, ur in enumerate(Row(line) for line in drawer):
            hr = hud_rows[vp_h + j]
            m = Row.__new__(Row)
            m.segs, m.text, m.bg = [*ur.segs, *hr.segs], ur.text + hr.text, ur.bg + hr.bg
            m.put, m.single = dict(ur.put), ur.single and hr.single
            body.append(m)
    return hdr_rows + body + ftr_rows


class Crt:
    """`inner` on an old CRT: its snow in the blank cells, its refresh sweep under all
    that has no background of its own."""

    def __init__(self, inner):
        self.inner = inner

    def lines(self, console, options):
        """The CRT's rows' Segments, each the region's width and as many as its height (`render_lines` padded them):
        what a screen shows from its top as they are, nothing to split or measure again."""
        return graded(*self.laid(console, options))

    def laid(self, console, options):
        """The CRT's `Row`s, its effects put over them, and the phosphor's profile they are graded in: None where
        the frame's budget leaves the grade out or no row has text (`tty_plane` writes them, `graded` else)."""
        # A screen-mode Live gives no height: the screen's, as a Layout takes it. Passed
        # through on None, there was no CRT at all (42f9432).
        options = options.update(height=options.height or console.height)
        fast = getattr(self.inner, '_crt_fast', None)
        rows = compose_fast(console, options, fast) if fast is not None else None
        if rows is None:
            rows = [Row(line) for line in console.render_lines(self.inner, options, pad=True)]
        prof = phosphor.profile()
        # the effects the frame's budget leaves at this window's size (`rate.Rate.tuned`, EFFECTS): the trail first,
        # the field's animation next, the grade last
        level = rate_of(console).level
        if not (rows and rows[0].text):
            return rows, None
        if level < 2:
            _crt(rows, time.monotonic(), prof, trail=level < 1)
        return rows, (prof if level < 3 else None)

    def __rich_console__(self, console, options):
        newline = Segment.line()
        for line in self.lines(console, options):
            yield from line
            yield newline


def graded(rows, prof):
    """`Crt.laid`'s rows as Segments, graded in phosphor's profile `prof` where one is given."""
    lines = [row.segments() for row in rows]
    if prof is None:
        return lines
    return phosphor.grade_lines(lines, len(rows), len(rows[0].text), prof, singles=[chrome_row.single(r) for r in rows])


def _pulse(t):
    """Slow incommensurate CRT interference envelope in 0..1: calm troughs, gentle swells."""
    wave = 0.5 + 0.5 * math.sin(math.tau * t / PULSE_S)
    drift = 0.5 + 0.5 * math.sin(math.tau * t / DRIFT_S + 1.1)
    return (wave * drift) ** 1.6


def _crt(rows, t, prof=None, trail=True):
    from tools.cores import raster_braille as c_braille
    height, width = len(rows), len(rows[0].text)
    prof = prof or phosphor.profile()
    pal = phosphor.palette(prof)
    stride = width + 2
    free = c_braille.crt_mark_free(rows, width, height)
    if free is None:
        free = bytearray(b'\x01' * (stride * (height + 2)))
        zeros = _zero_bg(width)
        for r, row in enumerate(rows):
            base = (r + 1) * stride + 1
            txt, bg, put = row.text, row.bg, row.put
            for m in _NONBLANK.finditer(txt):
                a, b = m.span()
                free[base + a:base + b] = zeros[:b - a]
            if 1 in bg:
                for m in _BG1.finditer(bg):
                    a, b = m.span()
                    free[base + a:base + b] = zeros[:b - a]
            if put:
                for c, cell in put.items():
                    is_blank = bool(cell[0]) and cell[0] in BLANK and (cell[1] is None or cell[1].bgcolor is None)
                    free[base + c] = 1 if is_blank else 0
    # Sample sparse structural contours at 5 Hz for page-switch phosphor burn-in ghosting.
    snap_tick = int(t * 5.0)
    if snap_tick != _SNAP_TICK[0]:
        _SNAP_TICK[0] = snap_tick
        crt_fx.snapshot_contours(rows)
    # 2-frame Braille phosphor persistence and soft 1-cell halation in a single fused scan - left out where the
    # frame's budget asks (`trail` False), the trail let go so it does not come back stale
    if trail:
        nxt = TRAIL.paint(rows, t, free, stride, prof)
        crt_fx.scan_trail_and_halo(rows, free, stride, prof, nxt, phosphor.MAX_TRAIL)
        if nxt is not None:
            TRAIL._cells = nxt
    else:
        TRAIL.clear()
    seed_i = int(t * NOISE_HZ)
    rng = random.Random(seed_i)
    pulse = _pulse(t)

    def clear(r, c):
        """Off any text or line by a cell: a dot beside one reads as part of it."""
        o = (r + 1) * stride + c
        return bool(free[o + 1] and free[o] and free[o + 2]
                    and free[o - stride] and free[o - stride + 1] and free[o - stride + 2]
                    and free[o + stride] and free[o + stride + 1] and free[o + stride + 2])
    crt_fx.apply_burn_in(rows, t, clear, free, stride, prof)
    jolt_amp = phosphor.apply_jolt(rows, t, rng, clear, free, stride, pal, prof=prof)
    degauss_amp = crt_fx.apply_degauss(rows, t, rng, clear, free, stride, prof, pal=pal)
    tear_amp = crt_retro.apply_h_tear(rows, t, rng, clear, free, stride, pal, prof=prof)
    crt_retro.apply_corner_convergence(rows, free, stride, prof)
    stress_amp = crt_fx.stress_level(t)[0]
    pulse_eff = min(1.0, pulse + 0.65 * jolt_amp + 0.35 * degauss_amp + 0.25 * max(stress_amp, tear_amp))
    # The sweeping scanline, ambient snow, and decaying sparkle wake (fused C11 kernel when available).
    decay_dots = int(DECAY_ROWS * 4)
    beam_dot = (t / SWEEP_S) % 1.0 * (height * 4 + decay_dots + 1) - 1.0
    scan_pal, ghost_pal = pal['scan'], pal['ghost']
    s_idx = min(len(scan_pal) - 1, int(pulse_eff * len(scan_pal)))
    scan_hi, scan_lo = scan_pal[s_idx], ghost_pal[s_idx]
    snow_lo, snow_hi, band_pal = pal['snow'], pal['swell'], pal['band']
    field_c = c_braille.crt_field(free, width, height, seed_i, pulse_eff, jolt_amp, beam_dot,
                                  decay_rows=DECAY_ROWS, noise_base=NOISE, noise_swell=NOISE_SWELL, band_density=BAND_DENSITY)
    if field_c is not None:
        styles16 = (scan_hi, scan_lo, snow_lo[0], snow_lo[1], snow_lo[2],
                    snow_hi[0], snow_hi[1], snow_hi[2], *band_pal[:8])
        rs_f, cs_f, bs_f, ks_f = field_c
        for rf, cf, bf, kf in zip(rs_f, cs_f, bs_f, ks_f):
            rows[rf].put[cf] = (chr(0x2800 + bf), styles16[kf])
        return
    lead_i = int(math.floor(beam_dot))
    lead_r, lead_sub = divmod(lead_i, 4)
    if 0 <= lead_r < height:
        # Subtle analog shimmer: mostly continuous whisper hairline, micro-modulated along x.
        pair_bit = SCAN_PAIR[lead_sub]
        dot_pair = SCAN_SINGLE[lead_sub]
        ghost_bit = SCAN_PAIR[lead_sub - 1] if lead_sub > 0 else 0
        for c in range(width):
            if clear(lead_r, c):
                roll = rng.random()
                if roll < 0.72:
                    bits = pair_bit | (ghost_bit if roll < 0.14 else 0)
                    rows[lead_r].put[c] = (chr(0x2800 + bits), scan_hi if roll < 0.56 else scan_lo)
                elif roll < 0.90:
                    rows[lead_r].put[c] = (chr(0x2800 + dot_pair[c & 1]), scan_lo)
    ghost_r, ghost_sub = divmod(lead_i - 1, 4)
    if ghost_r != lead_r and 0 <= ghost_r < height:
        g_pair = SCAN_PAIR[ghost_sub]
        for c in range(width):
            if clear(ghost_r, c) and rng.random() < 0.55:
                rows[ghost_r].put[c] = (chr(0x2800 + g_pair), scan_lo)
    # Mark scanline cells occupied so ambient snow/wake dots never overwrite the hairline.
    for sr in (lead_r, ghost_r):
        if 0 <= sr < height:
            for c in rows[sr].put:
                free[(sr + 1) * stride + c + 1] = 0
    for _ in range(int((NOISE + NOISE_SWELL * pulse_eff + 0.03 * jolt_amp) * width * height)):
        r, c = rng.randrange(height), rng.randrange(width)
        if clear(r, c):
            bits = 1 << rng.randrange(8)
            if pulse_eff > 0.35 and rng.random() < 0.14 * pulse_eff:
                bits |= 1 << rng.randrange(8)
            palette = snow_hi if rng.random() < pulse_eff else snow_lo
            rows[r].put[c] = (chr(0x2800 + bits), rng.choice(palette))
            free[(r + 1) * stride + c + 1] = 0
    beam = beam_dot / 4.0
    band_gain = 0.75 + 0.50 * pulse_eff
    for r in range(max(0, int(beam - DECAY_ROWS)), min(height, int(beam) + 1)):
        level = 1.0 - (beam - r) / DECAY_ROWS
        if level <= 0.0:
            continue
        idx = min(len(band_pal) - 1, int(level * (0.75 + 0.25 * pulse_eff) * len(band_pal)))
        ink = band_pal[idx]
        for _ in range(int(BAND_DENSITY * band_gain * level * level * width)):
            c = rng.randrange(width)
            if clear(r, c):
                bits = (rng.choice(SCAN_PAIR) if level > 0.65 and rng.random() < 0.28
                        else 1 << rng.randrange(8))
                rows[r].put[c] = (chr(0x2800 + bits), ink)
                free[(r + 1) * stride + c + 1] = 0
