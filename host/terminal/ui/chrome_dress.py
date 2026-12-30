"""The house HUD over a page's drawing: its lock brackets, clock, tags, teletype and bezel ticks.

`chrome.Chrome` and `chrome.compose_fast` dress a page's `Row`s so (`dress`): every piece in blank cells alone,
none over what the page draws, one with no room left out whole.
"""
import time

from rich.color import Color
from rich.style import Style

from coaxial.graphics.approach import AMBER, DATA, RED
from machine.rig import hud_locale
from terminal.ui import crt_fx, crt_retro, phosphor

#: The lock's amber, the status tag's red and the subtag's teal.
INK = {
    'lock': Style(color=Color.from_rgb(*AMBER)),
    'tag': Style(color=Color.from_rgb(*RED)),
    'sub': Style(color=Color.from_rgb(*DATA)),
}
#: The smallest drawing dressed with clock, tags and teletype, rows and cells; with the bezel's ticks; the widest one
#: the badge on its first row has no heartbeat beside.
MIN_H, MIN_W, BEZEL_H, BEZEL_W, BEAT_MIN_W = 6, 40, 10, 50, 48
#: The lock's widths, cells, past which it carries the tube's badge, and the bus' heartbeat beside the badge.
LOCK_BADGE_W, LOCK_BEAT_W = 18, 22
#: The front page's title: its bus rail is drawn, no lock.
FRONT = 'COAXIAL 63100'

_BORN = time.monotonic()


def clock(now=None):
    """'T+mm:ss.s': the page's time since it opened."""
    minutes, seconds = divmod((time.monotonic() if now is None else now) - _BORN, 60.0)
    return 'T+%02d:%04.1f' % (minutes % 100, seconds)


def put(rows, r, c, text, style):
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
        if w == hud_locale.WIDE_CELLS:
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
    put(rows, r, c, prefix, id_style)
    if clip:
        put(rows, r, c + len(prefix), clip, body_style)
    return True


def _tagged(rows, kana, t):
    """The page's clock bottom left, its status tag blinking over the subtag's row bottom right."""
    height, width = len(rows), len(rows[0].text)
    put(rows, height - 1, 1, clock(t), INK['lock'])
    if int(t * 1.5) % 2 == 0:
        put(rows, height - 1, width - hud_locale.display_width(kana[1]) - 1, kana[1], INK['tag'])
    put(rows, height - 2, width - hud_locale.display_width(kana[2]) - 1, kana[2], INK['sub'])


def _drawn(rows):
    """[(row, (its first cell drawn, its last))] of the rows that draw anything."""
    return [(r, span) for r, span in ((r, row.drawn()) for r, row in enumerate(rows)) if span]


def _locked(rows, spans, ink, reserve=0):
    """The lock's corners put round what the page draws (`spans`, `_drawn`): (top, bottom, left, right), None where
    nothing is drawn or they do not fit. All four or none: half a lock read as a broken one."""
    if not spans:
        return None
    top, bottom = spans[0][0] - 1, spans[-1][0] + 1
    left = min(span[0] for _r, span in spans) - 2
    right = max(span[1] for _r, span in spans) + 1
    if top == 0 and left < reserve:
        return None
    corners = ((top, left, '\u250c\u2500'), (top, right, '\u2500\u2510'), (bottom, left, '\u2514\u2500'),
               (bottom, right, '\u2500\u2518'))
    if not (top >= 0 and bottom < len(rows) and left >= 0 and right < len(rows[0].text) - 1
            and all(rows[r].blank(c + i) for r, c, text in corners for i in range(len(text)))):
        return None
    for r, c, text in corners:
        put(rows, r, c, text, ink)
    return top, bottom, left, right


def _bracketed(rows, box, locked, badge, beat, *, ink, tick, t, reserve=0):
    """What the lock `box` carries: `locked` blinking on its top, the tube's `badge`, the bus' `beat` (glyph, style), its
    ticks in `tick`."""
    top, bottom, left, right = box
    if int(t * 2.0) % 2 == 0 and (top > 0 or left + 3 >= reserve):
        put(rows, top, left + 3, locked, ink)
    if right - left > LOCK_BADGE_W:
        put(rows, top, right - len(badge) - 2, badge, tick)
    if right - left > max(LOCK_BADGE_W, LOCK_BEAT_W):
        put(rows, top, right - len(badge) - 4, *beat)
    for c in range(left + 10, right - 6, 10):
        if top > 0 or c >= reserve:
            put(rows, top, c, '\u2575', tick)
    for r in range(top + 4, bottom - 2, 6):
        put(rows, r, left, '\u2574', tick)
        put(rows, r, right + 1, '\u2576', tick)


def _teletyped(rows, box, tag, prefix, body, *, inks):
    """The `MA/GN/ON` teletype pinned to one row so it never wraps or hops rows: the lock `box`'s foot, else the last one
    between the clock and the `tag`; `inks` its name's and its words'."""
    if box is not None:
        _top, bottom, left, right = box
        _put_ticker(rows, bottom, left + 3, prefix, body, *inks, room=right - left - 4)
        return
    room = max(0, len(rows[0].text) - hud_locale.display_width(tag) - 16)
    _put_ticker(rows, len(rows) - 1, 13, prefix, body, *inks, room=room)


def _headed(rows, badge, beat, tick):
    """With no lock, the tube's `badge` and the bus' `beat` on the drawing's first row."""
    width = len(rows[0].text)
    put(rows, 0, width - len(badge) - 2, badge, tick)
    if width >= BEAT_MIN_W:
        put(rows, 0, width - len(badge) - 4, *beat)


def _footed(rows, box, tick):
    """The lock `box`'s ticks in `tick` along its foot, the teletype over them."""
    _top, bottom, left, right = box
    for c in range(left + 10, right - 6, 10):
        put(rows, bottom, c, '\u2577', tick)


def _bezelled(rows, tick, reserve=0):
    """The glass bezel's registration ticks in a large drawing's extreme corners."""
    height, width = len(rows), len(rows[0].text)
    if not (height >= BEZEL_H and width >= BEZEL_W):
        return
    for r, c in ((0, 0), (0, width - 1), (height - 1, 0), (height - 1, width - 1)):
        if r > 0 or c >= reserve:
            put(rows, r, c, '\u00b7', tick)


def _bus(t, told):
    """(the teletype's name and words at `t`, empty where not `told`; whether the bus is in alarm; whether it talks)."""
    prefix, body, is_alarm = phosphor.ticker_parts(t) if told else ('', '', False)
    j_amp, j_alarm = phosphor.jolt_level(t)
    alarm = is_alarm or j_alarm or crt_fx.stress_level(t)[1]
    return prefix, body, alarm, bool(prefix) or j_amp > 0.1


def dress(rows, title, lock, t, reserve=0):
    """The HUD of the page `title` (None untagged) put in `rows`' blank cells at `t`, its brackets where `lock`."""
    height, words = len(rows), hud_locale.pack()
    kana = words['pages'].get(title) if height >= MIN_H and len(rows[0].text) >= MIN_W else None
    prof = phosphor.profile()
    pal = phosphor.palette(prof)
    spans = _drawn(rows) if lock and height >= 8 else []      # the page's own, before the HUD's pieces are put
    if kana:
        _tagged(rows, kana, t)
    badge, tick = phosphor.BADGES.get(prof, 'SPN').strip(), pal['graticule']
    prefix, body, alarm, talking = _bus(t, kana)
    lock_ink = crt_fx.lock_style(INK['lock'], t, prof)
    beat = crt_fx.heartbeat(t, talking, alarm, pal)
    box = _locked(rows, spans, lock_ink, reserve=reserve)
    if box is not None:
        _bracketed(rows, box, words['locked'], badge, beat, ink=lock_ink, tick=tick, t=t, reserve=reserve)
    if kana and prefix:
        inks = (pal['jolt'], pal['jolt']) if alarm else (pal['ticker_id'], pal['ticker'])
        _teletyped(rows, box, kana[1], prefix, body, inks=inks)
    if box is not None:
        _footed(rows, box, tick)
    elif kana:
        _headed(rows, badge, beat, tick)
    if kana:
        _bezelled(rows, tick, reserve=reserve)
    if title == FRONT and not lock:
        crt_retro.apply_menu_bus(rows, t, put, prof)
