"""What the install page draws: the front page greyed, the box of INSTALL or UPDATE, setup as it runs.

The terminal's own look (terminal/ui/theme.py) on the standard library alone: the box is the front page's second
question (terminal/menu_hover.py), the bars are the boot screen's (terminal/warmup.py), the colours theirs. Every bar
tells what its program said of itself; where a program says nothing of how far it is, a light goes to and fro instead.
Also the two still pictures the shells show before any python is there (tools/setup/front.py).
"""
import textwrap

from tools.setup import rolling, said
from tools.setup.abreast import clock
from tools.setup.console import Sheet

#: The front page's colours: greyed, a label, a frame, a name, what is lit, its band, the band's quiet words, the keys
#: at the foot and what they do; what is laid, what failed, what waits, what runs.
GREY, LABEL, FRAME, NAME, LIT = '38;5;239', '38;5;66', '38;5;66', '1;38;5;44', '38;5;214'
BAND, BAND_DIM, KEY, KEYS = '1;38;5;51;48;5;23', '38;5;44;48;5;23', '1;38;5;44;48;5;235', '38;5;242;48;5;235'
GREEN, RED, AMBER, CYAN = '1;38;5;42', '1;38;5;196', '38;5;184', '1;38;5;51'
#: A row's mark and its colour, by its state; the running one's spins.
MARKS = {said.OK: ('✓', LABEL), said.DONE: ('✓', GREEN), said.FAILED: ('✗', RED), said.MANUAL: ('!', LIT),
         said.NOTE: ('·', LABEL), rolling.WAITS: ('○', AMBER), rolling.RUNS: ('', CYAN), rolling.LEFT: ('–', AMBER),
         rolling.APART: ('–', LABEL)}
SPIN, SPIN_HZ = '⠋⠙⠹⠸⠼⠴⠦⠧⠇⠏', 10.0
#: A bar's cells: lit, lit by half, dark; the boot screen's two rows of them, the upper and the lower. The light that
#: goes to and fro: its cells, and how long it takes from one end to the other, s.
THIN, UPPER, LOWER = ('⠶', '⠆', '⠤'), ('⣶', '⡆', '⣀'), ('⠿', '⠇', '⠉')
LIGHT_W, LIGHT_S = 4, 1.2
#: The box's cells, and the rows of its two choices; the cells a choice's key and name stand at; the cells a name and
#: its kana take in the front page's list.
BOX_W, BOX_H, INSTALL_Y, QUIT_Y = 58, 9, 4, 6
KEY_X, CHOICE_X, WHAT_X = 4, 7, 17
NAME_W, KANA_W, LISTED_X = 24, 13, 5
#: The panel that says how far a python's fetch is: the row its spinner and words stand in, its bar's row, its cells.
WORD_Y, BAR_Y, BAR_X, BAR_W = 2, 4, 4, 28
#: The running list's margins where the terminal has room for them, and from which size it has.
MARGIN_X, MARGIN_Y, ROOMY_COLS, ROOMY_ROWS = 5, 2, 100, 32
#: The rows over the running ones, the most of them, the share of the rest the last words take and the fewest rows
#: they are shown in.
HEAD_H, RUNNING_MOST, WORDS_SHARE, WORDS_LEAST = 4, 8, 0.3, 4
#: A row's cells: its name, its bar, the share said beside it, its time; wide ones where the panel is.
ROW_W, ROW_WIDE, GAUGE_W, GAUGE_WIDE, SHARE_W, TIME_W, WIDE_FROM = 24, 30, 14, 30, 5, 6, 110
#: How fast the box opens into the running list, s.
OPENS_S = 0.25
CHOICES = (('I', 'INSTALL', 'SET UP THIS MACHINE'), ('Q', 'QUIT', 'LEAVE IT AS IT IS'))
#: The box where setup laid this machine before and something is behind: UPDATE, then the terminal as it is where the
#: terminal opens so, else QUIT; what the box says of the machine; the most rows of what is behind, the widest box, and
#: the mark a row of it begins with.
UPDATES = (('U', 'UPDATE', 'LAY WHAT THIS CHECKOUT ASKS'), ('L', 'LATER', 'THE TERMINAL AS LAID NOW'),
           ('Q', 'QUIT', 'THE TERMINAL DOES NOT OPEN AS LAID'))
BEHIND, BEHIND_MOST, BEHIND_W, MARK = 'laid, not as this checkout asks', 6, 100, '· '


def spinner(now):
    """The spinner's cell at `now`, s."""
    return SPIN[int(now * SPIN_HZ) % len(SPIN)]


def _middle(sheet, wide, tall):
    """The first cell (x, y) of what is `wide` by `tall` in the middle of the sheet."""
    return max(0, (sheet.cols - wide) // 2), max(0, (sheet.rows - tall) // 2)


def bar(sheet, x, y, cells, *, share, now, glyphs=THIN):
    """A bar of `cells` from (x, y) lit to `share`, 0 to 1; None: a light to and fro, as no one said how far."""
    lit, half, dark = glyphs
    if share is None:
        sheet.put(x, y, dark * cells, GREY)
        way = max(1, cells - LIGHT_W)
        at = int(now / LIGHT_S * way) % (2 * way)
        sheet.put(x + min(at, 2 * way - at), y, lit * min(LIGHT_W, cells), CYAN)
        return
    halves = int(2 * cells * max(0.0, min(1.0, share)) + 0.5)
    sheet.put(x, y, lit * (halves // 2) + half * (halves % 2), LIT)
    sheet.put(x + (halves + 1) // 2, y, dark * (cells - (halves + 1) // 2), GREY)


def keyed(sheet, *keys):
    """The foot: each key of `keys` and what it does, as the front page's."""
    y = sheet.rows - 1
    sheet.put(0, y, ' ' * sheet.cols, KEYS)
    x = 2
    for k, (key, does) in enumerate(keys):
        x = sheet.put(x, y, '  |  ' if k else '', KEYS)
        x = sheet.put(x, y, key, KEY)
        x = sheet.put(x, y, ': ' + does, KEYS)


def backdrop(sheet, listed, note, *keys):
    """The front page as it stands behind: its band with the `note`, its entries greyed, the `keys` at its foot."""
    sheet.put(0, 0, ' ' * sheet.cols, BAND)
    sheet.put(1, 0, 'COAXIAL 63100', BAND)
    sheet.put(16, 0, 'ｺｱｷｼｬﾙ', BAND_DIM)
    sheet.put(sheet.cols - len(note) - 1, 0, note, BAND_DIM)
    sheet.box(0, 1, sheet.cols, sheet.rows - 2, title='MAIN TERMINAL ACCESS', tint=FRAME, lit=NAME)
    for k, (key, name, kana, what) in enumerate(listed[:sheet.rows - 4]):
        sheet.put(LISTED_X, 2 + k, ('%s  %s%s%s' % (key, name.ljust(NAME_W), kana.ljust(KANA_W), what))[
            :sheet.cols - LISTED_X - 1], GREY)
    keyed(sheet, *keys)


def _told(lines, wide):
    """`lines` of what is behind as the box's rows `wide` cells: each marked and wrapped, at most BEHIND_MOST, the rest
    counted."""
    rows = [row for line in lines for row in textwrap.wrap(line, wide, initial_indent=MARK,
                                                           subsequent_indent=' ' * len(MARK))]
    if len(rows) > BEHIND_MOST:
        rows = rows[:BEHIND_MOST - 1] + ['and %d rows more: setup says each' % (len(rows) - BEHIND_MOST + 1)]
    return rows


def _chosen(sheet, x, y, picked, choices):
    """The box's choices, a row each from `y` two apart, only the pick lit."""
    for k, (key, name, what) in enumerate(choices):
        tint, at = (LIT if k == picked else LABEL), y + k * (QUIT_Y - INSTALL_Y)
        sheet.put(x + 2, at, '>' if k == picked else ' ', LIT)
        sheet.put(x + KEY_X, at, key, tint)
        sheet.put(x + CHOICE_X, at, name, tint)
        sheet.put(x + WHAT_X, at, what, LABEL)


def offered(sheet, picked, lines=None, runs=True):
    """The box in the middle: the second question's quiet rows, only the pick lit. `lines`: what is behind on a machine
    setup laid before, UPDATE offered over them, and beside it the terminal as it is where it `runs`, else QUIT."""
    if lines is None:
        x, y = _middle(sheet, BOX_W, BOX_H)
        sheet.box(x, y, BOX_W, BOX_H, title='SYSTEM SETUP', tint=FRAME, lit=NAME)
        at = sheet.put(x + KEY_X, y + 2, 'THIS MACHINE', NAME)
        sheet.put(at + 3, y + 2, 'nothing laid here yet', LABEL)
        _chosen(sheet, x, y + INSTALL_Y, picked, CHOICES)
        return
    wide = max(BOX_W, min(BEHIND_W, sheet.cols - 2, 2 * KEY_X + len(MARK) + max(map(len, lines), default=0)))
    rows = _told(lines, wide - 2 * KEY_X)
    tall = BOX_H + len(rows) + 1
    x, y = _middle(sheet, wide, tall)
    sheet.box(x, y, wide, tall, title='SYSTEM SETUP', tint=FRAME, lit=NAME)
    at = sheet.put(x + KEY_X, y + 2, 'THIS MACHINE', NAME)
    sheet.put(at + 3, y + 2, BEHIND, LABEL)
    for k, row in enumerate(rows):
        sheet.put(x + KEY_X, y + INSTALL_Y + k, row, LABEL)
    _chosen(sheet, x, y + INSTALL_Y + len(rows) + 1, picked, UPDATES[:1] + (UPDATES[1:2] if runs else UPDATES[2:]))


def fetching():
    """The panel the shells show while they fetch a python, its row of words and its bar left to them."""
    sheet = Sheet(BOX_W, BOX_H)
    sheet.box(0, 0, BOX_W, BOX_H, title='SYSTEM SETUP', tint=FRAME, lit=NAME)
    bar(sheet, BAR_X, BAR_Y, BAR_W, share=0.0, now=0.0, glyphs=('⣿', '⡇', '⠤'))
    sheet.put(BAR_X, BOX_H - 3, 'A PYTHON OF ITS OWN, KEPT IN THIS FOLDER', LABEL)
    return sheet


def _unfolded(sheet, since):
    """(x, y, wide, tall) of the running list, `since` s after it began to open from the box's place."""
    mx, my = (MARGIN_X if sheet.cols >= ROOMY_COLS else 0), (MARGIN_Y if sheet.rows >= ROOMY_ROWS else 0)
    whole = (mx, 1 + my, sheet.cols - 2 * mx, sheet.rows - 2 - 2 * my)
    box = (*_middle(sheet, BOX_W, BOX_H), BOX_W, BOX_H)
    share = max(0.0, min(1.0, since / OPENS_S))
    return tuple(round(a + (b - a) * share) for a, b in zip(box, whole))


class Panel:
    """The running list's panel on a sheet: its rows drawn from the top down, `y` the next one's."""

    def __init__(self, sheet, roll, now, place):
        self.sheet, self.roll, self.now = sheet, roll, now
        x, self.top, wide, self.tall = place
        self.x, self.wide, self.y, self.end = x + 2, wide - 4, self.top + 1, self.top + self.tall - 1
        self.roomy = wide >= WIDE_FROM

    def headed(self, title, tint, took, runs):
        """What is laid of what is wanted, in words and on the boot screen's bar, and for how long it has run: till the
        first is begun, that setup looks at what is here."""
        done, wanted = self.roll.counted()
        looks = runs and not self.roll.begun
        right = '%d/%d  %s' % (done, wanted, clock(took))
        self.sheet.put(self.x, self.y, spinner(self.now) if runs else '●', tint)
        at = self.sheet.put(self.x + 2, self.y, '[%s]' % title, tint)
        self.sheet.put(at + 2, self.y, 'LOOKING AT WHAT IS HERE' if looks else '', LABEL)
        self.sheet.put(self.x + self.wide - len(right), self.y, right, LABEL)
        share = None if looks else done / wanted if wanted else 1.0
        bar(self.sheet, self.x, self.y + 1, self.wide, share=share, now=self.now, glyphs=UPPER)
        bar(self.sheet, self.x, self.y + 2, self.wide, share=share, now=self.now, glyphs=LOWER)
        self.y += HEAD_H

    def ruled(self, title):
        """A quiet rule across the panel under a title."""
        self.sheet.put(self.x, self.y, title + ' ', NAME)
        self.sheet.put(self.x + len(title) + 1, self.y, '─' * (self.wide - len(title) - 1), '38;5;23')
        self.y += 1

    def running(self, most):
        """The rows being laid, at most `most` of them: each its bar, its program's last words, its time."""
        rows = self.roll.running()
        if not rows or most <= 0:
            return
        name_w, gauge_w = (ROW_WIDE, GAUGE_WIDE) if self.roomy else (ROW_W, GAUGE_W)
        for row in rows[:most]:
            x = self.sheet.put(self.x, self.y, spinner(self.now), CYAN) + 1
            self.sheet.put(x, self.y, row.name[:name_w - 1], CYAN)
            bar(self.sheet, x + name_w, self.y, gauge_w, share=row.share, now=self.now)
            x += name_w + gauge_w
            if row.share is not None:
                self.sheet.put(x, self.y, ('%d%%' % (100 * row.share)).rjust(SHARE_W), LIT)
            x += SHARE_W + 1
            self.sheet.put(x, self.y, (row.words or row.detail)[:max(0, self.x + self.wide - TIME_W - x - 1)], GREY)
            self.sheet.put(self.x + self.wide - TIME_W, self.y, clock(self.now - row.began).rjust(TIME_W), LABEL)
            self.y += 1
        self.y += 1

    def failed(self, most):
        """The rows that failed, at most `most` of them, each with its program's last words: what stands in the way."""
        rows = [row for row in self.roll.rows if row.state == said.FAILED][:max(0, most)]
        for row in rows:
            self._row(row, self.y)
            self.y += 1
        self.y += bool(rows)

    def rows(self, tall, back):
        """`tall` rows of the list, each under its head, `back` of them up from its end, or from what is being laid."""
        lines = self.roll.listed()
        runs = [k for k, (_head, row) in enumerate(lines) if row is not None and row.state == rolling.RUNS]
        last = min(len(lines), max(runs) + 2) if runs else len(lines)
        first = max(0, min(max(0, len(lines) - tall), last - tall) - back)
        for k, (head, row) in enumerate(lines[first:first + tall]):
            if head is not None:
                self.sheet.put(self.x, self.y + k, head.upper()[:self.wide], NAME)
            else:
                self._row(row, self.y + k)
        self.y += tall

    def _row(self, row, y):
        """A row of the list: its mark, its name, what is said of it, how long it took or has run."""
        mark, tint = MARKS[row.state]
        mark = mark or spinner(self.now)
        quiet, name_w = row.state in (said.OK, said.NOTE, rolling.APART), ROW_WIDE if self.roomy else ROW_W
        took = self.now - row.began if row.state == rolling.RUNS else row.took
        self.sheet.put(self.x + 1, y, mark, tint)
        self.sheet.put(self.x + 3, y, row.name[:name_w - 1 if row.detail or took is not None else self.wide - 3],
                       LABEL if quiet else tint)
        detail = ' - '.join([row.detail, row.words] if row.state == said.FAILED and row.words else [row.detail])
        self.sheet.put(self.x + 3 + name_w, y, detail[:max(0, self.wide - name_w - TIME_W - 4)], GREY if quiet else LABEL)
        if took is not None:
            self.sheet.put(self.x + self.wide - TIME_W, y, clock(took).rjust(TIME_W), tint)

    def words(self):
        """The last words of all the programs, each under the row it lays, to the panel's end."""
        self.ruled('WORDS')
        name_w = ROW_WIDE if self.roomy else ROW_W
        tall = self.end - self.y
        for k, (name, words, _counts) in enumerate(list(self.roll.words)[-tall:]):
            self.sheet.put(self.x + 1, self.y + k, name[:name_w], LABEL)
            self.sheet.put(self.x + 3 + name_w, self.y + k, words[:self.wide - name_w - 3], GREY)


def watched(sheet, roll, began, now, *, back=0, title='INSTALLING', tint=CYAN, until=None):
    """The setup as it runs: what is laid of all, the rows being laid each with its bar, the whole list `back` rows up,
    the programs' last words. `until`: when it ended, its times standing since."""
    place = _unfolded(sheet, now - began)
    sheet.box(*place, title='SYSTEM SETUP', tint=FRAME, lit=NAME)
    if now - began < OPENS_S:
        return
    panel = Panel(sheet, roll, now, place)
    panel.headed(title, tint, (until or now) - began, until is None)
    room = panel.end - panel.y
    feed = int(room * WORDS_SHARE)
    feed = feed if feed > WORDS_LEAST and until is None and roll.words else 0
    (panel.running if until is None else panel.failed)(min(RUNNING_MOST, (room - feed) // 2))
    panel.rows(panel.end - panel.y - feed, back)
    if feed:
        panel.words()


def still(cols, rows, listed):
    """The page as it opens, greyed but its box, as the shells show it."""
    sheet = Sheet(cols, rows - 1)                       # the last row left free: its end would scroll the page
    backdrop(sheet, listed, 'NOTHING LAID HERE YET', ('ENTER', 'INSTALL'), ('Q', 'EXIT'))
    offered(sheet, 0)
    return sheet
