"""What a setup that runs has said, as a list that rolls: its rows, those being laid, how far each is."""
import collections
import re

from tools.setup import said
from tools.setup.abreast import ESCAPE

#: A row's mark beside the states its setup says: waited for, being laid, not laid though it was to be, optional.
WAITS, RUNS, LEFT, APART = 'waits', 'runs', 'left', 'apart'
#: What a row that was to be laid may stand in.
WANTED = (said.DONE, said.FAILED, WAITS, RUNS, LEFT)
#: The last words kept, whosever they are.
KEPT_WORDS = 60
#: What setup leaves to do, numbered under its last head.
NEXT, _NUMBERED = 'next', re.compile(r'^  \d+\. (.+)$')
#: A bar a program draws of itself: no words of it.
_BAR = re.compile(r'^[\s\-\\|/_.=#>0-9%KMGBkb:▀-▟━╸╺]*$')
#: How programs say how far they are: apt's own line, a percentage, so much of so much, one of so many.
_STATUS = re.compile(r'^(?:dl|pm)status:[^:]*:([\d.]+):(.*)$')
_PERCENT = re.compile(r'(?<![\d.])(\d{1,3}(?:\.\d+)?) ?%')
_PARTS = re.compile(r'([\d.]+) ?([KMG]?i?B) ?/ ?([\d.]+) ?([KMG]?i?B)')
_COUNT = re.compile(r'[\[(] *(\d+)/(\d+)[\])]')
#: The bytes of a unit, by its first letter.
_UNITS = {'B': 1.0, 'K': 1e3, 'M': 1e6, 'G': 1e9}


def _bytes(number, unit):
    """`number` of a unit of bytes as bytes."""
    return float(number) * _UNITS[unit[0]]


def measured(text):
    """(how far a program says it is, 0 to 1, None where it does not; its words without what only counts)."""
    status = _STATUS.match(text)
    if status:
        return min(1.0, float(status.group(1)) / 100.0), status.group(2).strip()
    share = None
    if found := _PERCENT.search(text):
        share = float(found.group(1)) / 100.0
    elif found := _PARTS.search(text):
        whole = _bytes(*found.group(3, 4))
        share = _bytes(*found.group(1, 2)) / whole if whole else None
    elif found := _COUNT.search(text):
        share = int(found.group(1)) / max(1, int(found.group(2)))
    return (share if share is None else min(1.0, share)), '' if _BAR.match(text) else text


class Row:
    """One thing setup looks at or lays: the head it stands under, its state, what is said of it, its program's last
    words and how far that says it is, when it was begun and how long it took, s."""

    def __init__(self, name, head):
        self.name, self.head = name, head
        self.state, self.detail, self.words, self.share = WAITS, '', '', None
        self.began: float | None = None
        self.took: float | None = None


class Rolling:
    """The rows in the order they were first said, whether one was begun yet, the last words of all of them, what is
    left to do."""

    def __init__(self):
        self.rows, self.head, self.begun, self.left = [], '', False, []
        self.words: collections.deque = collections.deque(maxlen=KEPT_WORDS)
        self._by_name = {}

    def told(self, line, at):
        """One `line` of setup's, said at `at` s: a head, a row, a row's own words, what is left to do."""
        line = ESCAPE.sub('', line).rstrip()
        read = said.read(line)
        if read is None:
            numbered = _NUMBERED.match(line) if self.head == NEXT else None
            if numbered:
                self.left.append(numbered.group(1))
            else:
                self._words(None, line.strip())
        elif read[0] == said.HEAD:
            self.head = read[1]
        elif read[0] == said.SAID:
            self._words(self._by_name.get(read[1]), read[2])
        elif read[0] not in (said.LEFT, said.LATER):
            self._said(*read, at)

    def _words(self, row, text):
        """A program's own words, `row`'s where they are said as one's."""
        share, words = measured(text)
        if row is not None:
            # whole, and words of something else: what comes after a download says no share of its own
            row.share = None if share is None and words and row.share == 1.0 else row.share if share is None else share
            row.words = words or row.words
        if words:                                       # one that says how far it is says so again in its own place
            name, counts = row.name if row else '', share is not None
            if counts and self.words and self.words[-1][::2] == (name, counts):
                self.words.pop()
            self.words.append((name, words, counts))

    def _said(self, state, name, detail, at):
        """A row said in a state: one said missing waits, but where nothing here needs it."""
        row = self._by_name.get(name)
        if row is None:
            row = self._by_name[name] = Row(name, self.head)
            self.rows.append(row)
        row.detail = detail or row.detail
        if state == said.DOING:
            if row.state != RUNS:
                row.state, row.began, row.took, row.words, row.share = RUNS, at, None, '', None
                self.begun = True
            return
        if state in (said.MISSING, said.WAITING):
            row.state = APART if detail.startswith(said.OPTIONAL) else WAITS
            return
        row.took = at - row.began if row.state == RUNS else row.took
        row.state = state

    def running(self):
        """The rows being laid now, the first begun first."""
        return sorted((row for row in self.rows if row.state == RUNS), key=lambda row: row.began or 0.0)

    def ended(self):
        """The setup ended: nothing is being laid any more, and what waited was not laid."""
        for row in self.rows:
            row.state = LEFT if row.state in (RUNS, WAITS) else row.state

    def counted(self):
        """(laid, wanted): the rows laid so far, and all that were not there."""
        return sum(row.state == said.DONE for row in self.rows), sum(row.state in WANTED for row in self.rows)

    def listed(self):
        """The rows under their heads, each head once, where it was first said: [(head, None) or (None, row)]."""
        under: dict = {}
        for row in self.rows:
            under.setdefault(row.head, []).append((None, row))
        return [line for head, rows in under.items() for line in [(head, None), *rows]]
