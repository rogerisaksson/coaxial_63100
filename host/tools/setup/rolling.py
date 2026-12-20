"""What a setup that runs has said, as a list that rolls: its rows, the one being laid, times."""
import re

from tools.setup import said

#: A row's mark beside the states its setup says: waited for, being laid, not laid though it was tried for.
WAITS, RUNS, LEFT = 'waits', 'runs', 'left'
#: A program's own escapes, and the bars and spinners it draws over themselves: no words of it.
_ESCAPE = re.compile(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|.)')
_BAR = re.compile(r'^[\s\-\\|/_.=#>0-9%KMGBkb:▀-▟━╸╺]*$')
#: How a row's detail begins where nothing here needs the thing: told, and not waited for.
OPTIONAL = 'optional'
#: The finished states, a row's tried for where it ends in one.
ENDED = (said.DONE, said.FAILED)


class Row:
    """One thing setup looks at or lays: the head it stands under, its state, what is said of it, when it was begun and
    how long it took, s."""

    def __init__(self, name, head):
        self.name, self.head = name, head
        self.state, self.detail, self.began, self.took = WAITS, '', None, None


class Rolling:
    """The rows in the order they were first said. `laying`: the plan's line is passed, so a row said missing is the
    one being laid now, till another is said."""

    def __init__(self):
        self.rows, self.head, self.laying, self.now = [], '', False, None
        self.words, self.left, self.later = '', [], []
        self._by_name = {}

    def told(self, line, at):
        """One `line` of setup's, said at `at` s: a head, a row, what is left to do, or a program's own words."""
        line = _ESCAPE.sub('', line).rstrip()
        line = line.rsplit('\r', 1)[-1] if '\r' in line else line
        read = said.read(line)
        if read is None:
            if line.strip() and not _BAR.match(line):
                self.words = line.strip()
        elif read[0] == said.HEAD:
            self.head = read[1]
            self.laying = self.laying or self.head == said.PLAN
        elif read[0] in (said.LEFT, said.LATER):
            (self.left if read[0] == said.LEFT else self.later).append(read[1])
        else:
            self._said(*read, at)

    def _said(self, state, name, detail, at):
        """A row said in a state."""
        row = self._by_name.get(name)
        if row is None:
            row = self._by_name[name] = Row(name, self.head)
            self.rows.append(row)
        if self.now is not None and self.now is not row:
            self._passed(self.now)
        row.detail = detail or row.detail
        if state == said.MISSING and detail.startswith(OPTIONAL):
            row.state = LEFT
            return
        if state == said.DOING or (state == said.MISSING and self.laying):
            row.state, self.now = RUNS, row
            row.began = at
            self.words = ''
            return
        row.state = WAITS if state == said.MISSING else state
        if state in ENDED and row.began is not None:
            row.took = at - row.began
        self.now = None if self.now is row else self.now

    def _passed(self, row):
        """`row`, the one being laid, passed by another with no word of its end: looked at alone, and waiting still."""
        row.state = WAITS if row.state == RUNS else row.state
        self.now = None

    def ended(self):
        """The setup ended: nothing is being laid any more, and what waited was not laid."""
        for row in self.rows:
            row.state = LEFT if row.state in (RUNS, WAITS) else row.state
        self.now = None

    def counted(self):
        """(laid, wanted): the rows laid so far, and those that were not there."""
        done = sum(row.state in ENDED for row in self.rows)
        return done, done + sum(row.state in (WAITS, RUNS) for row in self.rows)

    def listed(self):
        """The rows under their heads, each head once, where it was first said: [(head, None) or (None, row)]."""
        under: dict = {}
        for row in self.rows:
            under.setdefault(row.head, []).append((None, row))
        return [line for head, rows in under.items() for line in [(head, None), *rows]]
