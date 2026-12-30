"""The setups' report, the same lines on every system: rows, heads, what is left to do.

setup/report.ps1 writes these lines on Windows, `Report` here on Linux and macOS and in the steps both run
(tools/setup/shared.py); `read` takes one apart again - the setup that ran a shared step, the tasks told side by side
(tools/setup/abreast.py), the install page that rolls them by (tools/setup/page.py). Standard library alone: it runs
before .venv is.
"""
import re
import subprocess
import sys

#: A row's states: there already; laid now; not there; being laid; not laid, and why; a person's to do; by the way; laid
#: once another is.
OK, DONE, MISSING, DOING, FAILED, MANUAL, NOTE, WAITING = (
    'ok', 'done', 'missing', 'doing', 'failed', 'manual', 'note', 'waiting')
STATES = (OK, DONE, MISSING, DOING, FAILED, MANUAL, NOTE, WAITING)
#: A program's own words under the row it lays, so that several told side by side are told apart.
SAID = 'said'
#: How a row's detail begins where nothing here needs the thing: told, and not waited for.
OPTIONAL = 'optional'
#: What a shared step leaves to do, told the setup that ran it: what setup is not whole without, and what is optional.
LEFT, LATER = 'todo', 'later'
#: A head's kind, as `read` names it, and the one above the plan's lines: what follows it is laid, not looked at.
HEAD, PLAN = 'head', 'plan'
#: The cells a row's state and name take, as setup/report.ps1's Write-Item lays them; a head's rule.
STATE_W, NAME_W, RULE_W = 8, 26, 60
_ROW = re.compile(r'^  (%s)(?: +(.*))?$' % '|'.join(STATES + (SAID, LEFT, LATER)))
_HEAD = re.compile(r'^-- (.+?) -*$')
#: A state's colour on a terminal, as setup/report.ps1 colours it.
_TINT = {OK: 32, DONE: 32, MISSING: 33, DOING: 36, FAILED: 31, MANUAL: 35, WAITING: 33}


def line(state, name, detail=''):
    """A row as it is written: its state, its name and its detail in their cells."""
    return ('  %-*s%-*s %s' % (STATE_W, state, NAME_W, name, detail)).rstrip()


def headed(text):
    """A head as it is written: its text and the rule after it."""
    return '-- %s %s' % (text, '-' * max(1, RULE_W - len(text)))


def read(text):
    """(state, name, detail) of a row's line, (HEAD, text, '') of a head's, (LEFT or LATER, what, '') of what is left;
    None of any other line - a program's own words."""
    text = text.rstrip()
    head = _HEAD.match(text)
    if head:
        return HEAD, head.group(1), ''
    row = _ROW.match(text)
    if row is None:
        return None
    state, rest = row.group(1), row.group(2) or ''
    if state in (LEFT, LATER):
        return state, rest, ''
    if len(rest) > NAME_W and rest[NAME_W] != ' ':      # a name past its cells: its first word
        name, _, detail = rest.partition(' ')
        return state, name, detail.strip()
    return state, rest[:NAME_W].strip(), rest[NAME_W:].strip()


class Report:
    """A setup's rows as they come, what is left to do kept beside them. `check`: looked at, nothing laid.
    `changes`: rows already there unsaid, a head said only above something that changed - the pass that lays. `child`: a
    shared step's own, what is left told in its lines to the setup that runs it."""

    def __init__(self, check=False, changes=False, child=False):
        self.check, self.changes, self.child = check, changes, child
        self.todo, self.later = [], []
        self._head, self._shown = None, None
        self._tinted = sys.stdout.isatty()

    def head(self, text):
        """The head of the rows that follow."""
        self._head = text
        if not self.changes:
            self._headed()

    def _headed(self):
        """The head said, where one waits and it is not the one the rows stand under already."""
        if self._head not in (None, self._shown):
            print(('' if self.child else '\n') + headed(self._head), flush=True)
            self._shown = self._head
        self._head = None

    def row(self, state, name, detail=''):
        """A row said; one already there is not where only changes are."""
        if self.changes and state == OK:
            return
        self._headed()
        text = line(state, name, detail)
        if self._tinted and state in _TINT:
            text = '\x1b[%dm%s\x1b[0m%s' % (_TINT[state], text[:2 + STATE_W], text[2 + STATE_W:])
        print(text, flush=True)

    def words(self, name, text):
        """A program's own words, said as those of the row `name`."""
        print(line(SAID, name, text), flush=True)

    def left(self, what, later=False):
        """`what` is still to do - `later`: nothing here needs it, told apart and out of the exit code."""
        (self.later if later else self.todo).append(what)
        if self.child:
            print('  %-*s%s' % (STATE_W, LATER if later else LEFT, what), flush=True)

    def took(self, argv, **kw):
        """A setup step run by another python, its rows taken in as this report's own and its other words passed on:
        its exit code."""
        run = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                               errors='replace', **kw)
        assert run.stdout is not None
        with run.stdout as words:
            for text in words:
                self._taken(text.rstrip())
        return run.wait()

    def _taken(self, text):
        """One line of a step run by another python: a row, a head, what it leaves, or its program's words."""
        told = read(text)
        if told is None and not text:
            return
        if told is None:
            print(text, flush=True)
        elif told[0] == HEAD:
            self.head(told[1])
        elif told[0] in (LEFT, LATER):
            self.left(told[1], later=told[0] == LATER)
        else:
            self.row(*told)
