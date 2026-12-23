"""The image question's words: its answers, the offer it shows, and what the baseline answer does.

    answers.parsed(asked)          # (answer, the baseline it names) of a stated answer
    answers.Offer(...)             # what the question shows: the host, each node, what each answer does

The question itself, and what each answer does to the boards: coaxial.devices.owning.
"""
from typing import NamedTuple

from coaxial.devices import baselines, images, lineage, versions
from coaxial.errors import RigError

YES, LATER, NO, BASELINE = 'yes', 'later', 'no', 'baseline'
#: The question's answers in the order it lists them; a script states BASELINE too, never offered.
ANSWERS = (YES, LATER, NO)
STATED = ANSWERS + (BASELINE,)
#: A script's stated choice, where the rig was given none.
ANSWER_ENV = 'COAXIAL_IMAGE_ANSWER'
#: What a baseline answer does on a given board: the board's own kept; the newest loaded; neither possible.
KEPT, LOADED, UNBUILT = 'kept', 'loaded', 'unbuilt'
#: The command that brings this checkout's builds up to their sources, and the one that builds a baseline.
BUILDS = 'python -X utf8 host/tools/target/current.py'
BUILDS_BASELINE = 'python -X utf8 host/tools/target/baselines.py --build %s'
#: How each answer is stated where nothing was asked: an update, a node's own host.
UPDATE_WITH, HOST_WITH = '--image yes (%s=yes)' % ANSWER_ENV, '--host %s'


class Offer(NamedTuple):

    """What the question shows: this checkout's build, each node and its colour, and what each answer does."""

    nodes: tuple
    host: images.Image
    plan: lineage.Plan
    baseline: tuple
    cost: str = ''

    def behind(self):
        """The nodes the question is about: not green, their image named."""
        return tuple(node for node in self.nodes if node.colour != versions.GREEN and node.image.size)

    def rows(self):
        """[(who, firmware, API, bootloader, commit, colour, why)]: this host, then each node."""
        own = versions.host()
        rows = [('THIS HOST', own.version, versions.api(own.proto), '', versions.checkout(),
                 versions.YELLOW if own.from_git else versions.GREEN, 'laid from git' if own.from_git else 'its build')]
        return rows + [('UNIT %d  %s' % (node.unit, node.port), node.image.firmware, versions.api(node.image.proto),
                        '' if node.boot is None else 'boot %d' % node.boot, node.image.commit, node.colour, node.why)
                       for node in self.nodes]

    def answers(self):
        """((answer, key, name, what it does) ...) in the order asked: UPDATE first, Enter's pick."""
        behind = self.behind()
        update = ('load this checkout\'s %s onto unit%s %s, node by node, each verified and sealed'
                  % (self.host.firmware, '' if len(behind) == 1 else 's', ', '.join(str(n.unit) for n in behind)))
        later = ((LATER, 'L', 'LATER', self.plan.why + ('; ' + self.cost if self.cost else '')),
                 ) if self.plan.offered else ()
        return ((YES, 'U', 'UPDATE', update),) + later + ((NO, 'Q', 'QUIT', 'leave - the boards untouched'),)

    def said(self):
        """The whole offer in lines, for a refusal: this checkout's build, then each node."""
        return ('this checkout:  %s\n%s' % (images.line(self.host), '\n'.join(
            '  unit %d on %s: %s\n    %s, %s' % (node.unit, node.port, images.line(node.image), node.colour, node.why)
            for node in self.nodes)))


def baseline_words(baseline, asked=False):
    """What a baseline answer does, in words: `baseline` (how, row); `asked` where the answer named the row."""
    how, row = baseline
    named = '%s (firmware %s, protocol %d.%d)' % ((row.name, row.firmware) + tuple(row.proto))
    if how == KEPT and row.commit is None:
        return ('the board holds baseline %s - %s: program nothing, run in its terms'
                % (named, baselines.IDENTITY_ONLY))
    if how == KEPT:
        return 'the board holds baseline %s: program nothing, run in its terms' % named
    if row.commit is None:
        return 'the board does not hold baseline %s, which is %s' % (named, baselines.IDENTITY_ONLY)
    if how == LOADED:
        return 'the board holds no supported baseline: load the newest, %s, read back, verify, run' % named
    if asked:
        return 'baseline %s is not built here: %s' % (named, BUILDS_BASELINE % row.name)
    return ('the board holds no supported baseline, and the newest, %s, is not built here: %s'
            % (named, BUILDS_BASELINE % row.name))


def baseline_for(board, want=None):
    """What a baseline answer does on a board running `board` (`images.Image`): (KEPT, its baseline) where the
    board holds one this host speaks to - the one named `want`, where one was - else (LOADED | UNBUILT, the
    one named, the newest a commit builds with none named)."""
    row = baselines.known(board.size, board.crc)
    if row is not None and images.spoken(board.proto) and want in (None, row):
        return KEPT, row
    wanted = want or baselines.newest()
    return (LOADED if baselines.cached(wanted) else UNBUILT), wanted


def parsed(asked):
    """(answer, the baseline it names or None) of a stated answer: one of STATED, 'baseline:NAME', or a
    `baselines.Baseline` row itself; (None, None) for none stated."""
    if isinstance(asked, baselines.Baseline):
        return BASELINE, asked
    word = str(asked or '').strip()
    answer, _, name = word.partition(':')
    answer = answer.lower()
    if not word:
        return None, None
    row = baselines.named(name) if name else None
    if answer not in STATED or (name and (answer != BASELINE or row is None)):
        raise RigError('%r is no answer to the image question: %s, or baseline:NAME of %s'
                       % (asked, ', '.join(STATED), ', '.join(r.name for r in baselines.BASELINES)))
    return answer, row
