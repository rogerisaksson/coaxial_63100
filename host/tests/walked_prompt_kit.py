"""The model's prompt line walked whole: busy, printed under, answered well and badly, in every order."""
import io

from coaxial_ollama import spinner
from walked_kit import Replayed, walked

#: The rows printed under a prompt that a state tells apart: none, one, more; the spinner's beat here, s.
MORE, TICK_S = 2, 0.002


class _Tty(io.StringIO):

    """A stream that takes escape sequences, as a terminal."""

    def isatty(self):
        return True


class Line(Replayed):

    """`Prompt` on a stream of its own, its spinner's thread real."""

    WORDS = {
        'busy': lambda p: p.busy(),
        'a row printed': lambda p: p.prompt.out.write('row\n') and None,
        'answered well': lambda p: p.prompt.stop(True),
        'answered badly': lambda p: p.prompt.stop(False),
    }
    ONCE = ('busy', 'answered well', 'answered badly')
    STANDS = (
        ('busy, and stopped', lambda s: not (s['stands'] == spinner.BUSY and s['stopped'])),
        ('stopped, and its spinner turns', lambda s: not (s['stopped'] and s['turns'])),
        ('answered, and never busy', lambda s: s['stands'] != spinner.ANSWERED or s['stopped']),
    )

    def fresh(self):
        self.shut()
        self.prompt = spinner.Prompt('walked', _Tty(), tick=TICK_S)

    def shut(self):
        if getattr(self, 'prompt', None) is not None:
            self.prompt.stop(True)

    def busy(self):
        """Told busy: refused of a prompt busy already, or stopped."""
        asked = self.prompt.stands == spinner.ASKED and not self.prompt.done.is_set()
        self.prompt.busy()
        return None if asked else 'not asked, or stopped'

    def state(self):
        p = self.prompt
        return {'stands': p.stands, 'stopped': p.done.is_set(), 'turns': p.thread is not None and p.thread.is_alive(),
                'rows': min(MORE, p.out.lines), 'good': p.color != spinner.RED}


def test_a_prompt_in_every_order(report):
    """Busy, printed under and answered in every order: busy once and of a prompt not stopped - told again or after,
    nothing changes, the rows printed since kept -, and stopped, its spinner turns no more."""
    line = Line()
    try:
        walk = walked(line)
    finally:
        line.shut()
    report.check('a prompt told anything in any order is busy once, and stopped turns no more', walk.right, walk.said())


TESTS = (test_a_prompt_in_every_order,)
