"""The terminal's question about a board's image: both images side by side, the verdict, three keys.

    Coaxial63100(own_image=asked.image).open()     # `screen.open_rig` gives it where a person is at the keys

Drawn in the boot capsule that is up (`warmup.asking`) and read through `console.Keys`, the views' own reader:
a console's records, a tty's bytes, the kitty protocol's sequences (VS Code's xterm.js among them). Y loads this
checkout's build, B runs against a supported baseline, N - and a bare Enter, Esc, Q, or ten minutes unanswered -
leaves the board untouched (`owning.own` holds what each does).
"""
import argparse
import sys
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from coaxial.devices import baselines, boot, images, owning
from machine.rig import links
from terminal.ui.console import Keys
from terminal.ui.stage import stage

#: The key that states each answer, either case; Enter is the answer that programs nothing.
KEYS = {'y': owning.YES, 'b': owning.BASELINE, 'n': owning.NO, '\r': owning.NO, '\n': owning.NO}
#: Between two reads of the keys, s; how long a question stands unanswered before the answer is no, s.
ASK_S, ASK_MOST_S = 0.02, 600.0
#: What the capsule says while each answer's load runs: the ST-Link's port takes 22 s (docs/BOOT.md).
LOADING = {owning.YES: 'LOADING THIS BUILD', owning.BASELINE: 'RUNNING THE BASELINE'}
#: Whether the last question's answer was no: the loader's, read once (`left`).
_LEFT = [False]


def answer_of(typed, leave=None):
    """The answer the keys `typed` state, the first that states one; no where the reader was told to leave
    (Q, Esc); None while nothing stated one."""
    for key in typed:
        answer = KEYS.get(key.lower())
        if answer is not None:
            return answer
    return owning.NO if leave else None


def card(offer):
    """The question as the capsule shows it: the two images, the verdict, the three answers."""
    table = Table(box=None, padding=(0, 2), show_header=False)
    for at, (field, board, host) in enumerate(offer.rows()):
        style = 'label' if at == 0 else ('value' if board != host else 'name')
        table.add_row(Text(field, style='label'), Text(str(board), style=style), Text(str(host), style=style))
    answers = Table(box=None, padding=(0, 2), show_header=False)
    for answer, key, what in offer.answers():
        default = '  (Enter)' if answer == owning.NO else ''
        answers.add_row(Text('[%s]' % key, style='value'), Text(answer.upper(), style='name'),
                        Text(what + default, style='label'))
    head = Text('UNIT %d ON %s RUNS ANOTHER IMAGE THAN THIS CHECKOUT\'S BUILD'
                % (offer.unit, str(offer.where).upper()), style='name')
    body = Group(head, Text(''), table, Text(''), Text(offer.verdict[1], style='value'), Text(''), answers)
    return Align(Panel(body, title=Text(' FIRMWARE ', style='label'), title_align='left', box=box.HEAVY,
                       border_style='frame.hud', padding=(1, 2)), align='center', vertical='middle')


def read(keys, clock=time.monotonic, sleep=time.sleep):
    """The answer typed on `keys`, polled every ASK_S; no once ASK_MOST_S passed with none."""
    until = clock() + ASK_MOST_S
    while clock() < until:
        leave, _zoom = keys.poll()
        answer = answer_of(keys.taken(), leave)
        if answer is not None:
            return answer
        sleep(ASK_S)
    return owning.NO


def entered(keys, clock=time.monotonic, sleep=time.sleep):
    """Whether Enter - or Esc, or Q - was typed on `keys` before ASK_MOST_S passed: a line held on the screen
    until it is read."""
    until = clock() + ASK_MOST_S
    while clock() < until:
        leave, _zoom = keys.poll()
        if leave or any(key in ('\r', '\n') for key in keys.taken()):
            return True
        sleep(ASK_S)
    return False


def hold(prompt):
    """`prompt` shown under what the screen holds until Enter is typed (`entered`); at once where no terminal
    is there to type on."""
    sys.stdout.write(prompt)
    sys.stdout.flush()
    if sys.stdin.isatty():
        with Keys(True) as keys:
            entered(keys)
    sys.stdout.write('\n')


def image(offer):
    """`offer` asked of the person at the keys: 'yes', 'baseline' or 'no'; None where no terminal is there to
    ask on, which the rig refuses in words."""
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        return None
    from terminal import warmup
    with warmup.asking(card(offer)) as capsule:
        try:
            with Keys(True) as keys:
                answer = read(keys)
        except KeyboardInterrupt:
            answer = owning.NO
    _LEFT[0] = answer == owning.NO
    if answer in LOADING:
        capsule.step(capsule.share, LOADING[answer])
    return answer


def sample():
    """An offer to show the card by, no board asked: the oldest baseline as a board would hold it, against this
    checkout's build - the baseline's own numbers where no build is at hand."""
    row = baselines.BASELINES[0]
    board = images.Image(row.firmware, row.proto, images.UNKNOWN, baselines.PRESET, row.commit, row.size, row.crc,
                         row.name)
    found = boot.host_image()
    host = images.of_build(*found) if found else board._replace(name='this checkout', crc=row.crc ^ 1)
    return owning.Offer(1, links.PORT, board, host, images.verdict(board, host), owning.baseline_for(board))


def main(argv=None):
    """The card drawn for `--frames` frames on `sample`'s offer, nothing asked: the smoke, and
    tools/render/page.py's picture of it."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--frames', type=int, default=1)
    parser.add_argument('--simulated', action='store_true')
    parser.add_argument('--port', default=None)
    args = parser.parse_args(argv)
    from rich.live import Live
    from terminal import warmup
    shown = card(sample())
    with Live(warmup.framed(shown, time.monotonic()), console=stage(), screen=True, auto_refresh=False) as live:
        for _frame in range(max(1, args.frames)):
            live.update(warmup.framed(shown, time.monotonic()), refresh=True)
    return 0


def left():
    """Whether the last question was answered no, told once: the loader goes to the front page on it."""
    was, _LEFT[0] = _LEFT[0], False
    return was
