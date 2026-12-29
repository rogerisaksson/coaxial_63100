"""The terminal's firmware question: the host and each node in its colour; UPDATE, LATER or QUIT.

    Coaxial63100(own_image=asked.image).open()     # `screen.open_rig` gives it where a person is at the keys

Drawn in the boot capsule that is up (`warmup.asking`) in the front page's second question's look, as setup's
UPDATE box is (tools/setup/pictures.py): quiet rows, only the pick lit, the keys at the foot. Read through
`console.Keys`, the views' own reader: a console's records, a tty's bytes, the kitty protocol's sequences (VS
Code's xterm.js among them). Up and Down move the pick and Enter takes it - UPDATE first -; U, L and Q state theirs;
Esc, and ten minutes unanswered, are QUIT: the boards untouched (`owning.own_all` holds what each does).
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

from coaxial.devices import baselines, boot, images, lineage, owning, versions
from machine.rig import links
from terminal.ui.console import Keys
from terminal.ui.stage import stage

#: Between two reads of the keys, s; how long a question stands unanswered before the answer is no, s.
ASK_S, ASK_MOST_S = 0.02, 600.0
#: What the capsule says while each answer's work runs: the ST-Link's port takes 22 s (docs/BOOT.md).
LOADING = {owning.YES: 'LOADING THIS BUILD', owning.LATER: 'LAYING THE HOST FROM GIT'}
#: What Enter is typed as.
ENTER = ('\r', '\n')
#: The keys at the box's foot, as setup's box and the front page's say them.
FOOT = (('UP DOWN', 'NAVIGATE'), ('ENTER', 'SELECT'), ('U', 'UPDATE'), ('L', 'LATER'), ('Q', 'QUIT'))
#: Whether the last question's answer was no: the loader's, read once (`left`).
_LEFT = [False]


def answer_of(typed, answers, picked=0, leave=None):
    """(the answer the keys `typed` state, the pick after them): a key's own of `answers` ((answer, key, name,
    what) ...), or Enter the pick's - Up and Down moving it meanwhile -; no where the reader was told to leave (Q,
    Esc); None while nothing stated one."""
    keyed = {key.lower(): answer for answer, key, _name, _what in answers}
    for key in typed:
        word = key.lower()
        if word in ('up', 'down'):
            picked = (picked + (1 if word == 'down' else -1)) % len(answers)
        elif word in ENTER:
            return answers[picked][0], picked
        elif word in keyed:
            return keyed[word], picked
    return (owning.NO if leave else None), picked


def _rows(offer):
    """The host's and each node's row, each in its colour and its word; then why a node is not green, a line each."""
    table, told = Table(box=None, padding=(0, 2), show_header=False), []
    for who, firmware, api, boot_, commit, colour, why in offer.rows():
        tint = 'tint.%s' % colour
        word, _, more = why.partition(' - ')
        table.add_row(Text(who, style='name'), Text(firmware, style=tint), Text('API %s' % api, style=tint),
                      Text(boot_, style='label'), Text('git %s' % str(commit)[:lineage.SHORT + 1], style='label'),
                      Text('%s, %s' % (colour, word), style=tint))
        if more and colour != versions.GREEN:
            told.append(Text.assemble(('  · ', 'label'), ('%s: ' % who.split('  ')[0].lower(), 'label'),
                                      (more, 'label')))
    return Group(table, *([Text('')] + told if told else []))


def card(offer, picked=0):
    """The question as the capsule shows it: the host and each node, then the answers, only `picked` lit."""
    behind = offer.behind()
    named, says = (('UNIT %d ON %s' % (behind[0].unit, behind[0].port.upper()), 'runs another image than this '
                    'checkout\'s build') if len(behind) == 1 else ('%d OF %d NODES' % (len(behind), len(offer.nodes)),
                                                                   'run another image than this checkout\'s build'))
    lines = [Text.assemble((named, 'name'), ('   ' + says, 'label')), Text(''), _rows(offer), Text('')]
    for k, (_answer, key, name, what) in enumerate(offer.answers()):
        lit = 'value' if k == picked else 'label'
        lines += [Text.assemble((' > ' if k == picked else '   ', 'value'), (key, lit), ('  ', ''),
                                (name.ljust(8), lit), (what, 'label')), Text('')]
    lines.append(Text.assemble(*[part for k, (key, does) in enumerate(FOOT) for part in (
        ('  |  ' if k else '', 'label'), (key, 'value'), (': ' + does, 'label'))]))
    return Align(Panel(Group(*lines), title=Text(' FIRMWARE ', style='label'), title_align='left', box=box.HEAVY,
                       border_style='frame.hud', padding=(1, 2)), align='center', vertical='middle')


def read(keys, answers, shown=None, clock=time.monotonic, sleep=time.sleep):
    """The answer typed on `keys`, polled every ASK_S, the pick shown anew as it moves (`shown`); no once ASK_MOST_S
    passed with none."""
    until, picked = clock() + ASK_MOST_S, 0
    while clock() < until:
        leave, _zoom = keys.poll()
        answer, moved = answer_of(keys.taken(), answers, picked, leave)
        if answer is not None:
            return answer
        if moved != picked and shown is not None:
            shown(moved)
        picked = moved
        sleep(ASK_S)
    return owning.NO


def entered(keys, clock=time.monotonic, sleep=time.sleep):
    """Whether Enter - or Esc, or Q - was typed on `keys` before ASK_MOST_S passed: a line held on the screen
    until it is read."""
    until = clock() + ASK_MOST_S
    while clock() < until:
        leave, _zoom = keys.poll()
        if leave or any(key in ENTER for key in keys.taken()):
            return True
        sleep(ASK_S)
    return False


def hold(prompt):
    """`prompt` shown under what the screen holds until Enter is typed (`entered`); at once where no terminal
    is there to type on. The keys are read from before it is shown: a tty put in a view's mode lets go of what was
    typed till then (`tty.setcbreak`), an Enter typed at the prompt's first word with it."""
    with Keys(sys.stdin.isatty()) as keys:
        sys.stdout.write(prompt)
        sys.stdout.flush()
        if keys.console:
            entered(keys)
    sys.stdout.write('\n')


def image(offer):
    """`offer` asked of the person at the keys: 'yes', 'later' or 'no'; None where no terminal is there to ask on,
    which the rig answers with a line a node."""
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        return None
    from terminal import warmup
    with warmup.asking(card(offer)) as capsule:
        try:
            with Keys(True) as keys:
                answer = read(keys, offer.answers(), lambda picked: capsule.asks(card(offer, picked)))
        except KeyboardInterrupt:
            answer = owning.NO
    _LEFT[0] = answer == owning.NO
    if answer in LOADING and (answer == owning.YES or offer.plan.commit):
        capsule.step(capsule.share, LOADING[answer])
    return answer


def sample():
    """An offer to show the card by, no board asked: the newest baseline as a board would hold it, against this
    checkout's build - the baseline's own numbers where no build is at hand."""
    row = baselines.newest()
    board = images.Image(row.firmware, row.proto, images.UNKNOWN, baselines.PRESET, row.commit or images.UNKNOWN,
                         row.size, row.crc, row.name)
    found = boot.host_image()
    host = images.of_build(*found) if found else board._replace(name='this checkout', crc=row.crc ^ 1)
    node = versions.seen(links.PORT, 1, board, host)        # an application before MINOR 37 tells no bootloader
    here = lineage.Versions(host.firmware, host.firmware, versions.host().proto, baselines.OLDEST)
    plan = lineage.plan((node,), here)
    return owning.Offer((node,), host, plan, owning.baseline_for(board), owning.cost(plan) if plan.commit else '')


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
