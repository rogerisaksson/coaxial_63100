"""The image step of an open: a board running another image than the checkout's is asked about.

    owning.own(rig)        # Coaxial63100.open()'s step on a real board

Three answers (docs/BOOT.md): YES loads this checkout's build, reads back, verifies and runs; BASELINE runs
against a supported baseline - the one the board holds, nothing programmed, else the newest, loaded the same way;
NO leaves, the board untouched. Who answers is the rig's `own_image`: an answer's word, a callable given the
`Offer` (the terminal's question), or True - `$COAXIAL_IMAGE_ANSWER`, and with none stated a refusal that shows
the two images and names the three ways to state one. Nothing here waits on a person.
"""
import os
import sys
import zlib
from typing import NamedTuple

from coaxial.comm.session import standing
from coaxial.devices import baselines, boot as bootmod, images, loads
from coaxial.comm.broker_client import UNNAMED, who
from coaxial.errors import RigError

YES, BASELINE, NO = 'yes', 'baseline', 'no'
ANSWERS = (YES, BASELINE, NO)
#: A script's stated choice, where the rig was given none.
ANSWER_ENV = 'COAXIAL_IMAGE_ANSWER'
#: What a baseline answer does on a given board: the board's own kept; the newest loaded; neither possible.
KEPT, LOADED, UNBUILT = 'kept', 'loaded', 'unbuilt'
#: The command that brings this checkout's builds up to their sources, and the one that builds a baseline.
BUILDS = 'python -X utf8 host/tools/target/current.py'
BUILDS_BASELINE = 'python -X utf8 host/tools/target/baselines.py --build %s'


class Declined(RigError):

    """The answer was no: the board is untouched and the open is off."""


class Unanswered(RigError):

    """Nobody was there to answer and no choice was stated."""


class Offer(NamedTuple):

    """What a question shows: the two images, the verdict between them, and what each answer would do."""

    unit: int
    where: str
    board: images.Image
    host: images.Image
    verdict: tuple
    baseline: tuple

    def rows(self):
        """The two images side by side (`images.beside`)."""
        return images.beside(self.board, self.host)

    def answers(self):
        """((answer, key, what it does) ...) in the order asked; NO is what a bare Enter means."""
        return ((YES, 'Y', 'load this checkout\'s build through the bootloader, read back, verify, run'),
                (BASELINE, 'B', _baseline_words(self.baseline)),
                (NO, 'N', 'leave - the board untouched'))

    def said(self):
        """The whole offer in lines, for a refusal: the board's image, the host's, the verdict."""
        return ('unit %d on %s runs another image than this checkout\'s build\n  on the board:  %s\n'
                '  this checkout: %s\n  verdict:       %s'
                % (self.unit, self.where, images.line(self.board), images.line(self.host), self.verdict[1]))


def _baseline_words(baseline, asked=False):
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
    """(answer, the baseline it names or None) of a stated answer: one of ANSWERS, 'baseline:NAME', or a
    `baselines.Baseline` row itself; (None, None) for none stated."""
    if isinstance(asked, baselines.Baseline):
        return BASELINE, asked
    word = str(asked or '').strip()
    answer, _, name = word.partition(':')
    answer = answer.lower()
    if not word:
        return None, None
    row = baselines.named(name) if name else None
    if answer not in ANSWERS or (name and (answer != BASELINE or row is None)):
        raise RigError('%r is no answer to the image question: %s, or baseline:NAME of %s'
                       % (asked, ', '.join(ANSWERS), ', '.join(r.name for r in baselines.BASELINES)))
    return answer, row


def behind(path):
    """What the build tree holding `path` would still build - '' for nothing, as for an image no tree of this
    checkout built ($COAXIAL_IMAGE's). Ninja's dry run, 0.05 s: asked on every open of a real board."""
    from tools.target import current
    return current.late(path)


def _stated(rig, offer, live):
    """(answer, the baseline it names or None) to `offer`: the rig's own word, its callable's, the
    environment's - or Unanswered. An emulated node is this host's own to load: YES where nothing was stated
    and the board is not `live`."""
    asked = rig.own_image
    if callable(asked) and not isinstance(asked, baselines.Baseline):
        asked = asked(offer)
    elif asked is True:
        asked = os.environ.get(ANSWER_ENV, '') or (None if live else YES)
    answer, want = parsed(asked)
    if answer is None:
        raise Unanswered('%s\n  nobody is here to ask, and no answer was stated: %s=yes|baseline|no, '
                         'Coaxial63100(own_image=\'yes\'|\'baseline\'|\'no\'), or the terminal\'s --image; '
                         'baseline:NAME names one of %s'
                         % (offer.said(), ANSWER_ENV, ', '.join(row.name for row in baselines.BASELINES)))
    return answer, want


def _others(rig):
    """The other sessions that share the board through a broker, each as it named itself (`broker_client.who`);
    none on a port of this process's own."""
    if not rig.origin.label.endswith('- shared'):
        return []
    sessions = getattr(rig.board.transport, 'sessions', None)
    clients = getattr(rig.board.transport, 'clients', None)
    if sessions is not None:
        named = list(sessions())
    else:                                   # a transport that counts and names none; one that does neither
        named = [UNNAMED] * (clients() if clients is not None else 2)
    if who() in named:
        named.remove(who())
    else:
        named = named[1:]                   # this session, told by a broker that names none
    return named


def _verified(rig, want, answer):
    """The board read back after a load: the firmware its image's header states and the protocol expected, or
    a refusal naming what answered instead."""
    info = rig.board.probe()
    got = (info.get('firmware'), (info['proto_major'], info['proto_minor']))
    if got != (want.firmware, tuple(want.proto)):
        raise RigError('unit %d took the image (%d B, crc %08x) by answer %r and reports firmware %s, protocol '
                       '%d.%d where its build states firmware %s, protocol %d.%d'
                       % ((rig.unit, want.size, want.crc, answer, got[0]) + got[1]
                          + (want.firmware,) + tuple(want.proto)))


def _back(rig, was, why):
    """The board put back on the image its store still holds, `was`, after a load that answered wrong
    (`boot.restore`): a refusal saying `why` and which image runs now."""
    try:
        bootmod.restore(rig.board, (was.size, was.crc))
        rig.board.probe()
        back = 'the board is back on the image before (%d B, crc %08x), out of its store' % (was.size, was.crc)
    except RigError as exc:
        back = 'and the image before (%d B, crc %08x) could not be put back: %s' % (was.size, was.crc, exc)
    return RigError('%s; nothing was written to the store, %s' % (why, back))


def _load(rig, offer, answer, image, now):
    """`image` onto the board through its bootloader, the store written last: loaded into RAM alone and run
    (`boot.load`: the application polled until it names the image's size and CRC), its versions read back -
    and only then persisted, by a second pass that streams nothing. Until that pass the store holds the image
    before: a load that answers wrong is undone out of it (`_back`), one that stops midway leaves its node
    for the next open to put back (`boot.resumed`), and one that never answers leaves it there for a power
    cycle. The load is recorded once the store holds it."""
    print('coaxial: unit %d runs image (%d B, crc %08x); loading %s (%d B, crc %08x) through the unit\'s '
          'bootloader' % (rig.unit, offer.board.size, offer.board.crc, now.name, now.size, now.crc),
          file=sys.stderr)
    try:
        bootmod.load(rig.board, image, persist=False)
    except RigError as exc:
        raise RigError('%s; the load stopped with nothing written to the store, which still holds the image '
                       'before (%d B, crc %08x): the next open, or a reset, puts a node that waits in its '
                       'bootloader back on it, and a power cycle one that answers nothing'
                       % (exc, offer.board.size, offer.board.crc)) from exc
    try:
        _verified(rig, now, answer)
    except RigError as exc:
        raise _back(rig, offer.board, str(exc)) from exc
    bootmod.load(rig.board, image, persist=True)
    rig.board.probe()
    loads.told(rig.origin.port, rig.unit, answer, loads.BOOTLOADER, offer.board, now)


def _refuse_shared(rig, offer):
    others = _others(rig)
    if others:
        raise RigError('%s\n  and %d other session%s the board (%s) - close them, and the next open asks '
                       'again; nothing is loaded under a session that runs'
                       % (offer.said(), len(others), ' shares' if len(others) == 1 else 's share',
                          '; '.join(others)))


def for_blank(rig):
    """(path, image, its identity, the answer, the baseline or None) a node blank in its bootloader is loaded
    with: this checkout's build, or the baseline a stated answer names - the newest with none named. Nobody is
    asked: a blank node holds nothing to lose. None where no image is at hand."""
    asked = rig.own_image
    answer, want = parsed(os.environ.get(ANSWER_ENV, '') if asked is True or callable(asked) else asked)
    if answer == NO:
        return None
    if answer == BASELINE:
        row = want or baselines.newest()
        found = baselines.cached(row)
        if found is None:
            raise RigError(_baseline_words((UNBUILT, row), want is not None))
        return found + (images.of_baseline(row, found[1]), BASELINE, row)
    found = bootmod.host_image()
    return None if found is None else found + (images.of_build(*found), YES, None)


def _named(rig):
    """The baseline the rig's stated answer names - its own word's or the environment's - or None: one named
    is put on the board though the board runs this checkout's build."""
    asked = os.environ.get(ANSWER_ENV, '') if rig.own_image is True else rig.own_image
    return None if callable(asked) and not isinstance(asked, baselines.Baseline) else parsed(asked)[1]


def own(rig):
    """The image step (the module's words): returns with `rig.image_loaded` (path, whether loaded) and
    `rig.baseline` the baseline the rig runs against, None on this checkout's build."""
    found = bootmod.host_image()
    if found is None:
        return                              # no build at hand: nothing to compare
    path, image = found
    live = standing(rig.origin) == 'live'
    late = live and behind(path)
    if late:
        raise RigError('this checkout\'s build %s is behind its sources (%s), so it is not the latest: %s '
                       'builds it' % (path, late, BUILDS))
    running = rig.board.boot.state()['image']
    if running == (0, 0) or (running == (len(image), zlib.crc32(image)) and _named(rig) is None):
        rig.image_loaded = (path, False)    # a debugger's start, left alone; the build itself, nothing named
        return
    host, board = images.of_build(path, image), images.of_board(rig.board)
    offer = Offer(rig.unit, rig.origin.label, board, host, images.verdict(board, host), baseline_for(board))
    answer, want = _stated(rig, offer, live)
    if answer == NO:
        raise Declined('unit %d keeps its image (%d B, crc %08x): the answer was no, the board is untouched'
                       % (rig.unit, board.size, board.crc))
    how, row = baseline_for(board, want)
    if answer == BASELINE and how == KEPT:
        rig.image_loaded, rig.baseline = (None, False), row
        return
    if answer == BASELINE and how == UNBUILT:
        raise RigError(_baseline_words((how, row), want is not None))
    _refuse_shared(rig, offer)
    if answer == YES:
        _load(rig, offer, answer, image, host)
        rig.image_loaded = (path, True)
        return
    found = baselines.cached(row)
    if found is None:                       # gone since the offer was made
        raise RigError(_baseline_words((UNBUILT, row), want is not None))
    kept, old = found
    _load(rig, offer, answer, old, images.of_baseline(row, old))
    rig.image_loaded, rig.baseline = (kept, True), row
