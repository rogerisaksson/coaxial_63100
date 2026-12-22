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
from typing import NamedTuple

from coaxial.comm.session import standing
from coaxial.devices import baselines, boot as bootmod, images, loads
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


def _baseline_words(baseline):
    how, row = baseline
    named = '%s (firmware %s, protocol %d.%d)' % ((row.name, row.firmware) + tuple(row.proto))
    if how == KEPT:
        return 'the board holds baseline %s: program nothing, run in its terms' % named
    if how == LOADED:
        return 'the board holds no supported baseline: load the newest, %s, read back, verify, run' % named
    return ('the board holds no supported baseline, and the newest, %s, is not built here: %s'
            % (named, BUILDS_BASELINE % row.name))


def baseline_for(board):
    """What a baseline answer does on a board running `board` (`images.Image`): (KEPT, its baseline) where the
    board holds one this host speaks to, else (LOADED | UNBUILT, the newest)."""
    row = baselines.known(board.size, board.crc)
    if row is not None and images.spoken(board.proto):
        return KEPT, row
    newest = baselines.newest()
    return (LOADED if baselines.cached(newest) else UNBUILT), newest


def behind(path):
    """What the build tree holding `path` would still build - '' for nothing, as for an image no tree of this
    checkout built ($COAXIAL_IMAGE's). Ninja's dry run, 0.05 s: asked on every open of a real board."""
    from tools.target import current
    return current.late(path)


def _stated(rig, offer, live):
    """The answer to `offer`: the rig's own word, its callable's, the environment's - or Unanswered. An
    emulated node is this host's own to load: YES where nothing was stated and the board is not `live`."""
    asked = rig.own_image
    if callable(asked):
        asked = asked(offer)
    elif asked is True:
        asked = os.environ.get(ANSWER_ENV, '').strip().lower() or (None if live else YES)
    if asked in ANSWERS:
        return asked
    if asked is None:
        raise Unanswered('%s\n  nobody is here to ask, and no answer was stated: %s=yes|baseline|no, '
                         'Coaxial63100(own_image=\'yes\'|\'baseline\'|\'no\'), or the terminal\'s --image'
                         % (offer.said(), ANSWER_ENV))
    raise RigError('%r is no answer to the image question: %s' % (asked, ', '.join(ANSWERS)))


def _others(rig):
    """How many other sessions share the board through a broker: 0 on a port of this process's own."""
    clients = getattr(rig.board.transport, 'clients', None)
    if not rig.origin.label.endswith('- shared'):
        return 0
    return 1 if clients is None else max(0, clients() - 1)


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


def _load(rig, offer, answer, image, now):
    """`image` onto the board through its bootloader (`boot.load`: the application polled until it names the
    image's size and CRC), its versions read back, the load recorded."""
    print('coaxial: unit %d runs image (%d B, crc %08x); loading %s (%d B, crc %08x) through the unit\'s '
          'bootloader' % (rig.unit, offer.board.size, offer.board.crc, now.name, now.size, now.crc),
          file=sys.stderr)
    bootmod.load(rig.board, image)
    _verified(rig, now, answer)
    loads.told(rig.origin.port, rig.unit, answer, loads.BOOTLOADER, offer.board, now)


def _refuse_shared(rig, offer):
    others = _others(rig)
    if others:
        raise RigError('%s\n  and %d other session%s the board - close them, and the next open asks '
                       'again; nothing is loaded under a session that runs'
                       % (offer.said(), others, ' shares' if others == 1 else 's share'))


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
    if bootmod.stale(rig.board, image) is None:
        rig.image_loaded = (path, False)
        return
    host, board = images.of_build(path, image), images.of_board(rig.board)
    offer = Offer(rig.unit, rig.origin.label, board, host, images.verdict(board, host), baseline_for(board))
    answer = _stated(rig, offer, live)
    if answer == NO:
        raise Declined('unit %d keeps its image (%d B, crc %08x): the answer was no, the board is untouched'
                       % (rig.unit, board.size, board.crc))
    how, row = offer.baseline
    if answer == BASELINE and how == KEPT:
        rig.image_loaded, rig.baseline = (None, False), row
        return
    if answer == BASELINE and how == UNBUILT:
        raise RigError(_baseline_words(offer.baseline))
    _refuse_shared(rig, offer)
    if answer == YES:
        _load(rig, offer, answer, image, host)
        rig.image_loaded = (path, True)
        return
    found = baselines.cached(row)
    if found is None:                       # gone since the offer was made
        raise RigError(_baseline_words((UNBUILT, row)))
    kept, old = found
    _load(rig, offer, answer, old, images.of_baseline(row, old))
    rig.image_loaded, rig.baseline = (kept, True), row
