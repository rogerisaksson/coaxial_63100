#!/usr/bin/env python3
"""The image question on the C bootloader: its cases, each answer's effect, the refusals."""
import io
import os
import struct
import sys

from board_image_kit import BUILD, OTHERS, Scene, built, named, record
from board_question_kit import (test_a_chain_is_asked_once, test_an_armed_stage_asks_nothing,
                                test_another_build_is_reported_as_itself, test_green_is_told_and_asked_nothing,
                                test_later_names_the_host_that_matches)
from test_boot_core import SEAL_MAGIC, STORE_BASE, run

from coaxial.comm import protocol
from coaxial.devices import baselines, boot, images, loads, owning


def test_yes_loads_the_build(report, node):
    """The board on a supported baseline, the build newer: yes loads it, reads back, verifies, records."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    with record():
        rig, desk, refused, said = scene.asked(owning.YES)
        rows = loads.history()
    report.check('yes: this checkout\'s build loaded through the bootloader, said on stderr',
                 refused is None and desk.running == named(scene.host) and desk.in_app
                 and rig.image_loaded == (BUILD, True) and rig.baseline is None and 'loading this checkout' in said,
                 '%s %s' % (refused, said))
    report.check('read back: the board reports the firmware and protocol the build states',
                 rig.board.version_info['firmware'] == '1.7.0'
                 and (rig.board.version_info['proto_major'], rig.board.version_info['proto_minor']) == protocol.PROTO)
    report.check('the store keeps it, sealed - written by a second pass that streamed nothing again',
                 struct.unpack('<III', node.read(STORE_BASE, 12)) == (SEAL_MAGIC,) + named(scene.host)
                 and desk.chunks == len(boot.chunks_of(scene.host)), desk.chunks)
    row = rows[-1] if rows else {}
    report.check('the load recorded: the answer, the route, what was on the board and what is',
                 len(rows) == 1 and row['answer'] == owning.YES and row['route'] == loads.BOOTLOADER
                 and (row['was']['size'], row['was']['crc'], row['was']['firmware'], row['was']['name'])
                 == named(scene.old) + ('1.6.0', 'desk')
                 and (row['now']['size'], row['now']['crc'], row['now']['preset']) == named(scene.host) + ('Release',),
                 row)
    report.check('the record names the build by its commit, not as the checkout that loaded it - and reads a row '
                 'from before that named it so by its commit too',
                 row.get('now', {}).get('name') == row.get('now', {}).get('commit') != loads.HERE
                 and loads.named({'name': loads.HERE, 'commit': 'c051dc7fb+'})['name'] == 'c051dc7fb+',
                 row.get('now'))


def test_baseline_keeps_a_supported_one(report, node):
    """The board holds a supported baseline: baseline programs nothing and the rig runs in its terms."""
    scene = Scene(node, proto=(2, 30))
    with record():
        rig, desk, refused, _said = scene.asked(owning.BASELINE)
        rows = loads.history()
    report.check('baseline on a board holding one: nothing programmed, nothing recorded, the rig names it',
                 refused is None and desk.running == named(scene.old) and desk.in_app and not rows
                 and rig.baseline == scene.row and rig.image_loaded == (None, False), refused)
    with record():
        rig, desk, refused, _said = scene.asked(owning.BASELINE, shared=3)
    report.check('and on a board other sessions share: nothing is reset, so nothing is refused',
                 refused is None and rig.baseline == scene.row and desk.in_app, refused)


def test_baseline_loads_the_newest(report, node):
    """The board's image unknown: baseline loads the newest supported one - named, verified - or says how it is
    built where it is not built here; never the board's own kept unasked."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    released = built((1, 5, 0), 'Nov 02 2031 10:00:00')
    scene.says[named(released)] = ((2, 30), (1, 5, 0), 'Nov 02 2031 10:00:00')
    scene.row = baselines.Baseline('released', '1.5.0', (2, 30), 'c0ffee123', 1, 1)
    with record():
        rig, desk, refused, _said = scene.asked(owning.BASELINE)
        report.check('no baseline built here: refused with the command that builds it, the board untouched',
                     refused is not None and 'tools/target/baselines.py --build released' in str(refused)
                     and desk.running == named(scene.old) and desk.in_app, refused)
        rig, desk, refused, said = scene.asked(owning.BASELINE, cached=('kept/coaxial_63100.elf', released))
        rows = loads.history()
    report.check('built here: the newest baseline loaded, read back as its own versions, the rig names it',
                 refused is None and desk.running == named(released) and rig.baseline == scene.row
                 and rig.image_loaded == ('kept/coaxial_63100.elf', True)
                 and rig.board.version_info['firmware'] == '1.5.0' and 'loading released' in said,
                 '%s %s' % (refused, said))
    report.check('and recorded as the baseline answer\'s load',
                 len(rows) == 1 and rows[0]['answer'] == owning.BASELINE and rows[0]['now']['name'] == 'released',
                 rows)


def test_a_named_baseline(report, node):
    """An answer may name its baseline: that one is run against - loaded where the board holds another - and
    one known by its identity alone is said to be so."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    released = built((1, 5, 0), 'Nov 02 2031 10:00:00')
    scene.says[named(released)] = ((2, 30), (1, 5, 0), 'Nov 02 2031 10:00:00')
    other = baselines.Baseline('released', '1.5.0', (2, 30), 'c0ffee124', *named(released))
    with record():
        rig, desk, refused, _said = scene.asked(other, cached=('kept/coaxial_63100.elf', released))
        report.check('a baseline named where the board holds another: the one named loaded, verified, recorded',
                     refused is None and desk.running == named(released) and rig.baseline == other
                     and loads.history()[-1]['now']['name'] == 'released', refused)
        rig, desk, refused, _said = scene.asked('baseline:desk')
        report.check('named by its name where the board holds it: kept, nothing programmed',
                     refused is None and rig.baseline == scene.row and desk.running == named(scene.old), refused)
        same = Scene(node)
        same.old, same.says = same.host, dict(scene.says)
        rig, desk, refused, _said = same.asked(other, cached=('kept/coaxial_63100.elf', released))
        report.check('named on a board that runs this checkout\'s build: put on it all the same - the way back',
                     refused is None and desk.running == named(released) and rig.baseline == other, refused)
        _rig, _desk, refused, _said = scene.asked('baseline:nowhere')
        report.check('a name no baseline has is refused, the names told',
                     refused is not None and 'baseline:NAME of desk' in str(refused), refused)
    found = baselines.named('as-found')
    report.check('the table: the newest a commit builds is what baseline loads; the as-found image is an '
                 'identity only, and said to be wherever it is kept',
                 found is not None and found.commit is None and found not in baselines.buildable()
                 and baselines.newest() == baselines.buildable()[-1] and baselines.cached(found) is None
                 and baselines.IDENTITY_ONLY in owning.baseline_words((owning.KEPT, found)),
                 owning.baseline_words((owning.KEPT, found)) if found else None)
    how = owning.baseline_for(images.of_image(scene.old, (2, 30)), found)
    lost = owning.baseline_words(how, True)
    report.check('named on a board that holds another image, one known by its identity alone is refused as not '
                 'buildable, no command told', how == (owning.UNBUILT, found)
                 and baselines.IDENTITY_ONLY in lost and '--build' not in lost, lost)
    report.check('every pinned baseline built here is the size and CRC the table pins',
                 all(named(kept[1]) == (row.size, row.crc)
                     for row in baselines.buildable() for kept in [baselines.cached(row)] if kept))


def test_no_and_nobody(report, node):
    """No leaves the board untouched; with nobody to ask and nothing stated, a line a node and the board opened as
    it stands, nothing waiting - red refused, which nothing here speaks to."""
    scene = Scene(node)
    with record():
        rig, desk, refused, _said = scene.asked(owning.NO)
        report.check('no: declined, the board untouched and still running its image',
                     isinstance(refused, owning.Declined) and desk.running == named(scene.old) and desk.in_app
                     and rig.image_loaded is None, refused)
        rig, desk, refused, said = scene.asked(True)
        report.check('nobody to ask, nothing stated: never blocked, nothing programmed, the board opened as it is',
                     refused is None and desk.running == named(scene.old) and desk.in_app
                     and rig.image_loaded == (None, False) and rig.baseline == scene.row, refused)
        lines = [line for line in said.splitlines() if line.startswith('coaxial: unit 3 on COM9')]
        report.check('one line a node: its firmware, API, bootloader, its colour and why, and how to update',
                     len(lines) == 1 and all(part in lines[0] for part in (
                         'firmware 1.6.0, API %d.%d, bootloader %d' % (protocol.PROTO + (boot.BOOTLOADER,)),
                         'yellow, older',
                         '--image yes', owning.ANSWER_ENV + '=yes')) and 'nobody is here to ask' in said, said)
        os.environ[owning.ANSWER_ENV] = owning.BASELINE
        rig, desk, refused, _said = scene.asked(True)
        report.check('the environment\'s answer is taken: baseline, the board\'s own kept',
                     refused is None and rig.baseline == scene.row and desk.running == named(scene.old), refused)
        rig, desk, refused, _said = scene.asked('maybe')
        report.check('a word that is no answer is refused as one', refused is not None and 'no answer' in str(refused),
                     refused)
        asked = []
        rig, desk, refused, _said = scene.asked(lambda offer: asked.append(offer) or owning.NO)
        offer = asked[0] if asked else None
        report.check('a callable is asked with the offer: the host and the node, update and quit - later not offered '
                     'where no commit is known to build the image, and said why',
                     isinstance(refused, owning.Declined) and offer is not None
                     and [row[0] for row in offer.rows()] == ['THIS HOST', 'UNIT 3  COM9']
                     and [answer for answer, *_rest in offer.answers()] == [owning.YES, owning.NO]
                     and not offer.plan.offered and 'only the update' in offer.plan.why
                     and offer.baseline[0] == owning.KEPT, offer)
        rig, desk, refused, _said = scene.asked(owning.LATER)
        report.check('later stated where nothing matches: refused in words, the board untouched',
                     refused is not None and 'only the update' in str(refused) and desk.running == named(scene.old),
                     refused)


def test_the_verdicts(report, node):
    """The four cases' verdicts, and what baseline means in each."""
    scene = Scene(node)
    host = images.of_image(scene.host, protocol.PROTO)
    cases = (('the very image', protocol.PROTO, scene.host, images.SAME),
             ('an older MINOR of this MAJOR', (2, 30), scene.old, images.SPEAKS),
             ('a newer MINOR', (2, protocol.PROTO[1] + 2), scene.old, images.SPEAKS),
             ('a MINOR below the cut', (2, baselines.OLDEST[1] - 1), scene.old, images.UNSPEAKABLE),
             ('another MAJOR', (1, 40), scene.old, images.UNSPEAKABLE))
    for what, proto, img, want in cases:
        got = images.verdict(images.of_image(img, proto), host)
        report.check('%s: %s' % (what, want), got[0] == want, got[1])
    old = scene.row
    kept = (baselines.BASELINES, baselines.cached)
    baselines.BASELINES, baselines.cached = (old,), lambda row: None
    try:
        report.check('a known baseline below the cut is not kept: the newest is what baseline means',
                     owning.baseline_for(images.of_image(scene.old, (2, 3)))[0] == owning.UNBUILT
                     and owning.baseline_for(images.of_image(scene.old, (2, 30))) == (owning.KEPT, old))
    finally:
        baselines.BASELINES, baselines.cached = kept
    with record():
        scene = Scene(node, proto=(1, 40))
        _rig, desk, refused, _said = scene.asked(True)
        report.check('protocols unspeakable: the refusal says so, and why the cut is where it is',
                     isinstance(refused, owning.Unanswered) and 'the board speaks protocol 1.40' in str(refused)
                     and baselines.WHY_OLDEST in str(refused) and desk.in_app, refused)


def test_the_refusals(report, node):
    """A shared board, a build behind its sources, a board that reports other versions than its image states."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    with record():
        _rig, desk, refused, _said = scene.asked(owning.YES, shared=3)
        report.check('yes on a board two other sessions share: refused, each named, not reset',
                     refused is not None and '2 other sessions share the board (%s)' % '; '.join(OTHERS) in str(refused)
                     and desk.in_app and desk.running == named(scene.old), refused)
        _rig, desk, refused, _said = scene.asked(owning.YES, shared=1)
        report.check('a broker serving this session alone shares nothing: loaded',
                     refused is None and desk.running == named(scene.host), refused)
        kept = owning.behind
        owning.behind = lambda path: '3 steps, the first Building C object main.c.obj'
        try:
            _rig, desk, refused, _said = scene.asked(owning.YES)
        finally:
            owning.behind = kept
        report.check('a build behind its sources is not the latest: refused with the command, nothing compared',
                     refused is not None and 'behind its sources (3 steps' in str(refused)
                     and owning.BUILDS in str(refused) and desk.frames == 0, refused)
        scene.says[named(scene.host)] = (protocol.PROTO, (1, 6, 9), 'Dec 22 2031 21:00:00')
        recorded = len(loads.history())
        _rig, desk, refused, _said = scene.asked(owning.YES)
        report.check('loaded and reporting another firmware than the image states: refused in words, not recorded',
                     refused is not None and 'reports firmware 1.6.9' in str(refused)
                     and len(loads.history()) == recorded, refused)


def test_a_wrong_answer_is_undone(report, node):
    """A load whose application answers other versions than its image states: nothing is written to the
    store, and the board is put back on the image before, out of the store."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    with record():
        scene.asked(owning.YES)
        newer = Scene(node)
        newer.old, newer.host = scene.host, built((1, 8, 0), 'Dec 24 2031 09:00:00')
        newer.says = {named(newer.old): scene.says[named(scene.host)],
                      named(newer.host): (protocol.PROTO, (1, 6, 9), 'Dec 24 2031 09:00:00')}
        recorded = len(loads.history())
        _rig, desk, refused, _said = newer.asked(owning.YES, known=False)
        report.check('the new application reports another firmware: refused in words, the load not recorded',
                     refused is not None and 'reports firmware 1.6.9' in str(refused)
                     and len(loads.history()) == recorded, refused)
        report.check('the board is back on the image before, out of the store, and says so',
                     desk.running == named(newer.old) and desk.in_app
                     and 'the board is back on the image before' in str(refused), desk.running)
        report.check('the store was never written with the image that answered wrong',
                     struct.unpack('<III', node.read(STORE_BASE, 12)) == (SEAL_MAGIC,) + named(newer.old))


def test_the_terminals_question(report, node):
    """The terminal's question, setup's family: U, L and Q state theirs, Enter takes the pick - UPDATE first -, Up and
    Down move it; the kitty protocol's sequences decoded as the views' reader decodes them; nobody asked where no
    terminal is."""
    from terminal.ui import asked, kitty
    offered = ((owning.YES, 'U', 'UPDATE', ''), (owning.LATER, 'L', 'LATER', ''), (owning.NO, 'Q', 'QUIT', ''))
    report.check('U, L, Q in either case state yes, later, no',
                 [asked.answer_of([key], offered)[0] for key in 'uUlLqQ'] == [owning.YES] * 2 + [owning.LATER] * 2
                 + [owning.NO] * 2)
    report.check('a bare Enter takes the pick - UPDATE unmoved -, Down and Up move it round; Esc and Q are no; '
                 'another key is no answer yet',
                 asked.answer_of(['\r'], offered) == (owning.YES, 0) and asked.answer_of(['down', '\n'], offered)
                 == (owning.LATER, 1) and asked.answer_of(['up', '\r'], offered) == (owning.NO, 2)
                 and asked.answer_of([], offered, 0, 'menu')[0] == owning.NO
                 and asked.answer_of([], offered, 0, 'quit')[0] == owning.NO
                 and asked.answer_of(['x', 'down'], offered) == (None, 1))
    typed = kitty.decoded('\x1b[117;1:1u\x1b[117;1:3u')[0]
    entered = kitty.decoded('\x1b[13;1:1u')[0]
    report.check('the kitty protocol\'s U and Enter (xterm.js, kitty) read as the keys they are',
                 asked.answer_of(list(typed), offered)[0] == owning.YES
                 and asked.answer_of(list(entered), offered)[0] == owning.YES, '%r %r' % (typed, entered))

    class Typed:
        """Keys that say nothing for two polls, then `keys`."""

        def __init__(self, keys):
            self.polls, self.keys = 0, keys

        def poll(self):
            self.polls += 1
            return None, 0.0

        def taken(self):
            return self.keys if self.polls > 2 else []

    waited, shown = [], []
    report.check('the question waits for a key that states an answer, the pick shown anew as it moves',
                 asked.read(Typed(['x', 'down', 'down', '\r']), offered, shown.append, sleep=waited.append)
                 == owning.NO and len(waited) == 2 and shown == [], (waited, shown))
    ticks = iter(range(0, 10 ** 6, 400))
    report.check('unanswered past its time, the answer is no: the board untouched',
                 asked.read(Typed([]), offered, clock=lambda: next(ticks), sleep=waited.append) == owning.NO)
    report.check('a held line waits for Enter, Esc or Q on the same reader, and no longer than its time',
                 asked.entered(Typed(['x', '\r']), sleep=waited.append)
                 and not asked.entered(Typed(['x']), clock=lambda: next(ticks), sleep=waited.append))
    scene = Scene(node)
    with record():
        _rig, desk, refused, said = scene.asked(asked.image)
    report.check('no terminal to ask on: nobody is asked, a line a node, the board opened as it is',
                 sys.stdin.isatty() or (refused is None and desk.in_app and 'coaxial: unit 3 on COM9' in said), refused)
    with record():
        offers = []
        scene.asked(lambda offer: offers.append(offer) or owning.NO)
    from rich.console import Console
    from terminal.ui.theme import THEME
    out = io.StringIO()
    Console(file=out, width=150, force_terminal=False, theme=THEME).print(asked.card(offers[0], 1))
    shown = out.getvalue()
    report.check('the card shows the host and the node, each its colour, the answers and the keys at its foot, '
                 'only the pick lit',
                 all(part in shown for part in ('THIS HOST', 'UNIT 3  COM9', '1.7.0', '1.6.0', 'green', 'yellow',
                                                'U  UPDATE', 'Q  QUIT', 'ENTER: SELECT', 'UP DOWN: NAVIGATE'))
                 and ' > Q  QUIT' in shown and ' > U' not in shown, shown[:600])


ROSTER = (test_yes_loads_the_build, test_baseline_keeps_a_supported_one, test_baseline_loads_the_newest,
          test_a_named_baseline,
          test_no_and_nobody, test_the_verdicts, test_the_refusals, test_a_wrong_answer_is_undone,
          test_the_terminals_question, test_green_is_told_and_asked_nothing, test_an_armed_stage_asks_nothing,
          test_a_chain_is_asked_once, test_later_names_the_host_that_matches,
          test_another_build_is_reported_as_itself)


if __name__ == '__main__':
    sys.exit(run(ROSTER, 'boardimage'))
