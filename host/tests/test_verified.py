#!/usr/bin/env python3
"""A commit told of its tree's whole relays (`tools.dev.verified`): kept, redder, lacking.

Which relay is kept, when one is redder than the gate, which a tree lacks.

No network, no git written: a gate's log tail as its comment holds it, relays laid as their stamps."""
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: A gate's log tail as CI's comment on a commit holds it: a suite red on a check, one crashed, the rest green.
TAIL = ('CI offline (3.14) failed. Log tail:\n\n~~~\n'
        'test_structure.py    2557 passed, 0 failed  41.7s\n'
        'test_wasd.py         22 passed, 1 failed  479.6s\n'
        'test_sight.py        CRASHED exit=3221225477 12.0s\n'
        'test_wasd.py         22 passed, 1 failed  479.6s\n'
        'Total: ~2673  Passed: 2672, Skipped: ~0, Failed: 1, Crashed: 0, (7 of 125 suites ran)\n'
        '  test_wasd.py: no fall and no stumble on the keys from any start (13 spasms)\n~~~\n')


def test_a_whole_relay_is_kept_and_a_narrow_one_not(report):
    """A relay of every offline suite, each to a tally or a crash - or of the parity suites (`spread.PARITY`) in an
    arm64 container - is its kind's whole and kept for the push; one with --file, --part or --on, a suite left out or
    online is not (`tools.dev.verified.whole`)."""
    from tools.dev import spread, verified
    arch = spread.PARITY
    sizes, every = {'test_a.py': (3, 0, 0), 'test_b.py': (2, 1, 0)}, ['test_a.py', 'test_b.py', 'test_c.py']

    def relay(**kw):
        return types.SimpleNamespace(**dict({'offline': True, 'part': None, 'file': [], 'container': None}, **kw))
    got = [verified.whole(relay(), every, sizes, ['test_c.py']), verified.whole(relay(), every, sizes, []),
           verified.whole(relay(file=['test_a.py']), every[:1], sizes, []),
           verified.whole(relay(part=(1, 8)), every[:1], sizes, []), verified.whole(relay(on='arm64'), every[:1], sizes, []), verified.whole(relay(offline=False), every[:1], sizes, []),
           verified.whole(relay(container='sve2', file=list(arch)), every[:1], sizes, []),
           verified.whole(relay(container='linux', file=list(arch)), every[:1], sizes, [])]
    report.check('whole: every suite to a tally or a crash, or the %d parity suites in sve2; --file, --part, --on, a '
                 'suite missed, online, the parity suites on x86 not' % len(arch),
                 got == [True, False, False, False, False, False, True, False] and 'test_wear.py' in arch, got)


def test_a_tree_redder_than_the_gate_is_told(report):
    """A whole relay red on a suite the gate's last run had green, or failing more of a red suite's checks, is told; a
    suite the gate did not run is held to the base commit's relay; a red no worse than the gate's is not; GitHub not
    asked, the base commit's relay alone holds it (`tools.dev.verified.judged`) - 5d515a49's test_wear, green on every
    runner before, told."""
    from tools.dev import verified
    gate = verified.tallies(TAIL)

    def stamp(suites, crashed=()):
        return {'kind': 'linux', 'suites': suites, 'crashed': list(crashed)}
    here = stamp({'test_structure.py': [2556, 1], 'test_wasd.py': [22, 1], 'test_wear.py': [10, 4]}, ['test_sight.py'])
    base = stamp({'test_wear.py': [14, 0]})
    told = verified.judged(here, gate, base)
    worse = verified.judged(stamp({'test_wasd.py': [21, 2]}), gate, None)
    same = verified.judged(stamp({'test_wasd.py': [22, 1]}, ['test_sight.py']), gate, None)
    blind = (verified.judged(stamp({'test_wear.py': [10, 4]}), None, None),
             verified.judged(stamp({'test_wear.py': [10, 4]}), None, base))
    report.check('green on the gate and red here told, more of a red suite\'s checks told, a red no worse not, an '
                 'unrun one held to the base commit\'s relay',
                 gate == {'test_structure.py': 0, 'test_wasd.py': 1, 'test_sight.py': verified.CRASH}
                 and [w.split()[0] for w in told] == ['test_structure.py', 'test_wear.py'] and len(worse) == 1
                 and same == [] and blind[0] == [] and len(blind[1]) == 1, (told, worse, same, blind))


def test_a_commit_is_told_what_relay_its_tree_lacks(report):
    """A tree with no whole relay in the Linux container is told it can break on CI; one that touches the robot's C
    (its sources, headers, build flags) needs sve2's of the parity suites too; a host's relay red where the gate
    is green is held to its base alone, never to the Linux gate (`tools.dev.verified.notices`); a container's to the
    gate's jobs on its own platform (`tools.dev.verified.held_to`)."""
    from tools.dev import verified
    gate = verified.tallies(TAIL)
    host = {'kind': 'host-windows', 'suites': {'test_structure.py': [2556, 1]}, 'crashed': []}
    linux = {'kind': 'linux', 'suites': {'test_structure.py': [2557, 0]}, 'crashed': []}
    none = verified.notices({}, ['linux', 'sve2'], {'linux': gate}, {})
    desk = verified.notices({'host-windows': host, 'linux': linux}, ['linux'], {'linux': gate}, {})
    c = [bool(verified.C_FILES.search(f)) for f in ('wbc/src/wbc_imp.c', 'wbc/inc/wbc_imp.h', 'host/tools/cores/build.py',
                                                     'host/machine/law/modal.py')]
    report.check('no relay: told for linux and sve2, each that it can break on CI; a desk-only red not told; C and its '
                 'flags need sve2',
                 len(none) == 2 and all(n.endswith(verified.MAY) for n in none) and 'sve2' in none[1]
                 and desk == [] and c == [True, True, True, False], (none, desk, c))
    told = '\n'.join('CI %s failed. Log tail:\n\n~~~\ntest_wasd.py  9 passed, %d failed  4.0s\n~~~\n' % job for job in (
        ('host (x86-64, Python 3.12, part 1/11, seed 7)', 1), ('arch (macos, Python 3.14, part 1/2, seed 7)', 5),
        ('arch (arm64, Python 3.14, part 2/4, seed 7)', 3)))
    held = [verified.tallies(verified.held_to(told, kind)) for kind in ('linux', 'sve2', 'host-windows')]
    report.check("a container's relay held to the gate's jobs on its own platform, the host's to none",
                 held == [{'test_wasd.py': 1}, {'test_wasd.py': 3}, {}], held)


ROSTER = (test_a_whole_relay_is_kept_and_a_narrow_one_not, test_a_tree_redder_than_the_gate_is_told,
          test_a_commit_is_told_what_relay_its_tree_lacks)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
