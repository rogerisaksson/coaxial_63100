#!/usr/bin/env python3
"""Which suites a change reaches (`tools.dev.scope`). The path map's rows, the suites that read a file themselves, what settles
without the model, the tiers a budget buys and what the quarter and the three quarters hold."""
import sys

from tools.dev.focus import chosen
from gynoid_kit import Report
from probes_kit import test_a_probe_told_another_tree_judges_that_tree


def test_smart_selection(report):
    """Which suites a change can have broken."""
    from tools.dev import scope
    from tools.dev import suites as table

    for paths, expect_suites, expect_live, why in (
            (['host/coaxial_ollama/language.py'],
             set(table.OLLAMA), {'language'},
             'the language lock is half the live suite, not all of it'),
            (['host/coaxial_ollama/replies.py'],
             set(table.OLLAMA), {'tools'},
             'what an answer means is the tool-choice half'),
            (['host/coaxial_mcp/render.py'],
             {'test_mcp.py', 'test_parity.py'} | set(table.OLLAMA), set(),
             'a renderer cannot change which tool gets called'),
            (['docs/HARDWARE.md'], {'test_ollama_runner.py'}, set(),
             'a document can only break the docs index'),
            (['modbus/src/modbus_rtu.c'],
             {'test_modbus_core.py', 'test_conformance.py', 'test_mcp.py'},
             set(),
             'the byte-level master for the wire, and the host build for '
             'the framing itself - which needs no cable'),
            (['shtp/src/shtp.c'], {'test_shtp_core.py'}, set(),
             'the SHTP layer is built and run here, and touches no Modbus '
             'wire'),
            (['host/tests/test_parity.py'], {'test_parity.py'}, set(),
             'editing a suite is a reason to run it'),
            (['host/coaxial_ollama/debug.py'],
             {*table.OLLAMA, table.STRUCTURE}, {'all'},
             'the prompt and the tool sets are both in there, and the structure reads its table'),
    ):
        suites, live, _ = scope.pick(paths)
        report.check('%s -> %s' % (paths[0].rsplit('/', 1)[-1],
                                   ', '.join(sorted(suites)) or 'none'),
                     suites == expect_suites, ', '.join(sorted(suites)))
        report.check('   ...and live: %s (%s)'
                     % (', '.join(sorted(expect_live)) or 'not at all', why),
                     live == expect_live, ', '.join(sorted(live)) or 'none')

    # The first row that prefixes a path takes it.
    from tools.dev.touches import TOUCHES
    shadowed = [path for at, (path, _) in enumerate(TOUCHES)
                if any(path.startswith(above) for above, _ in TOUCHES[:at])]
    report.check('every row of the path map can match: none sits under a '
                 'shorter prefix above it', not shadowed, ', '.join(shadowed))

    # A path the map does not know is the case to fail safe on: run everything
    # rather than quietly cover nothing.
    suites, live, why = scope.pick(['nothing/the/map/knows.xyz'])
    report.check('an unmapped path runs everything, and says why',
                 table.CONFORMANCE in suites and live == {'all'}
                 and 'unmapped' in why[-1], why[-1][:52])

    # And the other half of that: an entry deliberately mapped to nothing is a
    # rule, not a hole, and must not fall through to the whole gate.
    suites, live, why = scope.pick(['datasheets/imu/UserGuide.pdf'])
    report.check('a path nothing reads runs nothing, and says that instead',
                 not suites and not live and 'nothing reads it' in why[-1],
                 why[-1][:52])

    report.check('and the whole lot goes every tenth commit',
                 table.FULL_EVERY == 10)

    # The map settles the cheap cases on its own.
    for paths, what in (
        (['terminal/adc.ps1'], 'a demo wrapper'),
        (['system_terminal.ps1'], 'the demo picker'),
        (['host/coaxial/draw/desk.py'], 'a pure renderer'),
        (['host/terminal/views/show_desk.py'], 'a live view'),
        (['datasheets/imu/UserGuide.pdf'], 'something no suite reads'),
    ):
        suites, _, why = scope.pick(paths)
        report.check('%s does not need the model' % what,
                     scope.settled(suites, why),
                     ', '.join(sorted(suites)) or 'nothing to run')

    for paths, what in (
        (['host/coaxial/devices/board.py'], 'the library'),
        (['board/src/board_cal.c'], 'firmware'),
        (['nothing/the/map/knows.xyz'], 'an unmapped path'),
    ):
        suites, _, why = scope.pick(paths)
        report.check('%s still goes to the model' % what,
                     not scope.settled(suites, why),
                     ', '.join(sorted(suites)))

    report.check('and what it settles on runs without a board or a model',
                 table.CONFORMANCE not in table.CHEAP
                 and table.LIVE_MODEL not in table.CHEAP
                 and not (set(table.OLLAMA) & table.CHEAP),
                 ', '.join(sorted(table.CHEAP)))

    # A tier is a budget and the model spends inside it.
    class _Args:
        def __init__(self, coverage, files):
            self.coverage, self.file, self.live = coverage, list(files), True

    args = _Args(25, [table.STRUCTURE, 'test_simulated.py',
                      table.CONFORMANCE])
    left = scope.within_tier(args, 'all')
    report.check('the 25% tier drops what the model added past it',
                 table.CONFORMANCE not in args.file and left == ''
                 and not args.live, ', '.join(args.file))
    report.check('   ...and keeps what was inside it',
                 args.file == [table.STRUCTURE, 'test_simulated.py'],
                 ', '.join(args.file))

    # 75 % is the tier that does buy conformance and the live tool matrix.
    args = _Args(75, [table.STRUCTURE, table.CONFORMANCE])
    left = scope.within_tier(args, 'tools')
    report.check('a tier that does stretch to conformance keeps it',
                 table.CONFORMANCE in args.file and left == 'tools',
                 '%s live:%s' % (', '.join(args.file), left))

    args = _Args(None, [table.CONFORMANCE])
    report.check('and with no tier at all nothing is clamped',
                 scope.within_tier(args, 'all') == 'all'
                 and args.file == [table.CONFORMANCE])

    # A tier is arithmetic, not a table of three, so any 5 % step can be
    # named.
    grew = []
    for percent in table.TIERS:
        suites, sections = table.plan_for(percent)
        grew.append((percent, set(suites), sections))

    report.check('every 5 %% step from %d to 100 is a tier'
                 % table.STEP, len(table.TIERS) == 20
                 and table.TIERS[0] == 5 and table.TIERS[-1] == 100,
                 '%d tiers' % len(table.TIERS))
    report.check('structure is in every one of them - it is the precondition '
                 'for reading any other result',
                 all(table.STRUCTURE in s for _, s, _ in grew))
    report.check('a deeper tier never runs less than a shallower one',
                 all(grew[i][1] <= grew[i + 1][1]
                     for i in range(len(grew) - 1)),
                 ' -> '.join('%d:%d' % (p, len(s)) for p, s, _ in grew[:6]))
    report.check('the live suite is the last thing any budget buys',
                 all(sections is None for p, _, sections in grew
                     if p < table.LIVE_FROM),
                 'joins at %d %%' % table.LIVE_FROM)

    quarter = {*table.STRUCTURES, table.MODBUS_CORE, table.SHTP_CORE, 'test_simulated.py', table.DRIVE_CORE, table.DRIVE_OBSERVER, table.FILTER_CORE, table.THERMAL_CORE, table.THERMAL_APP, table.BOOT_CORE,
               table.BOOT_CLIENT, table.BOARD_IMAGE, table.WIRE_MAP, table.CTRL_CORE, table.WORLD_CORE, table.SERVO_CORE, table.WALKED, table.WIRE, table.SENSORLESS, table.DAQ_API, table.CONTROLLER, table.GYNOID,
               table.SIGHT, table.RELIEF, table.CAMERA, table.GAZE, table.REACH, table.TERMS, table.GVS, table.REPLAYS, table.SCENARIOS, table.WBC, table.WBC_CORE, table.CHAIN, table.LEAP, table.WASD, table.TURN_ENTRY,
               table.ORTHO, table.POSTURES, table.FOURS, table.GROUNDWORK, table.SUBSTRATE, table.CRAWL, table.BEDSIDE, table.VAULT, table.BALLISTIC, table.DSP, table.KERNEL, table.SHIELD, table.WAYFINDER, table.SAYS, table.INTROSPECT,
               table.GATE, table.TUNE, table.FLOOR, table.SITUATION, table.BUSES, table.WRENCH, table.SYSID, table.SYSID_LIVE, table.WEAR, table.ERRANDS, table.DOCKS, table.CHAIR_SEATED, table.MOVE_HANDOVER, table.FLOOR_MOVES, table.ENGRAMS, table.HOTSWAP, table.CYCLIC, table.QUAD, table.QUAD_PULL,
                table.QUAD_COURSE, table.SWEEP, table.TOLD, table.SOUND, table.FINGER, table.HANDS, table.HAND_SOLIDS, table.COMPILED, table.CORES_TOLD, table.QUICK, table.TICK, table.LIBM, table.PLATFORM, table.PLACED, table.DEPENDS,
                table.SETUP, table.CI, table.CI_LEDGER, table.DESK, table.VERIFIED, table.WORKFLOW, table.SPREAD, table.CONTAINER_RELAY, table.BORNE, table.REGISTRY, table.AFFORD,
                table.CLASSES, table.AERO_CORE, table.MPPI_CORE, table.SE3_CORE, table.SE3_GRIP, table.SMART, table.QUAD_STREAMS, table.BOOT, table.FLEXED, table.BOARD_SINK,
                table.CRAFT_PARTS, table.DUCTED, table.CRAFTS_DRAWN, table.HELIQUAD, table.HELIQUAD_DRIVES, table.HELIQUAD_BUILT} | set(table.OLLAMA)
    for percent, expect in ((25, quarter),
                            (75, quarter | {'test_parity.py', 'test_mcp.py', table.EMULATOR, table.BASELINES, table.PORTED,
                                            table.NATIVE, table.NATIVE_BODY, table.NATIVE_HEAT, table.NATIVE_SYSID,
                                            table.CONFORMANCE, table.BENCH})):
        suites, _ = table.plan_for(percent)
        report.check('%d %% is what it always was' % percent,
                     set(suites) == expect,
                     ', '.join(sorted(set(suites) ^ expect)) or 'unchanged')


def _smart(path, plan, *, coverage=None):
    """(the suites the path map names for `path`, the suites and the live sections --smart runs of a model that answers `plan`)."""
    import contextlib
    import io
    from types import SimpleNamespace
    from tools.dev import pick_tests, scope
    kept = scope.changed_files, scope._commits, scope._client_for, pick_tests.pick
    args = SimpleNamespace(model='none', coverage=coverage, file=[], live=False, dry_run=False)
    try:
        scope.changed_files, scope._commits, scope._client_for = lambda against='HEAD': [path], lambda: 7, lambda tag: None
        pick_tests.pick = lambda tag: (plan, plan.why)
        with contextlib.redirect_stdout(io.StringIO()):
            _tags, live = scope._smart(args, None, 'all')
    finally:
        scope.changed_files, scope._commits, scope._client_for, pick_tests.pick = kept
    return scope.pick([path])[0], set(args.file), live


def test_the_model_takes_nothing_off_the_map(report):
    """--smart runs every suite the path map names, whatever the model answers, and what the model adds. The model's catalogue holds 19 suites,
    none of the robot's: a change of the robot's law ran 36 suites of the model's pick and none of the 46 the map names, and the tally looked whole."""
    from tools.dev import pick_tests
    from tools.dev import suites as table
    one = pick_tests.Plan([table.SMART], [], 'none', 'one it knows')
    for path in ('host/machine/law/stride.py', 'wbc/src/wbc_step.c', 'board/src/board_cal.c', 'host/coaxial/devices/board.py'):
        named, ran, _live = _smart(path, one)
        missing = named - ran - {table.LIVE_MODEL}
        report.check('%s: all %d suites the map names run, and the one the model adds' % (path.rsplit('/', 1)[-1], len(named)),
                     named and not missing and table.SMART in ran, 'missing ' + (', '.join(sorted(missing)) or 'none'))
    lists = pick_tests.SCHEMA['properties']
    report.check('and is asked for no list longer than what there is to name: one that looped was cut, half a JSON',
                 (lists['suites']['maxItems'], lists['tags']['maxItems']) == (len(pick_tests.SUITES), len(table.TAGS)))
    _named, _ran, live = _smart('host/coaxial_ollama/replies.py', one)
    report.check('a live section the map names is kept where the model names none', live == 'tools', live or 'none')
    _named, _ran, live = _smart('host/coaxial_ollama/replies.py', pick_tests.Plan([table.SMART], [], 'language', 'another'))
    report.check('and one the model names is added to it', live == 'language,tools', live or 'none')
    allowed = set(table.plan_for(25)[0]) | set(table.ARITHMETIC) | set(table.STRUCTURES) | set(table.OLLAMA)
    _named, ran, _live = _smart('board/src/board_cal.c', one, coverage=25)
    report.check('a tier still cuts what the budget does not buy', ran and ran <= allowed, ', '.join(sorted(ran - allowed)) or 'nothing past it')


def test_a_file_runs_the_suites_that_read_it(report):
    """--smart runs the suites that read a changed file themselves (`tools.dev.readers`), told by their imports and by no table: by hand, 123 of the
    226 files beside the suites went to no suite, and a module to 45 % of the suites that import it. What every suite runs on is held by its row."""
    import os
    from tools.dev import readers, scope
    from tools.dev import suites as table
    from tools.dev.schemes import TESTS
    here = os.path.dirname(os.path.abspath(__file__))
    kits = [TESTS + name for name in sorted(os.listdir(here)) if name.endswith('.py') and not name.startswith('test_')]
    silent = [path for path in kits if not scope.pick([path])[0]]
    report.check('each of the %d files beside the suites runs the suites that stand on it' % len(kits), kits and not silent, ', '.join(silent) or 'none silent')
    for path, suite in (('host/machine/eyes/classes.py', 'test_classes.py'), ('host/machine/law/soled.py', table.WALKED),
                        ('host/machine/law/stride.py', table.WASD), ('host/tools/dev/mirrors.py', table.MIRRORS),
                        ('host/tests/walked_decoder_kit.py', table.WASD)):
        named, _live, why = scope.pick([path])
        report.check('%s runs %s' % (path.rsplit('/', 1)[-1], suite), suite in named, why[-1][:200])
    most = max(sorted(readers.HARNESS), key=lambda path: len(scope.pick([path])[0]))
    report.check('what every suite runs on runs its own suites, not the lot', len(scope.pick([most])[0]) < len(table.ALL_SUITES) / 4,
                 '%s: %d of %d' % (most.rsplit('/', 1)[-1], len(scope.pick([most])[0]), len(table.ALL_SUITES)))


def test_a_suite_added_runs_the_tiers(report):
    """`tools.dev.enrolled`: a commit that adds a suite or stages the suites' tables is one the tiers are run for,
    a commit of anything else is not; a red check of the tiers' suite is told as a hit."""
    from tools.dev import enrolled

    asked = [enrolled.asks(added, staged) for added, staged in (
        (['host/tests/test_new.py'], ['host/tests/test_new.py']), ([], ['host/tools/dev/suites_failed.py']),
        ([], ['host/tests/test_ci.py']), (['host/tests/new_kit.py', 'docs/NEW.md'], ['host/tools/dev/scope.py']))]
    report.check("a suite added and the suites' tables staged ask for the tiers; a suite changed, a kit added do not",
                 asked == [True, True, False, False], asked)


ROSTER = (test_smart_selection, test_a_file_runs_the_suites_that_read_it, test_the_model_takes_nothing_off_the_map, test_a_suite_added_runs_the_tiers, test_a_probe_told_another_tree_judges_that_tree)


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
