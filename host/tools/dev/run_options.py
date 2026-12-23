"""What the command line of tools/dev/run_tests.py can say: its options, checked against each other."""
import argparse
import os
import re

from tools.dev import background, linux_pool, spread
from tools.dev.suites import ALONE, BENCHMARKS, FULL_EVERY, NEEDS_BOARD, PARAMS_ENV, TIERS

#: Suites on the relay (tools.dev.focus), a baton a thread of the share a desk's batch fills (`background.widths`),
#: the longest first, as the free commit holds: their wall time is mostly the stand-ins' sleep
#: (sensorless 24 s of CPU in 151 s, the DAQ front door 0.9 in 72, the broker 2.2 in 31); one after
#: another was a 400 s gate.
BATONS = background.widths()[-1]


def _container_options(parser):
    """The Linux runner containers' options: CI's gate as local containers, or a warm relay of them."""
    parser.add_argument('--linux', action='store_true',
                        help="this run on Linux: the offline gate in a container shaped as CI's runner "
                             '(tools/dev/linux.py) - its Ubuntu, its Pythons, two cores of two threads, 16 GB -, '
                             "a container a Python of gate.yml's matrix, side by side")
    parser.add_argument('--container', nargs='?', const='linux', metavar='TARGET',
                        help="run this relay's jobs in warm Linux containers (tools/dev/linux.py) instead of host "
                             'processes; TARGET names linux, amd64, avx, avx2, avx512, arm64, sve2 or sme2')
    parser.add_argument('--bare', action='store_true',
                        help='with --file: run only the named suites, without prepending ARITHMETIC and STRUCTURES')
    parser.add_argument('--python', action='append',
                        help="with --linux or --container: this Python of gate.yml's matrix alone (repeatable)")
    parser.add_argument('--arch', help="with --linux or --container: the image's architecture - arm64 emulated (linux.py)")
    parser.add_argument('--isa', help="with --linux or --container: the robot's cores' target there (COAXIAL_ISA)")
    parser.add_argument('--cpu', help='with --linux or --container on arm64: the emulated processor (QEMU_CPU)')
    parser.add_argument('--parts', type=int,
                        help='with --linux: runner containers a Python side by side (--part k/n each; 0 fits RAM and cores)')


def _pick_options(parser):
    """What says which checks run."""
    parser.add_argument('--all', action='store_true',
                        help='every check there is, the board\'s and the live model\'s: --conformance --live')
    parser.add_argument('--conformance', action='store_true',
                        help='also run test_conformance.py - needs a real '
                             'board on COM4, not just simulated')
    parser.add_argument('--model', default='auto',
                        help="the tag test_live_model.py runs against, or "
                             "'auto' for the tag THIS host runs - the "
                             "same capability pick board_chat makes. This "
                             "script loads it once and releases it when "
                             "the run ends.")
    parser.add_argument('--smart', action='store_true',
                        help='run what the changes can have broken, and the '
                             'whole lot every %dth commit. --dry-run says '
                             'what it would do without running it.'
                             % FULL_EVERY)
    parser.add_argument('--dry-run', action='store_true',
                        help='with --smart: print the choice and why')
    parser.add_argument('--part', metavar='K/N',
                        help="the k-th of n parts the suites split in by their work (tests/work.json, "
                             "machine_detector.parts): the gate's runners take one each (gate.yml)")
    parser.add_argument('--on', metavar='PLATFORM', choices=tuple(spread.PLATFORMS),
                        help='the suites whose turn it is on this platform of the gate at --seed (%s), and --part of '
                             'those: a machine of the gate run again, on any host' % ', '.join(spread.PLATFORMS))
    parser.add_argument('--seed', type=int, default=0,
                        help="with --on: the gate run's seed - its number -, which says whose turn it is (tools.dev.spread)")
    parser.add_argument('--without', metavar='PLATFORM', nargs='*', default=[], choices=tuple(spread.FALLBACK),
                        help='with --on: the platforms GitHub gave no machine of in that run (%s), their turn on their '
                             "stand-ins: 'none' of them where no word follows" % ', '.join(spread.FALLBACK))
    parser.add_argument('--tune', nargs='*', metavar='NAME=VALUE',
                        help="the relays' settings turned while they run, machine-wide: width (jobs at once), reserve (the "
                             'share of the commit kept free), young (s a job counts whole); reset: each its own; none '
                             'named: what each stands at (tools.dev.tuned); nothing run')
    parser.add_argument('--ledger', action='store_true',
                        help="the machine's ledger: its cores kept and taken, each relay's jobs, each container of "
                             "the gate (tools.dev.ledger); nothing run")
    parser.add_argument('--sections',
                        help='which live sections: tools|sequence|language')
    parser.add_argument('--live', action='store_true',
                        help='also run test_live_model.py - a real ollama '
                             'model against the real board, minutes not '
                             'seconds')
    parser.add_argument('--file', action='append', default=[],
                        help='run only this test file (repeatable), instead '
                             'of the default set; test_x.py:word,word runs its '
                             'tests with those words in their names')
    parser.add_argument('--coverage', type=int, choices=TIERS,
                        help='run about this percentage of every check there '
                             'is, cheapest-per-check first. Implies --smart.')


def _run_options(parser):
    """What says how they run, and which subjects and rows of a suite."""
    parser.add_argument('--tags', help='subjects inside the ollama suites, '
                                       'instead of asking the model')
    parser.add_argument('--only', help='named tests in the ollama suites, '
                                       'comma-separated: intent,picker')
    parser.add_argument('--structure', action='store_true',
                        help='the structure family (suites.STRUCTURES): imports, cycles, '
                             'duplicate definitions, dead imports, shape, the tree, '
                             'the mirrors, the wire. '
                             'Run it after editing anything under host/.')
    parser.add_argument('--match',
                        help='run only the live rows whose question contains '
                             'this text, and nothing else. One changed rule '
                             'is one row, not fifteen minutes.')
    parser.add_argument('--offline', action='store_true',
                        help='skip the suites whose meaning depends on a real '
                             'board (%s). The default set runs either way - '
                             'it falls back to the simulated board and says '
                             'so.' % ', '.join(NEEDS_BOARD))
    parser.add_argument('--jobs', type=int,
                        help="batons on the relay: jobs at once - unless told, the width this host does most work at as "
                             "the run measures it: a desk's share of its threads (%d here, --tune), a CI runner's "
                             'cores or its every thread - as the free commit holds; 1 is one after another; with '
                             '--container, %d warm containers (fewer where the suites or the room ask fewer), each '
                             'joining as the ledger admits its cores. The suites that time the link or hold the '
                             'model (%s) run alone whatever this says.' % (BATONS, linux_pool.BATONS, ', '.join(ALONE)))
    parser.add_argument('--bench', action='store_true',
                        help="a benchmark's run: the benchmarking suites (%s), "
                             'or those --file names, each suite\'s processes '
                             'above normal priority so the host\'s other loads '
                             'do not move what they time.' % ', '.join(BENCHMARKS))
    parser.add_argument('--measure', action='store_true',
                        help="the host's measure: every suite run whole to its end, none cut at a "
                             'limit and none stopping the run - the table of each suite\'s work laid '
                             'from its log (machine_detector.py --keep --tail): a limit from another '
                             "host's work cut a suite the runner renders on its processor; an "
                             "instrumented run's (COAXIAL_GCOV: cover.py) cut at its own record's.")
    parser.add_argument('--verify', action='store_true',
                        help='the whole relays a push needs, side by side, each kept by its tree (tools/dev/verified.py)')
    parser.add_argument('--float', action='store_true',
                        help='every suite\'s processes where the system schedules them, none held to a core of '
                             'its own (placed.FLOAT): held is the default - moved by the system, a job of 28 '
                             'touched 40 cores in 5 s and did a sixth less work; a job whose suite asks for an '
                             'emulator is sent a core a machine beside its own (suites.asked).')
    parser.add_argument('--params',
                        help='JSON/TOML file, inline JSON, or key=value overrides '
                             'forwarded via COAXIAL_PARAMS to simulation suites.')


def _clashed(args):
    """Why the options `args` do not go together, None where they do."""
    if args.linux and args.container:
        return 'pass --container (warm relay) or --linux (gate.yml container run), not both'
    if (args.python or args.arch or args.isa or args.cpu) and not (args.linux or args.container):
        return '--python, --arch, --isa and --cpu go with --linux or --container'
    if args.parts is not None and not args.linux:
        return '--parts goes with --linux (use --jobs with --container)'
    if args.container and (args.conformance or args.live or args.bench):
        return '--conformance, --live and --bench ask for this host; --container runs offline suites'
    return None


def _given(params):
    """The suites' parameters `params` - a JSON or TOML file's, or as they were written - as PARAMS_ENV carries them."""
    import json
    import tomllib
    if not os.path.isfile(params):
        return params
    with open(params, 'rb') as pf:
        return json.dumps(tomllib.load(pf) if params.endswith('.toml') else json.loads(pf.read().decode('utf-8')))


def options(argv, doc=''):
    """Everything the command line can say, `doc` what the tool says of itself. Returns args."""
    parser = argparse.ArgumentParser(description=doc)
    _pick_options(parser)
    _run_options(parser)
    _container_options(parser)
    args = parser.parse_args(argv)
    args.conformance, args.live = args.conformance or args.all, args.live or args.all
    args.ledger = args.ledger or args.tune is not None      # both said of the ledger, nothing run
    clashed = _clashed(args)
    if clashed:
        parser.error(clashed)
    if args.float:
        from machine.process.placed import FLOAT
        os.environ[FLOAT] = '1'
    if args.params:
        os.environ[PARAMS_ENV] = _given(args.params)
    # test_x.py:word,word - the suite, and the words its tests are picked by.
    args.words = {name: tuple(filter(None, words.split(',')))
                  for name, _, words in (f.partition(':') for f in args.file)}
    args.file = list(args.words)
    if args.part:
        m = re.fullmatch(r'(\d+)/(\d+)', args.part)
        if not m or not 1 <= int(m.group(1)) <= int(m.group(2)):
            parser.error('--part k/n, 1 <= k <= n: %s' % args.part)
        args.part = (int(m.group(1)), int(m.group(2)))
    return args
