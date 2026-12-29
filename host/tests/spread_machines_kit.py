"""How many machines each platform has, and what its suites are reckoned to take (test_spread)."""
from tools.dev import spread as _spread

#: The seeds the checks lay: past twice a tour, from a run's number like any other.
SEEDS = range(1087, 1087 + 2 * _spread.TOUR + 1)
#: The host's machines of a gate: the twenty GitHub runs at once less the firmware's two.
MACHINES = 18
#: A suite's work, kernels, as the tables are told it by who measured it: the desk, the reference's runner, two others'.
DESK, OWN, LESS, MORE = 5134.0, 12.0, 1.0, 2.4
#: A suite of no shards, and how long it is told to take on one of the reference's batons, s.
LONG, LONG_S = 'test_baselines.py', 3600.0


def test_the_machines_end_together(report):
    """`spread.machines`, `spread.longest`: as many machines as told, one a platform at least, none past its most -
    macOS's queue is short: it takes its two at once -; none of the others' moved makes the run's longest shorter; none
    given where it shortens its platform's nothing; and macOS's end before the others', the run's length never its."""
    from tools.dev import spread
    rows = {seed: spread.machines(MACHINES, seed) for seed in SEEDS}
    report.check('eighteen machines at every seed, no platform past its most', all(
        sum(n.values()) == MACHINES and all(1 <= k <= (spread.PLATFORMS[p].most or MACHINES) for p, k in n.items())
        for n in rows.values()), rows)
    worse = []
    for seed, n in rows.items():
        took = {p: spread.longest(p, seed, k) for p, k in n.items()}
        worst = max(took, key=lambda p: took[p])
        if n[worst] < (spread.PLATFORMS[worst].most or MACHINES):
            worse += [(seed, worst, p) for p, k in n.items() if p != worst and k > 1 and not spread.PLATFORMS[p].most
                      and spread.longest(p, seed, k - 1) < took[worst]]
    report.check("no machine of a platform of many would end the run sooner on the longest's", not worse, worse)
    idle = [(seed, p, k) for seed, n in rows.items() for p, k in n.items() if k > 1 and not spread.PLATFORMS[p].most
            and spread.longest(p, seed, k) >= spread.longest(p, seed, k - 1)]
    report.check("each machine past a platform's first shortens that platform's longest", not idle, idle[:4])
    late = {seed: (round(spread.longest(spread.MACOS, seed, n[spread.MACOS])),
                   round(max(spread.longest(p, seed, k) for p, k in n.items() if p != spread.MACOS)))
            for seed, n in rows.items() if spread.MACOS in n}
    report.check("macOS's machines end before the run's others: never the run's length", all(mac <= rest for mac, rest in late.values()), late)
    few = spread.machines(1, SEEDS[0])
    report.check('fewer machines than platforms: one each', set(few.values()) == {1} and spread.REFERENCE in few, few)


def test_a_runner_is_laid_by_runners(report):
    """`machine_detector.weights`: a suite's work the reference's runner's; one it has no row of the most another runner
    took, the desk's own where none did - the desk's Renode laid test_baselines as 26 minutes of a runner's that has
    none. And `spread.machines` with such a suite in the tables all the same: the machines it cannot use go where they
    shorten something."""
    from unittest import mock
    from tools.dev import machine_detector, spread
    laid = {machine_detector.PATH: {'by_others.py': DESK, 'by_its_own.py': DESK, 'by_the_desk.py': DESK},
            machine_detector.RUNNER_PATH: {'by_its_own.py': OWN, 'by_its_own.py::one': OWN},
            machine_detector.TABLES[machine_detector.ARM]: {'by_others.py': LESS, machine_detector.BATONS: LESS},
            machine_detector.TABLES[machine_detector.WIN]: {'by_others.py': MORE, 'by_its_own.py': MORE}}
    with mock.patch.object(machine_detector, 'table', lambda path=machine_detector.PATH: laid.get(path, {})):
        got = machine_detector.weights()
    report.check("a suite's work the reference's runner's, else the most another runner took, else the desk's",
                 got == {'by_others.py': MORE, 'by_its_own.py': OWN, 'by_its_own.py::one': OWN, 'by_the_desk.py': DESK}, got)
    laid_by, first, seed = spread.weights, spread.REFERENCE, SEEDS[0]
    hour = dict(laid_by(first), **{LONG: LONG_S * spread.PLATFORMS[first].pace})
    with mock.patch.object(spread, 'weights', lambda p: hour if p == first else laid_by(p)):
        n = spread.machines(MACHINES, seed)
        spare = [k for k in range(2, n[first] + 1) if spread.longest(first, seed, k) >= spread.longest(first, seed, k - 1)]
    report.check('one suite of no shards, an hour long: no machine more on its platform than shortens it',
                 not spare and sum(n.values()) == MACHINES, (n, spare))
