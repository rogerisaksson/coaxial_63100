#!/usr/bin/env python3
"""The gate's machines: how many each platform takes at once, the host's suites in parts over them.

    python3 tools/dev/workflow.py 20 '3.12 3.14' 'Debug Release' 1087 true   # KEY=json lines, the workflow job's outputs

GitHub runs twenty jobs of a public repository at once and queues the rest, so the gate relays a run to twenty
machines (gate.yml, its workflow job): the firmware's presets take one each, and the host's suites the rest - the
reference whole in so many parts, and the other platforms what the run's seed gives them in turn (`tools.dev.spread`),
each as many machines as make the run's longest job shortest. A matrix an architecture, a row named by its system,
its Python and its part: x86-64's - the reference's machines, and Linux again on the other Python - is one plan;
arm64's is laid twice over, with a machine given of each platform GitHub runs short of (`spread.FALLBACK`) and with
none, their turn then their stand-ins'. Those platforms' own machines are no rows of the run: each is asked for in a
run of its own, which then runs them (`scarce`, tools/dev/given.py), and the gate's `mac` job says which of the two
plans is the run's. Asked by hand with fewer machines, fewer parts. Plain Python: the workflow job runs it before
anything is installed.
"""
import datetime
import itertools
import json
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import job_limit, spread

#: Where GitHub shows a job's own words, a file it names: the run's plan, a line a machine.
SUMMARY = 'GITHUB_STEP_SUMMARY'
#: s in a minute: GitHub bounds a job in whole minutes (timeout-minutes).
MINUTE_S = datetime.timedelta(minutes=1).total_seconds()
#: The key of arm64's machines laid with no platform absent.
WHOLE = 'none'


def rows(platforms, shared, seed, pythons) -> list[dict[str, Any]]:
    """[{'platform', 'runner', 'system', 'python', 'part', 'n'}] the machines `shared` gives those of `platforms` it
    names, in their order: a matrix's rows, a job named by the last four."""
    return [{'platform': p, 'runner': spread.PLATFORMS[p].runner, 'system': spread.PLATFORMS[p].system,
             'python': spread.python_of(p, seed, pythons), 'part': k, 'n': shared[p]}
            for p in platforms if p in shared for k in range(1, shared[p] + 1)]


def _own(arch):
    """The platforms of `arch` the run lays as rows of its own, in their order: those GitHub runs short of apart."""
    return [p for p, its in spread.PLATFORMS.items() if its.arch == arch and p not in spread.FALLBACK]


def _ways(count, seed, pythons, scarce, carry):
    """(arm64's rows, [{'platform', 'runner'}] the machines the run keeps what it builds for - none where `carry` is
    not), each by which of the `scarce` platforms is absent: their names joined, WHOLE where none is."""
    arm, kinds = {}, {}
    for size in range(len(scarce) + 1):
        for absent in itertools.combinations(scarce, size):
            given = spread.machines(count, seed, absent=absent)
            kept = [{'platform': p, 'runner': spread.PLATFORMS[p].runner} for p in given if p not in spread.FALLBACK]
            arm[' '.join(absent) or WHOLE], kinds[' '.join(absent) or WHOLE] = rows(_own(spread.ARM), given, seed, pythons), kept * bool(carry)
    return arm, kinds


def followed(platform, seed, n):
    """Whole minutes the job that follows `platform`'s own run of `n` machines waits for that run at most: the relay's
    own limit for a job of the turn's suites (`job_limit.limited`) on the seconds the turn is planned to take
    (`spread.longest`), so a run that goes silent is cut there and not at GitHub's six hours."""
    planned = spread.longest(platform, seed, n)
    return math.ceil(max(job_limit.limited(name, planned) for name in spread.on(platform, seed)) / MINUTE_S)


def plan(machines, pythons, presets, seed, carry='') -> dict[str, Any]:
    """{'presets': the firmware's; 'x86': the x86-64 matrix's rows, the reference's first; 'scarce': {platform: its
    rows} of the platforms GitHub runs short of, each run in a run of its own where a machine is given, and so
    marked ('alone': it keeps what it builds itself); 'arm64': arm64's other rows by which of those is absent, their
    names joined, 'none' where none is; 'kinds': by the same, the machines the run keeps what it builds for
    (tools/dev/carried.py) - a scarce platform's own run keeps its own; 'follow': {platform: the minutes the job that
    follows its own run waits at most (`followed`)}; 'seed'; 'carry'; 'jobs': the run's machines,
    the scarce ones with them}: the host's on what is left of `machines` after the presets, one a platform at least
    (`spread.machines`)."""
    pythons, presets, seed = list(filter(None, str(pythons).split())), list(filter(None, str(presets).split())), int(seed)
    count = int(machines) - len(presets)
    shared = spread.machines(count, seed)
    scarce = [p for p in spread.FALLBACK if p in shared]
    arm, kinds = _ways(count, seed, pythons, scarce, carry)
    return {'presets': presets, 'x86': rows(_own(spread.X86), shared, seed, pythons),
            'scarce': {p: [dict(row, alone=True) for row in rows([p], shared, seed, pythons)] for p in scarce},
            'arm64': arm, 'kinds': kinds, 'follow': {p: followed(p, seed, shared[p]) for p in scarce}, 'seed': seed,
            'carry': bool(carry), 'jobs': len(presets) + sum(shared.values())}


def reference(laid):
    """The reference's machines of a plan `laid`."""
    return [row for row in laid['x86'] if row['platform'] == spread.REFERENCE]


def others(laid, absent=WHOLE):
    """The other platforms' machines of a plan `laid` with the scarce platforms `absent` (their names joined, 'none'
    for none): x86-64's beside the reference's, arm64's, and the machines of the scarce platforms that are given."""
    given = [row for platform, its in laid['scarce'].items() if platform not in absent.split() for row in its]
    return [row for row in laid['x86'] if row['platform'] != spread.REFERENCE] + given + laid['arm64'][absent]


def main(argv=None):
    """The workflow job's outputs as GitHub's output file takes them, KEY=json a line; which suites run where in the
    job's summary, a line a machine - with every platform, and with those GitHub runs short of absent -, and a line
    saying the plan."""
    words = sys.argv[1:] if argv is None else list(argv)
    if len(words) not in (4, 5):
        print('usage: workflow.py MACHINES PYTHONS PRESETS SEED [CARRY]', file=sys.stderr)
        return 2
    laid = plan(*words)
    for key, value in laid.items():
        print('%s=%s' % (key, json.dumps(value) if key != 'carry' else 'true' * bool(value)))
    seed, presets, told = int(words[3]), len(laid['presets']), os.environ.get(SUMMARY)
    if told:
        with open(told, 'a', encoding='utf-8') as f:
            for absent in laid['arm64']:
                f.write('\n%s\n\n' % ('every platform given a machine:' if absent == WHOLE else 'no machine of %s given:' % absent))
                f.write(''.join('- %s\n' % line for line in spread.said(
                    seed, int(words[0]) - presets, words[1].split(), () if absent == WHOLE else tuple(absent.split()))))
    asked: list[str] = [row['platform'] for row in reference(laid) + others(laid)]
    print('::notice::seed %d, %s machines: %s, firmware %d - %d jobs' % (
        seed, words[0], ', '.join('%s %d' % (p, asked.count(p)) for p in dict.fromkeys(asked)), presets, laid['jobs']),
        file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
