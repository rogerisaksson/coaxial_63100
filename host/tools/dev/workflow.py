#!/usr/bin/env python3
"""The gate's machines: how many each platform takes at once, the host's suites in parts over them.

    python3 tools/dev/workflow.py 20 '3.12 3.14' 'Debug Release' 1087 true   # KEY=json lines, the workflow job's outputs

GitHub runs twenty jobs of a public repository at once and queues the rest, so the gate relays a run to twenty
machines (gate.yml, its workflow job): the firmware's presets take one each, and the host's suites the rest - the
reference whole in so many parts, and the other platforms what the run's seed gives them in turn (`tools.dev.spread`),
each as many machines as make the run's longest job shortest. A matrix an architecture, a row named by its system,
its Python and its part. The machines of the platforms GitHub runs short of (`spread.BESIDE`) are no rows of the run:
each is asked for in a run of its own, which runs their turn when they come (`scarce`, tools/dev/given.py). Asked by
hand with fewer machines, fewer parts. Plain Python: the workflow job runs it before anything is installed.
"""
import json
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import spread

#: Where GitHub shows a job's own words, a file it names: the run's plan, a line a machine.
SUMMARY = 'GITHUB_STEP_SUMMARY'


def carries(platform, part):
    """What the builds of `platform`'s machine `part` are handed on as, a platform's together: the reference's second row's
    (`spread.ALSO`) are the reference's, of the same key. Two jobs saved under it, the later was refused in 12 gates of 14,
    and what four machines had built was built again."""
    return '%s-part-again-%d' % (spread.REFERENCE, part) if platform == spread.ALSO else '%s-part-%d' % (platform, part)


def rows(platforms, shared, seed, pythons) -> list[dict[str, Any]]:
    """[{'platform', 'runner', 'system', 'python', 'part', 'n', 'carries'}] the machines `shared` gives those of
    `platforms` it names, in their order: a matrix's rows, a job named by the four before the last."""
    return [{'platform': p, 'runner': spread.PLATFORMS[p].runner, 'system': spread.PLATFORMS[p].system,
             'python': spread.python_of(p, seed, pythons), 'part': k, 'n': shared[p], 'carries': carries(p, k)}
            for p in platforms if p in shared for k in range(1, shared[p] + 1)]


def _own(arch):
    """The platforms of `arch` the run lays as rows of its own, in their order: those GitHub runs short of apart."""
    return [p for p, its in spread.PLATFORMS.items() if its.arch == arch and p not in spread.BESIDE]


def plan(machines, pythons, presets, seed, carry='') -> dict[str, Any]:
    """{'presets': the firmware's; 'x86': the x86-64 matrix's rows, the reference's first; 'scarce': {platform: its
    rows} of the platforms GitHub runs short of, each run in a run of its own, and so marked ('alone': it keeps what
    it builds itself); 'arm64': arm64's other rows; 'kinds': [{'platform', 'runner'}] the machines the run keeps what
    it builds for (tools/dev/carried.py), none where `carry` is not; 'seed'; 'carry'; 'jobs': the run's machines,
    the scarce ones with them}: the host's on what is left of `machines` after the presets, one a platform at least
    (`spread.machines`)."""
    pythons, presets, seed = list(filter(None, str(pythons).split())), list(filter(None, str(presets).split())), int(seed)
    count = int(machines) - len(presets)
    shared = spread.machines(count, seed)
    scarce = [p for p in spread.BESIDE if p in shared]
    kinds = [{'platform': p, 'runner': spread.PLATFORMS[p].runner} for p in shared if p not in (*scarce, spread.ALSO)] * bool(carry)
    return {'presets': presets, 'x86': rows(_own(spread.X86), shared, seed, pythons),
            'scarce': {p: [dict(row, alone=True) for row in rows([p], shared, seed, pythons)] for p in scarce},
            'arm64': rows(_own(spread.ARM), shared, seed, pythons), 'kinds': kinds, 'seed': seed,
            'carry': bool(carry), 'jobs': len(presets) + sum(shared.values())}


def reference(laid):
    """The reference's machines of a plan `laid`."""
    return [row for row in laid['x86'] if row['platform'] == spread.REFERENCE]


def others(laid):
    """The other platforms' machines of a plan `laid`: x86-64's beside the reference's, the scarce platforms' own and
    arm64's."""
    return [row for row in laid['x86'] if row['platform'] != spread.REFERENCE] + sum(laid['scarce'].values(), []) + laid['arm64']


def main(argv=None):
    """The workflow job's outputs as GitHub's output file takes them, KEY=json a line; which suites run where in the
    job's summary, a line a machine, and a line saying the plan."""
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
            f.write(''.join('- %s\n' % line for line in spread.said(seed, int(words[0]) - presets, words[1].split())))
    asked: list[str] = [row['platform'] for row in reference(laid) + others(laid)]
    print('::notice::seed %d, %s machines: %s, firmware %d - %d jobs' % (
        seed, words[0], ', '.join('%s %d' % (p, asked.count(p)) for p in dict.fromkeys(asked)), presets, laid['jobs']),
        file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
