#!/usr/bin/env python3
"""The gate's machines: how many each platform takes at once, the host's suites in parts over them.

    python3 tools/dev/workflow.py 20 '3.12 3.14' 'Debug Release' 1087 true   # KEY=json lines, the workflow job's outputs

GitHub runs twenty jobs of a public repository at once and queues the rest, so the gate relays a run to twenty
machines (gate.yml, its workflow job): the firmware's presets take one each, and the host's suites the rest - the
reference whole in so many parts, and the other platforms what the run's seed gives them in turn (`tools.dev.spread`),
each as many machines as make the run's longest job shortest. Asked by hand with fewer machines, fewer parts. Plain
Python: the workflow job runs it before anything is installed.
"""
import json
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import spread

#: Where GitHub shows a job's own words, a file it names: the run's plan, a line a machine.
SUMMARY = 'GITHUB_STEP_SUMMARY'


def plan(machines, pythons, presets, seed, carry='', away='') -> dict[str, Any]:
    """{'presets': the firmware's; 'host': [{'python', 'part', 'n'}] the reference's machines; 'arch': [{'platform',
    'runner', 'isa', 'python', 'part', 'n'}] the other platforms'; 'seed'; 'carry': whether the run keeps what it
    builds, and 'kinds': [{'platform', 'runner'}] the machines it is kept for (tools/dev/carried.py); 'heat': the
    rows of each platform that has a stand-in (`spread.FALLBACK`) on its runner, run where GitHub gives none of its
    machines; `away`, the platforms GitHub gives no machine now (tools/dev/runner_guard.py `away`): their 'arch' rows on
    their stand-in's runner and target from the start, 'stand' true, and none of them in 'heat' (tools/dev/runner_guard.py); 'jobs': the run's
    machines}: the host's on what is left of `machines` after the presets, one a platform at least (`spread.machines`)."""
    pythons, presets, seed = list(filter(None, str(pythons).split())), list(filter(None, str(presets).split())), int(seed)
    shared = spread.machines(int(machines) - len(presets), seed)
    rows = {p: [{'python': spread.python_of(p, seed, pythons), 'part': k, 'n': n} for k in range(1, n + 1)]
            for p, n in shared.items()}
    arch = [{'platform': p, 'runner': spread.PLATFORMS[p].runner, 'isa': spread.PLATFORMS[p].isa, **row}
            for p, held in rows.items() if p != spread.REFERENCE for row in held]
    kinds = [{'platform': p, 'runner': spread.PLATFORMS[p].runner} for p in shared] if carry else []
    stood = {p: spread.PLATFORMS[spread.FALLBACK[p][0]] for p in spread.FALLBACK}
    gone = set(str(away).split()) & set(stood)
    arch = [dict(row, runner=stood[row['platform']].runner, isa=stood[row['platform']].isa, stand=True)
            if row['platform'] in gone else row for row in arch]
    heat = [dict(row, runner=stood[row['platform']].runner) for row in arch
            if row['platform'] in stood and row['platform'] not in gone]
    return {'presets': presets, 'host': rows[spread.REFERENCE], 'arch': arch, 'seed': seed, 'carry': bool(carry),
            'kinds': kinds, 'heat': heat, 'jobs': len(presets) + sum(shared.values())}


def main(argv=None):
    """The workflow job's outputs as GitHub's output file takes them, KEY=json a line; which suites run where in the
    job's summary, a line a machine, and a line saying the plan."""
    words = sys.argv[1:] if argv is None else list(argv)
    if len(words) not in (4, 5, 6):
        print('usage: workflow.py MACHINES PYTHONS PRESETS SEED [CARRY [AWAY]]', file=sys.stderr)
        return 2
    laid = plan(*words)
    for key, value in laid.items():
        print('%s=%s' % (key, json.dumps(value) if key != 'carry' else 'true' * bool(value)))
    seed, presets, told = int(words[3]), len(laid['presets']), os.environ.get(SUMMARY)
    for row in laid['arch']:
        if row.get('stand') and row['part'] == 1:
            print('::notice::%s: GitHub gave no machine lately, its parts run on %s' % (row['platform'], row['runner']),
                  file=sys.stderr)
    if told:
        with open(told, 'a', encoding='utf-8') as f:
            f.write(''.join('- %s\n' % line for line in spread.said(seed, int(words[0]) - presets, words[1].split())))
    others: list[str] = [row['platform'] for row in laid['arch']]
    print('::notice::seed %d, %s machines: host %d on %s, %s, firmware %d - %d jobs' % (
        seed, words[0], len(laid['host']), spread.REFERENCE,
        ', '.join('%s %d' % (p, others.count(p)) for p in dict.fromkeys(others)), presets, laid['jobs']), file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
