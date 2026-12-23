"""Setup's own runs of new machines: those a run takes, the tenth push that asks one, setup.yml's jobs."""
import os
import re
import subprocess
import sys

from tools import REPO
from tools.dev import fresh_machines
from tools.setup import system


def test_a_run_of_new_machines_takes_those_asked(report):
    """`fresh_machines.taken` and `matrix`: one a system, each system and processor on its own metal each tenth
    push to main - asked by the gate (`tenth.due`), no push starting a run of setup's -, all each week, any by a word;
    a word of none refused."""
    held = fresh_machines.MACHINES
    report.check('few: one of each system; all: every one, in their order', [n.split('-')[0] for n in fresh_machines.taken('few')] ==
                 ['ubuntu', 'macos', 'windows'] and fresh_machines.taken('all') == list(held) == fresh_machines.taken(''))
    from tools.dev import tenth
    with open(os.path.join(REPO, '.github', 'workflows', 'gate.yml'), encoding='utf-8') as f:
        gate = f.read()
    with open(os.path.join(REPO, '.github', 'workflows', 'setup.yml'), encoding='utf-8') as f:
        starts = re.search(r'^on:\n((?:  .*\n)+)', f.read(), re.M)
    tenth_laid = fresh_machines.matrix(tenth.MACHINES)
    report.check('tenth: each system and processor on its own metal - both Linux, both Macs, both Windows, the '
                 'FreeBSD guest -, not the distributions nor the bare Mac', fresh_machines.taken(tenth.MACHINES) == [
                     'ubuntu-latest', 'ubuntu-24.04-arm', 'macos-latest', 'macos-15-intel', 'windows-latest',
                     'windows-11-arm', 'freebsd 15'] and 'distributions' not in {row['kind'] for row in tenth_laid},
                 tenth_laid)
    made = ['2026-01-%02dT00:00:00Z' % day for day in range(tenth.EVERY, 0, -1)]
    report.check('setup is asked where every one of the last ten pushes came after its newest run, or it never ran; a '
                 'run of the same moment as a push, queued or red, is one that ran',
                 tenth.due(None, []) == (True, 0) and tenth.due('2025-12-31T23:59:59Z', made) == (True, tenth.EVERY)
                 and tenth.due(made[-1], made) == (False, tenth.EVERY - 1) and tenth.due(made[0], made) == (False, 0),
                 tenth.due(made[-1], made))
    report.check("the gate asks on a push to main, in a job that alone may, once its Mac is asked whatever the "
                 "answer; no push starts setup's own run",
                 re.search(r"\n  tenth:\n    if: \$\{\{ !cancelled\(\) && github.event_name == 'push' && "
                           r"github.ref == 'refs/heads/main' \}\}\n    needs: mac\n"
                           r"(?:    .*\n)*?      actions: write\n(?:    .*\n)*?        run: python3 host/tools/dev/tenth.py\n", gate)
                 and starts is not None and re.findall(r'^  (\w+):', starts.group(1), re.M) == ['schedule', 'workflow_dispatch'],
                 starts and starts.group(1))
    report.check('by a word of their names, or a system', fresh_machines.taken('debian, mac') == [
        'macos-latest', 'macos-latest bare', 'macos-15-intel', 'debian 12'], fresh_machines.taken('debian, mac'))
    laid = fresh_machines.matrix('windows')
    report.check('a run takes the machines asked alone, each told its kind, its family and its runner',
                 laid == [{'machine': name, 'kind': 'windows', 'family': fresh_machines.WINDOWS, 'os': name}
                          for name in ('windows-latest', 'windows-11-arm')], laid)
    refused = subprocess.run([sys.executable, fresh_machines.__file__, 'amiga'], capture_output=True, text=True, check=False)
    report.check('a word of none is refused, the machines named', refused.returncode == 1 and 'debian 12' in refused.stderr, refused.stderr)
    with open(os.path.join(REPO, '.github', 'workflows', 'setup.yml'), encoding='utf-8') as f:
        text = f.read()
    families = {name: told['family'] for name, (_kind, told) in held.items()}
    jobs = re.findall(r'^  ([\w-]+):$', text.split('\njobs:\n', 1)[1], re.M)
    report.check('one job over every machine the run takes, each named by the family of systems it runs and the '
                 "machine, its kind choosing its steps: a job a kind would stand skipped, its name shown as written",
                 jobs == ['machines', 'setup'] and 'include: ${{ fromJSON(needs.machines.outputs.machines) }}' in text
                 and '    name: ${{ matrix.family }} (${{ matrix.machine }})\n' in text
                 and all("matrix.kind == '%s'" % kind in text for kind, _told in held.values())
                 and families == {name: (fresh_machines.WINDOWS if name.startswith('windows') else fresh_machines.LINUX
                                         if name.startswith('ubuntu') or held[name][0] == 'distributions'
                                         else fresh_machines.UNIX) for name in held}, (jobs, families))
    guests = fresh_machines.matrix('bsd')
    report.check('a guest is a system GitHub has no runner of, on the x86-64 Linux runner: no arm64 one shows a KVM',
                 guests == [{'machine': 'freebsd 15', 'kind': 'guests', 'family': fresh_machines.UNIX,
                             'os': 'ubuntu-latest', 'guest': 'freebsd'}], guests)
    report.check("a guest's runner lays what the setup names, by the gate's apt path, and keeps what a run built",
                 'apt: %s\n' % ' '.join(system.GUEST) in text and '--built /mnt/guest/built' in text
                 and 'path: /mnt/guest/built' in text and '/mnt/guest/machine' not in text)
