"""The cores' target on the machine at hand: resolved, its ladders, the gate's step (test_platform)."""
import os
import pathlib
import re

from tools.cores import build
from tools.dev import arithmetic, carried, ci, machine_detector, metal, spread

GATE = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml'
#: The gate's step that resolves a job's target - none asked: the machine's widest -, and the two lines that take
#: what it gives.
STEP = 'run: python tools/dev/metal.py >> "$GITHUB_OUTPUT"'
TAKEN = ('key=$(python tools/dev/carried.py key)-${COAXIAL_ISA:-own}', 'COAXIAL_ISA: ${{ steps.held.outputs.isa }}')
#: A level in a target's first flag: x86-64-v3's 3, armv9.2-a's 9.2.
LEVEL = re.compile(r'v(\d+(?:\.\d+)?)')


def _resolved(asked, machine, beneath, *runs, unbuilt=()):
    """`metal.resolved` on a processor that runs the targets `runs`, its compiler building none for those `unbuilt`; a
    refusal as the word that tells its reason."""
    try:
        return metal.resolved(asked, machine, beneath, lambda target: target in runs,
                              lambda target: 'refused' * (target in unbuilt))
    except ValueError as fault:
        return next(word for word in ('translated', 'another', 'none') if word in str(fault))


def a_target_is_held_to_the_machine(report):
    """`metal.resolved` on drawn machines, its ladders against the build's targets and this processor, the host's
    line, and the gate's wiring of the step."""
    v3 = ('avx', 'fma3', 'avx2')
    got = [_resolved('avx512', 'x86_64', 'x86_64', *v3), _resolved('avx512', 'x86_64', 'x86_64', *v3, 'avx512'),
           _resolved('avx2', 'amd64', 'amd64', *v3), _resolved('sve2', 'aarch64', 'aarch64'),
           _resolved('sme2', 'aarch64', 'aarch64', 'sve2')]
    report.check("a target asked that the processor runs is built; one it lacks falls to the widest below that it runs, "
                 "or to its family's vectors alone, and says what it lacked",
                 got == [('avx2', 'no avx512 on this processor'), ('avx512', ''), ('avx2', ''),
                         ('', 'no sve2 on this processor'), ('sve2', 'no sme2 on this processor')], got)
    widest = [_resolved('', 'x86_64', 'x86_64', *v3, 'avx512'), _resolved('', 'x86_64', 'x86_64', *v3),
              _resolved('', 'amd64', 'amd64', 'avx'), _resolved('', 'aarch64', 'aarch64', 'sve2'),
              _resolved('', 'arm64', 'arm64'), _resolved('', 'arm64', 'arm64', 'sve2', unbuilt=('sve2',)),
              _resolved('', 'x86_64', 'x86_64', *v3, 'avx512', unbuilt=('avx512',))]
    report.check('none asked, the widest the processor runs is built - a set it has not is nothing it lacks -, its '
                 "family's vectors alone where it runs none; one its compiler builds none for falls to the next, and "
                 'says the compiler\'s own word',
                 widest == [('avx512', ''), ('avx2', ''), ('avx', ''), ('sve2', ''), ('', ''),
                            ('', 'sve2 on this processor, and its compiler builds none for it (refused)'),
                            ('avx2', 'avx512 on this processor, and its compiler builds none for it (refused)')], widest)
    refused = [_resolved('avx2', 'aarch64', 'aarch64', 'avx2'), _resolved('sve2', 'amd64', 'amd64', 'sve2'),
               _resolved('avx2', 'amd64', 'arm64', *v3), _resolved('', 'x86_64', 'arm64'), _resolved('neon', 'aarch64', 'aarch64')]
    report.check("refused: another processor's target, though something says it runs; a process run translated - x86-64 "
                 'code on an arm64 Windows, or under Rosetta - whatever it asks; a target that is none',
                 refused == ['another', 'another', 'translated', 'translated', 'none'], refused)
    levels = {names: [float(LEVEL.findall(build.TARGETS[target][0])[0]) for target in rungs]
              for names, rungs in metal.LADDERS.items()}
    report.check("the ladders are the build's targets, each once, a processor's in the order of their levels, each with "
                 "the mark its compiler defines for it; a family's vectors are no target",
                 sorted(sum(metal.LADDERS.values(), ())) == sorted(build.TARGETS) == sorted(metal.MARKS)
                 and all(row == sorted(row) for row in levels.values()) and set(metal.BASE) == set(metal.LADDERS)
                 and not set(metal.BASE.values()) & set(build.TARGETS), levels)
    machine, beneath = arithmetic.machine(), metal.beneath()
    rungs = metal.LADDERS.get(metal.kind(machine), ())
    runs, asked = [build.held(target) for target in rungs], os.environ.get('COAXIAL_ISA', '')
    built = [target for target in rungs if build.held(target) and not metal.builds(target)]
    own = metal.kind(beneath) != metal.kind(machine) or metal.resolved('', machine, beneath, build.held, metal.builds)
    report.check('on this processor (%s) a target runs wherever a wider one does; its compiler builds for each it runs, '
                 'the trial compiled; the widest of them is what none asked resolves to, and the target this run is '
                 'built for is one it resolves to itself' % machine_detector.processor(),
                 runs == sorted(runs, reverse=True) and metal.kind(beneath) != ()
                 and (own is True or own == ((built or [''])[-1], ''))
                 and (own is True or not asked or metal.resolved(asked, machine, beneath, build.held, metal.builds) == (asked, '')),
                 (machine, beneath, dict(zip(rungs, runs)), built, asked, own))
    here = {'runner': True, 'cores': 4, 'threads': 4, 'processor': 'Cobalt 100', 'machine': 'amd64', 'metal': 'arm64',
            'system': 'Windows', 'width': 4, 'pace': 1.32, 'paces': {4: 1.32}}
    lines = [machine_detector.said(row) for row in (here, {**here, 'metal': 'amd64'}, {k: v for k, v in here.items() if k != 'metal'})]
    report.check("the host's line names the machine its code runs as, and the processor beneath where that is another; "
                 'the gate reads the first of them as before',
                 'amd64 Windows translated on arm64 (Cobalt 100);' in lines[0] and 'translated' not in lines[1] + lines[2]
                 and [ci.PACE.findall(line)[0][0] for line in lines] == ['amd64 Windows'] * 3, lines)
    report.check("an x86 assembler's option is passed on an x86-64 Windows alone, and the carried libraries are keyed by "
                 "the machine their code is for",
                 bool(build.UNALIGNED) == (os.name == 'nt' and machine in arithmetic.X86)
                 and carried.key().split('-')[2] == machine, (build.UNALIGNED, carried.key()))
    gate = GATE.read_text(encoding='utf-8')
    jobs = {name: gate.split('\n  %s:\n' % name, 1)[1].split('\n\n', 1)[0] for name in ('arch-x86-64', 'arch-arm64')}
    order = {name: [text.find(word) for word in ('uses: ./.github/actions/inputs', STEP, TAKEN[0], TAKEN[1])]
             for name, text in jobs.items()}
    named = [field for field in spread.Platform._fields if field in ('isa', 'target')] + [
        word for word in ('cpuinfo', 'avx512f', 'matrix.isa') if word in gate] + [
        line.strip() for line in gate.splitlines() if 'steps.held.outputs.isa' in line and TAKEN[1] not in line]
    source = (pathlib.Path(build.__file__).parent / 'isa.c').read_text(encoding='utf-8')
    asks = [word for word in ('__builtin_cpu_supports', 'getauxval(AT_HWCAP2)', 'IsProcessorFeaturePresent', 'sysctlbyname')
            if word not in source]
    report.check("both matrices of the host's suites resolve their target by this tool, none asked, once the compiler is "
                 'there and before the carried C is asked for or a core built; no job reads a processor in its shell, '
                 "no platform names a target and no step's command carries one - what was resolved goes by the step's "
                 'environment, a step being titled by its command; the processor is asked what it runs on every system - '
                 "cpuid on x86, the system's own call on ARM: Linux, Windows, macOS",
                 all(-1 < at[0] < at[1] < at[2] < at[3] for at in order.values()) and not named and not asks,
                 (order, named, asks))
