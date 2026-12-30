#!/usr/bin/env python3
"""The robot's cores' target on a machine: the widest its processor runs and its compiler builds for.

    python tools/dev/metal.py >> "$GITHUB_OUTPUT"           # isa=avx512: a job of the gate, before a core is built
    python tools/dev/metal.py sve2 >> "$GITHUB_OUTPUT"      # a target asked: probe.yml's `isa`

No job names a target. The machine GitHub gives is asked what it runs - by the build's own probe (`build.held`, isa.c:
cpuid on x86, the system's own word on ARM), never looked up by its name - and the robot's cores are built for the
widest of its processor's targets (LADDERS) that it runs and its compiler builds for (`builds`: a trial compiled
under the target's flags, the compiler's own mark of the set defined). Where it runs none of them the cores are
built for what the compiler reads of the processor (`build.native`), named by its family (BASE): Apple silicon has
no SVE2. On every platform alike:
- a process the system runs translated is refused, x86-64 code on an arm64 processor (`beneath`): the gate holds a
  machine's own code;
- a target asked that is another processor's is refused; one this processor lacks, or its compiler does not build
  for, falls to the widest below it, said in a notice.
"""
import os
import platform
import re
import subprocess
import sys
import tempfile
from contextlib import suppress

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import arithmetic  # noqa: E402

#: Each processor's targets of the robot's cores, the narrowest first: one runs wherever the next does.
LADDERS: dict[tuple[str, ...], tuple[str, ...]] = {arithmetic.X86: ('avx', 'fma3', 'avx2', 'avx512'),
                                                    arithmetic.ARM: ('sve2', 'sme2')}
#: The vectors every processor of a kind has: what its cores are built for where it runs none of its ladder's targets.
BASE: dict[tuple[str, ...], str] = {arithmetic.X86: 'sse', arithmetic.ARM: 'neon'}
#: The macro a compiler defines where it builds for a target's set.
MARKS = {'avx': '__AVX__', 'fma3': '__FMA__', 'avx2': '__AVX2__', 'avx512': '__AVX512F__',
         'sve2': '__ARM_FEATURE_SVE2', 'sme2': '__ARM_FEATURE_SME2'}
#: What a compiler is tried on under a target's flags, to an object: refused where its mark is not defined, else a
#: loop whose lanes are independent; and for a set of scalable vectors a vector kept across a call, a frame of the
#: set's own - Arm's GCC for arm64 Windows vectorises for SVE2 and then builds no core: "sorry, unimplemented: stack
#: probes for SVE frames".
TRIAL = ('#ifndef %s\n#error "these flags build no %s"\n#endif\n'
         'void apart(double * restrict a, const double * restrict b)\n{\n'
         '  for (int i = 0; i < 1024; i++)\n  {\n    a[i] = b[i] * b[i];\n  }\n}\n')
FRAMED = ('#include <arm_sve.h>\nvoid seen(void);\nsvfloat64_t kept(svfloat64_t a)\n{\n  seen();\n  return a;\n}\n')
#: Windows' numbers for a processor (IMAGE_FILE_MACHINE_AMD64, _ARM64), each by its name for a process of that one.
NATIVE = {0x8664: 'amd64', 0xAA64: 'arm64'}
#: macOS asked whether its processor is Apple silicon, whatever code the process is: 1 there; the longest waited, s.
SILICON, ASKED_S = ('/usr/sbin/sysctl', '-n', 'hw.optional.arm64'), 10.0


def _windows_machine():
    """The processor's machine as Windows tells it, an emulated process's too; None where it does not."""
    import ctypes
    kernel, native = ctypes.WinDLL('kernel32', use_last_error=True), ctypes.c_ushort(0)
    kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.IsWow64Process2.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_ushort), ctypes.POINTER(ctypes.c_ushort))
    told = kernel.IsWow64Process2(kernel.GetCurrentProcess(), ctypes.byref(ctypes.c_ushort(0)), ctypes.byref(native))
    return NATIVE.get(native.value, arithmetic.machine()) if told else None


def beneath():
    """The processor underneath this process, named as `arithmetic.machine` names one: another than the process's
    where the system runs its code translated - an x86-64 process on an arm64 Windows (IsWow64Process2), or on Apple
    silicon under Rosetta."""
    told = _windows_machine() if sys.platform == 'win32' else None
    if told is not None:
        return told
    if sys.platform != 'darwin':
        return arithmetic.machine()
    with suppress(OSError, subprocess.SubprocessError):
        if subprocess.run(SILICON, capture_output=True, text=True, timeout=ASKED_S).stdout.strip() == '1':
            return 'arm64'
    return arithmetic.machine()


def kind(name: str) -> tuple[str, ...]:
    """The processor `name` is a name of, as LADDERS has them; () where none of them."""
    return next((names for names in LADDERS if name in names), ())


#: The words a compiler refuses in - GCC's own for what it has not written yet among them -, and the place of a
#: source it sets before them: a file, a line, a column.
REFUSALS, PLACED = ('error', 'sorry, unimplemented'), re.compile(r'^.*?:\d+:(?:\d+:)?\s*')


def reason(stderr, code):
    """Why a compiler built nothing, in its own words: the first line of `stderr` that refuses (REFUSALS), without
    its place in the source; its exit `code` only where it said nothing."""
    said = next((line.strip() for line in stderr.splitlines() if any(word in line for word in REFUSALS)), '')
    return PLACED.sub('', said) or 'its compiler left with %d' % code


def built():
    """The robot's targets this machine's processor runs and its compiler builds for, the narrowest first: what a
    core is built for here beside the family's own vectors."""
    from tools.cores import build
    return [target for target in LADDERS.get(kind(arithmetic.machine()), ()) if build.held(target) and not builds(target)]


def builds(target):
    """'' where this machine's compiler builds for `target` - TRIAL, and FRAMED for an ARM target, to an object under
    the target's flags, the compiler itself uninstrumented -, else why not: its own first line of it."""
    from tools.cores import build
    cc = build.find_cc()
    if cc is None:
        return 'no compiler on this machine'
    env = {name: value for name, value in os.environ.items() if name != 'LD_PRELOAD'}
    with tempfile.TemporaryDirectory() as folder:
        done = subprocess.run([cc, '-O2', '-ffp-contract=off', *build.TARGETS[target], '-c', '-x', 'c', '-', '-o',
                               os.path.join(folder, 'trial.o')],
                              input=TRIAL % (MARKS[target], target) + FRAMED * (target in LADDERS[arithmetic.ARM]),
                              capture_output=True, text=True, timeout=build.OWN_S, env=env)
    return '' if done.returncode == 0 else reason(done.stderr, done.returncode)


def resolved(asked, machine, metal, held, builds=lambda target: ''):
    """(the target built for, '' the processor's family alone; what kept a wider one from it, '' where nothing did)
    where `asked` - '' the widest there is - is asked of a process of `machine` code on a `metal` processor,
    `held(target)` telling whether the processor runs a target and `builds(target)` why its compiler builds none for
    it. A target the processor has not, none asked, keeps nothing from it: an EPYC 7763 has no AVX-512. ValueError
    where the gate builds nothing: the process translated, a target unknown or another processor's."""
    if kind(metal) != kind(machine):
        raise ValueError("the process is %s code, the processor %s: run translated, and the gate holds a machine's "
                         'own code' % (machine, metal))
    rungs = LADDERS.get(kind(machine), ())
    named = next((ladder for ladder in LADDERS.values() if asked in ladder), None) if asked else rungs
    if named is None:
        raise ValueError("%s is none of the robot's targets: %s" % (asked, ', '.join(sum(LADDERS.values(), ()))))
    if named is not rungs:
        raise ValueError('%s is another processor\'s target; this process is %s code' % (asked, machine))
    rungs = rungs[:rungs.index(asked) + 1] if asked else rungs
    kept = []
    for target in reversed(rungs):
        if not held(target):
            kept += ['no %s on this processor' % target] * (target == asked)
            continue
        why = builds(target)
        if not why:
            return target, '; '.join(kept)
        kept.append('%s on this processor, and its compiler builds none for it (%s)' % (target, why))
    return '', '; '.join(kept)


def main(argv=None):
    """`isa=` and the target the cores are built for, a line for GitHub's output file - none where that is the
    processor's family, built as its compiler reads it; the machine, the set, and what kept a wider one from it, said."""
    from tools.cores import build
    from tools.dev import machine_detector
    words = sys.argv[1:] if argv is None else list(argv)
    if len(words) > 1:
        print('usage: metal.py [ISA]      # a target asked; none: the widest the processor runs', file=sys.stderr)
        return 2
    machine = arithmetic.machine()
    here = '%s %s, %s' % (machine, platform.system(), machine_detector.processor())
    try:
        built, kept = resolved(''.join(words), machine, beneath(), build.held, builds)
    except ValueError as fault:
        print('::error::%s: %s' % (here, fault), file=sys.stderr)
        return 1
    widest = built or BASE.get(kind(machine), "its compiler's own")
    print('::notice::%s: %s: the cores built for %s' % (here, kept, widest) if kept else
          '%s: the cores built for %s, the widest it runs' % (here, widest), file=sys.stderr)
    print('isa=%s' % built)
    return 0


if __name__ == '__main__':
    sys.exit(main())
