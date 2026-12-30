#!/usr/bin/env python3
"""What a gate's machine compiled for its own instruction set, compiled for the other its kind has.

    COAXIAL_ISA=avx2 python tools/dev/other_set.py     # after the suites: this job's builds (kept_libs.compiled) for avx512 too

GitHub gives a job of one kind now an x86-64 with AVX-512 and now one without (`tools.dev.metal`), and a suite that met the
other for the first time compiled what the last gate had compiled for the one. Here the machine is the job's own again, its
suites done: each library of its set is built for the other beside it, all processors at it, none loaded. Nothing compiled, or
a kind with one set alone: nothing to do. A build that fails is said and no fault of the gate's: that set's first machine
meets it.
"""
import os
import sys
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The sets one kind of GitHub's machines comes with, each the other's.
OTHER = {'avx2': 'avx512', 'avx512': 'avx2'}


def turned(extra, mine, other):
    """The flags `extra` with the target `mine` in them (`build.TARGETS`) as the target `other` is told; None where they name
    none, a library every machine of the kind shares."""
    at = next((k for k in range(len(extra)) if tuple(extra[k:k + len(mine)]) == tuple(mine)), None)
    return None if at is None else [*extra[:at], *other, *extra[at + len(mine):]]


def main():
    from tools.cores import build, kept_libs
    isa = os.environ.get(build.ISA_VAR, '')
    if isa not in OTHER:
        print('other set: this kind of machine has one alone')
        return 0
    asked = []
    for made in kept_libs.compiled(kept_libs.OUT, 0.0):
        extra = turned(made.extra, build.TARGETS[isa], build.TARGETS[OTHER[isa]])
        if extra is not None and kept_libs.COUNTED not in made.file:
            asked.append((made.sources, made.includes, made.name, extra))

    def laid(ask):
        """One library built for the other set: '' or why not."""
        try:
            build.cached(*ask)
        except (OSError, RuntimeError) as fault:
            return '%s: %s' % (ask[2], str(fault)[-200:])
        return ''
    with ThreadPoolExecutor(build.compile_workers(len(asked))) as pool:
        faults = [why for why in pool.map(laid, asked) if why]
    print('other set: %d of the %d compiled here laid for %s too%s' % (
        len(asked) - len(faults), len(asked), OTHER[isa], ''.join('\n  ' + why for why in faults)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
