"""Own C compiled as each build here compiles it, its warnings told: the cores' and the firmware's.

    lines = c_warned.found(paths)      # each warning a line, its builds named; a source not compiled told

A header is compiled by its own includers. A host build (tools/dev/misra_builds.py's: the boards' and the cores' on
this desk, and at its AVX) compiles a source under the warnings tools/cores/build.py puts on the cores (FLAGS); a
firmware build under those its toolchain and CMakeLists put on every file (misra_builds.warned), and the source's
own. None is allowed: tools/dev/lint.py tells each line as a finding, and so a source no build here compiles, one a
compiler refused, and the vendor's.
"""
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

from tools import REPO
from tools.dev import misra, misra_builds, within

#: A compiler's line naming a warning, and one naming a refusal.
WARNING, ERROR = 'warning:', 'error:'
#: The tree's folder as a compiler names a file in it: a finding names the file from the tree.
TREE = REPO.replace('\\', '/') + '/'


def _flags(b, source, tree=TREE):
    """The flags build `b` compiles `source` under, its warnings first: the cores' on a host build, the firmware's
    on its own."""
    from tools.cores import build
    warns = build.FLAGS + build.UNALIGNED if b.platform == 'native' else misra_builds.warned()
    first = [x for d in b.defines if d.startswith('--include=') for x in ('-include', tree + d[len('--include='):])]
    told = ['-D' + d for d in b.defines if not d.startswith('--')]
    incs = [x for i in b.includes for x in ('-I', i if os.path.isabs(i) else tree + i)]
    return warns + list(b.flags) + (b.options or {}).get(source, []) + first + told + incs


def _tree(line, tree=TREE):
    """A compiler's `line`, the files in the tree named from the tree."""
    return re.sub('^' + re.escape(tree), '', line.strip().replace('\\', '/'), flags=re.I)


def _compiled(b, source, scratch, tree=TREE):
    """(build `b`'s name, `source`, the warnings its compile said, the line it refused on or '') of `source`
    compiled to an object as `b` compiles it."""
    obj = os.path.join(scratch, '%s_%s.o' % (b.name.replace('@', '_'), source.replace('/', '_')))
    done = subprocess.run([b.cc, '-c', '-o', obj] + _flags(b, source, tree) + [tree + source], capture_output=True,
                          text=True, encoding='utf-8', errors='replace')
    said = [_tree(line, tree) for line in done.stderr.splitlines() if line.strip()]
    refused = next((line for line in reversed(said) if ERROR in line), said[-1] if said else 'nothing said')
    return b.name, source, [line for line in said if WARNING in line], refused if done.returncode else ''


def _sources(asked, root=REPO, index=False):
    """(the own C files of `asked`, their headers' includers each, the sources to compile): the vendor's none."""
    mine = [p for p in asked if misra_builds.own(p)]
    tree = misra_builds.listed(index)
    reached = {h: misra.includers(root, tree, [h]) for h in mine if h.endswith('.h')}
    return mine, reached, {p for p in mine if p.endswith('.c')} | {s for got in reached.values() for s in got}


def _untold(asked, mine, reached, sources, work, strict_uncompiled=True):
    """The lines of what is not compiled: the vendor's, a header no own source includes, a source no build here
    compiles."""
    compiled = {s for _b, s in work}
    missing = ['%s: compiled by no build here - not linted' % s for s in sorted(sources - compiled)] if strict_uncompiled else []
    return (['%s: the vendor\'s (misra_builds.VENDOR) - not compiled here' % p for p in asked if p not in mine]
            + ['%s: included by no own source - not compiled' % h for h, got in reached.items() if not got]
            + missing)


def _said(done):
    """The lines of compiles `done`: each refusal, then each warning once with the builds that said it."""
    warned, refused = {}, []
    for name, source, warnings, why in done:
        for line in warnings:
            warned.setdefault(line, []).append(name)
        refused += ['%s (%s): does not compile - %s' % (source, name, why)] * bool(why)
    return refused + ['%s (%s)' % (line, ', '.join(names)) for line, names in warned.items()]


def found(paths, root=REPO, index=False, strict_uncompiled=True):
    """Each warning of the C files `paths` name - a header by its own includers - compiled as each build here
    compiles them, a line each with its builds; a source no build here compiles, a refusal and the vendor's told."""
    from tools.cores import build
    tree = root.replace('\\', '/') + '/'
    asked = sorted({within.named(p, root) if os.path.isabs(p) else p.replace('\\', '/') for p in paths})
    mine, reached, sources = _sources(asked, root=root, index=index)
    here = [b for b in misra_builds.builds() if b.predefined is None]
    work = [(b, s) for b, built in misra_builds.reads(here, sources) for s in sorted(built)]
    with tempfile.TemporaryDirectory(prefix='c_warned_') as scratch:
        with ThreadPoolExecutor(build.compile_workers(len(work) or 1)) as pool:
            done = list(pool.map(lambda w: _compiled(w[0], w[1], scratch, tree), work))
    return _untold(asked, mine, reached, sources, work, strict_uncompiled=strict_uncompiled) + _said(done)
