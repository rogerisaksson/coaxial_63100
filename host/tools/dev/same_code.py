#!/usr/bin/env python3
"""Whether a change keeps the code its compilers emit: each own source built at a base and now.

    python -X utf8 tools/dev/same_code.py                       # the working tree against HEAD, every own source
    python -X utf8 tools/dev/same_code.py --against origin/main # ... against another base
    python -X utf8 tools/dev/same_code.py --path board/src/board_io.c

A source is compiled as each build that compiles it compiles it (tools/dev/misra_builds.py: the firmware's two
by arm-none-eabi-gcc under the toolchain's flags, the host's by its gcc under FAST), each function and datum in a
section of its own, at the base - its C laid apart out of git - and in the working tree; each object's code (its
disassembly with relocations, function-relative) and data are compared section by section. A change whose code is
the same everywhere is as fast as the one before it, to the instruction: a rule's parenthesis, suffix or brace. One
whose code differs is named, function by function - to be timed (tools/sim/pace.py) or read.
"""
import argparse
import concurrent.futures
import difflib
import io
import os
import re
import subprocess
import sys
import tarfile
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev.misra_builds import builds, listed, own, reads

#: Each function and datum in a section of its own, at both ends: a section is a function's or a datum's.
APART = ['-ffunction-sections', '-fdata-sections']
#: What else a compile reads beside the C, one at both ends: the tree's folder (__FILE__, the prefix mapped onto
#: one name - a longer path shifted every string after it, and each relocation to them) and the moment (__DATE__,
#: __TIME__: the console's banner).
MAPPED, MOMENT = '-ffile-prefix-map=%s=tree', {'SOURCE_DATE_EPOCH': '0'}
#: Where objdump opens a section's disassembly or contents, and a function within it.
SECTION = re.compile(r'^(?:Disassembly of section|Contents of section) (\S+?):?$')
SYMBOL = re.compile(r'^[0-9a-f]+ <(.+)>:$')
#: The number gcc gives a local's name (a static moved into the one function that reads it: FILTERS.2), its
#: clones' (.constprop.0): a name, not code.
NUMBERED = re.compile(r'([A-Za-z_]\w*)\.\d+\b')


def _lay(top, ref):
    """Every C file and header of commit `ref` laid under `top`, as git holds them."""
    names = [p for p in subprocess.run(['git', 'ls-tree', '-r', '--name-only', ref], cwd=REPO, capture_output=True,
                                       text=True, check=True).stdout.split('\n') if p.endswith(('.c', '.h'))]
    held = subprocess.run(['git', 'archive', '--format=tar', ref, '--'] + names, cwd=REPO, capture_output=True,
                          check=True).stdout
    with tarfile.open(fileobj=io.BytesIO(held)) as tar:
        tar.extractall(top, filter='data')


def _objdump(cc):
    return re.sub(r'gcc(\.exe)?$', r'objdump\1', cc, flags=re.I)


def parts(text):
    """{section or function: its lines} of objdump's text: code by function, data by section."""
    out, at = {}, None
    for line in NUMBERED.sub(r'\1', text).split('\n'):
        head = SECTION.match(line) or SYMBOL.match(line)
        if head is not None:
            at = head.group(1)
            out.setdefault(at, [])
        elif at is not None and line.strip():
            out[at].append(line.rstrip())
    return out


def built(b, top, source, out):
    """{section or function: its lines} of `source` in tree `top` compiled as build `b` compiles it, or None
    where it does not compile (the compiler's last words beside)."""
    first = [x for d in b.defines if d.startswith('--include=') for x in ('-include', os.path.join(top, d[10:]))]
    told = ['-D' + d for d in b.defines if not d.startswith('--')]
    incs = [x for i in b.includes for x in ('-I', i if os.path.isabs(i) else os.path.join(top, i))]
    done = subprocess.run([b.cc, '-c', '-o', out] + list(b.flags) + APART + [MAPPED % top] + first + told + incs
                          + [os.path.join(top, source)], capture_output=True, text=True, errors='replace',
                          env=dict(os.environ, **MOMENT))
    if done.returncode:
        return None, done.stderr.strip().split('\n')[-1][:200]
    said = [subprocess.run([_objdump(b.cc), how, out], capture_output=True, text=True, errors='replace').stdout
            for how in ('-dr', '-s')]
    code, data = parts(said[0]), parts(said[1])
    return dict(code, **{k: v for k, v in data.items() if k not in code and not k.startswith('.text')}), ''


def _pair(b, base, now, source, scratch, diff):
    """(build, source, {function or section that differs: its lines before and after where `diff`, else ''});
    {'new': ''} or {'failed: ...': ''} where one end has none."""
    name = '%s_%s' % (b.name, source.replace('/', '_'))
    if not os.path.isfile(os.path.join(base, source)):
        return b.name, source, {'new': ''}
    was, why_was = built(b, base, source, os.path.join(scratch, name + '.was.o'))
    is_, why_is = built(b, now, source, os.path.join(scratch, name + '.is.o'))
    if was is None or is_ is None:
        return b.name, source, {'failed: ' + (why_is or why_was): ''}
    return b.name, source, {k: '\n'.join(difflib.unified_diff(was.get(k, []), is_.get(k, []), lineterm='', n=1))
                            if diff else '' for k in sorted(set(was) | set(is_)) if was.get(k) != is_.get(k)}


#: An instruction's mnemonic in objdump's line; padding (nop, data16) is not counted.
INSTRUCTION = re.compile(r'^\s*[0-9a-f]+:\t[0-9a-f ]+\t(?!nop|data16|xchg\s+%ax,%ax)(\S+)')


def weighed(build, source, what):
    """{function: its instructions before -> after, 'the same instructions, reordered' where only their order
    or registers moved} of the functions `what` names, read off their diff (`--diff`)."""
    out = {}
    for name, told in what.items():
        lines = told.split('\n')[2:] if told else []
        was = sorted(m.group(1) for line in lines if line[:1] in ' -' for m in [INSTRUCTION.match(line[1:])] if m)
        now = sorted(m.group(1) for line in lines if line[:1] in ' +' for m in [INSTRUCTION.match(line[1:])] if m)
        if was or now:
            out[name] = 'the same instructions, reordered' if was == now else '%d -> %d instructions' % (
                len(was), len(now))
    return out


def compared(against='HEAD', paths=None, jobs=None, diff=False):
    """[(build, source, {what differs: its diff where `diff`})] of every own source (`paths` where told) each build
    compiles, at commit `against` and in the working tree."""
    mine = {p for p in listed(False) if own(p)}
    work = [(b, p) for b, srcs in reads([b for b in builds() if b.predefined is None], mine) for p in sorted(srcs)
            if paths is None or p in paths]
    with tempfile.TemporaryDirectory(prefix='same_code_') as scratch:
        base = os.path.join(scratch, 'base')
        _lay(base, against)
        with concurrent.futures.ThreadPoolExecutor(jobs or max(1, (os.cpu_count() or 2) // 2)) as pool:
            return list(pool.map(lambda w: _pair(w[0], base, REPO, w[1], scratch, diff), work))


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--against', default='HEAD', help='the base commit (HEAD)')
    p.add_argument('--path', action='append', help='only these sources')
    p.add_argument('--jobs', type=int, help='sources built at once (half the processors)')
    p.add_argument('--diff', action='store_true', help="each differing function's lines, before and after")
    args = p.parse_args(argv)
    found = compared(args.against, set(args.path) if args.path else None, args.jobs, args.diff)
    moved = [f for f in found if f[2]]
    print('same_code: %d of %d objects the same as at %s' % (len(found) - len(moved), len(found), args.against))
    for build, source, what in moved:
        print('  %-10s %-44s %s' % (build, source, ', '.join(list(what)[:8]) + (' ...' if len(what) > 8 else '')))
        print('\n'.join('      %s: %s' % (k, v) for k, v in sorted(weighed(build, source, what).items())))
        for told in (t for t in what.values() if t):
            print('\n'.join('      ' + line for line in told.split('\n')[2:42]))
    return 1 if moved else 0


if __name__ == '__main__':
    sys.exit(main())
