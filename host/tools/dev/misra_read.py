"""An own C source read under a build: cppcheck's dump, the MISRA addon on it, a read not whole told.

    exe, addon, version = misra_read.tool()             # cppcheck, its MISRA addon, its version: None each not here
    said, key = misra_read.macros(build)                # the build's compiler's macros, and the build's digest
    source, unread, lines, held = misra_read.one(exe, addon, build, top, source, misra_read.args(build, top, said))

tools/dev/misra.py reads the tree's own C by these, a source at a time, and holds each file to its row.
"""
import collections
import hashlib
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import unrun
from tools.dev.misra_builds import own, rel
from tools.dev.misra_register import held as held_elsewhere, marked

#: The compiler's macros, laid in each tree read; cppcheck's addon under its folder.
PREDEFINED, ADDON = '.predefined.h', ('addons', 'misra.py')

#: What gcc answers or knows itself and -dM never lists: its feature tests, read as gcc reads them - MuJoCo's
#: mjplugin.h meets its #error without them -, and ACLE's SME keywords, read as the attributes they are -
#: `__arm_locally_streaming` was a syntax to cppcheck, and se3's sums read short of their end.
TESTS = ('#define __has_attribute(x) 1\n#define __has_builtin(x) 1\n'
         '#define __arm_streaming\n#define __arm_locally_streaming\n#define __arm_streaming_compatible\n'
         '#define __arm_new(...)\n#define __arm_in(...)\n#define __arm_out(...)\n#define __arm_inout(...)\n'
         '#define __arm_preserves(...)\n')
#: cppcheck's word for a source it could not read whole, by its start: a quoted include not found among them - a
#: header git does not hold read a source near empty, its findings gone.
UNREAD = ('syntax', 'internal', 'preprocessorError', 'unknownMacro', 'cppcheckError', 'noValidConfiguration')
MISSING, SYSTEM = 'missingInclude', 'missingIncludeSystem'     # a quoted include not found; a system one, never read
#: A finding as the addon tells it, and as cppcheck does (`--template`): its file, its line, its rule.
FOUND = re.compile(r'^\[(.+?):(\d+)\] \(\w+\) .*\[misra-c2012-([\d.]+)\]$')
TOLD = re.compile(r'^(.+):(\d+):(\w+)$')
#: The addon's exits on a run it finished, no finding and some; a traceback exits 1 too (`unfinished`).
ADDON_DONE = (0, 1)


def tool():
    """(cppcheck, its MISRA addon, cppcheck's version), each None where it is not here."""
    exe = shutil.which('cppcheck')
    if exe is None:
        return None, None, None
    top = os.path.dirname(os.path.realpath(exe))
    found = [p for p in (os.path.join(top, '..', 'share', 'cppcheck', *ADDON), os.path.join(top, *ADDON),
                         os.path.join('/usr', 'share', 'cppcheck', *ADDON))
             if os.path.isfile(p)]
    said = subprocess.run([exe, '--version'], capture_output=True, text=True).stdout.strip()
    return exe, (os.path.normpath(found[0]) if found else None), said or None


def macros(b):
    """(build `b`'s compiler's own macros, cppcheck's header of them, the build's digest: they, its defines and
    folders, this python)."""
    said = (b.predefined if b.predefined is not None else subprocess.run(
        [b.cc, '-dM', '-E', '-x', 'c'] + list(b.flags) + ['-'], input='', capture_output=True, text=True,
        check=True).stdout) + TESTS
    told = said + repr((b.defines, [i for i in b.includes if not os.path.isabs(i)], b.platform, sys.version_info[:2]))
    return said, '%s %s' % (b.name, hashlib.sha256(told.encode()).hexdigest()[:12])


def args(b, top, said):
    """cppcheck's arguments for build `b` in the tree laid at `top`: its compiler's macros `said` laid as a header
    cppcheck reads first, the headers it includes first, its defines and folders."""
    with open(os.path.join(top, PREDEFINED), 'w', encoding='utf-8', newline='\n') as f:
        f.write(said)
    forced = [os.path.join(top, d[len('--include='):]) for d in b.defines if d.startswith('--include=')]
    defines = [d for d in b.defines if not d.startswith('--')]
    return (['--std=c11', '--platform=' + b.platform, '--include=' + os.path.join(top, PREDEFINED)]
            + ['--include=' + p for p in forced] + ['-D' + d for d in defines]
            + [x for i in b.includes if os.path.isdir(os.path.join(top, i)) for x in ('-I', i)])


def unfinished(source, b, told, said):
    """The faults of a read of `source` under build `b` whose dump `told` or addon run `said` did not finish: none
    found is no finding where cppcheck wrote no dump or the addon raised (a traceback, exit 1 as on a finding)."""
    return (['%s (%s): %s' % (source, b.name, unrun.said('cppcheck --dump', told))] * bool(told.returncode)
            + ['%s (%s): %s' % (source, b.name, unrun.said('the MISRA addon', said))]
            * (said.returncode not in ADDON_DONE or 'Traceback' in said.stderr))


def one(exe, addon, b, top, source, args):
    """(source, faults of a read not whole, {(path, line, rule): n} counted, ... held - HELD) of `source` read
    under build `b`."""
    told = subprocess.run([exe, '--dump', '--quiet', '--enable=missingInclude', '--template={file}:{line}:{id}'] + args
                          + [source], cwd=top,
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = subprocess.run([sys.executable, '-X', 'utf8', addon, os.path.join(top, source + '.dump')],
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    lines, held, unread, texts = collections.Counter(), collections.Counter(), unfinished(source, b, told, said), {}
    for line in (told.stdout + told.stderr).splitlines():
        m = TOLD.match(line.strip())
        if m and m.group(3) == SYSTEM:
            continue
        if m and (m.group(3).startswith(UNREAD) or m.group(3) == MISSING):
            unread.append('%s (%s): %s at %s:%s' % (source, b.name, m.group(3), rel(m.group(1), top), m.group(2)))
        elif m and own(rel(m.group(1), top)):
            lines[(rel(m.group(1), top), int(m.group(2)), m.group(3))] += 1
    for line in (said.stdout + said.stderr).splitlines():
        m = FOUND.match(line.strip())
        if not m:
            continue
        key = (rel(m.group(1), top), int(m.group(2)), m.group(3))
        if held_elsewhere(key, texts, top):
            held[key] += 1
        else:
            lines[marked(key, texts, top)] += 1
    return source, unread, lines, held
