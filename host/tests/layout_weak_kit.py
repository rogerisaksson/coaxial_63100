"""No own C source makes a definition weak: a build lists one source a function (test_layout)."""
import glob
import io
import os
import re

from tools.dev.leak_audit import C_DIRS

#: A definition made weak - GNU's attribute, a vendor's macro of it, the pragma - and a source's comments. GNU ld for
#: an arm64 Windows lands a call to a weak default its offset in the caller's section past the default's entry: 239 of
#: fakeboard.dll's 3010 calls did, the fake board's 148 stand-ins weak then; native:// now lists board/src's drivers
#: where the fake board lists their stand-ins (fake_drivers.c).
WEAK = re.compile(r'__attribute__\s*\(\((?:[^()]|\([^()]*\))*\b(?:__)?weak(?:__)?\b|\b__(?:weak|WEAK)\b'
                  r'|#\s*pragma\s+weak\b')
COMMENT = re.compile(r'/\*.*?\*/|//[^\n]*', re.S)


def weak(repo):
    """['path'] of the own C sources under `repo` (leak_audit.C_DIRS) that make a definition weak."""
    out = []
    for d in C_DIRS:
        for path in glob.glob(os.path.join(repo, d, '**', '*.[ch]'), recursive=True):
            with io.open(path, encoding='utf-8', errors='replace') as fh:
                if WEAK.search(COMMENT.sub('', fh.read())):
                    out.append(os.path.relpath(path, repo).replace(os.sep, '/'))
    return sorted(out)
