#!/usr/bin/env python3
"""A string declared once: a literal two modules declare at their top is one thing with two homes.

    python -X utf8 tools/dev/once.py               # every literal two of the tree's modules declare, file:line
    python -X utf8 tools/dev/once.py FILE ...      # each these files declare that another module declares too

A module-level string constant - `NAME = 'literal'`, a name of an unpacked tuple, an annotated one - names a
thing: a URL's scheme, a host, an escape, a model's tag, a build. The same literal declared by a second module
is that thing with a second home, the two free to drift apart; the second imports the name from the module
owning the meaning instead, the lowest layer that does (`declared`). A character alone - a glyph, a mark -
names no thing of its own and is passed by. APART holds the literals two modules declare apart, each with the
reason. The pre-commit hook stops a staged module declaring one again (`finds`); test_depends holds the tree
(`twice`). Generated files are not read.
"""
import ast
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev.module_names import UNDER
from tools.dev.named import asked, generated

#: The shortest literal that names a thing: a character alone is a glyph or a mark.
LEAST = 2
#: A page's title: its HEADLINE, read as a literal off the page's file (terminal/views/atlas/apps.py,
#: tools/dev/readme.py), and the TITLE its view draws; the view importing its page would close a loop over the
#: page's `run`, which imports the view.
_TITLE = "a page's HEADLINE, read off the file as a literal, and the TITLE of the view the page's run imports"
_PAGES = {'AIRCRAFT XE AEROBATICS': 'aerobat', 'SYSTEM ATLAS': 'atlas', 'HELICOPTER 3D FLYING': 'helicopter',
          'HUMANOID': 'humanoid', 'ORNITHOPTER DUNE FLYING': 'ornithopter'}
_EARLY = ("the install page's and the report's own, drawn and said before the packages the other module imports are laid")
#: {literal: (the modules declaring it apart, why)}: a third module declaring one is found all the same.
APART = {
    'README.md': (('host/tools/dev/readme.py', 'host/tools/notebooks/current.py'),
                  "two files of one name: the tree's README, the notebooks' index beside the papers"),
    'robot': (('host/terminal/pages/humanoid.py', 'host/tools/sim/pace.py'),
              "the robot among the machines compiled: the humanoid page's COMPILED, light for the front page, and "
              "the compile's own (warmed.MACHINES); neither may import the other at its top"),
    'later': (('host/tools/setup/said.py', 'host/coaxial/devices/answers.py'),
              "two words alike: a setup report's row kind for what a shared step leaves optional, and the firmware "
              "question's answer that keeps the boards as they are, run by the host that matches them"),
    'gynoid_mesomorph_medium_coax': (
        ('host/machine/body/mechatronics.py', 'host/tools/render/face_calibration.py'),
        "the head's build, put in the environment before the body's specs are read: their module reads it at import"),
    **{text: (('host/tools/setup/%s.py' % early, late), _EARLY) for text, early, late in (
        ('\x1b[?2026h', 'console', 'host/terminal/ui/tty_out.py'), ('\x1b[?2026l', 'console', 'host/terminal/ui/tty_out.py'),
        ('\x1b[0m', 'console', 'host/machine/rig/ansi.py'), ('\u280b\u2819\u2839\u2838\u283c\u2834\u2826\u2827\u2807\u280f',
                                                           'pictures', 'host/terminal/ui/recorder.py'),
        ('done', 'said', 'host/tools/sim/warmed.py'))},
    **{title: (('host/terminal/pages/%s.py' % page, 'host/terminal/views/show_%s.py' % page), _TITLE)
       for title, page in _PAGES.items()},
    'QUAD 3D FLYING': (('host/terminal/pages/quad.py', 'host/terminal/views/show_heliquad.py'), _TITLE),
}


def _bound(node):
    """[(target, value)] a module-top statement binds: an assignment's names, alone or unpacked from a tuple of as
    many, or an annotated one's."""
    if isinstance(node, ast.AnnAssign):
        return [] if node.value is None else [(node.target, node.value)]
    if not isinstance(node, ast.Assign):
        return []
    pairs = []
    for target in node.targets:
        if isinstance(target, ast.Name):
            pairs.append((target, node.value))
        elif isinstance(target, ast.Tuple) and isinstance(node.value, ast.Tuple) \
                and len(target.elts) == len(node.value.elts):
            pairs += zip(target.elts, node.value.elts)
    return pairs


def _named_string(target, value):
    """(literal, name) where `target` is a name, no dunder, bound to a string of LEAST characters or more; else None."""
    if isinstance(target, ast.Name) and not target.id.startswith('__') and isinstance(value, ast.Constant) \
            and isinstance(value.value, str) and len(value.value) >= LEAST:
        return value.value, target.id
    return None


def declared(text):
    """[(literal, name, line)] of the module-level string constants `text` declares: each name an assignment at
    the module's top binds to a string, alone, unpacked from a tuple or annotated; dunders passed by."""
    try:
        body = ast.parse(text).body
    except (SyntaxError, ValueError):
        return []
    return [(got[0], got[1], node.lineno) for node in body for target, value in _bound(node)
            if (got := _named_string(target, value)) is not None]


def _needle(literal):
    """The longest run of `literal` its source spells as written - no escape, no quote -; '' where none."""
    runs = ''.join(c if c.isprintable() and c not in '\\\'"' else '\n' for c in literal).split('\n')
    return max(runs, key=len)


def _kept(literal, paths):
    """Whether APART holds `literal` for every module of `paths`."""
    return literal in APART and set(paths) <= set(APART[literal][0])


def read(paths=None):
    """{path: text} of the tree's tracked Python under host/, or of those given; generated files left out."""
    if paths is None:
        listed = subprocess.run(('git', '-C', REPO, 'ls-files', UNDER), capture_output=True, text=True,
                                encoding='utf-8').stdout.split('\n')
        paths = [p for p in listed if p.endswith('.py')]
    texts = {}
    for path in paths:
        full = os.path.join(REPO, path)
        if not os.path.isfile(full):
            continue
        with open(full, encoding='utf-8', errors='replace') as f:
            text = f.read()
        if not generated(text):
            texts[path] = text
    return texts


def twice(texts):
    """[(literal, [(path, name, line)])] of each literal two of `texts`' modules declare, APART's passed by."""
    seen = {}
    for path, text in sorted(texts.items()):
        for literal, name, line in declared(text):
            seen.setdefault(literal, []).append((path, name, line))
    return [(literal, where) for literal, where in sorted(seen.items())
            if len({p for p, _n, _l in where}) > 1 and not _kept(literal, {p for p, _n, _l in where})]


def _homes(staged, mine, needles):
    """{literal: [(path, name, line)]} of the tree's modules but `staged` that spell one of `needles`, and `mine`."""
    homes = {}
    others = [(path, declared(text)) for path, text in read().items()
              if path not in staged and ('' in needles or any(n in text for n in needles))]
    for path, got in others + list(mine.items()):
        for literal, name, line in got:
            homes.setdefault(literal, []).append((path, name, line))
    return homes


def finds(items):
    """[(path, line, name, literal, elsewhere)] of each constant the (path, text) given - a commit's staged
    texts - declare that another module declares too: the tree's other modules read where they spell it."""
    staged = {p: t for p, t in items if p.startswith(UNDER) and p.endswith('.py') and not generated(t)}
    mine = {p: declared(t) for p, t in staged.items()}
    needles = {_needle(literal) for got in mine.values() for literal, _n, _l in got}
    homes = _homes(staged, mine, needles) if needles else {}
    return [hit for path, got in sorted(mine.items()) for hit in _hits(path, got, homes)]


def _hits(path, got, homes):
    """[(path, line, name, literal, elsewhere)] of `path`'s constants `got` another module of `homes` declares too."""
    out = []
    for literal, name, line in got:
        there = [w for w in homes[literal] if w[0] != path]
        if there and not _kept(literal, {path} | {p for p, _n, _l in there}):
            out.append((path, line, name, literal, '%s:%d %s' % (there[0][0], there[0][2], there[0][1])))
    return out


def main(argv):
    """Print each literal declared twice - in the tree, or by the files given and another module -, file:line;
    exit 1 on any."""
    if argv:
        found = finds(sorted(read(asked(argv)).items()))
        for path, line, name, literal, there in found:
            print('%s:%d: %s = %r, as %s' % (path, line, name, literal, there))
    else:
        found = twice(read())
        for literal, where in found:
            print('%r: %s' % (literal, ', '.join('%s:%d %s' % (p, n, name) for p, name, n in where)))
    print('%d string constants declared twice' % len(found))
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
