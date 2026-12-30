#!/usr/bin/env python3
"""Machines named, not "it": sentences opening on It or Its; an it in EXPLICIT prose or SHOWN text.

    python -X utf8 tools/dev/named.py               # every such sentence in the tree, file:line
    python -X utf8 tools/dev/named.py FILE ...      # in these files alone

Prose is a comment, a docstring or other string, a Markdown paragraph, list item, heading or table
cell (`regions`); a sentence ends at a stop before a space or at a blank line (`sentences`). A
sentence that opens on It or Its leaves its reader to guess the thing; the robot, the quad, the
helicopter, the ornithopter, the aerobat or whatever else it speaks of is named instead (CLAUDE.md,
rule 8). An EXPLICIT file holds no it in any prose; a file under SHOWN none in a string - the words
the terminal shows: a loader's strips and lines, a page's texts, a key's line, a flag's help (the
user's ask). The pre-commit hook stops a staged text on either (`finds`). Generated files and the
vendor's code are not read.
"""
import ast
import bisect
import io
import os
import re
import subprocess
import sys
import tokenize

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import within
from tools.dev.token_budget import GENERATED

#: The suffixes whose comments open on a hash; Python and Markdown are parsed apart.
HASHED = ('.toml', '.yml', '.yaml', '.ps1', '.sh', '.cmake')
#: The suffixes read: C's and C#'s comments alike, Lisp's comments and strings.
READ = ('.py', '.md', '.c', '.h', '.cs', '.lisp') + HASHED
#: Paths never read: the vendor's code and its generated HAL.
SKIPPED = ('drivers/', 'cmake/', 'core/')
#: The files whose prose names its thing every time, never "it": the loader's, the user's ask - each
#: it, its, it's and itself in them a find wherever it stands.
EXPLICIT = ('host/terminal/loader.py',)
#: Where each string is words the terminal shows, naming the thing every time, never "it": the
#: terminal's own, and the boot's beside its loaders - the robot's world, eyes and cores, the boards'
#: images, the rig's bootloader (the user's ask, after "BOARD 4 OF 4 ON ITS BUS").
SHOWN = ('host/terminal/', 'host/machine/process/page.py', 'host/machine/eyes/instances.py',
         'host/tools/cores/quick.py', 'host/tools/cores/libm_quick.py', 'host/tools/target/current.py',
         'host/coaxial/rig.py')
#: The pronoun anywhere in a sentence, any case: a quote closing a string straight after the word
#: is no letter of a longer one ('...loads it'), an apostrophe before a letter is (it's, it'll).
PRONOUN = re.compile(r"(?<![A-Za-z'])(it|its|it's|itself)(?![A-Za-z]|'[A-Za-z])", re.I)
#: What opens a sentence on the pronoun: marks and brackets before It or Its.
OPENS = re.compile(r"\s*[(\[\"'*_~-]*(It|Its|It's)(?![A-Za-z])")
#: A machine told as a woman, any case; a quoted word is the word itself.
PERSON = re.compile(r"(?<![A-Za-z'\"`])(she|her|hers|herself)(?![A-Za-z\"`]|'[A-Za-z])", re.I)
#: A stop before a space, or a blank line.
STOP = re.compile(r"[.!?][\"')\]]*(?=\s)|\n[ \t]*\n")
#: Words a stop follows inside a sentence.
ABBREVIATIONS = {'e.g', 'i.e', 'etc', 'vs', 'cf', 'approx', 'incl', 'resp', 'viz', 'al'}
_QUOTES = re.compile(r'(?<![A-Za-z0-9])[rRbBuUfFtT]{0,2}(?:"""|\'\'\'|"|\')')
#: Each kind's marks, blanked before its sentences are read: comment marks, quotes, list marks.
MARKS = {
    'comment': re.compile(r'^[ \t]*#[:!]?', re.M),
    'doc': _QUOTES,
    'string': _QUOTES,
    'cblock': re.compile(r'/\*+!?<?|\*+/|^[ \t]*\*+', re.M),
    'cline': re.compile(r'^[ \t]*//[/!]?<?', re.M),
    'lcomment': re.compile(r'^[ \t]*;+', re.M),
    'ldoc': re.compile(r'"'),
    'para': re.compile(r'^[ \t]*>?', re.M),
    'item': re.compile(r'^[ \t]*(?:[-*+]|\d+[.)])[ \t]+|^[ \t]*>', re.M),
    'heading': re.compile(r'^[ \t]*#+'),
    'cell': re.compile(r'^$'),
}
#: Inline code, a word of its own; a link's target, no words.
CODE, TARGET = re.compile(r'`[^`\n]*`'), re.compile(r'\]\([^)\s]*\)')
_C = re.compile(r'"(?:[^"\\\n]|\\.)*"|\'(?:[^\'\\\n]|\\.)*\'|/\*.*?\*/|//[^\n]*', re.S)
_LISP = re.compile(r'#\\.|"(?:[^"\\]|\\.)*"|;[^\n]*', re.S)
_HASH = re.compile(r'"(?:[^"\\\n]|\\.)*"|\'[^\'\n]*\'|#[^\n]*')
_ITEM = re.compile(r'\s*(?:[-*+]|\d+[.)])\s+')
_LINK = re.compile(r'\s*\[[^\]]+\]:\s')


def generated(text):
    """Whether a tool writes the file: its first line says so (token_budget.GENERATED)."""
    return GENERATED in text.split('\n', 1)[0]


def rows(text):
    """Each line's first character's offset."""
    return [0] + [m.end() for m in re.finditer('\n', text)]


def _alone(text, start, end):
    """Whether [start, end) stands alone on its lines: nothing but blanks before or after it."""
    head, tail = text.rfind('\n', 0, start) + 1, text.find('\n', end)
    return not text[head:start].strip() and not text[end:len(text) if tail < 0 else tail].strip()


def _blocked(found, text, kind, start, end, mark):
    """A comment joined to the block above it when both stand alone, on consecutive lines, at one
    column, under one mark; else a region of its own, flowing only if it stands alone."""
    alone = _alone(text, start, end)
    key = (start - text.rfind('\n', 0, start) - 1, mark)
    last = found[-1] if found else None
    if alone and last and last[0] == kind and last[3] and last[4] == key and \
            text.count('\n', last[2], start) == 1:
        last[2] = end
    else:
        found.append([kind, start, end, alone, key])


def _documented(tree):
    """{(line, column): whether it is the module's} of each docstring of `tree`."""
    return {(n.body[0].lineno, n.body[0].col_offset): isinstance(n, ast.Module)
            for n in ast.walk(tree)
            if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef))
            and n.body and isinstance(n.body[0], ast.Expr)
            and isinstance(n.body[0].value, ast.Constant) and isinstance(n.body[0].value.value, str)}


def _strings(tokens):
    """[[its first token, its last, its start, its end]] of each string of `tokens`, one in braces told whole."""
    opening = {getattr(tokenize, name, -1) for name in ('FSTRING_START', 'TSTRING_START')}
    closing = {getattr(tokenize, name, -1) for name in ('FSTRING_END', 'TSTRING_END')}
    pieces, depth, begun = [], 0, (0, (1, 0))
    for i, t in enumerate(tokens):
        if t.type in opening:
            begun = (i, t.start) if depth == 0 else begun
            depth += 1
        elif t.type in closing:
            depth -= 1
            pieces += [[begun[0], i, begun[1], t.end]] if depth == 0 else []
        elif depth == 0 and t.type == tokenize.STRING:
            pieces.append([i, i, t.start, t.end])
    return pieces


def _joined(pieces, tokens):
    """`pieces` (`_strings`) with those Python joins - nothing but line ends between them - told as one."""
    runs = []
    for first, last, start, end in pieces:
        if runs and all(tokens[k].type == tokenize.NL for k in range(runs[-1][1] + 1, first)):
            runs[-1][1], runs[-1][3] = last, end
        else:
            runs.append([first, last, start, end])
    return runs


def _python(text):
    """Python's prose: comment blocks, docstrings and strings, as [kind, start, end, flows, key]."""
    try:
        tokens = list(tokenize.generate_tokens(io.StringIO(text).readline))
        tree = ast.parse(text)
    except (SyntaxError, tokenize.TokenError, ValueError):
        return []
    at, docs, found, depth = rows(text), _documented(tree), [], 0
    braced = {getattr(tokenize, kind + '_' + name, -1): step for kind in ('FSTRING', 'TSTRING')
              for name, step in (('START', 1), ('END', -1))}
    for t in tokens:
        depth += braced.get(t.type, 0)
        if depth == 0 and t.type == tokenize.COMMENT and not t.string.startswith('#!'):
            start = at[t.start[0] - 1] + t.start[1]
            _blocked(found, text, 'comment', start, start + len(t.string), t.string[:2] == '#:')
    for _first, _last, start, end in _joined(_strings(tokens), tokens):
        kind = 'doc' if start in docs else 'string'
        found.append([kind, at[start[0] - 1] + start[1], at[end[0] - 1] + end[1], kind == 'doc',
                      docs.get(start, False)])
    return found


def _c(text):
    """C's and C#'s comments: blocks and runs of line comments, as [kind, start, end, flows, key]."""
    found = []
    for m in _C.finditer(text):
        if m.group().startswith('/*'):
            found.append(['cblock', m.start(), m.end(), _alone(text, m.start(), m.end()), None])
        elif m.group().startswith('//'):
            _blocked(found, text, 'cline', m.start(), m.end(), m.group()[:3])
    return found


def _lisp(text):
    """Lisp's comments and strings, as [kind, start, end, flows, key]."""
    found = []
    for m in _LISP.finditer(text):
        if m.group().startswith('"'):
            found.append(['ldoc', m.start(), m.end(), True, None])
        elif m.group().startswith(';'):
            marks = len(m.group()) - len(m.group().lstrip(';'))
            _blocked(found, text, 'lcomment', m.start(), m.end(), marks)
    return found


def _hashed(text):
    """A configuration's or a script's comments, as [kind, start, end, flows, key]."""
    found = []
    for m in _HASH.finditer(text):
        if m.group().startswith('#'):
            _blocked(found, text, 'comment', m.start(), m.end(), False)
    return found


def _line_of(line, fence):
    """What a line of Markdown is, inside a `fence` (its mark) or None: the fence's own, code, blank, a heading, a table's
    row, a list's item, or text."""
    stripped, fenced = line.strip(), re.match(r'\s*(```|~~~)', line)
    if fence:
        return 'shuts' if stripped.startswith(fence) else 'code'
    if fenced:
        return 'opens'
    if not stripped or _LINK.match(line):
        return 'blank'
    return {'#': 'heading', '|': 'cells'}.get(stripped[0], 'item' if _ITEM.match(line) else 'text')


def _markdown(text):
    """Markdown's prose: paragraphs and list items flowing, headings and table cells not."""
    found, at, fence, was = [], rows(text), None, 'blank'
    for start, line in zip(at, text.split('\n')):
        kind, end = _line_of(line, fence), start + len(line)
        if kind == 'opens':
            fence = line.lstrip()[:3]
        elif kind == 'heading':
            found.append(['heading', start, end, False, None])
        elif kind == 'cells':
            found += [['cell', start + c.start(), start + c.end(), False, None] for c in re.finditer(r'[^|]+', line)]
        elif kind == 'text' and was in ('text', 'item'):
            found[-1][2] = end
        elif kind in ('text', 'item'):
            found.append(['item' if kind == 'item' else 'para', start, end, True, None])
        fence = None if kind == 'shuts' else fence
        was = kind
    return found


def regions(path, text):
    """The file's prose, in order: [kind, start, end, flows, key] - a comment's key its (column,
    mark), a docstring's whether it is the module's."""
    suffix = os.path.splitext(path)[1]
    parse = {'.py': _python, '.md': _markdown, '.c': _c, '.h': _c, '.cs': _c, '.lisp': _lisp}
    found = parse.get(suffix, _hashed if suffix in HASHED else lambda _text: [])(text)
    return sorted(found, key=lambda region: region[1])


def masked(text, region):
    """The region's text with its marks blanked, inline code a word of x and links' targets blank:
    as long as the region, so its offsets hold."""
    blank = lambda m: ' ' * len(m.group())
    chunk = MARKS[region[0]].sub(blank, text[region[1]:region[2]])
    return TARGET.sub(blank, CODE.sub(lambda m: 'x' * len(m.group()), chunk))


def sentences(clean):
    """(start, end) of each sentence in a region's masked text: ended by a stop before a space,
    an abbreviation's excepted, or by a blank line."""
    found, start = [], 0
    for m in STOP.finditer(clean):
        word = re.search(r'([A-Za-z.]+)$', clean[:m.start()]) if m.group()[0] == '.' else None
        if word and word.group(1).lower().strip('.') in ABBREVIATIONS:
            continue
        found.append((start, m.end()))
        start = m.end()
    return found + [(start, len(clean))]


def opened(path, text):
    """[(offset, sentence)] of each sentence in the file's prose that opens on It or Its."""
    found = []
    for region in regions(path, text):
        clean = masked(text, region)
        for start, end in sentences(clean):
            m = OPENS.match(clean, start, end)
            if m:
                found.append((region[1] + m.start(1), ' '.join(clean[start:end].split())))
    return found


def pronouns(path, text):
    """[(offset, word)] of each it, its, it's or itself in the prose of an EXPLICIT file, or in a
    string of a file under SHOWN; none elsewhere."""
    whole = path in EXPLICIT
    if not (whole or path.startswith(SHOWN)):
        return []
    return [(region[1] + m.start(1), m.group(1)) for region in regions(path, text)
            if whole or region[0] == 'string' for m in PRONOUN.finditer(masked(text, region))]


def finds(items):
    """(sentences, pronouns) in the (path, text) given - the tree's files `read`, or the texts a
    commit stages: [(path, line, sentence)] of each opening on It or Its, [(path, line, word)] of
    each it where the thing is named instead; other suffixes, skipped paths and generated files
    passed by."""
    opens, said = [], []
    for path, text in items:
        if path.endswith(READ) and not path.startswith(SKIPPED) and not generated(text):
            at = rows(text)
            opens += [(path, bisect.bisect_right(at, o), s[:110]) for o, s in opened(path, text)]
            said += [(path, bisect.bisect_right(at, o), w) for o, w in pronouns(path, text)]
    return opens, said


def persons(items):
    """[(path, line, word)] of each `she`, `her`, `hers` or `herself` in the prose of the (path, text) given: a machine is named by its
    noun. Files `finds` passes by are passed by."""
    return [(path, bisect.bisect_right(rows(text), region[1] + m.start(1)), m.group(1)) for path, text in items
            if path.endswith(READ) and not path.startswith(SKIPPED) and not generated(text)
            for region in regions(path, text) for m in PERSON.finditer(masked(text, region))]


def read(paths=None):
    """{path: text} of the files read - the tree's tracked ones, or those given - generated files,
    skipped paths and other suffixes left out."""
    if paths is None:
        listed = subprocess.run(('git', '-C', REPO, 'ls-files'), capture_output=True, text=True,
                                encoding='utf-8').stdout.split('\n')
        paths = [p for p in listed if p.endswith(READ) and not p.startswith(SKIPPED)]
    texts = {}
    for path in paths:
        with open(os.path.join(REPO, path), encoding='utf-8', errors='replace', newline='') as f:
            text = f.read()
        if not generated(text):
            texts[path] = text
    return texts


def asked(argv, root=REPO, paths=os.path):
    """The files a command line `argv` names, each from `root`: whole where it lies outside it - read all the same,
    and no file of the tree's by its name. `paths`: the system's rules, this one's unless told."""
    return [within.named(p, root, paths) for p in argv]


def main(argv):
    """Print each sentence opening on It or Its, and each pronoun in an EXPLICIT file's prose or a
    SHOWN file's strings, as file:line; exit 1 on any."""
    paths = asked(argv) or None
    opens, said = finds(sorted(read(paths).items()))
    for path, line, sentence in opens:
        print('%s:%d: %s' % (path, line, sentence))
    for path, line, word in said:
        print('%s:%d: "%s" where the thing is named' % (path, line, word))
    print('%d sentences open on It or Its; %d pronouns where the thing is named' % (len(opens), len(said)))
    return 1 if opens or said else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
