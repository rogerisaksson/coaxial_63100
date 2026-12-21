"""Per-language symbol extractors (`SYMBOLS`, `_py`) for `tools.dev.atlas_tree`."""
import ast
import csv
import re

from tools.dev import host_map, target_map

#: Top-level Lisp definition matcher (`defun`, `defmacro`, `defvar`, etc.).
DEF = re.compile(r'^\(\s*(def[\w-]+)\s+([^\s()]+)', re.M)


def _line(text, at):
    return text.count('\n', 0, at) + 1


def py_symbols(tree):
    """A module's public defs and classes, a class's public methods by its name."""
    out, owner = [], ''
    for indent, node in host_map.public(tree):
        owner = owner if indent else node.name
        name = owner + '.' + node.name if indent else node.name
        signature = (owner + '.' if indent else '') + host_map.signature(node)
        out.append((name, signature, host_map.brief(ast.get_docstring(node)), node.lineno))
    return out


def _h(text):
    """A header's prototypes."""
    out = []
    for proto in target_map.prototypes(text):
        name = re.search(r'(\w+)\s*\(', proto)
        at = name and re.search(r'\b%s\s*\(' % name.group(1), text)
        if name:
            out.append((name.group(1), proto, '', _line(text, at.start()) if at else 0))
    return out


def _c(text):
    """A C file's public functions, and the commands its rows and device cases hand out."""
    out = [(m.group(1), '%s "%s" -> %s' % m.groups(), '', _line(text, m.start()))
           for m in target_map.ROW.finditer(text)]
    out += [('%s.%s' % m.group(1, 2), '%s.%s -> %s' % m.groups(), '', _line(text, m.start()))
            for m in target_map.CASE.finditer(text)]
    return out + [(m.group(1), ' '.join(m.group(0)[:-1].split()), '', _line(text, m.start()))
                  for m in target_map.DEFINITION.finditer(text) if not m.group(0).startswith('static')]


def _lisp(text):
    """A text's top-level definitions."""
    return [(m.group(2), '(%s %s' % m.groups(), '', _line(text, m.start())) for m in DEF.finditer(text)]


def _md(text):
    """A document's headings to the third level, its fenced code passed over."""
    out, fenced = [], False
    for n, line in enumerate(text.splitlines(), 1):
        fenced ^= line.lstrip().startswith('```')
        m = None if fenced else re.match(r'(#{1,3})\s+(.+?)\s*#*$', line)
        if m:
            out.append((m.group(2), line.strip(), '', n))
    return out


def _asc(text):
    """A schematic's parts: each symbol's instance name, its value, its model."""
    parts = []
    for n, line in enumerate(text.splitlines(), 1):
        word = line.split()
        if word[:1] == ['SYMBOL']:
            parts.append([word[1] if len(word) > 1 else '', '', '', n])
        elif parts and word[:2] == ['SYMATTR', 'InstName']:
            parts[-1][1] = ' '.join(word[2:])
        elif parts and word[:2] == ['SYMATTR', 'Value']:
            parts[-1][2] = ' '.join(word[2:])
    return [(name, (name + ' ' + value).strip(), model, n) for model, name, value, n in parts if name]


def _csv(text):
    """A table's rows by their first cell, read below the first row that heads three columns or more."""
    out, headed = [], False
    for n, row in enumerate(csv.reader(text.splitlines()), 1):
        first = row[0].strip() if row else ''
        if headed and first:
            out.append((first, first, '', n))
        headed = headed or sum(bool(c.strip()) for c in row) >= 3
    return out


def _words(pattern):
    found = re.compile(pattern, re.M)
    return lambda text: [(m.group(1), m.group(0).strip(), '', _line(text, m.start()))
                         for m in found.finditer(text)]


#: A kind's symbols from its text (a module's from its tree, in `build`).
SYMBOLS = {'.h': _h, '.c': _c, '.lisp': _lisp, '.md': _md, '.asc': _asc, '.csv': _csv,
           '.ps1': _words(r'^\s*[Ff]unction\s+([\w-]+)'),
           '.cs': _words(r'^\s*(?:(?:public|internal|private|sealed|static|partial|abstract)\s+)*'
                         r'(?:class|struct|interface|enum)\s+(\w+)')}
