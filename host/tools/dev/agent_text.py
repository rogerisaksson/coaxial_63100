#!/usr/bin/env python3
"""What an agent is told in words, held to a size, to the tree, and to what no module says of itself.

    python -X utf8 host/tools/dev/agent_text.py         # each text's tokens and its faults; 1 on any

An agent reads CLAUDE.md with every request it makes, so what stands there is what no check, type or tool can hold
(docs/findings/agent_text.md: measured). Three faults: a text past its BUDGET; a file, a tool or a tool's flag it names that
the tree does not hold; a row of an architecture page that says again what its module says of itself, in its docstrings and
comments: `docs/structure.py FOLDER` prints the first of them as they stand now, the module holds the rest.
"""
import ast
import io
import os
import re
import sys
import tokenize

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import readme, token_budget

#: The texts told an agent with every request, and the tokens they may take: a text six times as long did no better
#: (docs/findings/agent_text.md).
TOLD, BUDGET = ('CLAUDE.md', 'AGENTS.md'), 1500
#: The architecture's pages; a table's row there, its first cell a module's path or name.
PAGES, ROW = 'docs/architecture/', re.compile(r'\|\s*`?([\w/.]+)`?\s*\|(.*)\|\s*$')
#: The share of a row's words its module's docstrings and comments say too, from which the row says nothing of its own - set
#: beside another module than its own one row in fifty comes that far; a word that counts; a number; a comment of C's.
AGAIN, WORD, NUMBER, NOTE = 0.8, re.compile(r'[a-z]{4,}'), re.compile(r'(?<![\w.])\d+(?:\.\d+)?'), re.compile(r'/\*.*?\*/|//[^\n]*', re.S)
#: What holds a docstring; the sources a row may name.
DOCUMENTED, SOURCES = (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef), ('.py', '.c', '.h')


def _flags(tree, text):
    """[(tool, flag)] `text` tells of that neither the tool nor a module beside it names."""
    found = []
    for path, rest in re.findall(r'`(?:python -X utf8 )?([\w/]+\.py)((?: +[^`]+)?)`', text):
        if path not in tree.paths:
            found.append((path, 'no such file'))
            continue
        beside = ''.join(tree.read(p) for p in tree.under(path.rsplit('/', 1)[0] + '/', '.py') if '/tests/' not in p)
        found += [(path, flag) for flag in re.findall(r'--[\w-]+', rest) if "'%s'" % flag not in beside]
    return found


def unheld(tree, text):
    """What `text` names that the tree does not hold: a path, a tool, a tool's flag."""
    words, _examples = readme.named_in(text)
    return readme.unheld_paths(tree, words) + ['%s takes no %s' % row for row in _flags(tree, text)]


def _said(path, text):
    """The words the module `text` at `path` says of itself: every docstring and comment."""
    if not path.endswith('.py'):
        return set(WORD.findall(' '.join(NOTE.findall(text)).lower()))
    said = [ast.get_docstring(node) or '' for node in ast.walk(ast.parse(text)) if isinstance(node, DOCUMENTED)]
    said += [token.string for token in tokenize.generate_tokens(io.StringIO(text).readline) if token.type == tokenize.COMMENT]
    return set(WORD.findall(' '.join(said).lower()))


def _module(paths, name):
    """The path in `paths` of the module a row names `name`, None where it names none."""
    ends = [name] if name.endswith(SOURCES) else [name + '.py']
    return next((path for path in paths for end in ends if path in (end, 'host/' + end) or path.endswith('/' + end)), None)


def repeated(tree):
    """[(page, line, module)] of the architecture pages' rows that say again what their modules say of themselves: their words,
    and no number the module has not."""
    paths, told, found = [path for path in tree.paths if path.endswith(SOURCES)], {}, []
    for page in tree.under(PAGES, '.md'):
        for n, line in enumerate(tree.read(page).split('\n'), 1):
            row = ROW.match(line)
            path = _module(paths, row.group(1)) if row else None
            said = set(WORD.findall(row.group(2).lower())) if row and path else set()
            if not (row and path and said):
                continue
            if path not in told:
                text = tree.read(path)
                told[path] = _said(path, text), set(NUMBER.findall(text))
            words, numbers = told[path]
            if len(said & words) >= AGAIN * len(said) and set(NUMBER.findall(row.group(2))) <= numbers:
                found.append((page, n, path))
    return found


def faults(tree=None):
    """Every fault of the agent's texts, told."""
    tree = tree or readme.Tree()
    out = []
    for path in TOLD:
        text = tree.read(path)
        tokens = token_budget.tokens(os.path.join(tree.root, path))
        out += ['%s: %d tokens, %d at most - what a check can hold is a check\'s (tools/dev/commit_rules.py)' % (path, tokens, BUDGET)] * (tokens > BUDGET)
        out += ['%s: %s' % (path, fault) for fault in unheld(tree, text)]
    return out + ['%s:%d says again what %s says of itself - drop the row, docs/structure.py prints it' % row for row in repeated(tree)]


def main():
    tree = readme.Tree()
    for path in TOLD:
        print('%-10s %5d tokens of %d' % (path, token_budget.tokens(os.path.join(tree.root, path)), BUDGET))
    found = faults(tree)
    print('\n'.join(found) if found else 'no fault')
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
