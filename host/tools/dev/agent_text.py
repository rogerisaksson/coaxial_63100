#!/usr/bin/env python3
"""What an agent is told in words, held to a size, to the tree, and to what no module says of itself.

    python -X utf8 host/tools/dev/agent_text.py         # each text's tokens and its faults; 1 on any

An agent reads CLAUDE.md with every request it makes, so what stands there is what no check, type or tool can hold
(docs/findings/agent_text.md: measured). Three faults: a text past its BUDGET; a file, a tool or a tool's flag it names that
the tree does not hold; a row of an architecture page that says again what its module's docstring says, which
`docs/structure.py FOLDER` prints as it stands now.
"""
import ast
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import readme, token_budget

#: The texts told an agent with every request, and the tokens they may take: a text six times as long did no better
#: (docs/findings/agent_text.md).
TOLD, BUDGET = ('CLAUDE.md', 'AGENTS.md'), 1500
#: The architecture's pages; a table's row there, its first cell a module's path or name.
PAGES, ROW = 'docs/architecture/', re.compile(r'\|\s*`?([\w/.]+)`?\s*\|(.*)\|\s*$')
#: The share of a row's words its module's docstring says too, from which it says nothing of its own; a word that counts.
AGAIN, WORD = 0.75, re.compile(r'[a-z]{4,}')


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


def _told_of(tree):
    """{a module's path from host/, without its suffix: the words of its docstring}."""
    told = {}
    for path in tree.under('host/', '.py'):
        try:
            told[path[len('host/'):-len('.py')]] = set(WORD.findall((ast.get_docstring(ast.parse(tree.read(path))) or '').lower()))
        except SyntaxError:
            continue
    return told


def repeated(tree):
    """[(page, line, module)] of the architecture pages' rows that say again what their modules say of themselves."""
    told, found = _told_of(tree), []
    for page in tree.under(PAGES, '.md'):
        for n, line in enumerate(tree.read(page).split('\n'), 1):
            row = ROW.match(line)
            named = row and next((m for m in told if m == row.group(1) or m.endswith('/' + row.group(1))), None)
            said = set(WORD.findall(row.group(2).lower())) if row and named else set()
            if said and len(said & told[named]) > AGAIN * len(said):
                found.append((page, n, named))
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
