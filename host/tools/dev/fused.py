"""A draw that parts between machines: a generator's own `uniform`, found in what a commit stages.

    python tools/dev/fused.py            # every one in host/, a line each

numpy's Generator.uniform is `low + (high - low) * r` in C, fused into one rounding by its macOS arm64 build
(`machine.sown`): a seeded draw of it parts in its last bit there, and with it every digest and every run laid on
the draw. `sown.uniform(rng, low, high, size)` gives one set of bits everywhere; the standard library's module
function `random.uniform` is Python's own two operations and stays.
"""
import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402

#: The method a generator's fused draw goes by, and the receivers whose `uniform` is exact: the module that lays
#: the draw on every machine, and the standard library's own.
DRAW, EXACT = 'uniform', ('sown', 'random')


def found(path, text):
    """[(path, line, the receiver's words)] of each `<receiver>.uniform(...)` in the Python `text` whose receiver is
    none of EXACT; none where the text does not parse."""
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    return [(path, node.lineno, ast.unparse(node.func.value)) for node in ast.walk(tree)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == DRAW
            and ast.unparse(node.func.value) not in EXACT]


def finds(items):
    """`found` over `items`, (path, text) each, their Python files alone."""
    return [hit for path, text in items if path.endswith('.py') for hit in found(path, text)]


def main():
    hits = []
    for folder, _folders, files in os.walk(HOST):
        for name in files:
            if name.endswith('.py'):
                path = os.path.join(folder, name)
                with open(path, encoding='utf-8') as f:
                    hits += found(os.path.relpath(path, os.path.dirname(HOST)).replace(os.sep, '/'), f.read())
    for hit in hits:
        print('%s:%d %s.uniform' % hit)
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
