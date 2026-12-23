"""A clock that steps on one system: time.monotonic in the stand-in, found in what a commit stages.

    python tools/dev/stepped.py          # every one in host/coaxial/simulated/, a line each

time.monotonic steps 15.6 ms on Windows before Python 3.13. The stand-in (`coaxial.simulated`) moves its parts on
by the wall's time between two looks, and a suite waits 10 ms between them: both looks fell within one step, the
part moved by no time, and its check went red on a Windows runner some runs and not others - a keepalive's edges
(`simulated.power`), then the STO chain's charge pump (`simulated.sto`, two runs in sixteen on arm64 Windows).
time.perf_counter steps under a microsecond on every system and measures the same interval.
"""
import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402

#: The stand-in's folder, from the repository's root, and the clock that steps there with the module that holds it.
STAND_IN, MODULE, CLOCK = 'host/coaxial/simulated/', 'time', 'monotonic'


def found(path, text):
    """[(path, line)] of each `time.monotonic` read or bound in the stand-in's Python `text`, and each `monotonic`
    imported from time there; none for a path outside the stand-in, a file that is not Python or a text that does
    not parse."""
    if not (path.replace(os.sep, '/').startswith(STAND_IN) and path.endswith('.py')):
        return []
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    read = [node.lineno for node in ast.walk(tree) if isinstance(node, ast.Attribute) and node.attr == CLOCK
            and isinstance(node.value, ast.Name) and node.value.id == MODULE]
    brought = [node.lineno for node in ast.walk(tree) if isinstance(node, ast.ImportFrom) and node.module == MODULE
               and any(alias.name == CLOCK for alias in node.names)]
    return sorted({(path, line) for line in read + brought})


def main():
    root, hits = os.path.dirname(HOST), []
    for folder, _folders, files in os.walk(os.path.join(root, *STAND_IN.strip('/').split('/'))):
        for name in sorted(files):
            path = os.path.join(folder, name)
            if name.endswith('.py'):
                with open(path, encoding='utf-8') as f:
                    hits += found(os.path.relpath(path, root).replace(os.sep, '/'), f.read())
    for hit in hits:
        print('%s:%d time.monotonic' % hit)
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
