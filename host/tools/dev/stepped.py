"""A clock that steps on one system: time.monotonic or time.time in the stand-in or rig, in a commit.

    python tools/dev/stepped.py          # every one in host/coaxial/simulated/ and host/machine/rig/, a line each

time.monotonic and time.time step 15.6 ms on Windows before Python 3.13. The stand-in (`coaxial.simulated`) moves
its parts on by the wall's time between two looks, and a suite waits 10 ms between them, or 1 ms: both looks fell
within one step, the part moved by no time, and its check went red on a Windows runner some runs and not others -
a keepalive's edges (`simulated.power`), then the STO chain's charge pump (`simulated.sto`, two runs in sixteen on
arm64 Windows). The rig (`machine.rig`) timed its passes, waits, paced parts, cycles and battery by the same
clock: a 40 ms pass read 31 or 47 ms there. time.perf_counter steps under a microsecond on every system and
measures the same interval; neither reads another clock, none of their times being handed on as the wall's.
"""
import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402

#: The stand-in's folder and the rig's, from the repository's root; the module whose clocks step, and those that do.
FOLDERS, MODULE, CLOCKS = ('host/coaxial/simulated/', 'host/machine/rig/'), 'time', ('monotonic', 'time')


def found(path, text):
    """[(path, line, clock)] of each of CLOCKS read or bound as `time.<clock>` in Python `text` of FOLDERS, and
    each imported from time there; none for a path outside them, a file that is not Python or a text that does
    not parse."""
    if not (path.replace(os.sep, '/').startswith(FOLDERS) and path.endswith('.py')):
        return []
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    read = [(node.lineno, node.attr) for node in ast.walk(tree) if isinstance(node, ast.Attribute)
            and node.attr in CLOCKS and isinstance(node.value, ast.Name) and node.value.id == MODULE]
    brought = [(node.lineno, alias.name) for node in ast.walk(tree)
               if isinstance(node, ast.ImportFrom) and node.module == MODULE
               for alias in node.names if alias.name in CLOCKS]
    return sorted({(path, line, clock) for line, clock in read + brought})


def main():
    root, hits = os.path.dirname(HOST), []
    walks = (os.walk(os.path.join(root, *held.strip('/').split('/'))) for held in FOLDERS)
    for folder, _folders, files in (step for walk in walks for step in walk):
        for name in sorted(files):
            path = os.path.join(folder, name)
            if name.endswith('.py'):
                with open(path, encoding='utf-8') as f:
                    hits += found(os.path.relpath(path, root).replace(os.sep, '/'), f.read())
    for hit in hits:
        print('%s:%d time.%s' % hit)
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
