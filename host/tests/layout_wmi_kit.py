"""No module the robot's processes load asks Windows' WMI through `platform` (test_layout)."""
import ast
import glob
import io
import os

#: What `platform` tells of the system, the host's name and its processor. On Windows each is a query of WMI (Python's
#: `_wmi`), run on a thread of its own that reads and writes in its asker's stack; the asker waits 100 ms for it and goes
#: on. Asked by a builds' thread that had ended by then, that stack was gone and the process died as it ended: 0xC0000005
#: at `_wmi+0x1650`, 83 of 240 runs of test_ballistic bound to a core of an arm64 Windows runner, and its gate red.
ASKS = frozenset(('machine', 'node', 'platform', 'processor', 'release', 'system', 'uname', 'version', 'win32_ver'))
#: The host's folders whose modules those processes load. The machine is `arithmetic.machine()`, the host `build_claimed.HOST`.
LOADED = ('coaxial', 'machine', 'terminal', 'tools/cores', 'tools/emu', 'tools/render', 'tools/sim')


def _asked(tree):
    """[(line, name)] of what the module `tree` asks `platform` of ASKS, by whatever name it has the module."""
    names, out = set(), []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names |= {a.asname or a.name for a in node.names if a.name == 'platform'}
        elif isinstance(node, ast.ImportFrom) and node.module == 'platform':
            out += [(node.lineno, a.name) for a in node.names if a.name in ASKS]
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id in names and node.attr in ASKS:
            out.append((node.lineno, node.attr))
    return out


def asks(host):
    """['path:line name'] of LOADED's modules under `host` that ask `platform` for one of ASKS."""
    out = []
    for path in sorted(p for d in LOADED for p in glob.glob(os.path.join(host, *d.split('/'), '**', '*.py'), recursive=True)):
        with io.open(path, encoding='utf-8') as fh:
            text = fh.read()
        if 'platform' in text:
            out += ['%s:%d %s' % (os.path.relpath(path, host).replace(os.sep, '/'), line, name)
                    for line, name in _asked(ast.parse(text))]
    return out


def test_no_module_asks_windows_wmi(r):
    """No module the robot's processes load asks `platform` for the system, the host's name or its processor: Python's WMI
    thread outlived its asker's and took the process down."""
    asked = asks(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    r.check('no module of the robot asks platform for what Windows asks WMI for', not asked, '; '.join(asked[:4]))
