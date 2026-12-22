#!/usr/bin/env python3
"""xterm.js, VS Code's terminal, headless in a process of its own: found, fetched, written to, asked.

    python -X utf8 tools/dev/xterm_js.py    # PACKAGES fetched where VS Code is not installed; what runs xterm.js said

    runtime()                       # VS Code's own program and packages where it is installed, else node and PACKAGES
    fetched()                       # PACKAGES from their registry into KEPT, each held to its digest
    Xterm(size, answer, runtime)    # .write(bytes), .resize(size), .seen() the screen (tools/dev/xterm_read.js)

Standard library alone.
"""
import base64
import collections
import glob
import hashlib
import io
import json
import os
import queue
import shutil
import subprocess
import sys
import tarfile
import threading
import urllib.request

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO  # noqa: E402

#: xterm.js' packages as VS Code 1.151 ships them: the name, the version, the sha256 of its registry's archive.
PACKAGES = (
    ('@xterm/headless', '6.1.0-beta.335', '95f419af6589ed966f5e9028dcbfd5620a4dd4ab0bbaeed0b7bbd24a4f3841c2'),
    ('@xterm/addon-unicode11', '0.10.0-beta.331', '11525311046b1836ef7bddbbdf77c18ef92ee41ef600047f4d0895a8ed6c5cbd'),
)
#: A package's archive at its registry, by its name, its name's last part and its version; the folder all lie in there.
REGISTRY, PACKED = 'https://registry.npmjs.org/%s/-/%s-%s.tgz', 'package/'
#: Where fetched packages are kept, as node looks them up; how long a fetch and xterm.js' answer may take, s.
KEPT, FETCH_S, SEEN_S = os.path.join(REPO, '.cache', 'xterm', 'node_modules'), 120, 60
#: The script that lays xterm.js and takes the steps.
SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'xterm_read.js')
#: From the folder over VS Code's `code` launcher: its own program, which runs a script as node does where
#: AS_NODE is set, and its packed packages - on Windows, on Linux, in a Mac's bundle.
PROGRAMS = ('Code.exe', 'code', os.path.join('..', '..', 'MacOS', 'Electron'), os.path.join('..', '..', 'MacOS', 'Code'))
ASARS = (os.path.join('*', 'resources', 'app', 'node_modules.asar'), os.path.join('resources', 'app', 'node_modules.asar'),
         'node_modules.asar')
AS_NODE = 'ELECTRON_RUN_AS_NODE'

#: What runs xterm.js: the program, the folder of its packages, what its environment is told, and which it is in words.
Runtime = collections.namedtuple('Runtime', 'program modules env what')


def _vscode():
    """VS Code's own program and packages as a Runtime; None where no `code` is on PATH or its files are not found."""
    launcher = shutil.which('code')
    if launcher is None:
        return None
    top = os.path.dirname(os.path.dirname(os.path.realpath(launcher)))
    programs = [path for name in PROGRAMS if os.path.isfile(path := os.path.normpath(os.path.join(top, name)))]
    asars = [path for name in ASARS for path in sorted(glob.glob(os.path.join(top, name)), key=os.path.getmtime)[-1:]]
    if not programs or not asars:
        return None
    return Runtime(programs[0], asars[0], {AS_NODE: '1'}, "VS Code's own xterm.js (%s)" % top)


def runtime():
    """The Runtime here: VS Code's own, else node on PATH with PACKAGES kept (`fetched`); None where neither."""
    found = _vscode()
    node = shutil.which('node')
    if found is None and node and all(os.path.isdir(os.path.join(KEPT, *name.split('/'))) for name, _v, _d in PACKAGES):
        found = Runtime(node, KEPT, {}, 'node with %s' % ', '.join('%s %s' % (name, version) for name, version, _d in PACKAGES))
    return found


def fetched():
    """PACKAGES fetched into KEPT, each archive held to its digest before it is unpacked: KEPT."""
    for name, version, digest in PACKAGES:
        with urllib.request.urlopen(REGISTRY % (name, name.rsplit('/', 1)[-1], version), timeout=FETCH_S) as source:
            data = source.read()
        if hashlib.sha256(data).hexdigest() != digest:
            raise SystemExit('xterm_js: %s %s: not the bytes its registry gave before' % (name, version))
        into = os.path.join(KEPT, *name.split('/'))
        shutil.rmtree(into, ignore_errors=True)
        with tarfile.open(fileobj=io.BytesIO(data), mode='r:gz') as archive:
            for member in archive.getmembers():
                if member.isfile() and member.name.startswith(PACKED):
                    member.name = member.name[len(PACKED):]
                    archive.extract(member, into, filter='data')
    return KEPT


class Xterm:
    """xterm.js of `size` (columns, rows) run by `runtime`: a program's bytes written to it, what it answers the
    program handed to `answer` as text, its screen asked for by `seen`."""

    def __init__(self, size, answer, runtime):
        self._run = subprocess.Popen([runtime.program, SCRIPT, runtime.modules, *map(str, size)], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, env=dict(os.environ, **runtime.env))
        self._seen: queue.Queue = queue.Queue()
        self._hearer = threading.Thread(target=self._hear, args=(answer,), name='xterm-js', daemon=True)
        self._hearer.start()

    def _hear(self, answer):
        """xterm.js' lines till its side closes: an answer handed on, a screen kept for `seen`."""
        assert self._run.stdout is not None
        for line in self._run.stdout:
            told = json.loads(line)
            if 'reply' in told:
                answer(base64.b64decode(told['reply']).decode('utf-8'))
            else:
                self._seen.put(told['seen'])

    def _step(self, step):
        assert self._run.stdin is not None
        self._run.stdin.write(json.dumps(step).encode('ascii') + b'\n')
        self._run.stdin.flush()

    def write(self, data):
        """`data`, a program's bytes, written to the terminal."""
        self._step({'w': base64.b64encode(data).decode('ascii')})

    def resize(self, size):
        """The terminal's window made `size`."""
        self._step({'size': list(size)})

    def seen(self):
        """The screen once all written before is parsed: {'buffer', 'modes', 'kitty', 'size', 'lines', 'edge', 'widths'}."""
        self._step({'seen': 1})
        return self._seen.get(timeout=SEEN_S)

    def close(self):
        """xterm.js ended: at its input's end by itself, killed where it does not."""
        assert self._run.stdin is not None and self._run.stdout is not None
        self._run.stdin.close()
        try:
            self._run.wait(timeout=SEEN_S)
        except subprocess.TimeoutExpired:
            self._run.kill()
            self._run.wait()
        self._hearer.join(timeout=SEEN_S)
        self._run.stdout.close()


def main():
    if runtime() is None and shutil.which('node'):
        fetched()
    found = runtime()
    print('xterm_js: ' + (found.what if found else 'no xterm.js here: neither VS Code nor node on PATH'))
    return 0 if found else 1


if __name__ == '__main__':
    sys.exit(main())
