#!/usr/bin/env python3
"""xterm.js, VS Code's terminal, headless in a process of its own: found, fetched, written to, asked.

    python -X utf8 tools/dev/xterm_js.py    # the packages fetched where VS Code is not installed; what runs xterm.js said

    runtime()                       # VS Code's own program and packages where it is installed, else node and PINNED's
    fetched()                       # PINNED's packages from their registry into KEPT, each held to its digest
    Xterm(size, answer, runtime)    # .write(bytes), .resize(size), .seen() the screen, .held(cells, size) a frame's
                                    # own cells against it (tools/dev/xterm_read.js)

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
import re
import shutil
import subprocess
import sys
import tarfile
import threading
import urllib.request

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO  # noqa: E402
from tools.dev.job_limit import bounded  # noqa: E402

#: xterm.js' packages pinned, a row each: the variable a job's inputs name it by, the sha256 of its registry's
#: archive, the file inside that names it, the archive (.github/inputs.sh reads the same table for the gate's jobs).
PINNED = os.path.join(REPO, '.github', 'xterm.txt')
#: A package's name and version in its archive's address; the folder all of an archive lies in.
NAMED, PACKED = re.compile(r'https://[^/]+/(.+)/-/[^/]+?-(\d[^/]*)\.tgz$'), 'package/'
#: The file that names a package, at its folder's top.
NAMES = 'package.json'
#: Where fetched packages are kept, as node looks them up; how long a fetch and xterm.js' answer may take, s - an
#: answer by hand, in a relay's job what is left of its limit (`job_limit.bounded`).
KEPT, FETCH_S, SEEN_S = os.path.join(REPO, '.cache', 'xterm', 'node_modules'), 120, 60
#: The script that lays xterm.js and takes the steps.
SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'xterm_read.js')
#: From the folder over VS Code's `code` launcher: its own program, which runs a script as node does where
#: AS_NODE is set, and its packed packages - on Windows, on Linux, in a Mac's bundle.
PROGRAMS = ('Code.exe', 'code', os.path.join('..', '..', 'MacOS', 'Electron'), os.path.join('..', '..', 'MacOS', 'Code'))
ASARS = (os.path.join('*', 'resources', 'app', 'node_modules.asar'), os.path.join('resources', 'app', 'node_modules.asar'),
         'node_modules.asar')
AS_NODE = 'ELECTRON_RUN_AS_NODE'

#: What runs xterm.js: the program, its two packages' folders (the terminal's, Unicode 11's), what its environment
#: is told, and which it is in words.
Runtime = collections.namedtuple('Runtime', 'program packages env what')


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
    held = tuple(os.path.join(asars[0], *name.split('/')) for _variable, name, *_rest in packages())
    return Runtime(programs[0], held, {AS_NODE: '1'}, "VS Code's own xterm.js (%s)" % top)


def packages():
    """PINNED's rows: [(the variable, the package's name, its version, its sha256, its archive's address)]."""
    with open(PINNED, encoding='utf-8') as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith('#')]
    return [(tool.upper(), *found.groups(), digest, source) for tool, digest, _program, source in rows
            if (found := NAMED.fullmatch(source))]


def _noded():
    """node on PATH with the packages as a Runtime - where a job's inputs name them (the gate's), else kept in KEPT
    (`fetched`); None where node or a package is not there."""
    node, pinned = shutil.which('node'), packages()
    named = [os.path.dirname(os.environ.get(variable, '')) for variable, *_rest in pinned]
    kept = [os.path.join(KEPT, *name.split('/')) for _variable, name, *_rest in pinned]
    found = next((folders for folders in (named, kept) if all(os.path.isfile(os.path.join(folder, NAMES))
                                                               for folder in folders)), None)
    if node is None or found is None:
        return None
    return Runtime(node, tuple(found), {}, 'node with %s' % ', '.join('%s %s' % row[1:3] for row in pinned))


def runtime():
    """The Runtime here: VS Code's own, else node on PATH with the pinned packages (`_noded`); None where neither."""
    return _vscode() or _noded()


def fetched():
    """The pinned packages fetched into KEPT, each archive held to its digest before it is unpacked: KEPT."""
    for _variable, name, version, digest, source in packages():
        with urllib.request.urlopen(source, timeout=FETCH_S) as served:
            data = served.read()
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
        self._run = subprocess.Popen([runtime.program, SCRIPT, *runtime.packages, *map(str, size)], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, env=dict(os.environ, **runtime.env))
        self._seen: queue.Queue = queue.Queue()
        self._hearer = threading.Thread(target=self._hear, args=(answer,), name='xterm-js', daemon=True)
        self._hearer.start()

    def _hear(self, answer):
        """xterm.js' lines till its side closes: an answer handed on, a screen or a frame held kept for `seen`, `held`."""
        assert self._run.stdout is not None
        for line in self._run.stdout:
            told = json.loads(line)
            if 'reply' in told:
                answer(base64.b64decode(told['reply']).decode('utf-8'))
            else:
                self._seen.put(told)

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

    def _told(self, what, seconds=None):
        """xterm.js' answer `what`, waited for `seconds`, what is left to wait (`bounded`) where none are given; none in
        them raised, saying so."""
        bound = bounded(SEEN_S) if seconds is None else seconds
        try:
            return self._seen.get(timeout=bound)[what]
        except queue.Empty:
            raise RuntimeError('xterm.js told no screen in the %.0f s waited' % bound) from None

    def seen(self, seconds=None):
        """The screen once all written before is parsed: {'buffer', 'modes', 'kitty', 'size', 'lines', 'edge', 'widths',
        'normal'} - the normal screen's lines kept and the cursor's place among them, shown or not; `seconds`:
        `_told`'s."""
        self._step({'seen': 1})
        return self._told('seen', seconds)

    def held(self, cells, size):
        """A frame's own cells (`terminal.ui.tty_cells.model`'s bytes, its `size`) held against the screen once all
        written before is parsed: {'size', 'window', 'stale', 'erased', 'looks'}, each of the last three (how many cells,
        the first three told)."""
        self._step({'cells': base64.b64encode(cells).decode('ascii'), 'size': list(size)})
        return self._told('held')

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
