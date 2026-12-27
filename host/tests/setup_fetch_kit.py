"""The python setup fetches, held on copies of the shells' own part served an archive of words here."""
import hashlib
import http.server
import io
import os
import re
import shutil
import ssl
import sys
import tarfile
import tempfile
import threading
import time
import urllib.error

from setup_page_kit import ANSWER_S, WINDOW
from tools import REPO
from tools.dev import pythons
from tools.dev.typed_at import Typed
from tools.setup import fetched

#: The python the shells fetch where a test serves it: a script that runs whatever it is asked, and says it is there.
STAND_IN = '#!/bin/sh\ncase "$*" in *page.py*) echo "STAGE TWO $*" ;; esac\nexit 0\n'
#: Pythons no machine has, so that setup finds none that fits.
UNHEARD = "PYTHONS: ${{ inputs.pythons || '3.98 3.99' }}\n"
#: The rows of setup/python.txt: what each system and processor is served.
ROWS = {('Linux', 'x86_64'), ('Linux', 'aarch64'), ('Darwin', 'arm64'), ('Darwin', 'x86_64'), ('Windows', 'AMD64')}
#: What the archive holds beside the script, bytes, so that half of it is half the bar.
BALLAST = 1 << 21


def _rows(path):
    """The rows of the python.txt at `path`, in their fields."""
    with open(path, encoding='utf-8') as f:
        return [line.split() for line in f if not line.startswith('#')]


def test_the_python_setup_fetches_is_one_ci_runs(report):
    """setup/python.txt: one version, one CI runs, for each system's processors, its bytes pinned; the workflow and the
    containers are driven by its rows and hold no address of their own."""
    rows = _rows(os.path.join(REPO, 'setup', 'python.txt'))
    versions = {found.group(1) for row in rows if (found := re.search(r'python-(\d+\.\d+)\.\d+', row[4]))}
    patches = {re.sub(r'.*python-(\d+\.\d+\.\d+).*', r'\1', row[4]) for row in rows}
    report.check('one version, and CI runs it', len(patches) == 1 and versions <= {'%d.%d' % v for v in pythons.gate()}, patches)
    report.check('every system and processor CI tries, each its bytes and their sum', {tuple(row[:2]) for row in rows} == ROWS and all(
        len(row) == 5 and int(row[2]) > BALLAST and re.fullmatch('[0-9a-f]{64}', row[3]) for row in rows), rows)
    for path in ('.github/workflows/setup.yml', 'host/tools/dev/linux_fresh.py'):
        with open(os.path.join(REPO, path), encoding='utf-8') as f:
            text = f.read()
        report.check('%s reads it' % path, 'python.txt' in text and 'python-build-standalone' not in text)


def test_a_server_windows_has_not_met_is_asked_by_windows_first(report):
    """`fetched.unrooted`, `REACHES`: a certificate no authority of the store holds is a new Windows' fault alone -
    Windows asks the address itself and the file is fetched then; any other fault is the fetch's own."""
    refused = urllib.error.URLError(ssl.SSLCertVerificationError(1, 'unable to get local issuer certificate'))
    report.check("on Windows a certificate held to no authority is the store's lack; on another system the server's",
                 fetched.unrooted(refused, 'win32') and not fetched.unrooted(refused, 'linux'))
    report.check('a server that does not answer, a disk that is full: no question of authorities',
                 not fetched.unrooted(urllib.error.URLError(TimeoutError('timed out')), 'win32')
                 and not fetched.unrooted(OSError('disk full'), 'win32'))
    report.check("Windows is asked by its own program, a file's head wherever it is sent on to, nothing kept",
                 fetched.REACHES[0] == 'curl.exe' and {'--head', '--location'} <= set(fetched.REACHES)
                 and fetched.REACHES[-1] == os.devnull, fetched.REACHES)


class _Served(http.server.BaseHTTPRequestHandler):
    """The archive, its first half at once, the rest when the test lets it."""
    body, go = b'', threading.Event()

    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Length', str(len(self.body)))
        self.end_headers()
        half = len(self.body) // 2
        try:
            self.wfile.write(self.body[:half])
            self.wfile.flush()
            self.go.wait(ANSWER_S)
            self.wfile.write(self.body[half:])
        except OSError:                                 # stopped midway by whom it was sent to
            pass

    def log_message(self, *_args):                      # its own lines, not this suite's
        pass


def _archived():
    """The archive of STAND_IN as the shells take one, and BALLAST."""
    held = io.BytesIO()
    with tarfile.open(fileobj=held, mode='w:gz') as packed:
        for name, body, mode in (('python/bin/python3', STAND_IN.encode(), 0o755), ('python/ballast', os.urandom(BALLAST), 0o644)):
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(body), mode
            packed.addfile(info, io.BytesIO(body))
    return held.getvalue()


def _tree(top, port, digest):
    """What the shells' part of setup takes of a checkout laid in the new folder `top`, its python served here."""
    os.mkdir(top)
    for name in ('setup.sh', 'setup.ps1'):
        shutil.copy(os.path.join(REPO, name), top)
    shutil.copytree(os.path.join(REPO, 'setup'), os.path.join(top, 'setup'))
    os.makedirs(os.path.join(top, '.github', 'workflows'))
    with open(os.path.join(top, '.github', 'workflows', 'gate.yml'), 'w', encoding='utf-8') as f:
        f.write(UNHEARD)
    path = os.path.join(top, 'setup', 'python.txt')
    rows = _rows(path)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.writelines('%s %s %d %s http://127.0.0.1:%d/python\n' % (*row[:2], len(_Served.body), digest, port) for row in rows)


def _opened(top, env=None):
    """The install page as its launcher opens it in the tree `top`, on a terminal of its own, INSTALL chosen."""
    words = (('powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', os.path.join(top, 'setup.ps1'), '-Page')
             if os.name == 'nt' else ('bash', os.path.join(top, 'setup.sh'), '--page'))
    run = Typed(words, top, WINDOW, env)
    run.until(('INSTALL',), ANSWER_S)
    time.sleep(0.5)                                     # the shell at its keyboard
    run.type('i')
    return run


def _kept(top):
    """What is under the tree's .cache/setup, its logs apart."""
    folder = os.path.join(top, '.cache', 'setup')
    return [name for name in os.listdir(folder) if not name.endswith('.log')] if os.path.isdir(folder) else []


def test_a_python_is_fetched_under_the_shells_own_panel(report):
    """Where no python fits: the box, INSTALL, the panel with its bar as far as the bytes are, then the page on the
    python fetched; Q midway and bytes that are not its sum's leave nothing behind, and Enter tries again."""
    _Served.body = _archived()
    digest = hashlib.sha256(_Served.body).hexdigest()
    with http.server.ThreadingHTTPServer(('127.0.0.1', 0), _Served) as server, tempfile.TemporaryDirectory() as top:
        threading.Thread(target=server.serve_forever, name='served', daemon=True).start()
        try:
            _stopped_midway(report, os.path.join(top, 'stopped'), server.server_port, digest)
            _wrong_bytes(report, os.path.join(top, 'wrong'), server.server_port)
            if os.name != 'nt':                         # no program of words is an .exe: CI's new machines go on
                _gone_on(report, os.path.join(top, 'whole'), server.server_port, digest)
        finally:
            _Served.go.set()
            server.shutdown()


def _given_back(run):
    """Whether the page gave the terminal back after the last it drew: the cursor shown, and the shell's own screen - by
    the escape that leaves the page's, or, where the pseudoconsole passed on neither that one nor the one that asked for
    the page's (Windows 10's own), by every row of the window wiped."""
    wrote = run.said()
    after = wrote[wrote.rfind(b' MB'):]
    screen = b'\x1b[?1049l' in after if b'\x1b[?1049h' in wrote else after.count(b'\x1b[K') >= WINDOW[1]
    return screen and b'\x1b[?25h' in after


def _stopped_midway(report, top, port, digest):
    """Half the archive here, then Q."""
    _Served.go.clear()
    _tree(top, port, digest)
    run = _opened(top)
    try:
        half = run.until((' 49%', ' 50%'), ANSWER_S)
        shown = run.shown()
        run.type('q')
        code = run.ended(ANSWER_S)
    finally:
        _Served.go.set()
        run.close()
    report.check('half the bytes here: the bar says half, and how many of how many', half is not None
                 and re.search(r'1\.0 OF 2\.\d MB', shown), shown[-300:])
    told = (code, _kept(top), _given_back(run))
    report.check('Q midway: left, no part of it kept, the terminal given back', told == (1, [], True), told)


def _wrong_bytes(report, top, port):
    """The archive whole, its sum another's: Enter, then Q."""
    _tree(top, port, '0' * 64)
    run = _opened(top)
    try:
        first = run.until(('NOT THE BYTES',), ANSWER_S)
        time.sleep(0.5)
        began = len(run.wrote)
        run.type('\r')
        again = run.until(('NOT THE BYTES',), ANSWER_S, began)
        time.sleep(0.5)
        run.type('q')
        code = run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('bytes that are not its sum\'s: said in the panel, tried again at Enter, left at Q with nothing kept',
                 (first, again, code, _kept(top)) == ('NOT THE BYTES', 'NOT THE BYTES', 1, []), (first, again, code, _kept(top)))


def _gone_on(report, top, port, digest):
    """The archive whole and its own: the page on its python, fetched by a curl that says whether it has the keyboard."""
    _tree(top, port, digest)
    own = os.path.join(top, 'own')
    os.mkdir(own)
    with open(os.path.join(own, 'curl'), 'w', encoding='utf-8') as f:
        f.write('#!/bin/sh\n[ -t 0 ] && touch "%s/typed at"\nexec "%s" "$@"\n' % (own, shutil.which('curl')))
    os.chmod(os.path.join(own, 'curl'), 0o755)
    run = _opened(top, dict(os.environ, PATH=own + os.pathsep + os.environ['PATH']))
    try:
        came = run.until(('STAGE TWO',), ANSWER_S)
        code = run.ended(ANSWER_S)
    finally:
        run.close()
    text = run.shown()
    report.check('whole: the page goes on by it, the yes given already, and the screen never given back between',
                 (came, code) == ('STAGE TWO', 0) and '--go' in text and b'\x1b[?1049l' not in run.wrote, text[-300:])
    report.check('what fetches it has not the keyboard, which is the panel\'s', os.listdir(own) == ['curl'], os.listdir(own))
    report.check('it is kept, by its sum, and no part beside it', _kept(top) == ['python-' + digest[:12]], _kept(top))
    path = os.path.join(top, '.github', 'workflows', 'gate.yml')
    with open(path, 'w', encoding='utf-8') as f:        # a python that fits has come to the machine since
        f.write(UNHEARD.replace('3.98 3.99', '3.%d 3.%d' % ((sys.version_info[1],) * 2)))
    run = Typed(('bash', os.path.join(top, 'setup.sh'), '--page'), top, WINDOW)
    try:
        came = run.until(('STAGE TWO',), ANSWER_S)
    finally:
        run.close()
    report.check('found again before any the machine has come to have, no yes asked', came == 'STAGE TWO' and '--go' not in run.shown(),
                 run.shown()[-300:])
