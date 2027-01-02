"""The ollama daemon a bench leans on: what it answers and holds, the tuning it must start with.

    python -X utf8 -m coaxial_ollama.daemon --check      # whether the running daemon has the tuning: exit 0 yes
    python -X utf8 -m coaxial_ollama.daemon --tune       # the tuning into the user's environment, what changed said

The tuning (TUNING) is what a long bench session needs to survive one: no prompt cache, no context checkpoints,
one model and one request at a time. A daemon keeps the environment it was started with - no API changes it -
so the tuning goes both into this process (a daemon started here inherits it) and into the user's environment
(the tray app's at the next login: Windows' HKCU\\Environment; elsewhere the service's own, said not set).
Whether the daemon now running has it: its own words in server.log where that was written since it started
(ollama rotates the file on every start; a daemon started from a console never writes it), else the marker
stamped when the environment was first complete, against the daemon's start. coaxial_ollama.bench and
setup/ollama.ps1 both ask here, the latter by this file's path: the standard library alone, psutil where it is.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime

from machine.rig import links

API = links.OLLAMA
WINDOWS = os.name == 'nt'
#: What the daemon has to be started with for a long bench session to survive one.
TUNING = {'LLAMA_ARG_CACHE_RAM': '0', 'LLAMA_ARG_CTX_CHECKPOINTS': '0', 'OLLAMA_MAX_LOADED_MODELS': '1',
          'OLLAMA_NUM_PARALLEL': '1'}
#: The daemon's processes by name: its tray app, its server and the runner it starts.
NAMES = ('ollama app', 'ollama', 'llama-server')
#: How long a stopped daemon's port takes to let go before one is started again, s; a tag asked between tries, s.
SETTLE_S, RETRY_S = 0.7, 2.0
#: How long one window may take to answer that the environment changed, ms: one that hangs is passed by.
TOLD_MS = 5000
HOME = os.environ.get('LOCALAPPDATA', '') if WINDOWS else os.path.expanduser(os.path.join('~', '.ollama'))
LOG = os.path.join(HOME, 'Ollama', 'server.log') if WINDOWS else os.path.join(HOME, 'logs', 'server.log')
MARKER = os.path.join(HOME, 'Ollama', 'coaxial-tuning.txt') if WINDOWS else os.path.join(HOME, 'coaxial-tuning.txt')


def asked(path, body=None, timeout=10):
    """The daemon's JSON answer at `path`, posted `body` where given; its words raised as RuntimeError where it
    says no - the `error` of its body, where ollama puts the sentence that matters."""
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(API + path, data=data, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as answer:
            return json.loads(answer.read() or b'{}')
    except urllib.error.HTTPError as e:
        try:
            words = json.loads(e.read() or b'{}').get('error') or str(e)
        except ValueError:
            words = str(e)
        raise RuntimeError(words) from None


def tags(tries=1):
    """The daemon's tags (/api/tags), None where nothing answers on its port after `tries`."""
    for i in range(tries):
        try:
            return asked('/api/tags', timeout=5)
        except (OSError, RuntimeError, ValueError):
            if i < tries - 1:
                time.sleep(RETRY_S)
    return None


def resident():
    """What the daemon holds on the card (/api/ps): [] where it says nothing."""
    try:
        return asked('/api/ps').get('models') or []
    except (OSError, RuntimeError, ValueError):
        return []


def unload(model, timeout=60):
    """`model` let go of at once (keep_alive 0)."""
    asked('/api/generate', {'model': model, 'prompt': '', 'keep_alive': 0}, timeout=timeout)


def user_value(name):
    """`name` as the user's environment holds it: Windows' HKCU\\Environment, elsewhere this process's."""
    if not WINDOWS:
        return os.environ.get(name)
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, 'Environment') as key:
            return str(winreg.QueryValueEx(key, name)[0])
    except OSError:
        return None


def persisted(name, value):
    """`name` set to `value` in the user's environment, the shells and the tray told (Windows'); False elsewhere."""
    if not WINDOWS:
        return False
    import ctypes
    import winreg
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, 'Environment', 0, winreg.KEY_SET_VALUE) as key:
        winreg.SetValueEx(key, name, 0, winreg.REG_SZ, value)
    broadcast, settingchange, abortifhung = 0xFFFF, 0x001A, 0x0002   # HWND_BROADCAST, WM_SETTINGCHANGE, SMTO_
    send = ctypes.windll.user32.SendMessageTimeoutW
    send.argtypes = (ctypes.c_void_p, ctypes.c_uint, ctypes.c_size_t, ctypes.c_wchar_p,
                     ctypes.c_uint, ctypes.c_uint, ctypes.POINTER(ctypes.c_size_t))
    send.restype = ctypes.c_ssize_t
    send(broadcast, settingchange, 0, 'Environment', abortifhung, TOLD_MS, ctypes.byref(ctypes.c_size_t()))
    return True


def tune():
    """The tuning into this process and the user's environment, the marker stamped once it is complete: the
    names whose user value had to change."""
    changed = []
    for name, want in TUNING.items():
        os.environ[name] = want
        if user_value(name) != want and persisted(name, want):
            changed.append(name)
    if changed or not os.path.isfile(MARKER):
        os.makedirs(os.path.dirname(MARKER), exist_ok=True)
        with open(MARKER, 'w', encoding='utf-8') as f:
            f.write(datetime.now().astimezone().isoformat() + '\n'
                    '# When this machine last had every LLAMA_ARG_/OLLAMA_ setting\n'
                    '# the bench wants. A daemon started before this line\n'
                    '# did not inherit them - see coaxial_ollama/daemon.py.\n')
    return changed


def serving():
    """The process answering on the daemon's port (psutil), None where none does or psutil is not here yet - a
    bare python's setup asks this file by its path before any package is installed."""
    try:
        import psutil
    except ImportError:
        return None
    port = int(API.rsplit(':', 1)[1])
    for c in psutil.net_connections(kind='tcp'):
        if c.laddr and c.laddr.port == port and c.status == psutil.CONN_LISTEN and c.pid:
            try:
                return psutil.Process(c.pid)
            except psutil.Error:
                return None
    return None


def _logged(began):
    """Whether the daemon `began` then says itself that it has the tuning: the last words of its log on the prompt cache
    and the checkpoints; None where that was written before it, or says neither."""
    if not (os.path.isfile(LOG) and os.path.getmtime(LOG) > began):
        return None
    want = ('context checkpoints disabled' if TUNING['LLAMA_ARG_CTX_CHECKPOINTS'] == '0'
            else 'context checkpoints enabled, max = ' + TUNING['LLAMA_ARG_CTX_CHECKPOINTS'])
    with open(LOG, encoding='utf-8', errors='replace') as f:
        said = [line for line in f if 'load_model: prompt cache is' in line or 'load_model: context checkpoints'
                in line]
    cache = [line for line in said if 'prompt cache is' in line]
    checkpoints = [line for line in said if 'context checkpoints' in line]
    return 'disabled' in cache[-1] and want in checkpoints[-1] if cache and checkpoints else None


def tuned():
    """Whether the daemon now running has the tuning: False where the environment is not right yet, None where
    nothing says - a caller should tune then: not knowing costs one restart, being wrong costs the session."""
    if any(user_value(n) != v for n, v in TUNING.items()):
        return False
    daemon = serving()
    if daemon is None:
        return None
    began = daemon.create_time()
    said = _logged(began)
    if said is not None:
        return said
    try:
        with open(MARKER, encoding='utf-8-sig') as f:
            stamped = datetime.fromisoformat(f.readline().strip()).timestamp()
    except (OSError, ValueError):
        return None
    return began > stamped


def started(exe):
    """`ollama serve` started apart from this process, hidden, the tuning in its environment."""
    if sys.platform == 'win32':
        subprocess.Popen([exe, 'serve'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         creationflags=subprocess.CREATE_NO_WINDOW | subprocess.DETACHED_PROCESS)
    else:
        subprocess.Popen([exe, 'serve'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def restarted(exe, say):
    """ollama stopped and started again so it takes the environment in - its tray app put back where that was
    what ran, a workstation's icon kept where its user looks for it: the tags once it answers, None where not."""
    import psutil
    names = {n + ('.exe' if WINDOWS else '') for n in NAMES} | set(NAMES)
    tray = None
    for process in psutil.process_iter(['name', 'exe']):
        if process.info['name'] not in names:
            continue
        if process.info['name'].startswith('ollama app'):
            tray = process.info['exe']
        try:
            process.kill()
        except psutil.Error as e:
            say('warn', 'daemon', 'could not stop %s: %s' % (process.info['name'], e))
    time.sleep(SETTLE_S)
    if not tray or not os.path.isfile(tray):
        started(exe)
        return tags(tries=10)
    if sys.platform == 'win32':                     # started apart from this process, as `started` starts ollama
        subprocess.Popen([tray], creationflags=subprocess.DETACHED_PROCESS)
    else:
        subprocess.Popen([tray], start_new_session=True)
    return tags(tries=10)


def ollama():
    """The ollama executable, None where it is not installed."""
    return shutil.which('ollama')


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--check', action='store_true', help='whether the running daemon has the tuning')
    parser.add_argument('--tune', action='store_true', help="the tuning into the user's environment")
    args = parser.parse_args(argv)
    if args.tune:
        changed = tune()
        print('set ' + ', '.join(changed) if changed else 'already set')
    if args.check:
        state = tuned()
        print({True: 'tuned', False: 'not tuned', None: 'unknown'}[state])
        return 0 if state else 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
