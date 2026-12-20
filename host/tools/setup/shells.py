"""The python a new shell and git's hooks find: the one setup laid the packages into.

On Windows the user's PATH in the registry, read raw and written as it was kept: its %VARIABLES% unexpanded, its kind
the same, no folder twice, the value before kept in a file beside. Found, never run: the Store's alias, with no runtime
under it, opens the Store, and under pymanager's every start costs 250 ms where the interpreter takes 75 and leaves
3.5 MB in the AppXSvc service. On Linux and macOS the hooks' own way to .venv (tools/setup/hooked.sh), asked as git asks it.
"""
import os
import stat
import sys
import time

from tools import REPO
from tools.setup import ran, said

WINDOWS = os.name == 'nt'
#: The row the python found is told in: a new shell's on Windows, the hooks' elsewhere.
FOUND = 'python on PATH' if WINDOWS else 'python for hooks'
#: The interpreter setup laid into, kept for env.ps1: another python may stand first on the machine's own PATH.
LAID_INTO = os.path.join(ran.KEPT, 'python')
#: The user's PATH as it was, kept by when it was changed; the hooks' way to .venv, and the PATH a bare one is tried on.
BEFORE, HOOKED, BARE = 'user-path-before-%d.txt', 'host/tools/setup/hooked.sh', '/usr/bin:/bin'
#: The registry's two PATHs: the machine's, read first, and the user's.
MACHINE_KEY, USER_KEY = r'SYSTEM\CurrentControlSet\Control\Session Manager\Environment', 'Environment'
#: The window message that tells the shell its environment changed, to every window, and how long one may take, ms.
WM_SETTINGCHANGE, HWND_BROADCAST, SMTO_ABORTIFHUNG, TOLD_MS = 0x1A, 0xFFFF, 2, 5000
#: What a program is found by on Windows where PATHEXT does not say.
ENDS = '.COM;.EXE;.BAT;.CMD'
#: pymanager's folder under the user's, its shims in it; the Store's, its aliases in it; a python's scripts.
MANAGER, SHIMS, ALIASES, SCRIPTS = 'Python', 'bin', 'WindowsApps', 'Scripts'
#: The aliases an interpreter of setup's stands for: off, a program begun before the PATH was put right finds it too.
#: py and pymanager have no other way in and stay.
ALIASED = ('python.exe', 'python3.exe', 'pythonw.exe')


def _kept(root, key):
    """(value, kind) of a registry key's Path, raw; ('', None) where it has none."""
    import winreg
    try:
        with winreg.OpenKey(getattr(winreg, root), key) as opened:
            return winreg.QueryValueEx(opened, 'Path')
    except OSError:
        return '', None


def _first(folders):
    """The first python a shell finds in `folders`, by PATHEXT; '' where none does."""
    ends = [e for e in os.environ.get('PATHEXT', ENDS).split(';') if e]
    for folder in folders:
        for end in ends:
            found = os.path.join(folder, 'python' + end.lower())
            if os.path.lexists(found):
                return found
    return ''


def folders():
    """The folders on the PATH of a shell opened now: the machine's, then the user's, their %VARIABLES% as kept."""
    path = _kept('HKEY_LOCAL_MACHINE', MACHINE_KEY)[0] + ';' + _kept('HKEY_CURRENT_USER', USER_KEY)[0]
    return [os.path.expandvars(folder) for folder in path.split(';') if folder]


def new_shell():
    """The python a shell opened now would find first."""
    return _first(folders())


def same(mine, found):
    """Whether the python `found` is `mine`: its folder's, or pymanager's shim of its own runtime - its alias under
    WindowsApps runs the same one as a packaged app and is not."""
    def folder(path):
        return os.path.normcase(os.path.dirname(os.path.abspath(path)))
    manager = os.path.normcase(os.path.join(os.environ.get('LOCALAPPDATA', '?'), MANAGER))
    return bool(found) and (folder(mine) == folder(found) or (
        folder(mine).startswith(manager + os.sep) and folder(found) == os.path.join(manager, SHIMS)))


def aliases(folder):
    """The python aliases in `folder`: links to a packaged app alone, never a program put there."""
    found = []
    for name in ALIASED:
        path = os.path.join(folder, name)
        if os.path.lexists(path) and os.lstat(path).st_reparse_tag == stat.IO_REPARSE_TAG_APPEXECLINK:
            found.append(path)
    return found


def put_first(folder):
    """`folder` and its Scripts first on the user's PATH in the registry, the value before kept: where it is kept."""
    import ctypes
    import winreg
    before, kind = _kept('HKEY_CURRENT_USER', USER_KEY)
    folders, seen = [], set()
    for entry in [folder, os.path.join(folder, SCRIPTS)] + [e for e in before.split(';') if e]:
        whole = os.path.normcase(os.path.expandvars(entry)).rstrip(os.sep)
        if whole not in seen:
            seen.add(whole)
            folders.append(entry)
    os.makedirs(ran.KEPT, exist_ok=True)
    kept = os.path.join(ran.KEPT, BEFORE % time.time())
    with open(kept, 'w', encoding='utf-8') as f:
        f.write(before)
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, USER_KEY, 0, winreg.KEY_SET_VALUE) as opened:
        winreg.SetValueEx(opened, 'Path', 0, winreg.REG_EXPAND_SZ if kind is None else kind, ';'.join(folders))
    ctypes.windll.user32.SendMessageTimeoutW(HWND_BROADCAST, WM_SETTINGCHANGE, 0, ctypes.c_wchar_p(USER_KEY),
                                             SMTO_ABORTIFHUNG, TOLD_MS, None)
    return kept


def _registry(report):
    """The user's PATH on Windows: this interpreter the one a new shell runs."""
    mine, found, name = sys.executable, new_shell(), FOUND
    folder = os.path.dirname(mine)
    if same(mine, found):
        report.row(said.OK, name, found)
        return
    report.row(said.MISSING, name, '%s - env.ps1, .mcp.json and the hooks run it'
               % ('a new shell runs ' + found if found else 'a new shell finds none'))
    by_hand = 'put %s and its Scripts first on your user PATH - new shells run another python' % (
        "setup's python" if folder.startswith(ran.KEPT) else folder)     # the page's own looks at it before it is laid
    if report.check:
        report.left(by_hand)
        return
    kept = put_first(folder)
    if same(mine, new_shell()):
        report.row(said.DONE, name, '%s - new shells; the value before in %s' % (folder, kept))
    else:                                           # the machine's PATH comes first: env.ps1 goes by LAID_INTO
        report.row(said.NOTE, name, "the machine's PATH finds another first: env.ps1 goes to %s" % mine)
        report.left('take the other python off the machine PATH, or put %s ahead of it' % folder, later=True)


def _aliased(report):
    """The Store's python aliases off, where a new shell finds setup's python without them."""
    if not same(sys.executable, new_shell()):
        return
    name, on = 'python aliases', aliases(os.path.join(os.environ['LOCALAPPDATA'], 'Microsoft', ALIASES))
    if not on:
        report.row(said.OK, name, 'off')
        return
    report.row(said.MISSING, name, 'on: each start by one leaves 3 MB in the AppXSvc service')
    if report.check:
        report.left('Settings, Apps, Advanced app settings, App execution aliases: python.exe, python3.exe, pythonw.exe off')
        return
    for path in on:
        os.remove(path)
    report.row(said.DONE, name, 'off - on again in Settings, App execution aliases')


def _hooked(report):
    """The python git's hooks find on a PATH with nothing of setup's: .venv's."""
    name = FOUND
    code, words = ran.asked(['sh', '-c', '. ./%s && command -v python' % HOOKED], cwd=REPO,
                            env={'PATH': BARE, 'HOME': os.path.expanduser('~')})
    found = ran.last(words)
    if code == 0 and os.path.realpath(os.path.dirname(found)) == os.path.realpath(os.path.dirname(sys.executable)):
        report.row(said.OK, name, found)
        return
    report.row(said.FAILED, name, 'git finds %s, not %s' % (found if code == 0 else 'none', sys.executable))
    report.left('a hook runs another python than %s: read %s' % (sys.executable, HOOKED))


def laid(report):
    """The python shells and hooks find, set where it is another, and kept for env.ps1."""
    report.head('shells')
    if not WINDOWS:
        _hooked(report)
        return
    _registry(report)
    _aliased(report)
    if not report.check:
        os.makedirs(ran.KEPT, exist_ok=True)
        with open(LAID_INTO, 'w', encoding='utf-8') as f:
            f.write(sys.executable)
