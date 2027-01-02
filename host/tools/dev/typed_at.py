"""A program run on a terminal of its own and typed at: a pty on Unix, Windows' pseudoconsole.

Standard library alone, so a machine with nothing laid is driven by whatever python drives it (tools/dev/fresh.py,
tools/dev/linux_fresh.py).
"""
import os
import re
import signal
import sys
import threading
import time
from typing import Any

#: How often what the program wrote is looked at, s; what a terminal's escapes are, to read its words without them.
POLL_S = 0.1
#: The bytes looked at again, a word and its colours being written in two.
OVERLAP = 4096
_ESCAPE = re.compile(rb'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|[()][0-9A-Za-z]|[^\[\]()])')


class Typed:
    """`words` run from the folder `root` on a terminal of `size` (columns, rows): what it wrote in `wrote`, typed at by
    `type`, its window dragged by `drag`, waited for by `until` and `ended`. `kept`: a file what it writes goes to as it
    comes, so a run stopped from outside leaves what it showed. `conpty`: on Windows a conpty.dll to make the
    pseudoconsole with (VS Code's own, `conpty_frames.vscode_conpty`), the system's where None."""

    def __init__(self, words, root, size, env=None, kept=None, conpty=None):
        self.wrote, self._held, self._kept, self._conpty = bytearray(), threading.Lock(), kept, conpty
        if kept is not None:
            open(kept, 'wb').close()
        self._pid, self._fd, self._left = 0, -1, 0
        self._console: Any = None
        (self._windows if os.name == 'nt' else self._unix)(words, root, size, env)

    def _windows(self, words, root, size, env):
        from tools.dev import conpty_input
        self._console = conpty_input.Pseudo(size, self._conpty, self._heard)
        self._console.__enter__()
        try:
            self._console.start(words, root, env=env)
        except BaseException:
            self._console.close()
            raise

    def _unix(self, words, root, size, env):
        if sys.platform == 'win32':
            return
        import pty
        self._pid, self._fd = pty.fork()
        if self._pid == 0:                              # sized before the program can ask
            try:
                _sized(0, *size)
                os.chdir(root)
                os.execvpe(words[0], words, os.environ if env is None else env)
            finally:
                os._exit(127)
        threading.Thread(target=self._read, name='typed-at', daemon=True).start()

    def _read(self):
        """What the program writes, till its side closes."""
        while True:
            try:
                said = os.read(self._fd, 1 << 16)
            except OSError:
                return
            if not said:
                return
            self._heard(said)

    def _heard(self, said):
        with self._held:
            self.wrote += said
            if self._kept is not None:
                with open(self._kept, 'ab') as f:
                    f.write(said)

    def type(self, text):
        """`text` typed at the program."""
        if self._console is not None:
            self._console.write(text)
        else:
            os.write(self._fd, text.encode('utf-8'))

    def drag(self, size):
        """The terminal's window made `size`; the kernel tells the program (SIGWINCH), on Windows its console."""
        if self._console is not None:
            self._console.resize(size)
        else:
            _sized(self._fd, *size)

    @property
    def pid(self):
        """The program's process; 0 off Windows once it has ended."""
        return self._pid if self._console is None else self._console.started.dwProcessId

    def said(self, since=0):
        """The bytes written from the byte `since` on, as they came."""
        with self._held:
            return bytes(self.wrote[since:])

    def shown(self, since=0):
        """The words written from the byte `since` on, the terminal's escapes left out."""
        with self._held:
            return _ESCAPE.sub(b' ', bytes(self.wrote[since:])).decode('utf-8', 'replace')

    def until(self, words, seconds, since=0):
        """The first of `words` written from the byte `since` on, waited for `seconds` at most; None where none came, or
        the program ended without. What was looked at is not read again: an hour's frames are many megabytes."""
        end, at = time.monotonic() + seconds, since
        while True:
            over = self.ended(0) is not None or time.monotonic() >= end
            text, read = self.shown(at), len(self.wrote)
            found = next((word for word in words if word in text), None)
            if found or over:
                return found
            at = max(since, read - OVERLAP)
            time.sleep(POLL_S)

    def ended(self, seconds):
        """The program's exit code, waited for `seconds` at most; None where it still runs."""
        end = time.monotonic() + seconds
        while True:
            code = self._code()
            if code is not None or time.monotonic() >= end:
                return code
            time.sleep(POLL_S)

    def _code(self):
        """The exit code now, None where it runs."""
        if self._console is not None:
            return self._console.code()
        if not self._pid or sys.platform == 'win32':
            return self._left if self._pid == 0 else None
        done, status = os.waitpid(self._pid, os.WNOHANG)
        if done:
            self._pid, self._left = 0, os.waitstatus_to_exitcode(status)
        return self._left if self._pid == 0 else None

    def close(self):
        """The program killed where it still runs, its terminal let go."""
        if self._console is not None:
            self._console.close()
            return
        if sys.platform == 'win32':
            return
        if self._pid and self.ended(0) is None:
            os.kill(self._pid, signal.SIGKILL)
            self.ended(1)
        if self._fd >= 0:
            fd, self._fd = self._fd, -1
            os.close(fd)


def _sized(fd, cols, rows):
    """The terminal at `fd` made `cols` by `rows`."""
    if sys.platform == 'win32':
        return
    import fcntl
    import struct
    import termios
    fcntl.ioctl(fd, termios.TIOCSWINSZ, struct.pack('HHHH', rows, cols, 0, 0))
