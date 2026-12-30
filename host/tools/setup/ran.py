"""What a setup step runs: a program for its last word, this interpreter in host/, git here."""
import contextlib
import os
import signal
import subprocess
import sys
import threading

from tools import HOST, REPO
from tools.dev import jobs

#: The folder setup keeps its own files in, out of git: the install page's log, the python setup laid into.
KEPT = os.path.join(REPO, '.cache', 'setup')
#: A shell's exit code for a program that is not there.
NONE = 127
#: A subprocess' words as text, whatever a program writes.
TEXT = {'text': True, 'encoding': 'utf-8', 'errors': 'replace'}


def asked(argv, **kw):
    """(exit code, all its words) of a program run to its end, its two streams as one; 127 where it is not there."""
    try:
        run = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             check=False, **TEXT, **kw)
    except OSError as e:
        return NONE, str(e)
    return run.returncode, run.stdout


def _passed_on(run, said):
    """What `run` says to its end, passed on as it comes where `said`."""
    words = []
    for text in run.stdout:
        words.append(text)
        if said:
            print(text, end='', flush=True)
    return ''.join(words)


def heard(argv, said=True, within=None, own=False, **kw):
    """`asked`, its words passed on as they come too where `said` - what takes a minute says how far it is -, itself and
    all it began ended where it takes longer than `within` s; with `own` what it began and left running ended at its
    end, in a job of its own (`jobs.Job`), no other program's touched."""
    try:
        with jobs.Job(own) as job, job.started(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                               stdin=subprocess.DEVNULL, **TEXT, **kw) as run:
            late = threading.Timer(within or threading.TIMEOUT_MAX, stopped, (run,))
            late.daemon = True
            late.start()
            try:
                words = _passed_on(run, said)
            finally:
                late.cancel()
    except OSError as e:
        return NONE, str(e)
    return run.returncode, words


def _ended(run):
    """A run and those it began ended."""
    if sys.platform == 'win32':
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(run.pid)], capture_output=True, check=False)
    else:
        from tools.dev import census                # here, not at the top: each shell's check imports this file
        for pid in census.Snapshot().tree([run.pid]):
            with contextlib.suppress(OSError):      # ended by itself, or an administrator's
                os.kill(pid, signal.SIGTERM)
    run.kill()


def stopped(run):
    """The program `run` (a Popen) and all it began ended, where it still runs: on macOS its own `ps` says what that is."""
    if run.poll() is None:
        _ended(run)
    run.wait()


def last(said):
    """The last of a program's words that says something: a report's row takes one line, a traceback's its last."""
    return next((text.strip() for text in reversed(said.splitlines()) if text.strip()), '')


def host(*words):
    """(exit code, last line) of this interpreter run on `words` in host/, as `python -X utf8 ...` there."""
    code, said = asked([sys.executable, '-X', 'utf8', *words], cwd=HOST)
    return code, last(said)


def shown(*words):
    """This interpreter run on `words` in host/, its words passed on as they come: its exit code."""
    return subprocess.call([sys.executable, '-X', 'utf8', *words], cwd=HOST, stdin=subprocess.DEVNULL,
                           stderr=subprocess.STDOUT)


def git(*words):
    """(exit code, its words without the last line's end) of git run in the checkout."""
    code, said = asked(['git', '-C', REPO, *words])
    return code, said.strip()


def checkouts():
    """The folders this checkout's files are kept under: its own, and the main checkout's where this is a worktree."""
    code, common = git('rev-parse', '--path-format=absolute', '--git-common-dir')
    main = [os.path.dirname(common)] if code == 0 and os.path.basename(common) == '.git' else []
    return list(dict.fromkeys(os.path.realpath(p) for p in [REPO, *main]))
