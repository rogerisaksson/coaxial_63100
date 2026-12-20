"""What a setup step runs: a program for its last word, this interpreter in host/, git here."""
import os
import subprocess
import sys

from tools import HOST, REPO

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
