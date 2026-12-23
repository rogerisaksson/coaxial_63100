"""The commit the robot's recordings are made at: HEAD of the checkout their folder sits in (`head`)."""
import os
import subprocess

from machine.process import introspect

#: The digits of a commit a recording's name carries.
SHORT = 8
#: How long git is given to tell HEAD, s, unless told: a git that hangs leaves a recording's commit untold, never its
#: writer held.
GIT_S = 2.0


def head(timeout=GIT_S):
    """HEAD of the checkout `introspect.RECORDINGS` sits in, as `git rev-parse` gives it within `timeout` s; None
    without git, outside a repository or past it. Asked each time, never kept: a page's session outlives commits."""
    try:
        run = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=os.path.dirname(introspect.RECORDINGS),
                             capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return (run.stdout.strip() if run.returncode == 0 else '') or None
