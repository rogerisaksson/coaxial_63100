"""A tool's run that did not finish, told: its exit and the last line it said naming an error.

    unrun.said('pyright', done)     # 'pyright did not run (exit 1): subprocess.CalledProcessError: ...'

tools/dev/lint.py, typed.py and misra_read.py tell a linter or a reader that did not finish by it, never as a
reading of nothing found.
"""


def said(tool, done):
    """The finding a run `done` of `tool` that did not finish makes: its exit, and the last line it said naming an
    error, else its last line."""
    lines = [line.strip() for line in ((done.stderr or '') + '\n' + (done.stdout or '')).splitlines() if line.strip()]
    why = next((line for line in reversed(lines) if 'Error' in line), lines[-1] if lines else 'nothing said')
    return '%s did not run (exit %s): %s' % (tool, done.returncode, why)
