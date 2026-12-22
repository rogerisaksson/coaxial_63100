#!/usr/bin/env python3
"""A machine with nothing laid, from system_terminal to its front page: INSTALL chosen, judged.

    python host/tools/dev/fresh.py                      # on a new machine: any python to drive it, its own unused
    python host/tools/dev/fresh.py --home DIR           # Unix: HOME a new folder, PATH the system's own
    python host/tools/dev/fresh.py --logs DIR           # what each step said kept there

The launcher is run on a terminal of its own (tools/dev/typed_at.py), as a person has it: the install page comes, its
entries greyed behind the box that offers INSTALL; Enter; the shells fetch a python under their own panel where none
is; the setup's list rolls to its end; the terminal opens by itself, its front page is drawn and Q leaves it. Then, each in a process of its own: what setup said held against it (a row failed, a core
or an image built with a warning), setup looking again and finding nothing to do, and FRAMES frames of the front page.
STEPS are judged one by one, no traceback in any; how long a person waited, by WAITS, is told. CI runs this on each system and processor (.github/workflows/
setup.yml); tools/dev/linux_fresh.py in containers here. Standard library alone.
"""
import argparse
import os
import re
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO  # noqa: E402 - the standard library's alone: nothing is laid yet
from tools.cores.compiler import ISA_VAR  # noqa: E402
from tools.dev.typed_at import Typed  # noqa: E402

WINDOWS = os.name == 'nt'
SHELL = ('powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File')
#: The launcher, and setup looking at what the install page laid: the words that page gives setup, --check for --yes.
TERMINAL = ('cmd', '/c', os.path.join(REPO, 'system_terminal.cmd')) if WINDOWS else (os.path.join(REPO, 'system_terminal.sh'),)
CHECK = ((*SHELL, os.path.join(REPO, 'setup.ps1'), '-Check', '-SkipOllama', '-SkipLinux', '-SkipCubeMX', '-SkipCubeIDE',
          '-SkipDriver') if WINDOWS else (os.path.join(REPO, 'setup.sh'), '--check', '--firmware'))
#: What setup said, kept by the install page (tools/setup/page.py LOG).
SAID = os.path.join(REPO, '.cache', 'setup', 'install.log')
#: The terminal's window, its frames a run; how long the page may take to come, setup to end, the front page to be
#: drawn after it and to leave, s.
SIZE, FRAMES = (150, 44), 60
#: A new login's PATH on Unix; what is kept of a run: the launcher's bytes, the front page's, setup's second look.
NEW_PATH = '/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin'
INSTALLED, FRAMED, CHECKED = 'terminal.bin', 'frames.bin', 'check.log'
PAGE_S, SETUP_S, OPEN_S, LEAVE_S = 120, 5400, 600, 60
#: The page before setup, its panel's bar, its list rolling, its end, and the front page's own foot, which the install page has not.
OFFERED, FETCHES, ROLLS, WHOLE, NOT_WHOLE, OPEN = 'INSTALL', '% ', 'INSTALLING', 'READY', 'NOT WHOLE', 'DIRECT'
TRACEBACK = 'Traceback (most recent call last)'
#: The steps, as judged.
STEPS = ('page', 'setup', 'open', 'report', 'check', 'frames')
#: What a person waits for, each from the one before: the page; from their yes what moves; the list; setup's end; the
#: terminal. What setup says of its tasks at their end: how long side by side, and one by one.
WAITS, TASKS = ('page', 'moves', 'list', 'setup', 'open'), 'laid side by side'


def environment(home):
    """The launcher's environment: this one's, on Unix with `home` where told a new login's - its PATH the system's."""
    if home is None or WINDOWS:
        return dict(os.environ, PYTHONFAULTHANDLER='1')
    os.makedirs(home, exist_ok=True)
    # a crash of the terminal's own says where every thread stood
    kept = {k: os.environ[k] for k in ('USER', 'LOGNAME', 'LANG', ISA_VAR) if k in os.environ}   # a stated target stays
    return dict(kept, PYTHONFAULTHANDLER='1', HOME=home, TERM='xterm-256color', PATH=NEW_PATH)


def installed(env, logs, waited):
    """{step: its faults} of the launcher from a machine with nothing laid to its front page open and left; when each
    of WAITS ended told in `waited`, s since the launcher's start, the yes itself at 'yes'."""
    faults, began_at = {}, time.monotonic()
    run = Typed(TERMINAL, REPO, SIZE, env, os.path.join(logs, INSTALLED))
    try:
        faults['page'] = [] if run.until((OFFERED,), PAGE_S) else ['no install page: ' + run.shown()[-400:]]
        if faults['page']:
            return faults
        waited['page'] = time.monotonic() - began_at
        time.sleep(1)                                   # a person looks before they press
        began, waited['yes'] = len(run.wrote), time.monotonic() - began_at
        run.type('\r')
        run.until((FETCHES, ROLLS, NOT_WHOLE, WHOLE), SETUP_S, began)
        waited['moves'] = time.monotonic() - began_at
        run.until((ROLLS, NOT_WHOLE, WHOLE), SETUP_S, began)
        waited['list'] = time.monotonic() - began_at
        ended = run.until((NOT_WHOLE, WHOLE), SETUP_S, began)
        waited['setup'] = time.monotonic() - began_at
        faults['setup'] = [] if ended == WHOLE else ['setup did not end whole: %s' % (ended or 'no end of it seen')]
        if faults['setup']:
            return faults
        began = len(run.wrote)
        faults['open'] = [] if run.until((OPEN,), OPEN_S, began) else ['no front page after setup: ' + run.shown(began)[-400:]]
        waited['open'] = time.monotonic() - began_at
        run.type('q')
        code = run.ended(LEAVE_S)
        faults['open'] += [] if code == 0 else ['the terminal left with %s' % code]
        faults['open'] += [TRACEBACK] if TRACEBACK in run.shown() else []
        return faults
    finally:
        run.close()


def reported():
    """What setup's own words hold against it: a row failed, a core or an image built with a warning or not at all."""
    if not os.path.exists(SAID):
        return ['setup kept no words at ' + SAID]
    with open(SAID, encoding='utf-8', errors='replace') as f:
        text = f.read()
    faults = [line.strip() for line in text.splitlines() if line.startswith('  failed ') or ', warned ' in line]
    faults += [] if re.search(r'^  done    image Release ', text, re.M) else ['no firmware image said built']
    return faults + ([TRACEBACK] if TRACEBACK in text else [])


def ran(words, env, seconds):
    """(exit code, its words) of a step run to its end with no terminal."""
    try:
        run = subprocess.run(words, cwd=REPO, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=seconds,
                             stdin=subprocess.DEVNULL, check=False, text=True, encoding='utf-8', errors='replace')
    except subprocess.TimeoutExpired as e:
        return None, (e.stdout or b'').decode('utf-8', 'replace') if isinstance(e.stdout, bytes) else str(e.stdout or '')
    return run.returncode, run.stdout


def framed(env, logs):
    """The front page's own frames on a terminal, from its launcher to its exit."""
    run = Typed((*TERMINAL, '--simulated', '--frames', str(FRAMES)), REPO, SIZE, env, os.path.join(logs, FRAMED))
    try:
        code = run.ended(OPEN_S)
        text = run.shown()
    finally:
        run.close()
    faults = [] if code == 0 else ['exit %s: %s' % (code, text[-400:])]
    return faults + ([TRACEBACK] if TRACEBACK in text else []) + ([] if OPEN in text else ['no front page drawn'])


def judged(env, logs, waited):
    """{step: its faults} of STEPS, each told as it ends; what comes after a step that stops them all is not run."""
    faults = installed(env, logs, waited)
    faults['report'] = reported() if 'setup' in faults else ['not run']
    if not faults.get('setup', ['not run']):
        code, text = ran(CHECK, env, OPEN_S)
        with open(os.path.join(logs, CHECKED), 'w', encoding='utf-8') as f:
            f.write(text)
        faults['check'] = [] if code == 0 and 'nothing outstanding' in text else ['exit %s' % code] + [
            line.strip() for line in text.splitlines() if re.match(r'^  (\d+\.|missing|failed) ', line)]
        faults['frames'] = framed(env, logs)
    return {step: faults.get(step, ['not run']) for step in STEPS}


def told(waited):
    """How long each of WAITS took, s, from the one before it, and what setup said of its tasks' times, as a line."""
    ends = sorted(waited.items(), key=lambda end: end[1])
    side = []
    if os.path.exists(SAID):
        with open(SAID, encoding='utf-8', errors='replace') as f:
            side = [line.strip() for line in f if line.startswith(TASKS)]
    return '; '.join(['waited: ' + ', '.join('%s %.1f s' % (what, at - before) for (what, at), before in
                                             zip(ends, [0.0] + [at for _what, at in ends]) if what in WAITS), *side[-1:]])


def _summed(faults, waited):
    """The steps' verdicts and the line `waited` on the page of a run in CI (GITHUB_STEP_SUMMARY), a row each; nothing elsewhere."""
    page = os.environ.get('GITHUB_STEP_SUMMARY')
    if page:
        with open(page, 'a', encoding='utf-8') as f:
            f.write('| step | verdict |\n| --- | --- |\n' + ''.join(
                '| %s | %s |\n' % (step, '; '.join(faults[step]).replace('|', '/').replace('\n', ' ') or 'ok') for step in STEPS) + '\n%s\n' % waited)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--home', help="Unix: the launcher's HOME, a new folder; its PATH the system's own")
    parser.add_argument('--logs', default=os.path.join(REPO, '.cache', 'fresh'), help='what each step said, kept there')
    args = parser.parse_args(argv)
    os.makedirs(args.logs, exist_ok=True)
    waited: dict = {}
    faults = judged(environment(args.home), args.logs, waited)
    for step in STEPS:
        print('%-7s %s' % (step, '; '.join(faults[step]) or 'ok'))
    print(told(waited))
    _summed(faults, told(waited))
    bad = [step for step in STEPS if faults[step]]
    print('fresh: ' + ('red: ' + ', '.join(bad) if bad else 'from nothing to the front page, all %d steps hold' % len(STEPS)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
