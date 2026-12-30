"""What an owner gone leaves behind (test_unloader): its ports, and its page's processes."""
import io
import sys

from tools.dev.job_limit import bounded

#: How long a page's processes are waited for to end once its shell is gone, and its window's sizes to be told, by
#: hand, s - in a relay's job what is left of its limit (`job_limit.bounded`).
GONE_S, SIZES_S = 30.0, 60.0
#: A process that asks for each port of its line once told to, tells those granted and how many asks raised, and
#: lives on till its input closes: its claims hold while the others ask.
_ASKER = ('import json, sys\n'
          'from tools.emu import probes\n'
          'print("up", flush=True)\n'
          'got, raised = [], 0\n'
          'for port in json.loads(sys.stdin.readline()):\n'
          '    try:\n'
          '        got += [port] * probes._claim_port(port)\n'
          '    except OSError:\n'
          '        raised += 1\n'
          'print(json.dumps([got, raised]), flush=True)\n'
          'sys.stdin.read()\n')


def test_a_dead_owners_port_goes_to_one_process(report):
    """`probes.free_port`'s claims: ports whose owner is gone, asked for by many processes at one instant, go to
    one process each and no ask raises; a live process's claim is not swept by another's."""
    import collections
    import json
    import os
    import subprocess

    from tools.dev import census, focus
    from tools.emu import probes, warm

    askers, asked, taken = 16, 256, 0
    dead = next(pid for pid in range(2 ** 22 + 1, 2 ** 22 + 1000) if not census.alive(pid))
    os.makedirs(focus.LEDGER, exist_ok=True)
    ports = [port for port in range(probes.PORTS[1] - 1, probes.PORTS[0], -1)
             if not os.path.exists(os.path.join(focus.LEDGER, '.port-%d' % port))][:asked]
    for port in ports:
        with open(os.path.join(focus.LEDGER, '.port-%d' % port), 'w', encoding='ascii') as f:
            f.write('%d\n' % dead)
    procs = [subprocess.Popen([sys.executable, '-X', 'utf8', '-c', _ASKER], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True) for _ in range(askers)]
    pipes = [(proc.stdin or io.StringIO(), proc.stdout or io.StringIO()) for proc in procs]
    try:
        up = [heard.readline().strip() for _told, heard in pipes]
        for told, _heard in pipes:
            told.write(json.dumps(ports) + '\n')
            told.flush()
        grants, raised = collections.Counter(), 0
        for _told, heard in pipes:
            got, bad = json.loads(heard.readline() or '[[], 1]')
            grants.update(got)
            raised += bad
        # A live asker's claim stays its own where this process sweeps the port; its own it gives back.
        theirs = next(iter(grants), None)
        if theirs is not None:
            probes.unclaimed(theirs)
        kept = theirs is not None and census.alive(probes.claimant(theirs) or dead)
        mine, taken = probes.free_port(), probes.free_port()
        probes.unclaimed(mine)
        back = probes.claimant(mine) is None
        # A claim of this process's that names another since - a tree claiming under no lock wrote over it - is
        # told lost, and no Renode is started on its port.
        with open(os.path.join(focus.LEDGER, probes.CLAIM % taken), 'w', encoding='ascii') as f:
            f.write('%d\n' % procs[0].pid)
        told_lost, refused = probes.lost([mine, taken]), ''
        try:
            warm.spawned(taken, None, os.devnull)[0].kill()
        except RuntimeError as exc:
            refused = str(exc)
    finally:
        for proc, (told, heard) in zip(procs, pipes):
            proc.kill()
            proc.wait()
            told.close()
            heard.close()
        for port in (*ports, taken):
            probes.unclaimed(port)
    left = [port for port in ports if probes.claimant(port) in (dead, *(proc.pid for proc in procs))]
    report.check('%d dead ports asked by %d processes at once: each granted to one at most, no ask raised, none '
                 'left to the dead' % (asked, askers),
                 up == ['up'] * askers and grants and max(grants.values()) == 1 and raised == 0 and not left,
                 'granted %d, to more than one %d, raised %d, left %d'
                 % (len(grants), sum(n > 1 for n in grants.values()), raised, len(left)))
    report.check("a live process's claim is left where another sweeps the port, one's own given back", kept and back,
                 (kept, back))
    report.check("a claim another process has written over is told lost, and no Renode started on its port",
                 told_lost == [taken] and (probes.find_renode() is None or 'another process' in refused),
                 (told_lost, refused[:80]))


#: A page whose console no longer answers, as `machine.process.tether` meets it: a child held, the shell watched,
#: the child's number told, then a wait for good - the console call that never returned. One line: cmd ends
#: a command at its line's end.
_STUCK = ('import subprocess, sys, time; '
          'from machine.process import tether; '
          'child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"]); '
          'tether.hold(child); '
          'tether.watch(); '
          'print(child.pid, flush=True); '
          'time.sleep(120)')
#: In a console of its own: the window as os and as `terminal.ui.window` ask it, and the page's console against
#: rich's own, each as a line.
_SIZES = ('import os, sys\n'
          'from rich.console import Console\n'
          'from terminal.ui import window\n'
          'said = [tuple(os.get_terminal_size()), tuple(window.size())] + [\n'
          '    (tuple(window.Staged(**kw).size), tuple(Console(**kw).size)) for kw in ({}, {"width": 70}, {"height": 9})]\n'
          'open(sys.argv[1], "w").write(repr(said))\n')


def test_a_page_whose_terminal_is_gone_ends(report):
    """`machine.process.tether`: a page whose shell is gone ends, and the processes it started with it, though its
    console never answers - VS Code's stopped reading a page's output, and its flight and four Renodes ran on after
    the terminal was closed. And the page's window asked as rich asks it, with the interpreter let go
    (`terminal.ui.window`): the same columns and rows in a console of its own. Windows' alone: elsewhere the
    terminal's SIGHUP ends the page's process group."""
    import os
    import subprocess
    import tempfile
    import time

    import psutil
    if os.name != 'nt':
        report.skip('a page whose terminal is gone ends', 'the terminal\'s SIGHUP ends the process group here')
        return
    # /s and quotes round the line: cmd /c strips its first and last quote, an interpreter's path with a space cut
    asked = 'cmd /s /c "%s"' % subprocess.list2cmdline([sys.executable, '-X', 'utf8', '-c', _STUCK])
    with subprocess.Popen(asked, stdout=subprocess.PIPE, text=True,
                          env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))) as shell:
        child = int((shell.stdout or io.StringIO()).readline() or 0)
        page = [p for p in psutil.Process(shell.pid).children() if 'python' in p.name().lower()]
        shell.kill()
    waited = bounded(GONE_S)
    until = time.monotonic() + waited
    while time.monotonic() < until and (psutil.pid_exists(child) or any(p.is_running() for p in page)):
        time.sleep(0.1)
    report.check('the shell gone, the page ended and the process it held with it', child and page and not
                 psutil.pid_exists(child) and not any(p.is_running() for p in page),
                 (child, [p.pid for p in page],
                  '%.1f s left of the %.0f s waited' % (until - time.monotonic(), waited)))
    with tempfile.TemporaryDirectory() as folder:
        said = os.path.join(folder, 'said.txt')
        shown = subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW, wShowWindow=0)
        told = bounded(SIZES_S)
        try:
            subprocess.run([sys.executable, '-X', 'utf8', '-c', _SIZES, said],
                           creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=shown,
                           env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path)), timeout=told)
        except subprocess.TimeoutExpired:
            report.check("the window as os asks it, and the page's console's as rich's own", False,
                         'no sizes told in the %.0f s waited' % told)
            return
        with open(said, encoding='utf-8') as f:
            sizes = eval(f.read())    # the child's own repr of tuples of ints
    report.check("the window as os asks it, and the page's console's as rich's own",
                 sizes[0] == sizes[1] and all(a == b for a, b in sizes[2:]), sizes)


TESTS = (test_a_dead_owners_port_goes_to_one_process, test_a_page_whose_terminal_is_gone_ends)
