"""Who loads the machine as a page's frame misses its slot: a report a stall, off the frame's thread.

    stalls.enable()                               # the terminal's own run (terminal.loader): tests leave it off
    stalls.missed('late', 0.052)                  # the writer's frame 52 ms past its slot (tty_out.Writer)
    python -X utf8 -m terminal.ui.stalls [N]      # the last N reports (STALLS), the heaviest processes in each

A page keeps its beat while the machine leaves it cores: its frames slipped only as the load spun every thread -
48 of 64 spun, normal or idle, it held 34.7 ms; 56 took it to 46 ms at p95, 60 to 49 ms at p50, 64 to 5-9 frames
a second -, and a relay's jobs, below normal and off the desk's cores (`tools.dev.background.lower`), cost it none.
A report names what else ran: the processes that took the most of the machine over WINDOW_S as the frame slipped.
"""
import json
import os
import subprocess
import sys
import threading
import time

from tools import REPO

#: Where the reports go, a JSON line each; one at most every REPORT_S; the processes' CPU over WINDOW_S; the TOP
#: heaviest named, each's command cut at SAID characters; a screen's refresh where the screen's is not known
#: (`terminal.ui.refresh`, Linux's and CI's), Hz.
STALLS = os.path.join(REPO, 'build', 'stalls.log')
REPORT_S, WINDOW_S, TOP, SAID, UNKNOWN_HZ = 10.0, 0.5, 8, 120, 60.0
#: Windows' BELOW_NORMAL_PRIORITY_CLASS and CREATE_NO_WINDOW: the sampling's process under the page, unseen.
BELOW_NORMAL, NO_WINDOW = 0x4000, 0x08000000
LAST = [-REPORT_S]
ON = [False]
_LOCK = threading.Lock()


def enable():
    """Stalls reported from here on: the terminal's own run (`terminal.loader`) - a test's page or the render's
    harness reports none."""
    ON[0] = True


def late_s():
    """How far past its slot a frame is shown a refresh late: a refresh of the screen's, UNKNOWN_HZ's where its is
    not known."""
    from terminal.ui import refresh
    return refresh.interval() or 1.0 / UNKNOWN_HZ


def missed(kind, by):
    """A frame missed its slot (`kind` 'late': `by` s past it): the machine's load reported to STALLS, REPORT_S apart
    at most, where reports are on (`enable`) - sampled in a process of its own below normal (`sampled`): the page's
    interpreter shares its lock with none of it, its frame's thread waits on none of it."""
    if not ON[0]:
        return
    now = time.monotonic()
    with _LOCK:
        if now - LAST[0] < REPORT_S:
            return
        LAST[0] = now
    threading.Thread(target=sampled, args=(kind, by), name='stalls', daemon=True).start()


def sampled(kind, by):
    """`report` run in a process of its own below normal, this page's process named in it: its sampling - the
    machine's processes listed twice - in that interpreter, not the page's; waited for here, on the thread
    `missed` starts, so the process is never left unreaped."""
    host = os.path.join(REPO, 'host')
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (host, os.environ.get('PYTHONPATH')) if p))
    subprocess.Popen([sys.executable, '-X', 'utf8', '-m', 'terminal.ui.stalls', '--report', kind, '%.6f' % by,
                      str(os.getpid())], cwd=host, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                     stderr=subprocess.DEVNULL,
                     creationflags=(BELOW_NORMAL | NO_WINDOW) if os.name == 'nt' else 0).wait()


def _times():
    """{pid: (name, its CPU seconds, when they were read, its process)} of every process this user may read; the
    idle process left out. Each read stamped its own: a loaded machine's processes took over a second to list."""
    import psutil
    got = {}
    for proc in psutil.process_iter(['name', 'cpu_times']):
        times = proc.info['cpu_times']
        if times is not None and proc.pid:
            got[proc.pid] = (proc.info['name'] or '?', times.user + times.system, time.perf_counter(), proc)
    return got


def _told(proc):
    """(A process's priority, its command - each path its file's name -, cut at SAID); '' for what it will not say."""
    import psutil
    try:
        nice = proc.nice()
        priority = getattr(nice, 'name', str(nice)).replace('_PRIORITY_CLASS', '').lower()
    except psutil.Error:
        priority = ''
    try:
        argv = proc.cmdline()
    except psutil.Error:
        argv = []
    said = ' '.join(os.path.basename(a) if ('/' in a or '\\' in a) else a for a in argv)
    return priority, ' '.join(said.split())[:SAID]


def loaded(window=WINDOW_S, top=TOP):
    """(The machine's threads busy over `window` s, the `top` heaviest processes: [name, pid, priority, threads
    busy, command])."""
    before = _times()
    time.sleep(window)
    after = _times()
    rates = sorted(((t - before[pid][1]) / max(at - before[pid][2], window), pid, name, proc)
                   for pid, (name, t, at, proc) in after.items() if pid in before)
    heaviest = [[name, pid, *_told(proc), round(rate, 2)] for rate, pid, name, proc in reversed(rates[-top:])]
    return round(sum(max(0.0, r[0]) for r in rates), 1), [[n, p, pr, rate, cmd] for n, p, pr, cmd, rate in heaviest]


def report(kind, by, log=None, page=None):
    """The machine's load as a frame missed its slot, a JSON line onto `log` (STALLS): when, what, by how much, the
    page's process (`page`, this one's unless told), the threads busy of the machine's, the heaviest processes."""
    busy, heaviest = loaded()
    line = {'at': time.strftime('%H:%M:%S'), 'kind': kind, 'by_ms': round(by * 1e3, 1),
            'page': os.getpid() if page is None else page,
            'busy': busy, 'threads': os.cpu_count(), 'top': heaviest}
    path = STALLS if log is None else log
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'a', encoding='utf-8') as f:
        f.write(json.dumps(line) + '\n')
    return line


def _reported(words):
    """The stalls of a page's run told, at a lower priority than the page's own."""
    if os.name != 'nt':
        os.nice(10)
    report(words[1], float(words[2]), page=int(words[3]))
    return 0


def main(argv=None):
    """The last N reports (10 unless told), each its heaviest processes; `--report KIND BY PAGE` one taken (`sampled`)."""
    words = sys.argv[1:] if argv is None else argv
    if words[:1] == ['--report']:
        return _reported(words)
    count = int(words[0]) if words else 10
    if not os.path.exists(STALLS):
        print('no stalls reported (%s)' % STALLS)
        return 0
    with open(STALLS, encoding='utf-8') as f:
        lines = f.readlines()[-count:]
    for raw in lines:
        got = json.loads(raw)
        print('%s %s %.0f ms - %.1f of %d threads busy' % (got['at'], got['kind'], got['by_ms'], got['busy'],
                                                          got['threads']))
        for name, pid, priority, rate, cmd in got['top']:
            print('    %5.2f  %-14s %6d %-12s %s' % (rate, name[:14], pid, priority, cmd))
    return 0


if __name__ == '__main__':
    sys.exit(main())
