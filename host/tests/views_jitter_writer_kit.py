"""The page's writer: a frame that will not be written is said, its wait's processor given to none."""
import sys

from tools.dev.job_limit import bounded
from views_kit import HOST

#: How long a frame's write is waited for, on any host, s.
PATIENCE_S = 20.0
#: A load that never sleeps on the processors of its line's mask, its thread at Windows' idle priority
#: (THREAD_PRIORITY_IDLE): below every thread of the suite's, whatever class a relay's job holds them both to. The
#: load says "ready" once it is so and ends at a line on its stdin, or as that closes.
LOAD = ('import ctypes, sys, threading\n'
        'kernel, told = ctypes.WinDLL("kernel32"), threading.Event()\n'
        'kernel.GetCurrentProcess.restype = kernel.GetCurrentThread.restype = ctypes.c_void_p\n'
        'kernel.SetProcessAffinityMask.argtypes = (ctypes.c_void_p, ctypes.c_size_t)\n'
        'kernel.SetThreadPriority.argtypes = (ctypes.c_void_p, ctypes.c_int)\n'
        'threading.Thread(target=lambda: (sys.stdin.readline(), told.set()), daemon=True).start()\n'
        'laid = (kernel.SetProcessAffinityMask(kernel.GetCurrentProcess(), int(sys.argv[1]))\n'
        '        and kernel.SetThreadPriority(kernel.GetCurrentThread(), -15))\n'
        'print("ready" if laid else "not laid", flush=True)\n'
        'while laid and not told.is_set():\n'
        '    pass\n')
#: The writer's wait (`tty_out.sleep_until`) and a bare sleep in turn on the processors of its line's mask, as many of
#: each as its line says or as its line's seconds hold: how far past its deadline each ended, s. A deadline lies its
#: line's step past the last end and a walking part of the timer's tick more (its line's phase a wait, within a
#: millisecond) - a whole number of ticks after a wake, the coarse sleep ends on the deadline itself and the spin has
#: no length.
WAITS = ('import ctypes, sys, time\n'
         'from terminal.ui import tty_out\n'
         'kernel = ctypes.WinDLL("kernel32")\n'
         'kernel.GetCurrentProcess.restype = ctypes.c_void_p\n'
         'kernel.SetProcessAffinityMask.argtypes = (ctypes.c_void_p, ctypes.c_size_t)\n'
         'if not kernel.SetProcessAffinityMask(kernel.GetCurrentProcess(), int(sys.argv[1])):\n'
         '    sys.exit("not bound")\n'
         'step, phase, late = float(sys.argv[3]), float(sys.argv[4]), []\n'
         'with tty_out.high_res_timer():\n'
         '    until = time.perf_counter() + float(sys.argv[5])\n'
         '    for n in range(2 * int(sys.argv[2])):\n'
         '        if not n % 2 and time.perf_counter() > until:\n'
         '            break\n'
         '        deadline = time.perf_counter() + step + (phase * n) % 0.001\n'
         '        if n % 2:\n'
         '            time.sleep(max(0.0, deadline - time.perf_counter()))\n'
         '        else:\n'
         '            tty_out.sleep_until(deadline)\n'
         '        late.append(time.perf_counter() - deadline)\n'
         'print(" ".join("%r" % each for each in late), flush=True)\n')
#: The waits of each kind, a deadline's step past the last end and what each walks on the timer's tick, s.
WAITS_N, STEP_S, PHASE_S = 200, 0.004, 0.00037
#: How long the waits may take, s, and the fewest of each kind that tell: 2 s alone on a processor, and beside a
#: desk's other relays, 63 jobs on 24 cores, a wait or a bare sleep lost a second and more of its processor. A zero
#: sleep's share of 40 waits, 16 and more, is three sigma over none.
SPENT_S, FEW = 10.0, 40
#: A wait ended this far past its deadline has lost its processor, s: two of the timer's periods
#: (`tty_out.TIMER_PERIOD_MS`) - a bare sleep ends within one, 1.1 ms at p99 here, the wait 0.3.
LOST_S = 0.002
#: How many sigma of two counts' difference, the root of their sum, the waits lost may pass the bare sleeps lost by: a
#: red by chance once in a thousand runs where both are lost alike. A zero sleep each turn of the spin lost 132 to 185
#: of 300 waits here to a bare sleep's none, eleven sigma and more.
SIGMAS = 3.0
#: How long by hand the load may take to say it is ready and to end, and the waits to be made, s - in a relay's job
#: what is left of its limit (`job_limit.bounded`).
LAID_S, WAITED_S = 20.0, 60.0


def test_a_frame_that_will_not_be_written_is_said(report):
    """`tty_out.Writer`: whatever writing a frame raises is the next `put`'s, the frame off its thread's hands. An error
    other than the terminal's had ended that thread with its frame in flight, and the page waited for it for good."""
    from terminal.ui import tty_out
    writer, real = tty_out.Writer(object()), tty_out.emit_atomic
    said = {}
    try:
        for fell in (OSError('the terminal is gone'), ValueError('I/O operation on closed file')):
            tty_out.emit_atomic = _raises(fell)
            writer.put(('a frame',), wait=False)
            written = writer.drain(PATIENCE_S)
            try:
                writer.put(None if not written else ('the next',), wait=False)
            except (OSError, ValueError) as told:
                said[type(fell).__name__] = told is fell
    finally:
        tty_out.emit_atomic = real
    if writer.drain(0.0):
        writer.close()
    report.check('a frame that will not be written is told at the next, whatever it raised', said == {
        'OSError': True, 'ValueError': True}, said)


def _raises(fell):
    def emit(_console, _prepared):
        raise fell
    return emit


def test_a_load_below_takes_no_wait_s_deadline(report):
    """`tty_out.sleep_until` beside a load of a lower priority on its one processor: its waits end past their deadlines
    no oftener than bare sleeps beside them do - a turn of its spin gives the interpreter's lock up and the processor to
    none. Each turn a zero sleep, Windows handed the processor to that load for the rest of its quantum: 44 to 62 % of
    the waits ended over 2 ms late, 32 at the most, and no bare sleep."""
    import subprocess
    import threading
    from machine.process import placed
    name = "a load of a lower priority on its one processor takes no wait's deadline"
    if sys.platform != 'win32':
        report.skip(name, "Windows' zero sleep alone gives a processor away")
        return
    mine = placed.now()
    argv, one, said = [sys.executable, '-X', 'utf8', '-c'], mine & -mine, []
    load = subprocess.Popen(argv + [LOAD, str(one)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        reader = threading.Thread(target=lambda: said.append(load.stdout.readline() if load.stdout else ''),
                                  daemon=True)
        reader.start()
        reader.join(bounded(LAID_S))
        if not one or not said or said[0].strip() != 'ready':
            report.skip(name, 'no load is laid on one processor of mask %x here: it said %r' % (mine, said[:1]))
            return
        try:
            ran = subprocess.run(argv + [WAITS, str(one), str(WAITS_N), repr(STEP_S), repr(PHASE_S), repr(SPENT_S)],
                                 cwd=HOST, capture_output=True, text=True, timeout=bounded(WAITED_S))
            late, fell = [float(t) for t in ran.stdout.split()], ran.stderr.strip()[-300:]
        except subprocess.TimeoutExpired:
            late, fell = [], 'the waits were not made in the %.0f s waited' % bounded(WAITED_S)
    finally:
        try:
            load.communicate('stop\n', timeout=bounded(LAID_S))
        except (OSError, ValueError, subprocess.TimeoutExpired):
            load.kill()
            load.wait()
    waits, bare = late[0::2], late[1::2]
    lost, host = (sum(1 for each in kind if each > LOST_S) for kind in (waits, bare))
    told = ('%d of %d waits ended over %.0f ms past their deadline, %.1f ms at the most; %d of %d bare sleeps beside '
            'them, %.1f at the most%s' % (lost, len(waits), 1e3 * LOST_S, 1e3 * max(waits, default=0.0), host,
                                          len(bare), 1e3 * max(bare, default=0.0), '; ' + fell if fell else ''))
    if not fell and len(waits) == len(bare) < FEW:
        report.skip(name, 'the host left the waits too few turns to tell in their %.0f s, %d the fewest: %s'
                    % (SPENT_S, FEW, told))
        return
    report.check(name, len(waits) == len(bare) >= FEW and lost - host <= SIGMAS * max(1.0, lost + host) ** 0.5, told)


TESTS = (test_a_frame_that_will_not_be_written_is_said, test_a_load_below_takes_no_wait_s_deadline)
