"""Static leak rule tables (`MADE`, `QUEUES`, `ENDS`, `UNBOUNDED`, `APART`) for `leak_static.py`."""
import re

#: What makes each rule's object, by its dotted name as the module names it.
MADE: dict[str, str] = dict.fromkeys((
    'open', 'io.open', 'gzip.open', 'bz2.open', 'lzma.open', 'codecs.open', 'tarfile.open', 'socket.socket',
    'tempfile.TemporaryFile', 'tempfile.NamedTemporaryFile', 'tempfile.SpooledTemporaryFile', 'zipfile.ZipFile',
    'sqlite3.connect', 'mmap.mmap'), 'LEAK_OPEN')
MADE.update({'subprocess.Popen': 'LEAK_PROC', 'tempfile.mkdtemp': 'LEAK_TEMP', 'threading.Thread': 'LEAK_THREAD',
             'threading.Timer': 'LEAK_THREAD', 'collections.deque': 'LEAK_QUEUE'})
#: A queue of any module by its class's name: unbounded where no maxsize is given (a SimpleQueue never has one).
QUEUES = frozenset({'Queue', 'LifoQueue', 'PriorityQueue', 'SimpleQueue', 'JoinableQueue'})
#: The calls on what a rule's maker made that end it; a call named for an end (ENDING) taking it whole too.
ENDS = {'LEAK_OPEN': {'close', '__exit__'}, 'LEAK_PROC': {'wait', 'communicate', 'kill', 'terminate', '__exit__'},
        'LEAK_TEMP': set(), 'LEAK_THREAD': {'join'}}
ENDING = re.compile(r'(?:^|[._])(?:close|kill|stop|rmtree|clean|reap|terminate|wait|join|shut|release|end)', re.I)
#: Calls that hand what they are given on to what holds it: `with closing(x)`, an ExitStack's `enter_context(x)`.
PASSED = frozenset({'closing', 'enter_context', 'push', 'callback', 'TextIOWrapper', 'BufferedReader',
                    'BufferedWriter'})
#: A process started apart from its starter: a console or no console of its own (Windows' flags), or a session of
#: its own (`start_new_session`) where it is let go at once.
DETACHED = re.compile(r'DETACHED_PROCESS|CREATE_NEW_CONSOLE|CREATE_BREAKAWAY_FROM_JOB')
SESSION = re.compile(r'start_new_session\W+True')
#: A text that names none of the makers holds no hit: not parsed.
NAMED = re.compile(r'\b(open|Popen|socket|mkdtemp|Thread|Timer|deque|ZipFile|connect|mmap|\w*TemporaryFile'
                   r'|\w*Queue)\b')
#: Long-running code: its queues bounded (LEAK_QUEUE).
LONG = ('host/machine/', 'host/coaxial/', 'host/terminal/', 'host/tools/cores/')
#: Why a bound is wrong, by kind: a pipe's reader must never wait; a time window is cut by its span.
_PIPED = ("filled from a process's pipe by `aside.heard`, whose reader must never wait: a bound would stop the "
          "process's writes with it (the pipe's deadlock); one ask in flight bounds it")
_WINDOW = 'a time window, what is older than its span dropped each pass: a count would cut it at another rate'
_ASKED = ('one ask in flight, the next asked once the one asked is answered: a bound on a queue both ends wait on '
          'is a deadlock where it is reached')
#: Queues unbounded by design, (path, the name each is kept by): why a bound is wrong for it.
UNBOUNDED = {
    ('host/machine/aircraft/senses.py', 'hist'): _WINDOW + ' (KEEP_S)',
    ('host/machine/aircraft/senses.py', 'fixes'): "fixes in flight, each taken once due: the instruments' rates "
                                                  'by their delays; a bound would drop one unlaid',
    ('host/machine/eyes/camera.py', '_told_q'): _PIPED,
    ('host/machine/way/planner.py', '_told_q'): _PIPED,
    ('host/machine/process/worn.py', 'answers'): _PIPED,
    ('host/machine/process/apart.py', '_commands'): "the page's commands to its world, each taken before the "
                                                    'next pass: none may be dropped, and the page never waits on it',
    ('host/machine/process/worker.py', '_heard'): 'the commands the robot heard, none dropped (`Running.heard`): '
                                                  'as many as the page sent',
    ('host/machine/rig/buses.py', 'inbox'): "frames landing on a bus's boards, each at its stamp: as many as the "
                                            "wire's baud carries; a bound would drop a setpoint",
    ('host/machine/rig/buses.py', 'mail'): "requests a bus's boards answer, each at its stamp: as many as the "
                                           "wire's baud carries; a bound would drop one the host waits on",
    ('host/machine/rig/live.py', '_chunks'): "held by its horizon: `send` refuses a chunk past `horizon` s "
                                             'buffered; a count would drop one queued unplayed',
    ('host/terminal/ui/ahead.py', '_asks'): _ASKED,
    ('host/terminal/ui/ahead.py', '_drawn'): _ASKED,
    ('host/terminal/views/quad/page.py', 'trace'): _WINDOW + ' (TRACE_S)',
}
#: Hits held apart, {path: {rule: count}}: told and counted, a commit stopped only past its row (`past`).
APART = {
    'host/machine/rig/gate.py': {'LEAK_QUEUE': 2, 'LEAK_THREAD': 1},
    'host/tests/depends_audit_kit.py': {'LEAK_PROC': 1},
    'host/tests/depends_round7_py_kit.py': {'LEAK_TEMP': 2},
    'host/tools/cores/quick_crt.c': {'LEAK_PYREF': 3},
    'host/tools/cores/quick_loop.c': {'LEAK_PYREF': 4},
    'host/tools/cores/quick_part.c': {'LEAK_PYREF': 1},
    'host/tools/cores/quick_step.c': {'LEAK_PYREF': 9},
    'host/tools/cores/quick_substep.c': {'LEAK_PYREF': 6},
    'host/tools/cores/quick_tty.c': {'LEAK_PYREF': 8},
}
