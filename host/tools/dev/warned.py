"""The warnings a suite's output holds, Python's and native libraries': each a failed check.

    warned.SHOWN              # what a job's interpreters are told to show (PYTHONWARNINGS)
    warned.lines(out)                # the distinct warnings a job said
    warned.held(parsed, out, suite)  # a job's result, each of them a failed check of its suite

A green suite's output is read by nobody: a deprecated call, a library on a wrong thread count or a broken
dependency said so there for months. The relay shows every warning (`focus.environment`, `linux_pool`) and counts
them here; one that is another's alone is let by under LET, by its text and its module, with why. numpy's word
of an operation's floating-point state (ARITHMETIC) is the suite's arithmetic, no dependency's, and no count here.
"""
import re

from tools.dev.suites_named import DEPENDS

#: The warnings that are a dependency's own and no call of this tree's can end: (the start of its text, its class,
#: the module it is told from), each with what tells it.
LET = (
    # CadQuery's selector grammar names a result on an ungrouped alternative; pyparsing says so only where warnings
    # are asked for (sys.warnoptions), at CadQuery's import
    ('warn_ungrouped_named_tokens_in_collection', 'Warning', 'pyparsing.core'),
    # the one raw fork kept, a page's driver's (`hang_forks.FORKED`: its child holds no lock, it execs at once);
    # Python 3.12 says so of every forkpty beside another thread
    ('This process', 'DeprecationWarning', 'pty'),
    # the tree's own word, no dependency's: a picture of a page drawn where the bench's Windows faces are not
    # (`ansi.TEXT_FONT`) - no face is laid on Linux or macOS yet, the picture there is Pillow's own
    ('no C', 'UserWarning', 'machine.rig.ansi'),
)
#: PYTHONWARNINGS of a job: every warning once a place, the last entry first to match. A resource left open is the
#: leak audit's to count, as the interpreter leaves it unsaid (`leak_audit.py warnings`): a core's build cut in its
#: thread by a process's end says one of its scratch folder on every cold tree.
SHOWN = ','.join(['default', 'ignore::ResourceWarning'] + ['ignore:%s:%s:%s' % each for each in LET])
#: What a suite's own check brings about, (the suite, a text of the warning): test_depends kills a process that
#: holds a world's queues (`depends_round6_procs_kit._keeper`: a world dead mid-state), and the tracker they share
#: removes that process's semaphores at the suite's end and says so.
BROUGHT = ((DEPENDS, 'leaked semaphore objects'),)
#: A warning as the interpreter writes it, from a line's first column - the source line it echoes is indented -:
#: where, its class, its text.
PYTHON = re.compile(r'^\S.*?:\d+: \w*Warning: ')
#: numpy's word of a floating-point state an operation raised: an infinity or a NaN of the suite's own numbers.
ARITHMETIC = re.compile(r'RuntimeWarning: (invalid value|overflow|underflow|divide by zero) encountered in ')
#: A native library's own: OpenBLAS's and OpenMP's thread pools, multiprocessing's tracker, a refused filter above.
NATIVE = re.compile(r'^(OpenBLAS (warning|blas_thread_init)|OMP: (Warning|Error|Info|Hint)|libgomp: |resource_tracker: '
                    r'|Invalid -W option ignored)')
#: A check's own line, whatever it quotes; escape sequences of a page's output; the most of a warning's line told.
CHECK, ANSI, WIDTH = re.compile(r'^(PASS|FAIL|SKIP)\b'), re.compile(r'\x1b\[[0-9;?]*[A-Za-z]'), 240


def lines(out, suite=''):
    """The distinct warnings among a job's output `out`, in its order, each cut at WIDTH; none of those `suite`'s own
    checks bring about (BROUGHT)."""
    found, own = {}, [text for name, text in BROUGHT if name == suite]
    for line in (out or '').splitlines():
        plain = ANSI.sub('', line).rstrip()
        if any(text in plain for text in own):
            continue
        said = PYTHON.match(plain) and not ARITHMETIC.search(plain)
        if not CHECK.match(plain) and (said or NATIVE.search(plain)):
            found.setdefault(plain[:WIDTH])
    return list(found)


def held(parsed, out, suite=''):
    """`parsed` (`runner.parse`'s result of a job of `suite`) with each warning of its output `out` a failed check told
    by its line; as it is with none, or where it has no tally - a crash says its own."""
    tally, code, failing, elapsed, crash, groups = parsed
    found = lines(out, suite)
    if tally is None or not found:
        return parsed
    passed, failed, skipped, rough = tally
    return ((passed, failed + len(found), skipped, rough), code, failing + ['warned: ' + line for line in found],
            elapsed, crash, groups)
