# Deadlock, Lock-Order, and Infinite-Loop Analysis

`host/tools/dev/hang_audit.py` checks the Python host and the C11 cores for
deadlocks, AB-BA lock-order inversions, hung subprocesses and infinite loops;
the git hooks hold every change to the static rules.

## Optional Dependencies

Install the optional hang-analysis packages without modifying
`host/requirements.txt` or `host/constraints.txt`:

```powershell
.\setup.ps1 -Hangs
# or directly:
python -m pip install -r host/requirements-hangs.txt -c host/constraints.txt
```

`host/requirements-hangs.txt` installs:

- `py-spy>=0.4.0`: samples live Python and native C stacks across threads
  without attaching a debugger or pausing the target process.
- `pytest-timeout>=2.3.0`: enforces per-test hard deadlines under `pytest`
  with thread-stack dumps on timeout.

Optional native tools used alongside the Python packages:

- `cppcheck` (WinLibs MinGW beside `gcc`): run by `static-c` over the
  first-party C trees, the hits kept to infinite loops, constant conditions
  and unsigned underflow.
- Docker + `coaxial-runner:latest-3.12`: builds the C cores with
  ThreadSanitizer (`-O1 -g -fno-omit-frame-pointer -fsanitize=thread`,
  `tools.dev.sanitized`) and runs the threaded suites with
  `detect_deadlocks=1`.

## Running `hang_audit.py`

`hang_audit.py` takes one mode; the static rules live in
`host/tools/dev/hang_static.py`, the watchdog, `pytest-timeout` and
ThreadSanitizer runs in `host/tools/dev/hang_watchdog.py`. `--path`
(repeatable) narrows the static checks, `--suite` (repeatable) replaces the
default suites, `--timeout` (default 120 s) bounds each run and `--jobs` sets
the parallelism:

```powershell
# Python AST rules over host/, in parallel
python -X utf8 host/tools/dev/hang_audit.py static-py

# C11 rules over the tracked first-party .c and .h files, plus cppcheck's hang IDs
python -X utf8 host/tools/dev/hang_audit.py static-c

# Lockdep's lock-order graph over 8 concurrent suites, each suite a process apart
python -X utf8 host/tools/dev/hang_audit.py lockdep

# The same 8 suites watched past --timeout, a stall classified by CPU and stack
python -X utf8 host/tools/dev/hang_audit.py watchdog --timeout 60

# pytest-timeout (thread method) on one suite, host/examples/pytest_production_line.py by default
python -X utf8 host/tools/dev/hang_audit.py pytest-timeout --timeout 30

# ThreadSanitizer in the Linux container over the threaded C cores' suites:
# test_mppi_core, test_world_core, test_native, test_qp
python -X utf8 host/tools/dev/hang_audit.py c-tsan

# static-py, static-c and lockdep (+ c-tsan with --container)
python -X utf8 host/tools/dev/hang_audit.py all --container
```

The pre-commit (`host/tools/dev/pre_commit.py`) holds the staged Python and C
texts to the static rules (`hang_static.staged_hits`, a lock-order cycle
across the staged files included) and stops the commit on a hit. After a pull
or a rebase, `.githooks/post-merge` and `.githooks/post-rewrite` hold the
files brought in to the same rules (`host/tools/dev/incoming.py`) and tell
each hit without stopping.

## Interpreting Results

- **`static-py` / `static-c`**: each hit prints as `[RULE] path:line detail`.
  Python: `PY_POPEN_PIPE_WAIT` (a piped `Popen` waited on with neither
  `communicate()` nor the pipes read), `PY_LOCK_ORDER_CYCLE` (nested `with`
  locks taken in both orders), `PY_MANUAL_LOCK_ACQUIRE` (a blocking
  `acquire()` with no timeout outside `with` or `try/finally`),
  `PY_UNBOUNDED_POST_KILL_COMM` (`communicate()` with no timeout after a kill
  or in a `TimeoutExpired` handler), `PY_UNBOUNDED_ACCEPT` (`accept()` in a
  module that never calls `settimeout`), `PY_WHILE_TRUE_NO_EXIT` (no break,
  return, raise, yield, process end or enclosing `try/except`); `host/tests/`
  is spared the last two. C: `C_UNSIGNED_GE_ZERO` (an unsigned loop counting
  down to `>= 0`), `C_COND_WAIT_IF` (`pthread_cond_wait` under `if`, not
  `while`), `C_UNBOUNDED_SPIN` (`for (;;)` or `while (1)` with no break,
  return, goto, exit or abort within 45 lines; `boot_main.c` spared) and
  `CPPCHECK_<id>` for `infiniteLoop`, `knownConditionTrueFalse`,
  `unsignedLessThanZero`, `unsignedPositive`, `mismatchingBitAnd` and
  `duplicateCondition`.
- **`lockdep`**: replaces `threading.Lock` and `threading.RLock` while a suite
  runs, records each acquisition edge (`outer -> inner`, a lock known by the
  line that made the lock) and reports `LOCK_ORDER_CYCLE` (an AB-BA cycle,
  no live collision needed) and `SELF_DEADLOCK` (a non-reentrant lock taken
  twice by one thread); a suite that stalls is classified as `watchdog` does.
- **`watchdog`**: past `--timeout`, averages the process tree's CPU over three
  samples - at least 50 % is `INFINITE_LOOP_OR_SPIN`, at most 15 %
  `DEADLOCK_OR_WAIT`, between `STALLED_MIXED` - takes two `py-spy dump`s
  0.35 s apart (`static_stack` where both match), then sends SIGABRT for a
  `faulthandler` dump (POSIX) and kills the process tree.
- **`c-tsan`**: compiles C11 worker pools (`mppi_pool.c`, `vision_epi.c`,
  `harness_world.c`, `world_drive.c`) with `-fsanitize=thread` inside the
  Linux container to detect thread data races and mutex order inversions.

## Fork and Hot-Path Rules at Every Commit

`host/tools/dev/hang_forks.py`, read by `hang_static.py`, holds the fork
policy: no process is forked, each is spawned or forkserved. `HANG_FORK` flags
a raw fork, a default-context `Process`, `Pool` or `Manager`, a `fork`
context, a `ProcessPoolExecutor` with no `mp_context` and a `preexec_fn`;
`HANG_ATFORK` asks each C source that starts threads to register
`pthread_atfork`. `hot_static.py` adds `HOT_SEARCH` (no path or import search)
and `HOT_IO` (no file, print, log or sleep) to the functions of the loop's
modules. The pre-commit and `incoming.py` run them; the tree stands at none.

`hot_numpy.py` stops a commit that adds numpy the interpreter runs in a loop
(`HOT_NUMPY`): numpy, scipy or cupy under any name, and `@`. A function is left
out where its C is proven to run instead (`tools.cores.bodied`, `held`), where
the function runs once (`laid`, `__init__`, a cached one) or where tools alone
call the function. A hand-written C's numpy twin grows only in a commit that
changes the C too (`HOT_TWIN`). The index is judged against `HEAD` over the whole
tree: a use moved to another function passes, another kind of use there does not.
`hot_numpy.py --path P` lists what stands, and `hot_ran.py ERRAND` which of it an
errand or a flight runs and at what share of the time. A walk runs 79 of the 1069
functions, 6.4 % of its time in them with the C they call; past the motion
control and the modal step, which are such calls, the dearest takes 0.6 %.
So what stands is ported where its share says so, not for the count.

`module_names.py` tells each name read of a module that no longer holds it
(`NAME_GONE`): a function moved takes its imports along, and the file that
breaks is not the one that changed.
`doc_names.py` holds the pages to the same: a `module.name` docs/ or the
README tells that its module no longer holds (`DOC_NAME_GONE`).
