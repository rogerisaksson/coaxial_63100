# Memory and Resource Leak Identification

Python memory, native heap, file descriptors and handles, sockets, threads,
child processes and the C11 cores' memory errors are audited by two tools:
`host/tools/dev/leak_audit.py`, a process's static and dynamic checks, and
`host/tools/sim/leaks.py`, the robot's running sessions.

## 1. Optional Toolchain Setup

`psutil` and `pytest` come with `host/requirements.txt`; `tracemalloc`,
`warnings` and `gc` with Python; `gcc` with the toolchain `setup.ps1` installs
(WinLibs on Windows). The optional analyzers live in
`host/requirements-leaks.txt`, imported only where called, so bench PCs and CI
run without them:

```powershell
.\setup.ps1 -Leaks
# or directly through the pinned lock:
python -m pip install -r host/requirements-leaks.txt -c host/constraints.txt
```

- **`pytest-leaks`**: CPython reference-count leak plugin, run as
  `pytest -R 3:3` on `host/examples/pytest_production_line.py` unless
  `--suite` names another. Reference counts need a debug CPython exposing
  `sys.gettotalrefcount`; elsewhere `leak_audit.py pytest-leaks` says which of
  the two is missing and passes.
- **`memray`**: native C and Python heap profiler (`memray run --native`).
  Wheels target Linux and macOS (`; sys_platform != 'win32'`); on Windows, or
  with `--container`, `leak_audit.py memray` runs memray in the
  `coaxial-runner:latest-3.12` container (4 CPUs, 8 GB).
- **`cppcheck`**: Optional C11 static analyzer shipped alongside MinGW `gcc` on
  Windows WinLibs and standard Linux packages.

## 2. Callable Audit Commands

`leak_audit.py` takes one mode; `--suite` (repeatable) replaces a mode's
default suites, `--jobs` the parallelism. `leaks.py` reads memory as the
process's private bytes: MuJoCo's arenas and the C cores' blocks are native,
out of `tracemalloc`'s sight.

```powershell
# 12 suites under -W default::ResourceWarning: an unclosed file, socket, pipe or subprocess
python -X utf8 host/tools/dev/leak_audit.py warnings

# A workload (--target native|relays|recordings) warmed 3 times, then --cycles (default 15):
# private MB, handles/FDs, threads, children, gc objects, the top 5 tracemalloc lines;
# exit 1 where handles, threads or children grew or a ResourceWarning was caught
python -X utf8 host/tools/dev/leak_audit.py python --target native --cycles 20

# CPython reference-count leak check (debug CPython builds exposing sys.gettotalrefcount)
python -X utf8 host/tools/dev/leak_audit.py pytest-leaks

# memray --native over leaks.py relays (4 relays, 40 passes) or --script FILE: stats, summary
python -X utf8 host/tools/dev/leak_audit.py memray --container

# cppcheck over the first-party C trees + gcc -c -O1 -fanalyzer on each tracked .c, in parallel
python -X utf8 host/tools/dev/leak_audit.py c-static --jobs 24

# AddressSanitizer + UndefinedBehaviorSanitizer over 15 C11 core suites in the Linux container
python -X utf8 host/tools/dev/leak_audit.py c-asan

# warnings, python and c-static; memray and c-asan too with --container
python -X utf8 host/tools/dev/leak_audit.py all --container

# Worlds laid anew as a restart lays them (--relays 16, --passes 300): MB a relay on the
# loop's own collector and collected through, the old worlds' models and bodies still held
python -X utf8 host/tools/sim/leaks.py relays

# 3 recordings begun and ended as the page's R does: hooks and writer processes left behind
python -X utf8 host/tools/sim/leaks.py recordings

# Each page (or the pages named) drawn 200 and 1000 frames, each run a process apart:
# kB and objects a frame, the kinds grown most
python -X utf8 host/tools/sim/leaks.py pages --frames 200 1000

# The same measured on another tree's host/ first, then here
python -X utf8 host/tools/sim/leaks.py relays --against TREE
```

## 3. Triage and Verification Workflow

1. **Separate warm-up from linear leaks**: `python` runs the workload 3 times
   before the first snapshot; `relays` lays 3 worlds and waits for the held
   builds (`tools.cores.held.settled`) before counting, then counts the later
   half; `pages` takes the difference of two lengths. A bounded cache
   plateaus; a leak grows with cycles, relays or frames.
2. **Trace exact allocation stacks**: `python` prints the five lines that grew
   most (`tracemalloc` at 10 frames, `compare_to(snap0, 'lineno')`) for
   Python objects; `memray` prints `memray stats` and `memray summary` of a
   `--native` profile for allocations in C extensions, MuJoCo and the
   compiled C11 libraries.
3. **Eliminate C11 UB and dangling state**: Run `leak_audit.py c-static` and
   `leak_audit.py c-asan` whenever C11 cores, harnesses, or CPython C
   extensions (`host/tools/cores/quick*.c`) change. `c-asan` runs with
   LeakSanitizer off (`detect_leaks=0`) and reports memory errors and
   undefined behaviour; leaks are `-fanalyzer`'s (static) and
   `memray --native`'s (at run time).
4. **Verify teardown invariants across platforms**: Run affected suites through
   `run_tests.py` on Windows and Linux (`--container`, plus `--container sve2
   --bare` for C11 cores), confirming zero `ResourceWarning` lines and zero
   handle, FD, thread, or child-process drift.

## 4. Leak Rules at Every Commit

`host/tools/dev/leak_static.py` holds the leak audits' findings as rules:
the pre-commit runs them on every staged text and `incoming.py` on what a pull
or a rebase brings in. `depends_hooks_kit.py` plants a fault for each and
holds the tree to none.

- `LEAK_OPEN`, `LEAK_PROC`, `LEAK_TEMP`: a handle, a `subprocess.Popen` or a
  `mkdtemp()` folder is a `with` item, ended in a `finally`, returned, or kept
  on an object whose class ends it.
- `LEAK_THREAD`: a thread is a daemon or joined.
- `LEAK_QUEUE`: a queue or `deque` of long-running code has a bound, or its
  reason for none in `UNBOUNDED`.
- `LEAK_PYREF` (`leak_glue.py`): in the CPython glue's C, no C-API call comes
  before a new reference is tested against NULL.

Hits in files round 7 rewrites and in the glue's C stay in `APART` rows: told,
a commit stopped only past its row.
