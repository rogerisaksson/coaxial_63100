# Memory and Resource Leak Identification

Memory, file-descriptor, handle, socket, thread, subprocess, GPU, and C11 heap
leaks are audited with a layered toolkit covering both Python and C11 layers.

## 1. Optional Toolchain Setup

Core runtime tools (`psutil`, `tracemalloc`, `warnings`, `gc`, `pytest`, `gcc`)
are installed via `host/requirements.txt`. Optional leak-hunting packages live
in `host/requirements-leaks.txt` so bench PCs and CI stay unaffected:

```powershell
.\setup.ps1 -Leaks
# or directly through the pinned lock:
python -m pip install -r host/requirements-leaks.txt -c host/constraints.txt
```

- **`pytest-leaks`**: CPython reference-count leak plugin (`pytest -R stab:run`).
  Reference-count tracking requires a debug CPython build exposing
  `sys.gettotalrefcount`; on standard release builds `leak_audit.py pytest-leaks`
  reports the missing debug symbol cleanly instead of failing.
- **`memray`**: Native C and Python heap profiler (`memray run --native`).
  Wheels target Linux and macOS (`; sys_platform != 'win32'`); Windows hosts
  run `memray` in `coaxial-runner` via `leak_audit.py memray`.
- **`cppcheck`**: Optional C11 static analyzer shipped alongside MinGW `gcc` on
  Windows WinLibs and standard Linux packages.

## 2. Callable Audit Commands

Use `host/tools/dev/leak_audit.py` for static and dynamic leak sweeps and
`host/tools/sim/leaks.py` for long-horizon simulation, recording, and 3D view
growth checks:

```powershell
# Unclosed files, sockets, pipes, subprocesses, SharedMemory (-W default::ResourceWarning)
python -X utf8 host/tools/dev/leak_audit.py warnings

# Repeated-cycle tracemalloc + psutil (private/USS, handles/FDs, threads, children) + gc
python -X utf8 host/tools/dev/leak_audit.py python --target native --cycles 20

# CPython reference-count leak check (debug CPython builds exposing sys.gettotalrefcount)
python -X utf8 host/tools/dev/leak_audit.py pytest-leaks

# Native C + Python heap profiling and leak trees (native on Linux/macOS, Docker on Windows)
python -X utf8 host/tools/dev/leak_audit.py memray --container

# Parallel static C11 analysis (cppcheck + gcc -c -O1 -fanalyzer across first-party C11 files)
python -X utf8 host/tools/dev/leak_audit.py c-static --jobs 24

# Dynamic AddressSanitizer + UndefinedBehaviorSanitizer over C11 core suites in Linux container
python -X utf8 host/tools/dev/leak_audit.py c-asan

# Long-horizon simulation restarts, recording teardown, and per-frame terminal page memory slope
python -X utf8 host/tools/sim/leaks.py relays
python -X utf8 host/tools/sim/leaks.py recordings
python -X utf8 host/tools/sim/leaks.py pages --frames 200 1000
```

## 3. Triage and Verification Workflow

1. **Separate warm-up from linear leaks**: Run warm-up passes before snapshots
   (`tracemalloc`, `psutil`, `leaks.py pages --frames 200 1000`) and check
   growth across two intervals. Bounded caches and one-time GPU/Vulkan thread
   pools plateau; real leaks scale linearly with cycles or frames.
2. **Trace exact allocation stacks**: Use `tracemalloc` snapshot diffs
   (`compare_to(snap0, 'traceback')`) for Python objects and
   `memray tree --leaks` for native allocations in C extensions, MuJoCo, and
   compiled C11 libraries.
3. **Eliminate C11 UB and dangling state**: Run `leak_audit.py c-static` and
   `leak_audit.py c-asan` whenever C11 cores, harnesses, or CPython C
   extensions (`host/tools/cores/quick*.c`) change.
4. **Verify teardown invariants across platforms**: Run affected suites through
   `run_tests.py` on Windows and Linux (`--container`, plus `--container sve2
   --bare` for C11 cores), confirming zero `ResourceWarning` lines and zero
   handle, FD, thread, or child-process drift.
