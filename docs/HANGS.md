# Deadlock, Lock-Order, and Infinite-Loop Analysis

This document explains how to check the Python host and C11 cores for
deadlocks, AB-BA lock-order inversions, hung subprocesses, and infinite loops.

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

- `cppcheck` (WinLibs MinGW beside `gcc`): static C11 checks for infinite
  loops, constant conditions, and unsigned underflow.
- Docker + `coaxial-runner`: runs multi-threaded C11 cores compiled with
  ThreadSanitizer (`-O1 -g -fsanitize=thread`).

## Running `hang_audit.py`

All static and dynamic checks live in
`host/tools/dev/hang_audit.py` and `host/tools/dev/hang_static.py`:

```powershell
# Parallel Python AST audit (Popen+PIPE+wait, lock-order cycles, manual acquire)
python -X utf8 host/tools/dev/hang_audit.py static-py

# Parallel C11 static audit (unsigned >= 0, if-guarded cond_wait, spin loops)
python -X utf8 host/tools/dev/hang_audit.py static-c

# Runtime Linux-style Lockdep lock-order graph audit across concurrent suites
python -X utf8 host/tools/dev/hang_audit.py lockdep

# Live watchdog classifying stalls as deadlock (0% CPU) vs infinite loop (spin)
python -X utf8 host/tools/dev/hang_audit.py watchdog --timeout 60

# Optional pytest-timeout check
python -X utf8 host/tools/dev/hang_audit.py pytest-timeout --timeout 30

# Multi-threaded C11 ThreadSanitizer (data races + lock-order inversions)
python -X utf8 host/tools/dev/hang_audit.py c-tsan

# Run static + lockdep (+ c-tsan when --container is passed)
python -X utf8 host/tools/dev/hang_audit.py all --container
```

## Interpreting Results

- **`static-py` / `static-c`**: flags structural deadlock and non-termination
  hazards across all tracked Python and first-party C11 files.
- **`lockdep`**: instruments `threading.Lock` and `threading.RLock` in a
  directed lock-order graph (`outer -> inner`) and catches potential AB-BA
  cycles and non-reentrant self-deadlocks even without a live collision.
- **`watchdog`**: monitors CPU usage and live `py-spy` stack samples when a
  subprocess exceeds `--timeout`, distinguishing `DEADLOCK_OR_WAIT` (low CPU,
  static stacks) from `INFINITE_LOOP_OR_SPIN` (sustained high CPU) before
  cleaning up the full process tree.
- **`c-tsan`**: compiles C11 worker pools (`mppi_pool.c`, `vision_epi.c`,
  `harness_world.c`, `world_drive.c`) with `-fsanitize=thread` inside the
  Linux container to detect thread data races and mutex order inversions.
