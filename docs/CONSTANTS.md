# Single-Source Constant Policy and Magic-Constant Audit

Control, estimation, actuation and firmware parameters live in declarative
specifications or named single-source headers, never as bare literals inside
runtime functions. `host/tools/dev/magic_audit.py` audits the function bodies
of the control and firmware code for literals the policy does not allow.

## Authoritative Owners

- **Hardware and build specifications (`.toml`):**
  `host/machine/library/*.toml` (cells, control, gearboxes, inverters,
  materials, motors, propellers, servos, world),
  `host/machine/humanoids/*.toml` (the robot's builds) and
  `host/machine/aircraft/crafts.toml` state dimensions, ratings, thermal
  limits and airframes.
- **Static meta-compiler and design ratios:**
  `host/machine/body/compile.py`, `host/machine/body/compile_ratios.py`,
  `host/machine/body/compile_laws.py`, `host/machine/body/peripherals_cfg.py`,
  `host/machine/aircraft/compile.py` and `host/machine/aircraft/design.py`
  solve the derived tables once per build and cache the tables in
  `.cache/compiled/`.
- **Generated C headers:** `host/tools/cores/defaults.py --write` writes
  `drive/inc/drive_defaults.h` and `mppi/inc/mppi.h` from the Python single
  source; `host/tools/cores/model.py --write` writes `wbc/inc/wbc_model.h`.
  `test_mirrors.py` holds each header to the generator's output byte for byte.
- **Firmware limits:** in `board/`, `comms/` and `thermal/`, only
  `board/inc/board_limits.h` (the drivers') and `comms/inc/comms_limits.h`
  (the wire's) define a macro named with a limit suffix (`OWNED`: `_MAX_HZ`,
  `_POLL_HZ`, `_BUF`, `_BAUD`, `_WAIT_MS`, `_LEASE_MS`, `_DTG_MAX`,
  `_MAX_ADDITIONS` and the rest); nothing in `board/` includes the comms
  limits, and each host copy of a firmware macro equals the macro (`MIRRORS`),
  all held by `test_mirrors.py`.
- **Module-level named constants:** tolerances, timeouts and polling intervals
  that no build varies are `UPPER_CASE` module constants or `#define` macros,
  with units and reason, in the owning file.

## Allowed Inline Literals

`magic_audit.breaches()` reads function and method bodies only; a module's or
a class's own assignments are named constants already. A literal passes as:

- a structural number: an integer in `TRIVIAL_INTS` (0-10, 12, 13, 16, 24, 32,
  36, 60, 64, 90, 100, 128, 169, 180, 255, 256, 360, 1000, 1024, 3600), a float
  in `TRIVIAL_FLOATS` (0.0625, 0.25, 0.5, 0.75, 1.5, 2.5, the whole 0-4, 6, 8,
  10, 12, 24, 60, 90, 100, 180, 360, 3600, and 1e-300, 1e300), a power of ten
  from 1e-15 to 1e15, a power of two or an all-ones mask (2^n - 1), a hex
  literal, or an integer index (a Python subscript, after `[` in C);
- a textbook formula's number, judged on the literal's own line: 20 beside
  `log10`, `LN10`, `power(10.0` or `exp` (decibels), 5 beside `sqrt(5.0)`,
  2e-3 beside 1e-3 and 2e-9 beside 1e-9 (central differences), the xorshift
  shifts (17 beside `^=` and `>>`; 11, 12, 25 and 27 beside `^=` or the
  multiplier `0x2545F4914F6CDD1D`);
- in C, text the scan never reads: preprocessor lines, comments, strings,
  `case N:` labels and initializer blocks (a file-scope or `static const`
  table).

The audit skips `__init__.py`, `*_rows.py` and every generated file (line 1
says "not by hand"), and eight files by name: `EXEMPT_PY` (aircraft
`senses.py`, law `latent.py` and `stride.py`, process `placed.py`) and
`EXEMPT_C` (`aero_turn.c`, `drive_math.c`, `wbc_blas.c`, `wbc_libm.c`:
polynomial and Rodrigues approximations, CBLAS enums).

## Numbers That Say What They Are

A number stays where it is used when `host/tools/dev/known_numbers.py` can tell
what it is, under every root:

- an equation's or a standard's, every number of the set in the one statement
  (`EQUATIONS`: luma's weights, the sRGB curve, a quintic, Runge-Kutta's);
- a polynomial's: three coefficients or more in Horner's form, or three numbers
  or more of seven digits in one function, which a fit gave and no hand did;
- a hash's or a generator's, with its shifts and masks;
- one said to be: `known(<the equation, the solver, the form>)` in a comment on
  its line or the line above, or in the docstring of its function for all of it.

Outside the audit's roots a place names a number too: a parameter's default, a
keyword's value, the count a `linspace` lays. A timeout, a threshold or a tuned
gain is none of these: name it, with its unit and reason.
`host/tools/dev/same_meaning.py` proves that naming changed nothing.

## At Every Commit

The pre-commit and `incoming.py` run `host/tools/dev/magic_static.py` over all
own Python and C, tests aside, and stop a commit that adds:

| Rule | What the commit adds |
| --- | --- |
| `MAGIC_NUMBER` | a number inside a function that the audit does not allow; a command line's `add_argument` states its own |
| `MAGIC_NAME` | a file's name, an absolute path, an address or a port inside a function |
| `MAGIC_COPY` | a named constant that a spec or another module already states: one word of the name and the value the same |
| `MAGIC_UNSAID` | a named number with no comment on the line or over the block |
| `MAGIC_CODE` | a whole number past one that `==`, `!=` or a `case` tells a code by: name the code where the codes are laid; a count, a remainder and a standard's own (`known(<which>)`) are none |

Under `PY_ROOTS` and `C_ROOTS` one inline number stops the commit. Elsewhere the
index is judged against `HEAD` over the whole tree: a commit stops where a rule's
hits grow, so a value moved or swapped passes. The tree stands at none
(`magic_static.py` lists what does, `--path P` each line), so a commit that adds
one is the one that is stopped.

## Running `magic_audit.py`

```powershell
python -X utf8 host/tools/dev/magic_audit.py --check
python -X utf8 host/tools/dev/run_tests.py --file test_mirrors.py
```

Each breach prints as `path:line (scope): inline literal V`, the scope a
function, `Class.method` or `c_body`; `--check` exits 1 on any breach. The
audit covers 18 Python packages (`PY_ROOTS`: `host/machine/` aerobat,
aircraft, eyes, helicopter, identify, law, moves, ornithopter, process,
senses, solver, stack, way; `host/coaxial/` control, devices, kalman, model,
simulated) and 10 C trees (`C_ROOTS`: `aero/src`, `board/src`, `ctrl/src`,
`drive/src`, `filter/src`, `mppi/src`, `se3/src`, `thermal/src`, `wbc/src`,
`world/src`). `test_mirrors.py` holds the breaches at zero
(`test_no_unjustified_magic_constants` in `host/tests/mirror_generated.py`).
