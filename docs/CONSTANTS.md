# Single-Source Constant Policy and Magic-Constant Audit

Control, estimation, actuation, and firmware parameters live in declarative
specifications or named single-source configuration headers rather than
unjustified inline literals inside runtime functions.

## Authoritative Owners

- **Hardware and build specifications (`.toml`):**
  `host/machine/library/*.toml`, `host/machine/humanoids/*.toml`, and
  `host/machine/aircraft/crafts.toml` state physical dimensions, actuator
  ratings, thermal limits, and airframe properties.
- **Static meta-compiler and design ratios:**
  `host/machine/body/compile.py`, `host/machine/body/compile_ratios.py`,
  `host/machine/body/compile_laws.py`, `host/machine/body/peripherals_cfg.py`,
  `host/machine/aircraft/compile.py`, and `host/machine/aircraft/design.py`
  solve derived control-law tables once per build and cache them in
  `.cache/compiled/`.
- **C11 twin and firmware defaults:**
  `drive/inc/drive_defaults.h`, `mppi/inc/mppi.h`, `wbc/inc/wbc_model.h`,
  `board/inc/board_limits.h`, and `comms/inc/comms_limits.h` define compiled
  defaults and bounds mirrored against host Python by `host/tests/test_mirrors.py`.
- **Module-level named constants:**
  Algorithmic tolerances, timeouts, and polling intervals that do not vary by
  robot build are declared as `UPPER_CASE` module constants or `#define` macros
  with units and rationale in their owning file.

## Allowed Inline Literals

Inline numeric literals inside function bodies are permitted only for:

- Established mathematical and physical equations (unit conversions, powers of
  10, bitmasks, `20 * log10` dB scaling, `sqrt(5)` golden ratio, Taylor and
  minimum-jerk polynomial coefficients, Xorshift32 shifts).
- Small structural dimensions, array indices, and halves/thirds/quarters.
- Declarative geometry, hardware layout, and rendering palette modules.

## Running `magic_audit.py`

Run the automated anti-regression check directly or through `test_mirrors.py`:

```powershell
python -X utf8 host/tools/dev/magic_audit.py --check
python -X utf8 host/tools/dev/run_tests.py --file test_mirrors.py
```

`host/tests/mirror_generated.py` enforces zero `magic_audit.breaches()` on
every push.
