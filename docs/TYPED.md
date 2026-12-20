# Typed Python for the Tree's Own Code

The tree's own Python under `host/`, its tests aside, is read by pyright in
strict mode. The errors that name a wrong program are held: each file's count
of each rule only falls.

```powershell
python -X utf8 host/tools/dev/typed.py                 # the errors held, by rule
python -X utf8 host/tools/dev/typed.py --show reportCallIssue --path host/coaxial/rig.py
python -X utf8 host/tools/dev/typed.py --check         # 1 where a file is past its row
python -X utf8 host/tools/dev/typed.py --write         # lay host/tools/dev/typed_rows.py
```

## What Is Held

`typed.HELD` names the rules:

- A wrong program: an argument, a call, an attribute, an index, an operator, an
  optional, a name possibly unbound or undefined, an override, an assignment,
  a return.
- The dead: an import, a variable, a function or a class unused; a private name
  read outside its module; a test that cannot fail.

Strict mode's unknown-type family (`reportUnknown*`, a parameter or type
argument unannotated) is not held yet: most of it is the libraries' untyped
surface, numpy's and MuJoCo's, not ours. Neither is what the machine decides,
such as an import missing here.

## The Rows

`host/tools/dev/typed_rows.py` holds each file's count of each held rule; its
`VERSION` names pyright and Python (a table another reader laid is not held).
The pre-commit reads the staged files as git holds them, beside setup's checks:

- A staged file past its row stops the commit.
- A row the code lowered is laid and staged.
- A table staged with a row above HEAD's, laid by the same reader, stops.
- A new file holds none.

## Deviations

A held rule is set aside on one line only where no correct program does without
it, named there with `# pyright: ignore[rule]`, and told here with its measure:

- `host/tools/sim/pace.py`, `sampled`: `sys._current_frames()` (reportPrivateUsage).
  The sampler reads the main thread's stack from its own thread every 0.5 ms;
  the standard library's one public way, `faulthandler.dump_traceback`, gives
  the same stack at 0.8 to 31 ms a sample against 14 to 106 us, and would be
  the heaviest load of what it measures. CPython's C calls through ctypes walk
  the thread list without the lock it is read under; a timer's signal does
  not exist on Windows.
