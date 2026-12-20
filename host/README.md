# Host software for coaxial_63100

```text
host/
  motor/            a PMSM: model, catalog, loads, identification; imports nothing here
  machine/          the executive: actuators over IO nodes, programs, any board family
  coaxial/          the Coaxial63100 inverter; Coaxial63100 (rig.py) is the front door
  coaxial_mcp/      MCP server: the board as sixteen tools over stdio
  coaxial_ollama/   the local-model runner, and what dbg.py drives
  board_chat.ps1    preflight + prompt loop: coaxial_ollama/bench.py's
  dbg.py            the prompt loop one layer down: /py and /sh cost no tokens
  testline/         production line: plans and their limits
  examples/         read_board.py (measure, judge nothing),
                    pytest_production_line.py (where limits belong)
  tests/            the suites, a script each; run_tests.ps1 is the interface
  terminal/         python -m terminal: the front page, pages/, views/ (show_*.py)
  tools/            scripts by function, a folder each:
    dev/            the relay (run_tests.py), the hooks, the maps, the ledger; fresh.py, a new
                    machine from nothing to the front page
    setup/          what setup.ps1 and setup.sh share, and the terminal's install page
    target/         build and flash (build_and_flash.py), find the board's port, hold the port
    bench/          measurements against the board, one question a script
    thermal/        the thermal model against the board: identified, validated
    render/         a page's frame to text and PNG (page.py), the renderer's checks
    sim/            the drive's Monte Carlo; the robot's scenarios, stunts, falls and pace;
                    the crafts' flights
    cores/          the C cores' gcc build and ctypes harnesses, native:// (native.py)
    emu/            the board's MCU on Renode (board/emu): the launcher
    notebooks/      the papers' sources (make_notebooks.py, current.py)
  lisp/             the robot's and the crafts' texts: humanoid/, aircraft/
  gcode/            the takes as G-code (`machine.texts.gcode`)
  pyproject.toml    the package, coaxial63100: pip install -e host/
  requirements.txt  what the host imports, a reason each; constraints.txt one version each
                    (tools/dev/pinned.py); requirements-<area>.txt an optional area's:
                    3d, face, gpu, hangs, leaks, linux
  data/             run transcripts, created on first run
```

## Quick start

```python
from coaxial import connect, disconnect

boards = connect([1])                  # unit ids; (unit, baud) or (unit, baud, port) per entry
for board in boards:
    board.afe.on()                 # powers the ADC reference: off, every channel is mid-scale
    print(board.analog.ntc_temperature(), board.analog.dcbus_voltage())
disconnect(boards)
```

`Coaxial63100` is the front door for one board - the AFE preflight, the supply
put back as found, the subsystems by name (`.daq`, `.imu`, `.angle`, `.thermal`,
`.gates`, `.drive`). The front door's example is in
[../README.md](../README.md); the notebooks are `../notebook_examples/`.
`pip install -e host/` makes the packages importable anywhere and hands out
`coaxial`, `coaxial-dbg` and `coaxial-mcp` as commands; `pyproject.toml` reads
the dependencies from `requirements.txt`, so the two cannot drift. From a shell:

```text
python -m coaxial all
python -m coaxial temp
python -m coaxial pins E
```

The layering - subsystems over protocol over transport over codecs - is in
[../docs/architecture/host.md](../docs/architecture/host.md).

## Acquisition, end to end

```python
daq = device.daq
daq.enable()                         # powers the analog front end
print(daq.catalogue())               # everything this board can record
daq.configure('phaseU', 'NTC')       # names in any spelling, or a list

with daq:                            # start, and stop however it goes
    rec = daq.read(-1)               # blocks for the first, takes the lot

t = daq.series(rec, 'time')          # one channel, one plain list
ntc = daq.series(rec, 'ntc')
for i in range(len(ntc)):
    print(t[i] - t[0], ntc[i])
```

The frame already says what each column is, so a plot needs no help naming the
columns - `df.filter(like=' (A)')` is the currents and `df.filter(like='PWMU')`
the U leg, in plain pandas.

`series()` is the common case - one channel's values - and takes the name as
loosely as `configure()` does, because a long channel name is what makes the
shape worth having. `columns()` is the whole table the same way. A record
underneath carries `start_time`, `dt` (MEASURED, from the gap to the next),
`channel_name`, `samples`, and `value('NTC')` for one of them.

`with daq` is the bracket a task wants and not for tidiness: a script that
dies between `start()` and `stop()` leaves the board sampling, and the next run
is refused until somebody clears the board by hand.

`daq.enable()` powers AFE_ON, which powers the converter's REFERENCE and
not only the signal path: off, every channel reads exact mid-scale and the
NTC exactly 25.00 C - plausible, and not a measurement. The enable is on
the acquisition rather than on `afe` because the rail is REFERENCE COUNTED - a
claim taken by the acquisition is released when the session closes, Ctrl+C
included, while `board.afe.on()` takes one that nothing gives back.

## Notebooks

```python
df = daq.frame(rec, scaled=True)     # time index, a column per channel
df['NTC (C)'].rolling(50).mean().plot()

with daq:                            # a rolling window, live
    for df in daq.frames(window=2.0, seconds=10, scaled=True):
        redraw(df)
```

`frame()` gives a DataFrame indexed by time with one column per channel - the
sampled pins included, so a gate duty and the current the duty produced are
columns of the SAME record. `scaled=True` adds real-unit columns from the
board's own calibration beside the codes.

`frames()` is the live case, keeping the last `window` seconds of RECORDS and
building each frame from them, so nothing is concatenated and nothing grows. A
plot that trims by hand becomes the bottleneck that fills the board's ring,
which is the bookkeeping the window exists to take away. Drawing is plain
matplotlib - `notebook_examples/acquisition.ipynb` draws the phase currents
live over the gate duties that drove them.

pandas is imported **where called**, so the library still runs on a bench
without pandas: `columns()` is a dict of plain lists, which is what `DataFrame`
takes anyway.

`notebook_examples/motion.ipynb` needs no board at all: a stepper's move and
ring, a servo's sag corrected, the sensorless observer against the shaft. The
paper then closes `coaxial.model.blocks`'s chain - ramp, d-axis probe, speed
loop, current loop, plant - and `identify` (`motor.sysid`) pulls R, Ld, Lq and
lambda back out of the run, a standard error each; last, the 5230SL turns an
APC20x10E up to 6717 rpm and back at 37 V, the model laid over the stand's 22
rows.

`notebook_examples/drive.ipynb` ranks five sensorless observers over drawn
plants, then searches the firmware's own compiled law across the 23-63 V link
sweep (`tools/sim/montecarlo.py`, sharded on the relay) - each link voltage's
tune and robustness, and the speed where back-EMF alone loses the rotor.
`notebook_examples/commissioning.ipynb` is the bench-day procedure end to end -
the motor measured step by step, identified, a tune searched against the motor,
the calibration record written, the drive verified - rehearsed on the
firmware's image on Renode, the stand-in where none runs, until a motor can
answer. Every notebook is checked in with outputs and reads without running.

**Zero and span belong to the calibration block**, not to the acquisition one:
they write the calibration record, so they live with the record.
`board.calibration.compensate(name, gain=, offset=)` writes one
channel's gain and offset into the calibration record - classic offset then
gain, `(code - offset) * gain`, in the order the board applies them. `gain` is a
plain multiplier in the call and parts per million on the wire. Either may be
left out to keep what the channel has.

```python
cal = device.board.calibration
cal.tare('phaseU', auto=True, save=False)   # measure now, write it
cal.tare()                                  # every current channel, saved
```

`tare()` is a measurement and then a `compensate()`: with `auto` the host reads
a burst and writes the mean as the offset, and with `auto=False` the board does
both in one op. Refused with the AFE off - the AFE powers the converter's
reference, so every channel reads exact mid-scale and a tare against mid-scale
stores a plausible number that means nothing. The board keeps the tare either
way: `save=True` commits the record to flash, so the next session and every
other host read the channel the same way.

**Single shot.** `daq.capture('phaseU', 'phaseV')` is the opposite of a stream:
no chain, nothing gating the capture, every sweep the loop manages becoming a
record until the ring is full - and only then does the slow link get involved.
The board samples ahead of the link for as long as the ring lasts, which is what
a ring is for. `records` defaults to what the board says the ring holds at the
stride, so the burst ends when the buffer is full rather than at a number
somebody guessed, and nothing is dropped by construction.

**Buffers.** `daq.configure_buffer(10000)` sizes the circular buffer in RECORDS.
With a broker in the path the buffer is the BROKER'S ring, and every client on
the broker - another process, another thread, a view and a chat session at
once - reads the one ring from a private cursor without taking records from the
others. A reader lapped by the writer is told how many records were lost in
`buffered['lost']`; a gap nobody counted is the one outcome a shared ring must
not have.

`catalogue()` is the board's own list - analog channels and sampled pins off
`0x6D`, plus the sensor fields - each row saying the kind and whether
`configure()` can ask for the row. The sensor fields (orientation, acceleration,
rotation rate, magnetic field, shaft angle) ride any software-clocked record
since MINOR 7 - four-word SNAPSHOTS beside the sums:
`configure('phaseU', 'shaft angle')`, and `frame()` scales them. On older
firmware the rows are listed and refused with the reason.

`start()` puts a reader thread on the link and `read()` takes from the thread's
queue, so the loop body costs the link nothing. Every read's answer carries the
backlog, so pacing costs no extra round trip. `daq.buffered` is
both ends: `{'host', 'peak', 'dropped', 'backlog', 'reads', 'records',
'rate', 'lost', 'cursor'}`.

## Two rules the library keeps

**Nothing returns a status.** Every call produces a result or raises from
`coaxial.errors`. `connect()` has no partial success: a caller holding the list
knows every board in the list answered.

**Scaling comes from the board.** Every conversion lives in the calibration
record (`0x6E` device 3); `board.analog.scaling()` reads the record and the
cooked reads use the scaling. `NtcParams` and `DividerParams` (`scaling.py`)
override the scaling for a fixture with a calibrated meter - an argument, not
new firmware.

## Tests

```text
.\run_tests.ps1 --coverage 25   # ~25 % of every check, the cheapest per check first
.\run_tests.ps1 --offline       # the gate: the default suites, parity and bench left out
.\run_tests.ps1 --all           # every check: a board on COM4 and the live model too
.\run_tests.ps1 --structure     # the structure family: host/, the tree, the mirrors, the wire
.\run_tests.ps1 --file test_daq_api.py:capture   # one suite's tests by a word in their names
python examples/read_board.py   # the board, read end to end
```

The suites are `tests/`, their work `tests/work.json`; the relay, the relay's
options and CI: [../docs/architecture/tests.md](../docs/architecture/tests.md).
A missing cable is not a failing suite: every one opens through
`open_session()`, which falls back to `native://` where a C compiler builds the
board layer, else to the image on Renode, else to the stand-in.

## MCP server

```text
python -m coaxial_mcp --port COM4        # stdio JSON-RPC
python -X utf8 tools/dev/run_tests.py --file test_mcp.py   # drives it over stdio
```

`../.mcp.json` registers the server for this workspace, on COM4 with `--auto`:
the stand-in where nothing answers. Sixteen tools, not one per firmware
command, because the whole tool list is re-read on every turn:
`board_info`, `docs`, `self_test`, `analog_read`, `afe_power`, `devices`,
`digital_read`, `imu`, `angle`, `orientation`, `gpio_pin`, `gpio_port`,
`test_gate`, `thermal`, `program`, `link`.

Results are dense fixed-column text rather than JSON. Measured on the
seven-tool server, the same seven-channel reading:

```text
compact text (this server)            278 chars   ~69 tokens
JSON, indented, full key names       2457 chars  ~614 tokens
8.8x
```

The seven-tool list was ~560 tokens; a pin read cost 1 token of result, a
whole-board analog sweep 69. `board_info` returns the channel map once and
readings refer to short names afterwards. Errors are one line carrying the
way out:

```text
ERR DeviceStateError: the analog front end is off ... -> afe_power(action=on)
ERR ValueError: PB10 is USART3_TX and is refused in every mode
```

## The local model

`board_chat.ps1` is the way in, `board_chat` in a shell that took in env.ps1
or env.sh; the front page's BOARD CHAT page runs the same loop. Underneath,
`coaxial_ollama` hands the board's tools to a model under Ollama, with a
Python scope holding the live `board` and an allowlisted shell:

```text
python -m coaxial_ollama --plan coaxial_ollama/plans/bringup.yaml
python -m coaxial_ollama --ask "what does the NTC read right now?"
python -X utf8 tools/dev/run_tests.py --file test_ollama_tools.py   # no board, no ollama
```

The model measures, never told the limit and never asked for a verdict. `Limit`
(`testline/plan.py`, re-exported by `coaxial_ollama.plan`) judges in Python from
a file under revision control, so a step's result is traceable to the plan
rather than to a sampling temperature.

Defaults are read-plus-code: board reads, `run_python`, and programs from
`--allow`. Pin writes and the test gate need `--allow-writes`; `--confirm`
asks before every side effect; `--read-only` removes code and commands.
Every message, tool call and result lands in a JSONL transcript in `data/`.

## dbg.py: the cheap loop

The same board and tools with the cost turned down, for the questions asked
sixty times an afternoon:

```text
python dbg.py "the NTC reads exactly 25.00 - what is wrong?"
python dbg.py -q "which channel is the DC link?"       # answer only
python dbg.py -m auto -q "read the NTC"                # the model this host runs
python dbg.py --repl                                   # prompt loop
python dbg.py --no-board --file ../core/src/main.c "what configures ADC3?"
```

Where the tokens go, counted on this tree as `/ctx` counts them
(`coaxial_ollama.context`: four characters a token) with each tool's terse
text, which a local model under 30 B gets:

| | tokens per turn, before the question |
| --- | --- |
| the plan runner: bringup.yaml's 635-token prompt, 22 tools | ~2440 |
| `dbg`, default `--tools code` (15 tools) | ~1730 |
| `dbg --tools read` (12 tools) | ~1420 |
| `dbg --tools none` | ~340 |

Five choices, no magic: a 220-token system prompt, a tool subset
(`--tools read|code|pins|build|motion|docs|all|none`), `--words` capping the
answer, `think` off where supported, and old tool results stubbed to their first
line. Cost is tracked, not printed: `/cost` and `/ctx` show the cost,
`--budget N` stops the session at the budget.

The commands that cost nothing:

```python
Coaxial 63100> /py round(board.analog.ntc_temperature()["celsius"], 2)
Coaxial 63100> /sh cube-cmake --build --preset Debug
Coaxial 63100> /board simulated      # or auto, rs485, COM4 - no tokens
Coaxial 63100> /model auto           # swap the model; hands VRAM back first
Coaxial 63100> /node RL 2            # which node on the bus; 0 is broadcast
Coaxial 63100> /tools read           # reprice the turn
Coaxial 63100> /clear                # the cheapest command there is
```

`/py` and `/sh` work with ollama not running. Which model this host
runs, and why: [../docs/MODELS.md](../docs/MODELS.md).
