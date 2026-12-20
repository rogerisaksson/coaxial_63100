# Coaxial 63100

A three-phase BLDC inverter whose PCB sits coaxially behind an outrunner's
stator - 63 V, 100 A, an STM32H753VIT6 at 475 MHz - the firmware (the
application and a bootloader), the Python host that drives a board or
sequences boards into machines, and the emulation that runs the firmware with
no board. *Coaxial* is the placement: no coax cable or connector exists.

<p align="center">
  <img src="docs/img/rotor_observer.png" width="760"
       alt="The rotor observer page, the demo's rotor at 2 803 rpm">
</p>

*Figure 1. The rotor observer on the stand-in: the demo up at 2 803 rpm on
the 50 A clamp, 0.64 kW into the motor, the estimate 0.01 deg off the
model's rotor.*

**Where to read.** New here, no board on the desk: section 1, then a
notebook. Writing Python against a board or a machine: sections 2 to 4.
Changing the tree: section 7. The insides: sections 8 and 9.

## 1 Start here: no board needed

Everything in this section runs on this machine alone; a board joins later.

```powershell
powershell -ExecutionPolicy Bypass -File .\setup.ps1   # pull, check, install, build, emulate, papers
. .\env.ps1                                           # each shell: PATH + aliases
.\system_terminal.ps1                                 # terminal front page
```

On Linux or macOS:

```bash
./setup.sh                  # check, install (apt or Homebrew), the Python environment, the C cores
source ./env.sh             # each shell: the environment active
./system_terminal.sh        # terminal front page
```

**Look.** On the front page pick a page by letter: the motor controller
turns a demo rotor, the robot walks. L steps the pages' boards, kept for the
next run: `native://` (SIM, the first), the image on Renode (EMU), the board
(NAT). Q leaves the terminal, ESC returns to the front page.

**Run.** Open a paper in [notebook_examples/](notebook_examples/README.md)
and Run All: each runs unchanged, on the firmware's own image or on the
stand-in.

**Write.** Five lines against the stand-in, software in the board's place:

```python
from coaxial import SIMULATED, Coaxial63100

with Coaxial63100(execution_mode=SIMULATED) as device:   # no board, no cable
    print(device)
    print(device.board.thermal.state())
```

**Ask.** `dbg "why is the NTC 25.00?"` asks the local model about the board;
`board all` measures with no model in the loop.

<details><summary>What setup does and needs</summary>

`setup.ps1` runs the stages below, each dependency checked before any is
fetched; `-Check` only reports. `setup.sh` does the same on Linux and macOS
for the terminal - `--check`, `--yes`; `--firmware` adds the firmware's
toolchain and images, `--ollama` the model's server, `--warm` the machines'
compiled control systems. `./system_terminal.sh` holds a key as held in a
terminal speaking the kitty keyboard protocol (VS Code's, kitty, WezTerm,
foot, iTerm2, Ghostty). `python -X utf8 host/tools/dev/linux_fresh.py` runs
the Linux setup on a fresh Ubuntu in a container: every C built
warning-free, the terminal read by xterm.js.

| stage | what the stage does | where |
| --- | --- | --- |
| `update` | git pull --ff-only; the pulled setup instead, if changed | `setup/update.ps1` |
| `check` | every dependency, nothing fetched: the plan | `setup/<area>.ps1` |
| `install` | the plan, after one yes (-Yes: none) | `setup/<area>.ps1` |
| `build` | both images, Debug and Release, zero warnings | `setup/build.ps1` |
| `emulate` | the Debug image on Renode, answering the library | `setup/build.ps1` |
| `notebooks` | the papers behind their sources, written and run | `setup/build.ps1` |

Python 3.12 to 3.14 is what CI runs the host on. The host is one package,
`coaxial63100` 1.6.0: `pip install -e host/`, which setup does.

`.\system_terminal.ps1 adc --simulated` (`./system_terminal.sh` alike, `-h`
the options) opens one page with no cable; `--frames N` ends the page after N
frames. The 3D pages raster on the GPU where a card answers (wgpu);
`COAXIAL_GPU=0` keeps them on the CPU. The robot's C cores are built for this
host's processor (`-march=native`, `-mcpu=native` on Arm); `COAXIAL_ISA=avx`,
`fma3`, `avx2`, `avx512`, `sve2` or `sme2` builds them for that target instead
(`host/tools/cores/build.py`). `run_tests.py --linux --arch arm64 --isa sme2`
runs the gate on an emulated Arm.

</details>

## 2 What the project is made of

| Part | Where | What the part is |
| --- | --- | --- |
| The board | `electronics/`, `datasheets/` | the inverter: the schematic, the bill of materials, the parts' datasheets |
| The firmware | `core/`, `board/`, `comms/`, the cores | C11: the application and a bootloader |
| The host | `host/` | Python: one board, boards into machines, the pages, the tools |
| The emulation | `board/emu`, `board/native`, `board/fake`, `host/tools/emu/` | the firmware run with no board |

The host's packages, in their own words:

| package | what the package is |
| --- | --- |
| `host/coaxial/` | The Coaxial63100 BLDC inverter: the board over the wire, the stand-in, the procedures |
| `host/coaxial_mcp/` | MCP server for the coaxial_63100 board |
| `host/coaxial_ollama/` | An Ollama-driven test runner for the coaxial_63100 bench |
| `host/machine/` | Machines over IO nodes: loops of float channels, programs a model writes, any board family |
| `host/motor/` | A PMSM: the constants and model, the motors and loads known here, their identification |
| `host/terminal/` | The terminal: the front page and the live views, as one process |
| `host/tools/` | Command-line scripts by function: dev, target, bench, thermal, render, sim, cores, notebooks |

5 machine types, each with limbs and routines (`Machine.discover`): `humanoid`,
`gynoid`, `quad`, `fixed_wing`, `ebike`.

## 3 Where the code runs

The same Python runs against a board, the firmware emulated, a stand-in or
no board: `execution_mode` says which.

| Mode | What runs | For |
| --- | --- | --- |
| `HARDWARE` | a board on a COM port | the bench |
| `SIMULATED` | the stand-in: software models claiming no hardware | pages and machines, no cable |
| `EMULATED`, `emulator://` | the firmware's own image on Renode's STM32H753 | validating the firmware |
| `EMULATED`, `native://` | the board layer and the cores built for this host | SIL and HIL, in real time |
| `VIRTUAL`, `DYNAMIC` | no board: actuators where told; joints as drives on a body under gravity | `Machine.discover` |

<details><summary>What each models, how fast, the fallback</summary>

- `emulator://`: the front end from the schematic and LTspice, the A1335, the
  BNO085 and the STO chain on the master's pilot modelled; conformance
  110/110; a limb of N boards on one RS485 bus; each UART at the rate the RCC
  and BRR set. Renode runs 3.8-4.5 wall s a board s under the drive.
- `native://`: TIM1, the ADCs, SPI and DMA, the front end and the parts
  modelled around the board layer: 18x headroom a board with the drive on;
  `?body=humanoid` the robot's 20 boards on 5 buses, a thread a limb, 2.2
  cores.
- Where no board answers: `native://` where a C compiler builds the board
  layer, else the image on Renode, else the stand-in - at once under
  `COAXIAL_FALLBACK=simulated`.
- No firmware source asks where the code runs; the target builds nothing of
  `board/fake`, `board/native`, `board/emu`.

</details>

## 4 Using the library

One board is a `Coaxial63100`; boards on a machine's buses are a `Machine`,
found and told what to do:

```python
from machine import SIMULATED, Machine
humanoid = Machine.discover('humanoid', execution_mode=SIMULATED)
print(humanoid.prompt())                                # what a model is told
humanoid.run('0 run=squat times=2\n0 run=walk stride=15')
```

<details><summary>A recording, the board's own clock on each sample</summary>

```python
from coaxial import Coaxial63100
with Coaxial63100(port='COM4') as device:      # execution_mode=SIMULATED: no cable
    daq = device.daq
    daq.open(); daq.enable(); device.set_time_from_pc()
    daq.configure('phaseU', 'NTC')                  # names in any spelling
    daq.start()                                     # reader thread drains the board
    for r in daq.read(-1):
        print(r.start_time, r.dt, [(s.name, s.value) for s in r.samples])
```

</details>

<details><summary>A sensorless start on native://, armed through the pilot</summary>

The stage armed as in the schematic - the master's pilot, the
interlock, no bypass - and the drive's gains from commissioning's arithmetic
on the record:

```python
import time
from coaxial import EMULATED, Coaxial63100
from coaxial.control.commission import Commissioning
from coaxial.simulated.sto import PILOT_VOLTS

with Coaxial63100(port='native://', execution_mode=EMULATED) as rig:
    rig.board.afe.on()
    rig.pilot(PILOT_VOLTS)                          # the STO chain supplies the drivers
    while not all(row[2] for row in rig.gates.interlock()):
        time.sleep(0.1)
    rig.gates.on()
    print(Commissioning(rig).gains()['written'])    # PI, injection, Kalman, crossover
    rig.drive.write(id_ref=0.0, iq_ref=5.0)
    rig.drive.on('sensorless')
    time.sleep(1.0)
    pairs = rig.drive.params()['motor_pole_pairs']
    print('%.0f rpm' % (rig.drive.state()['omega_hat'] / pairs * 9.549))
    rig.drive.off()
```

</details>

<details><summary>The board's heat, and what the envelope leaves</summary>

```python
from coaxial import EMULATED, Coaxial63100
with Coaxial63100(port='native://', execution_mode=EMULATED) as rig:
    print(rig.board.thermal.state())
    print(rig.board.thermal.budget())
```

</details>

<details><summary>The library's rules</summary>

- `r['NTC']` is the board's sum, `r.value('NTC')` the mean, `r.samples` the
  per-channel structs; `daq.catalogue()` lists what can be recorded.
- `device.motion`: `stepper`, `servo`, `velocity` (arm the stage first).
- Everything raises rather than returning a status. Channels and parts come
  from the board.
- `host/machine/` imports no board: a family (`coaxial.node`) is loaded by
  `Nodes.discover` when installed.
- `host/machine/aircraft/`: the quad, the helicopter, the ornithopter and the
  aerobat behind the 3D craft pages.

</details>

## 5 The pages

13 pages on the front page, each drawn in braille on the terminal:

| page | titled | what the page shows |
| --- | --- | --- |
| `adc` | METER BRIDGE | every analog channel on a meter bridge |
| `aerobat` | AIRCRAFT XE AEROBATICS | one coaxial board flying a 3D monoplane through stunts and gates |
| `angle` | SHAFT ANGLE | the magnet and the air gap, on a protractor |
| `atlas` | SYSTEM ATLAS | the system as a tree in 3D, the terminal up to the shunts, opened a node at a time |
| `chat` | BOARD CHAT | the local llm, or claude with the board over MCP - the second question |
| `helicopter` | HELICOPTER | one coaxial board flying a 3D helicopter, the tail on a belt, through stunts and gates |
| `humanoid` | HUMANOID | a slender gynoid walking, the twenty joints on virtual actuators |
| `imu` | BOARD ATTITUDE | the board turned by the IMU, drawn from the STL |
| `motor` | MOTOR CONTROLLER | the gate drivers, or the rotor observer - the second question |
| `ornithopter` | ORNITHOPTER | two coaxial boards flying a 4-wing Dune ornithopter through stunts and gates |
| `quad` | QUAD | four coaxial boards lifting a frame, full tilt into the sky and a stop 10 cm up |
| `session` | SESSION | one dash over one port - analog, thermals, bridges, DIO, the IMU, the shaft angle |
| `thermal` | THERMAL OBSERVER | where the heat sits, drawn on the board |

<details><summary>Figures 2-4: the front page, the heat, the robot</summary>

<img src="docs/img/menu.png" width="760" alt="The front page">

*Figure 2. The front page on `native://`, the board turning in a corner.*

<img src="docs/img/thermal_observer.png" width="760"
     alt="The thermal observer: the board's heat map">

*Figure 3. The thermal observer: the board's heat network under 30 A a
phase, the drivers at 64-67 C, the hot swap with the least headroom.*

<img src="docs/img/humanoid.png" width="760"
     alt="The humanoid page: a robot rising under MuJoCo">

*Figure 4. The humanoid: a robot rising under gravity in MuJoCo, a drive a
joint, each joint's torque against the peak.*

Each drawn on the stand-in by `python host/tools/render/page.py <page>
--size 150 44 --frames <n> --png <file>`.

</details>

## 6 Notebooks

13 executed papers in `notebook_examples/`, each written from a module in
`host/tools/notebooks/`: acquisition, link, sensors, power_stage, thermal,
drive, controller, cycle, sequencer, machines, motion, applications,
commissioning.

[Start there](notebook_examples/README.md): what to do before the first
paper, and each paper in a line.

<details><summary>How the papers are made</summary>

Each a setup - what the paper runs on, the knob for the bench -, numbered
sections, results and references.

```powershell
python host/tools/notebooks/current.py         # those behind their sources
python host/tools/notebooks/make_notebooks.py --execute [area ...]
```

`setup.ps1` and every pull and rebase run the first command: a paper whose
code changed is run again, one whose prose alone did is laid, the outputs
kept.

</details>

## 7 Working in the tree

| Folder | What the folder holds |
| --- | --- |
| `core/`, `drivers/`, `cmake/` | CubeMX's generated code, the HAL, the toolchain files |
| `board/`, `comms/` | the hardware layer; the Modbus map and the device operations |
| the cores | portable C11, each built for the target and for this host (section 8) |
| `host/` | the Python host and the suites (`host/tests/`) |
| `setup/`, `terminal/` | setup's stages; a launcher a board view |
| `docs/` | the documents under References, this README's source |
| `notebook_examples/` | the papers, executed |
| `electronics/`, `datasheets/`, `electronic_simulations/`, `render/` | the schematic and BOM, the parts' datasheets, the LTspice runs the emulated front end is fitted from (a submodule), the board's 3D model |

```powershell
cube-cmake --build --preset Debug              # zero warnings; two images (app + bootloader)
python host/tools/target/build_and_flash.py    # --boot flashes the bootloader first
.\host\run_tests.ps1 --coverage 25             # ~25 %; --offline the gate; --all every check
.\host\run_tests.ps1 --linux                   # the same on Linux: CI's runner as local containers
python host/tools/dev/cover.py --readme        # the gate under coverage, into docs/RESULTS.md
python -X utf8 docs/structure.py               # every folder's purpose; a folder: its files' synopses
```

176 suites in `host/tests/`, each a plain script with a separate tally.

A run starts by measuring the host - the cores, the pace with every baton
busy (`host/tools/dev/machine_detector.py`) - and lays a suite's shards and
limit by the measure: GitHub's runner of two cores and a desk of thirty-two
run the same table of work (`host/tests/work.json`). On a desk a batch runs
below normal priority, a third of the cores, four at most, left to the user;
on a CI runner alone, at the width that does most work
(`host/tools/dev/background.py`); a benchmark (`--bench`) above normal.
Relays and containers book cores and commit in the machine's ledger
(`run_tests.py --ledger`). A run stops at the first red suite; `--measure`
runs every suite whole.

<details><summary>The commit cycle: what git's hooks do here</summary>

`setup.ps1` points git at `.githooks/`.

| Hook | What the hook does |
| --- | --- |
| `pre-commit` | by the rules in `host/tools/dev/`, stops a commit on a file past the token budget, a module brief past 100 characters, text not English, a sentence opening on `It` or `Its` (`named.py`), own C past its MISRA row (`misra.py`), own Python past pyright's (`typed.py`), `setup.ps1 -Check` faulting on a new machine, a module or a program written nowhere setup reads (`depends.py`), a wait with no end or a broken hot-loop rule (`hang_static.py`, `hot_static.py`), array work a loop leaves to the interpreter (`hot_numpy.py`), a value nothing states (`magic_static.py`), a function past an aerospace limit (`measured.py`); lays and stages this README; puts the suites CI last left red first in line (`ci.py`); tells, never stops, where no whole relay ran the tree (`verified.py`); then removes the recordings over two days old |
| `commit-msg` | English only in a commit's message |
| `pre-push` | to `main`, the same rules on all it adds; every `machine` module imported and the robot's first 1.5 s run headless; a fault stops the push |
| `post-merge`, `post-rewrite`, `post-checkout` | after a pull, a rebase and a commit checked out: the images built where behind their sources, the papers laid where behind theirs; the code a pull or a rebase brought in held to the pre-commit's wait and hot-loop rules, the faults told (`host/tools/dev/incoming.py`) |

This README is laid by `python host/tools/dev/readme.py` out of
`docs/README.src.md`: the lists read off the code, every path, import,
folder, hook and document named by hand held to the tree at every commit.

</details>

<details><summary>CI</summary>

One workflow (`.github/workflows/gate.yml`) on every push to main and every
pull request: both presets built warning-free and each image run on Renode,
the offline suites in eight parts a Python, the robot's C on SVE2 (an Arm
runner) and AVX-512 (an x86 runner with the ISA); a red job leaves the log's
tail as a comment on the commit.

</details>

## 8 Inside: the board and the firmware

Three phase shunts, the DC link and an NTC through the analogue front end,
sampled on TIM1 at 50 kHz; the gate drivers supplied by the STO chain.
The board's schematic and layout: [Coaxial-63100 on CircuitMaker](https://workspace.circuitmaker.com/Projects/Details/RogerIsakssonLehtipalo/Coaxial-63100).

<details><summary>The front end, the gate stage, the parts, the link</summary>

- **Measurement.** The shunts, the DC link and the NTC into ADC1-3 on TIM1:
  centre-aligned, the dead time from the calibration record, the break on
  PE15. Scaling lives once, in the calibration record.
- **The gate stage.** The drivers' supply comes from the STO chain, not the
  MCU: the master's pilot on the RS485 pair, the MCU's keepalive, FAULTOUT on
  the break ([HARDWARE](docs/HARDWARE.md)). Only gate op 1 sets MOE.
- **Parts.** An A1335 angle sensor on the shaft and a BNO085 IMU. What is
  fitted comes from the board (`0x6D` kind 4), never from a name.
- **The link.** One UART, the console or Modbus RTU: the ST-Link's virtual COM
  port, or RS485 on a limb of boards ([PROTOCOL](docs/PROTOCOL.md)).

</details>

The firmware is C11 in layers, `core/` (CubeMX) -> `board/` -> `comms/` ->
the portable cores, each core tested on this host through gcc.

The 13 portable cores: `aero/` `boot/` `ctrl/` `daq/` `drive/` `filter/`
`modbus/` `mppi/` `se3/` `shtp/` `thermal/` `wbc/` `world/`.

<details><summary>The layers, the drive, the heat, the bootloader</summary>

- `core/`: CubeMX, generated; edited only inside the `USER CODE` blocks.
- `board/`: the hardware, one API header a `board_<x>.c`
  (`comms/inc/board/<x>.h`).
- `comms/`: the Modbus map and the 0x6E device operations - command tables,
  a handler `h_<device>_<op>` each, requests read and replies written.
- The drive runs field-oriented current control each PWM period, the rotor
  angle from high-frequency injection at rest and the back-EMF above the
  crossover: 2 922 of a period's 9 500 cycles, the sample path from ITCM.
- The thermal core carries the board's heat network, the envelope - which
  drops MOE at the record's ceiling - and the observer.
- The bootloader loads the host's own build over the bus at 10 Mbit:
  `Coaxial63100.open()` loads the build into a board running another or
  waiting blank ([BOOT](docs/BOOT.md)).

</details>

## 9 Inside: data-oriented design

One shape on both sides: data in, a step, data out; memory laid once; the
order a table; the hardware at one edge ([ARCHITECTURE](docs/ARCHITECTURE.md)).

<details><summary>The shape, in the code</summary>

Target: static structs, a step touching the arguments only, tables of
function pointers walked in order; the board layer fills the buffers the
cores read.

```c
/* drive/inc/drive.h: one PWM period */
bool drive_step(drive_t *d, const drive_sample_t *in, bool stage_enabled,
                drive_out_t *out);

/* ctrl/src/ctrl.c: a part's regulator, by kind */
static const ctrl_regulate_fn REGULATORS[CTRL_KINDS] = {
  [CTRL_PI] = pi, [CTRL_ANGLE_HOLD] = angle_hold, [CTRL_DIRECT] = direct,
  [CTRL_SPEED_PI] = speed_pi
};
```

Host: numpy structured arrays, a field a channel and a row a board, stepped
every row at once; one edge polls and pushes over the transport, a lost
frame counted and never raised into a step
(`notebook_examples/cycle.ipynb`):

```python
f = cyclic.frame('w_target', 'omega_hat', 'w_ref', 'iq_ref', rows=len(legs))
edge = cyclic.edge(legs, 'drive', ins=('omega_hat',), outs=('iq_ref',))
TABLE = (
    (cyclic.slew, cyclic.state('Slew', n, rate=100.0), ('dt', 'w_target'), 'w_ref'),
    (cyclic.pi, cyclic.state('PI', n, kp=0.1, ki=0.3, limit=3.0),
     ('dt', 'w_ref', 'omega_hat'), 'iq_ref'),
)
log = cyclic.run((edge,), TABLE, f, CYCLES, PERIOD)
```

</details>

## 10 Results

Generated at `81f1dadb` by `python host/tools/dev/cover.py --readme`: one
offline run (`host/tools/dev/run_tests.py --offline`), the Python under
coverage.py, the C under gcov. ST's generated code - CubeMX's core/, startup and
cmake/stm32cubemx/, the HAL - is not counted.

| Code | Lines | Covered |
| --- | ---: | ---: |
| **Host**: host/'s Python, the emulation's C | 119424 | **76.3 %** |
| **Target**: the firmware's C, the target-only files uncovered | 10658 | **76.8 %** |

8298 checks in 157 suites: 8298 passed, 0 failed; 9 skipped, a board's.

Each suite and each part: [docs/RESULTS.md](docs/RESULTS.md).

**Bench.** The bench board is unmodified (R93 on +5): AFE_ON high unpowers
the drivers, and no current is measured while the board switches. Measured:
duty 1-100 % dry; three legs switching dry at 24-60.8 V, 25 and 50 kHz, the
thermal observer within 0.2 K of the thermistor after 120 s blind at 53.8 V;
26 pulse runs into 8 ohm at 25 and 31 V, 3.1-3.75 A.

## References

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) - the layout, the
  data-oriented design, the tests
- [docs/PROTOCOL.md](docs/PROTOCOL.md) - everything on the wire, and
  [docs/PROTOCOL_VERSIONS.md](docs/PROTOCOL_VERSIONS.md) - the history
- [docs/HARDWARE.md](docs/HARDWARE.md) - the board, before a measurement
- [docs/BOOT.md](docs/BOOT.md) - the bootloader and the flash map
- [docs/DIMENSIONS.md](docs/DIMENSIONS.md) - the robot's axes by drive type
- [docs/BOM.md](docs/BOM.md) - what the robot buys and prints, counted, and
  how the frame is put together
- [docs/MODELS.md](docs/MODELS.md) - the local model
- [docs/ENGRAMS.md](docs/ENGRAMS.md) - hot-swappable motor engrams and stunt similarity
- [docs/LEAKS.md](docs/LEAKS.md) - memory and resource leak checks for Python
  and C11
- [docs/HANGS.md](docs/HANGS.md) - deadlock, lock-order, and infinite-loop
  checks for Python and C11
- [docs/CONSTANTS.md](docs/CONSTANTS.md) - single-source constant policy and
  magic-constant audit gate
- [docs/MISRA.md](docs/MISRA.md) - MISRA C for the tree's own C: how each
  build is read, the rows each file is held to, deviations
- [docs/TYPED.md](docs/TYPED.md) - the tree's own Python under pyright strict's
  errors of a wrong program, each file held to its row
- [docs/RESULTS.md](docs/RESULTS.md) - the last measured run, written by
  `host/tools/dev/cover.py`
- [docs/FINDINGS.md](docs/FINDINGS.md) - what was measured and settled on the
  board, and by subject in [docs/findings/](docs/findings/): read the findings
  before investigating anything
- [docs/TODO.md](docs/TODO.md) - open work, and [docs/DONE.md](docs/DONE.md) -
  closed work

<!-- Laid by host/tools/dev/readme.py from docs/README.src.md: write that. -->
