# Architecture: Host

The library: three domains, the rig and the wire, the board's devices,
acquisition, the MCP server, the local model's runner. Where the boards
run: [electronics](electronics.md); the terminal: [views](views.md).
Findings: [host](../findings/host.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/rig`). A row here says
what the module does not.

Three domains; imports run one way: `coaxial` -> `machine`, `motor`.

| Word | Is |
| --- | --- |
| motor | the PMSM a board drives, `motor/` |
| board, node | one Coaxial63100 on a bus; as a `machine` node, `coaxial.node` |
| host | the computer the library runs on |

```text
motor/              drivetrain.md
machine/            any board family, no import of one: robotics.md, and
                    each subject's modules in the subject's document
coaxial/            rig.py = Coaxial63100, the front door; cli and __main__
                    (python -m coaxial), errors, memory (the host's RAM, for
                    the preload and the model pick); node (the family for
                    machine: Coaxial node, joint, surface, rotor, torque);
                    profiles/ (a motor's drive record and stand-in model, a
                    JSON file a motor)
coaxial/comm/       the wire: transport (Modbus RTU framing, CRC), wire (the
                    payload codecs), protocol (ops, versions), broker and
                    broker_client (one port, many sessions), session, ports
                    (which port a board is on), hostclock (the board's time on
                    this host, an emulated board's virtual seconds), bench (a
                    transaction's share of the wire)
coaxial/devices/    one subsystem per functional area: board (the
                    composition), subsystem (the bases), system, link, afe
                    and analog, calibration and scaling, gpio, the gate drive
                    (gates, gate_drivers), the SPI parts (imu, angle; sensor:
                    the polled part's interface), power, thermal, drive,
                    boot, ctrl, wbc, aero - 0x6E devices 0-4 and 8-14
coaxial/acquire/    0x6E devices 5-7: capture (the measurement ring), daq (a
                    task), clock (the cycle counter tied to this host's); the
                    surface (acquisition: a Stream of records), the rig's
                    task and stream (the rig's mixins), record, reader,
                    fanout (one ring, many readers), bessel (the anti-alias
                    chain's design)
coaxial/model/      inverter, sensorless, blocks: drivetrain.md; the thermal
                    network, thermal_app and rooms: thermals.md
coaxial/control/    motion, commission, identify: drivetrain.md
coaxial/kalman/     estimators: thermal_ident and thermal_anchor
                    (thermals.md), observer (drivetrain.md)
coaxial/simulated/  the stand-in, acquire/, drive/ and thermal/ beside the
                    stand-in's devices: electronics.md
coaxial/graphics/   the renderers: views.md
coaxial/audio/      what is heard of a craft: views.md
coaxial/draw/       the 2D drawings: views.md
coaxial_mcp/        MCP server over stdio: the board's tools (tools, schema;
                    bus: the interfaces, the nodes, the link's health), the
                    repository's documents (docs; detail: how much a reader
                    gets), names said loosely resolved (names), render
coaxial_ollama/     the local model with the board's tools: the bench prompt
                    (bench, debug, turn, commands), the plan runner (runner,
                    plan, plans/), the host's model (capability, daemon,
                    pull), the robot's prompt (gynoid) and the crafts'
                    (pilot), a decision model (decide): MODELS.md
tools/notebooks/    the example notebooks' sources, a module an area, each a
                    short paper (parts: the cells all share); make_notebooks
                    writes notebook_examples/, checked in executed; current
                    lays or runs again the papers behind the sources
```

- `Board` (`devices/board.py`): one subsystem per annotation; `parts()`
  reads the subsystems back. A 0x6E device is
  `class X(Device, device=protocol.DEVICE_X)`; ops are `IntEnum`s in
  `protocol.py`.
- Interfaces with real + simulated implementations: `Acquisition`,
  `PolledSensor`, `GateControl`, `BootControl`. `GateStage` is concrete.
- `wire.py` names the wire's scales (`CENTI`, `MILLI`, `MICRO`, `NANO`,
  `Q16`, `BYTE_FRACTION`) and a `Reader` reads each (`r.centi()`,
  `r.q16()`, `r.fraction()`). Decorators: `afe.powered` (a reading refused
  while AFE_ON is off), `subsystem.remembered` (a fetch cached),
  `forgetting` (a writer clearing the named fetches).
- `session.py`: `open_session()` takes a URL as named, a serial port named
  alone - through its broker where one serves it, never another port in its
  stead -; none named, the broker's board, else a port that answers
  (`ports.discover`, this desk's `links.PORT` first); with none answering,
  `native://` (the firmware's C on this host) where a compiler builds the
  firmware, else Renode where Renode runs, else the stand-in;
  `COAXIAL_FALLBACK=simulated` falls back to the stand-in at once.
  `broker.py`: one port, many sessions (loopback 8763); after 3 s of quiet
  the broker reads the board's version for the attached clients, the
  firmware dropping a silent host's rail claims after 10 s.
