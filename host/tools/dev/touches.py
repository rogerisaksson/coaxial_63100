"""What a change to each part of the tree reaches: a path's prefix, its suites."""
from tools.dev.suites import HEATED, OLLAMA, QUADS, VIEWS
from tools.dev.suites_named import (AEROBAT, AERO_CORE, ATLAS, BENCH, BOARD_IMAGE, BOARD_MEM, BOOT_CLIENT, BORNE,
                                    BROKER, BUSES, CI, CLASSES, CONFORMANCE, CONTROLLER,
                                    CTRL_CORE, DAQ_API, DAQ_CORE, DEPENDS, DRIVE_CORE, DRIVE_OBSERVER, DSP,
                                    EMULATOR, ENGRAMS, ERRANDS, FILTER_CORE, FINGER, GROUND, GVS, HELICOPTER, HOTSWAP, KERNEL,
                                    LAYOUT, LEAP, LIBM, MCP, MIRRORS, MODBUS_CORE, MPPI_CORE, NATIVE, NATIVE_BODY, NATIVE_HEAT,
                                    NATIVE_SYSID, OLLAMA_LINK, OLLAMA_RUNNER, ORTHO, PAINT, PARITY, PLACED, PLATFORM,
                                    PORTED, QUAD_STREAMS, QUICK, REGISTRY, RENDER, REPLAYS, SCENARIOS, SE3_CORE,
                                    SE3_GRIP, SENSORLESS, SERVO_CORE, SETUP, SHIELD, SHTP_CORE, SIGHT, SIMULATED,
                                    SOUND, SPREAD, STICTION, STRUCTURE, TERMS, THERMAL_APP, THERMAL_CORE, TICK, TUNE, VECTORIZED,
                                    VERIFIED, VIEWS_FLOOR, VIEWS_HUMANOID, VIEWS_KEYS, WALKED, WAYFINDER, WBC, WBC_CORE, WIRE, WIRE_MAP,
                                    WORKFLOW, WORLD_CORE, WRENCH)
from tools.dev.touches_boots import BOOTS
from tools.dev.touches_cores import CORES
from tools.dev.touches_dev import DEV
from tools.dev.touches_drawn import DRAWN
from tools.dev.touches_machine import MACHINE

# What a change to each part of the tree can plausibly have broken.
TOUCHES = (
    ('host/coaxial_ollama/debug.py',           OLLAMA + ('live:all',)),
    ('host/coaxial_ollama/replies.py',         OLLAMA + ('live:tools',)),
    ('host/coaxial_ollama/language.py',        OLLAMA + ('live:language',)),
    # The model's prompt line, walked whole.
    ('host/coaxial_ollama/spinner.py',         (*OLLAMA, WALKED)),
    ('host/coaxial_ollama/',                   OLLAMA),
    ('host/coaxial_mcp/tools.py',              (MCP, PARITY,
                                                'live:tools') + OLLAMA),
    ('host/coaxial_mcp/render.py',             (MCP, PARITY) + OLLAMA),
    ('host/coaxial_mcp/',                      (MCP, PARITY)),
    # The broker is the port itself: every session goes through it when one is up.
    ('host/coaxial/comm/broker.py',            (BROKER, DAQ_API,
                                                PARITY, WALKED)),
    ('host/coaxial/comm/ports.py',             (BROKER, MCP,
                                                OLLAMA_LINK)),
    ('host/coaxial/rig.py',                    (DAQ_API, SIMULATED, BOOT_CLIENT, BOARD_IMAGE, WALKED,
                                                *VIEWS)),
    ('host/coaxial/acquire/stream.py',         (DAQ_API, SIMULATED, WALKED)),
    ('host/coaxial/acquire/stamps.py',         (DAQ_API, SIMULATED, WALKED)),
    ('host/coaxial/acquire/record.py',         (DAQ_API,)),
    ('host/coaxial/acquire/fanout.py',         (DAQ_API, BROKER)),
    ('host/coaxial/acquire/reader.py',         (DAQ_API, WALKED)),
    ('host/coaxial/devices/calibration.py',    (DAQ_API, SIMULATED)),
    ('host/coaxial/devices/board.py',          (BROKER, SIMULATED,
                                                PARITY, MCP)),
    # A session's link is held open by the model's tools too (test_ollama_link's step 4).
    ('host/coaxial/comm/session.py',           (BROKER, MCP,
                                                PARITY, OLLAMA_LINK)),
    ('host/tools/target/session.py',           (BROKER,)),
    # The pure character renderers: a reading in, text out.
    ('host/coaxial/draw/orientation.py',       (SIMULATED, MCP,
                                                RENDER)),
    ('host/coaxial/graphics/engine.py',        (RENDER, *VIEWS)),
    ('host/coaxial/graphics/crew.py',          (RENDER, *VIEWS, WALKED)),
    ('host/coaxial/graphics/wireframe.py',     (RENDER, PAINT, GROUND, *VIEWS)),
    ('host/coaxial/graphics/ground_fan.py',    (GROUND, RENDER, *VIEWS)),
    ('host/coaxial/graphics/ground.py',        (GROUND, RENDER, *VIEWS)),
    ('host/coaxial/graphics/paint.py',         (PAINT, RENDER, *VIEWS)),
    ('host/coaxial/graphics/strokes.py',       (PAINT, RENDER, *VIEWS)),
    ('host/coaxial/graphics/shading.py',       (PAINT, RENDER, *VIEWS)),
    ('host/coaxial/graphics/lines.py',         (PAINT, RENDER, *VIEWS)),
    ('host/coaxial/graphics/shadow.py',        (PAINT, RENDER, *VIEWS)),
    ('host/coaxial/graphics/card.py',          (RENDER, *VIEWS)),
    ('host/coaxial/draw/easel.py',             (RENDER, NATIVE, *VIEWS)),
    ('host/terminal/views/show_orientation.py', (RENDER, NATIVE, *VIEWS)),
    ('host/terminal/views/drawn.py',          (RENDER, NATIVE, *VIEWS)),
    ('host/terminal/ui/ahead.py',              (NATIVE, *VIEWS, PAINT, WALKED)),
    ('host/coaxial/draw/ascii3d.py',           (SIMULATED,)),
    ('host/coaxial/draw/desk.py',              (SIMULATED,)),
    ('host/coaxial/draw/dial',                 (SIMULATED,)),
    ('host/coaxial/graphics/mesh.py',          (SIMULATED,)),
    ('host/coaxial/audio/',                    (STRUCTURE, SOUND)),
    ('host/tools/sim/soundbench.py',           (STRUCTURE, SOUND)),
) + MACHINE + DRAWN + (
    ('host/coaxial/graphics/quadcopter.py',    QUADS + (RENDER,)),
    ('host/coaxial/graphics/helicopter.py',    (HELICOPTER, RENDER, STRUCTURE)),
    ('host/coaxial/graphics/ornithopter.py',   (HELICOPTER, RENDER, STRUCTURE)),
    ('host/coaxial/graphics/aerobat.py',       (HELICOPTER, AEROBAT, RENDER, STRUCTURE)),
    ('host/lisp/aircraft/helicopter.lisp',     (HELICOPTER, STRUCTURE)),
    ('host/lisp/aircraft/ornithopter.lisp',    (HELICOPTER, STRUCTURE)),
    ('host/tools/cores/mppi',                  (MPPI_CORE, HELICOPTER, STRUCTURE)),
    ('mppi/',                                  (MPPI_CORE, HELICOPTER, STRUCTURE)),
    ('host/tools/cores/se3.py',                (SE3_CORE, SE3_GRIP)),
    # A bearing point's friction alone, the world's contacts' too (wbc_world.c: se3_rubs, se3_kept).
    ('se3/src/se3_law.c',                      (SE3_CORE, SE3_GRIP, STICTION, TICK, STRUCTURE)),
    ('se3/src/se3_bits.h',                     (SE3_CORE, SE3_GRIP, STICTION, TICK, STRUCTURE)),
    ('se3/inc/se3.h',                          (SE3_CORE, SE3_GRIP, STICTION, TICK, STRUCTURE)),
    ('se3/',                                   (SE3_CORE, SE3_GRIP, STRUCTURE)),
    ('host/lisp/aircraft/aerobat.lisp',        (HELICOPTER, AEROBAT, STRUCTURE)),
    ('host/lisp/aircraft/',                    QUADS + (AERO_CORE, QUAD_STREAMS, HELICOPTER, AEROBAT)),
    ('host/coaxial/graphics/scenery.py',       QUADS + (RENDER, AEROBAT)),
    ('host/coaxial/graphics/horizon.py',       (STRUCTURE, VIEWS_FLOOR)),
    ('host/coaxial/graphics/arrows.py',        (STRUCTURE, ERRANDS, VIEWS_FLOOR)),
    ('host/coaxial/graphics/onboard.py',       QUADS),
    ('host/coaxial/graphics/inset.py',         QUADS + (SIGHT, VIEWS_HUMANOID)),
    ('host/coaxial/control/identify.py',       (STRUCTURE, NATIVE_SYSID)),
    ('host/tools/bench/sysid_drives.py',       (STRUCTURE, NATIVE_SYSID)),
    ('host/tools/sim/doorway.py',              (STRUCTURE, WAYFINDER)),
    ('host/tools/sim/margin.py',               (STRUCTURE, SHIELD)),
    ('host/tools/sim/finger.py',               (STRUCTURE, FINGER, PLATFORM)),
    ('host/tools/sim/grips.py',                (STRUCTURE, FINGER, PLATFORM)),
    ('wbc/inc/wbc_soa.h',                      (SHIELD, WBC_CORE)),
    ('wbc/src/wbc_soa.c',                      (SHIELD, WBC_CORE)),
    ('wbc/src/wbc_sil',                        (BUSES, WBC_CORE, TICK)),
    ('wbc/src/wbc_played.c',                   (BUSES, WBC_CORE, TICK)),
    ('wbc/src/wbc_beat.c',                     (WBC_CORE, TICK)),
    ('wbc/src/wbc_world.c',                    (WBC_CORE, TICK, STICTION)),
    ('wbc/inc/wbc_world.h',                    (WBC_CORE, TICK, STICTION)),
    ('wbc/test/harness_world.c',               (WBC_CORE, TICK, STICTION)),
    ('wbc/inc/wbc_beat.h',                     (WBC_CORE, TICK)),
    ('wbc/src/wbc_pass',                       (WBC_CORE, LEAP, EMULATOR, PORTED, BORNE, REGISTRY, TICK)),
    ('wbc/inc/wbc_pass.h',                     (WBC_CORE, LEAP, EMULATOR, PORTED, BORNE, REGISTRY, TICK)),
    ('host/tools/sim/observed.py',             (KERNEL,)),
    ('host/coaxial/node.py',                   (CONTROLLER, MCP)),
    ('host/coaxial/devices/ctrl.py',           (CONTROLLER, STRUCTURE)),
    ('host/coaxial/simulated/ctrl.py',         (CONTROLLER, STRUCTURE, WALKED)),
    ('host/terminal/views/show_session.py',    VIEWS + OLLAMA),
    ('host/terminal/views/session/',           VIEWS + OLLAMA),
    # A live view is a loop, a screen and a cable around a renderer that is
    # tested on its own.
    # The two pages the world's heat is judged on, their demo's loads and tour on native.
    ('host/terminal/views/show_rotor_observer.py', HEATED),
    ('host/terminal/views/rotor/',             HEATED),
    ('host/terminal/views/show_thermal_observer.py', HEATED),
    ('host/terminal/views/thermal/',           HEATED),
    ('host/terminal/ui/bindings.py',           (STRUCTURE, ORTHO, *VIEWS, OLLAMA_RUNNER,
                                                SIMULATED)),
    ('host/terminal/views/show_render.py',     (STRUCTURE, *VIEWS, OLLAMA_RUNNER)),
    ('host/terminal/views/gym.py',             (STRUCTURE, ORTHO, ERRANDS, VIEWS_HUMANOID)),
    ('host/terminal/views/show_humanoid.py',   (STRUCTURE, ORTHO, *VIEWS)),
    ('host/terminal/views/humanoid_keys.py',   (STRUCTURE, ORTHO, *VIEWS)),
    ('host/terminal/views/show_atlas.py',      (STRUCTURE, ATLAS, *VIEWS)),
    ('host/terminal/views/atlas/',             (STRUCTURE, ATLAS, *VIEWS)),
    ('host/terminal/pages/atlas.py',           (STRUCTURE, ATLAS, *VIEWS)),
    ('host/terminal/views/',                   (STRUCTURE, *VIEWS,
                                                SIMULATED)),
    ('host/terminal/ui/stage.py',              (STRUCTURE, *VIEWS, SIMULATED, QUICK)),
    # The image question a view's open asks.
    ('host/terminal/ui/asked.py',              (BOARD_IMAGE, STRUCTURE, *VIEWS)),
    ('host/terminal/ui/told.py',               (BOARD_IMAGE, STRUCTURE, *VIEWS)),
    ('host/terminal/ui/tty_out.py',            (STRUCTURE, *VIEWS, SIMULATED, WALKED)),
    # The frame rate's tuner, the mouse and a tube's frames, each walked whole.
    ('host/terminal/ui/tube_frames.py',        (STRUCTURE, *VIEWS, SIMULATED, QUICK, WALKED)),
    ('host/terminal/ui/rate.py',               (STRUCTURE, *VIEWS, SIMULATED, WALKED)),
    ('host/terminal/ui/console_mouse.py',      (STRUCTURE, *VIEWS, SIMULATED, WALKED)),
    ('host/terminal/ui/',                      (STRUCTURE, *VIEWS,
                                                SIMULATED)),
    ('host/terminal/compiling.py',             (STRUCTURE, VIEWS_KEYS, QUICK)),
    ('host/terminal/warmup.py',                (STRUCTURE, *VIEWS, WALKED)),
    ('host/terminal/cold.py',                  (STRUCTURE, *VIEWS)),
) + CORES + (
    ('host/tools/sim/warmed.py',               (STRUCTURE, QUICK, VIEWS_KEYS)),
    ('host/tools/sim/streams.py',              QUADS + (QUAD_STREAMS,)),
    ('host/tools/sim/wbc.py',                  (STRUCTURE, WBC, WBC_CORE, LEAP, WRENCH)),
    ('host/tools/sim/hop.py',                  (STRUCTURE, LEAP, WRENCH)),
    ('host/tools/sim/demand.py',               (STRUCTURE,)),
    ('host/tools/sim/ortho.py',                (STRUCTURE, ORTHO)),
    ('host/tools/sim/gvs',                     (STRUCTURE, GVS)),
    ('host/tools/sim/replay.py',               (STRUCTURE, REPLAYS)),
    ('host/tools/sim/scenarios.py',            (STRUCTURE, SCENARIOS)),
    ('host/tools/sim/engram_mc.py',            (STRUCTURE, ENGRAMS)),
    ('host/tools/sim/engram_scenes.py',        (STRUCTURE, ENGRAMS)),
    ('host/tools/sim/hotswap.py',              (STRUCTURE, HOTSWAP)),
    ('host/tools/sim/stunt_similarity.py',     (STRUCTURE, ENGRAMS)),
    ('host/tools/sim/player.py',               (STRUCTURE, SCENARIOS)),
    ('host/tools/sim/stunts.py',               (STRUCTURE, SCENARIOS)),
    ('host/tools/sim/staged.py',               (STRUCTURE, SCENARIOS)),
    ('host/tools/sim/jerk.py',                 (STRUCTURE,)),
    ('host/tools/sim/bench.py',                (STRUCTURE,)),
    ('host/tools/cores/manifest.py',           (STRUCTURE, MIRRORS, ORTHO)),
    ('host/tests/replays/',                    (REPLAYS,)),
    ('host/tools/cores/terms.py',              (STRUCTURE, TERMS)),
    ('host/tools/cores/',                      (WIRE, NATIVE, NATIVE_BODY, NATIVE_HEAT)),
    ('host/tools/dev/counts.py',               (OLLAMA_RUNNER,)),
    ('host/tests/takes/',                      (ORTHO, SCENARIOS)),
    # The bench's suite, run in a process of its own by the emulator's and the fake board's.
    ('host/tests/conformance_',                (CONFORMANCE, EMULATOR, WIRE)),
    ('host/tests/',                            ()),          # a suite itself, a file beside them by who reads it (`readers`)
    # Firmware and protocol: the byte-level master is the point of it - but the
    # portable core is also compiled and run on this host, which is the only
    # check on it that does not need a cable.
    ('modbus/',                                (MODBUS_CORE, CONFORMANCE, MCP)),
    # The SHTP layer is hardware-free like the Modbus core, so the host build
    # is what covers it.
    ('shtp/',                                  (SHTP_CORE,)),
    # The decimating filter is hardware-free the same way, and its design lives
    # on the host beside it.
    ('filter/',                                (FILTER_CORE,)),
    ('ctrl/',                                  (CTRL_CORE, WALKED)),
    ('aero/',                                  QUADS + (AERO_CORE, QUAD_STREAMS, WIRE, NATIVE, EMULATOR)),
    ('wbc/',                                   (WBC_CORE, LEAP, EMULATOR, PORTED, BORNE, REGISTRY, CLASSES, VECTORIZED, LIBM,
                                                PLATFORM, SHIELD)),
    ('world/',                                 (WORLD_CORE, SERVO_CORE, NATIVE, NATIVE_HEAT, EMULATOR, WALKED)),
    ('host/coaxial/acquire/bessel.py',         (FILTER_CORE, STRUCTURE)),
    # The control law is hardware-free like the SHTP layer; its suite closes
    # the loop through a motor model.
    ('drive/',                                 (DRIVE_CORE, DRIVE_OBSERVER, WORLD_CORE, WALKED)),
    ('host/coaxial/devices/drive.py',          (SENSORLESS, SIMULATED,
                                                PARITY)),
    ('host/coaxial/model/sensorless.py',       (SENSORLESS,)),
    ('host/motor/',                            (SENSORLESS, DRIVE_CORE, DRIVE_OBSERVER,
                                                CONTROLLER)),
    ('host/coaxial/control/commission',        (SENSORLESS,)),
    ('host/tools/bench/commission.py',         (STRUCTURE, SENSORLESS)),
    # The stage constants and the host control loops are design arithmetic with
    # closed-form checks; the Monte Carlo drives the compiled law.
    ('host/coaxial/model/inverter.py',         (SENSORLESS,)),
    ('host/coaxial/model/blocks.py',           (SENSORLESS, DRIVE_CORE)),
    ('host/coaxial/control/motion.py',         (SENSORLESS, SIMULATED)),
    ('host/tools/sim/montecarlo.py',           (STRUCTURE, DRIVE_CORE)),
    ('host/tools/sim/looks.py',                (STRUCTURE, ORTHO)),
    ('host/tools/sim/strides.py',              (STRUCTURE, ORTHO)),
    ('host/tools/sim/look.py',                 (STRUCTURE, ORTHO)),
    ('host/tools/sim/normal.py',               (STRUCTURE, ORTHO, DSP)),
    ('host/tools/sim/fbx.py',                  (STRUCTURE, ORTHO, DSP)),
    ('host/tools/sim/identify.py',             (STRUCTURE, DSP)),
    ('host/tools/sim/suite.py',                (STRUCTURE,)),
    ('host/tools/sim/tune.py',                 (STRUCTURE, TUNE)),
    ('host/tools/sim/telemetry.py',            (STRUCTURE, TUNE)),
    ('host/tools/sim/runtime.py',              (STRUCTURE, TUNE)),
    ('host/tools/sim/gate.py',                 (STRUCTURE, TUNE)),
    ('host/tools/sim/quad_',                   QUADS + (QUAD_STREAMS,)),
    ('host/tools/sim/leasttime',               QUADS),
    # BENCH: firmware in the main loop is what slows the board (the thermal
    # observer's per-poll ADC and SPI reads; a poll that lost a Modbus byte).
    # The wire: its shapes, and the kept maps a change of them is held to (WIRE_MAP).
    ('comms/',                                 (WIRE, NATIVE, EMULATOR, CONFORMANCE, MCP,
                                                BENCH, WIRE_MAP, WALKED)),
    ('board/src/board_mem.c',                  (BOARD_MEM, EMULATOR, CONFORMANCE)),
    ('board/',                                 (WIRE, NATIVE, NATIVE_BODY, NATIVE_HEAT, EMULATOR, CONFORMANCE,
                                                MCP, PARITY, BENCH, WALKED)),
    ('core/',                                  (EMULATOR, CONFORMANCE, BENCH)),
    # Renode's cores, sent along with a job or taken where it starts: the bus suite's limb, the placement's test.
    ('host/tools/emu/probes.py',               (EMULATOR, BUSES, PLACED)),
    # A Renode kept ahead, walked whole on processes of the kit's own.
    ('host/tools/emu/warm.py',                 (EMULATOR, WALKED)),
    ('host/tools/emu/',                        (EMULATOR,)),
    # Hardware-free like the filter: the host build covers it; board/'s glue is the bench's.
    ('thermal/',                               (THERMAL_CORE, THERMAL_APP, NATIVE_HEAT, CONFORMANCE,
                                                BENCH)),
) + BOOTS + (
    # The acquisition engine is hardware-free like the observer, so the host
    # build covers it; the glue that reads the converter is board_daq.c and the
    # bench's, and the record's bytes cross the wire.
    ('daq/',                                   (DAQ_CORE, CONFORMANCE, PARITY,
                                                BENCH, WALKED)),
    ('host/coaxial/model/thermal.py',          (THERMAL_CORE, SENSORLESS,
                                                STRUCTURE)),
    ('host/coaxial/model/thermal_app.py',      (THERMAL_APP, SIMULATED)),
    # A NOTEBOOK EXAMPLE reaches the library and nothing else reaches it.
    ('notebook_examples/',                     (STRUCTURE,)),
    # And the file the notebooks are written FROM.
    ('host/tools/notebooks/make_notebooks.py', (STRUCTURE,)),
    # A document can only break the docs index and the phrase table.
    ('docs/structure.py',                      (ATLAS, OLLAMA_RUNNER)),
    ('docs/PROTOCOL_VERSIONS.md',              (OLLAMA_RUNNER, WIRE_MAP)),
    ('docs/',                                  (OLLAMA_RUNNER,)),
    ('CLAUDE.md',                              (OLLAMA_RUNNER,)),
    # The agent's settings: its hooks are proven in the layout's suite.
    ('.claude/',                               (LAYOUT,)),
    ('README.md',                              (OLLAMA_RUNNER,)),
    # PowerShell around the Python.
    ('terminal/',                              (STRUCTURE,)),
    ('system_terminal.',                       (STRUCTURE, SETUP)),
    ('env.ps1',                                (STRUCTURE, DEPENDS, SETUP)),
    ('env.sh',                                 (STRUCTURE, DEPENDS, SETUP)),
    # Setup's screen, walked whole.
    ('host/tools/setup/console.py',            (SETUP, STRUCTURE, DEPENDS, WALKED)),
    ('host/tools/setup/',                      (SETUP, STRUCTURE, DEPENDS)),
    ('host/terminal/loader.py',                (SETUP,)),
    ('host/terminal/pages/',                   (SETUP,)),
    ('host/run_tests.ps1',                     (STRUCTURE,)),
    ('setup.',                                 (STRUCTURE, DEPENDS, SETUP)),
    ('setup/',                                 (STRUCTURE, DEPENDS, SETUP)),
    # What the tree asks of a new machine, written where setup reads it.
    ('host/requirements',                      (DEPENDS, STRUCTURE)),
    ('host/constraints.txt',                   (DEPENDS, WORKFLOW, PLATFORM)),
    # The jobs' inputs from outside, pinned and kept (test_workflow holds the table to its fetcher).
    ('.github/',                               (WORKFLOW, SPREAD, CI, VERIFIED, STRUCTURE)),
) + DEV + (
    # Neither the CAD export nor the schematic is read by a suite.
    ('render/',                                ()),
    ('electronics/',                           ()),
    ('datasheets/',                            ()),
    ('.gitignore',                             ()),
    ('.vscode/',                               ()),
    # A path takes the first row that prefixes it (scope.pick): the rows that
    # hold others come last.
    ('host/coaxial/simulated',                 (SIMULATED, WALKED,
                                                PARITY) + OLLAMA),
    ('host/coaxial/control/',                  (CONTROLLER, SENSORLESS, SIMULATED)),
    ('host/coaxial/devices/thermal.py',        (NATIVE_HEAT, SIMULATED,
                                                PARITY, MCP)),
    ('host/coaxial/model/rooms.py',            (NATIVE_HEAT, SIMULATED)),
    ('host/coaxial/',                          (SIMULATED, PARITY,
                                                MCP)),
    ('host/tools/',                            OLLAMA),
)
