"""The suites: their names, which join a run, the tiers (the path map: `touches`)."""
import ast
import re
from pathlib import Path

from tools.dev.suites_metacompiler import METACOMPILERS      # the static meta-compiler's suites
from tools.dev.suites_named import (AEROBAT, AERO_CORE, AFFORD, ATLAS, BALLISTIC, BEDSIDE, BASELINES, BENCH, BOARD_IMAGE, BOARD_MEM, BOARD_SINK, BOOT,
                                    BOOT_CLIENT,
                                    BOOT_CORE, BORNE, BROKER, BUSES, CAMERA, CHAIN, CHAIR_SEATED, CI, CI_LEDGER,
                                    CLASSES, COMPILED, CONFORMANCE, CONTAINER_RELAY, CONTROLLER, CORES_TOLD, CRAFT_PARTS, CRAFTS_DRAWN, CRAWL, CTRL_CORE,
                                    CYCLIC, DAQ_API, DAQ_CORE, DEPENDS, DESK, DOCKS, DRIVE_CORE, DRIVE_OBSERVER, DSP, DUCTED,
                                    EMULATOR, ENGRAMS, ERRANDS, FILTER_CORE, FINGER, FLEXED, FLOOR, FOURS, GATE, GAZE, GROUND,
                                    GROUNDWORK, GVS, GYNOID, HELI700, HELI700_FLOWN, HANDS, HAND_SOLIDS, HELICOPTER, HELIQUAD, HELIQUAD_BUILT, HELIQUAD_DRIVES,
                                    HOTSWAP, INTROSPECT, KERNEL, LAYOUT, LEAP, LIBM,
                                    LIVE_GYNOID, LIVE_MODEL, MCP, MIRRORS, MODBUS_CORE, MOVE_HANDOVER, FLOOR_MOVES, MPPI_CORE,
                                    NATIVE, NATIVE_BODY, NATIVE_HEAT, NATIVE_SYSID, ORTHO, ORTHO_TEXTS, PACE, PAINT,
                                    PARITY, PLACED, PLATFORM, PORTED, POSTURES, PROTOCOL_DOC, QP, QUAD, QUAD_COURSE,
                                    QUAD_PULL, QUAD_STREAMS, QUICK, REACH, REGISTRY, RELIEF, RENDER, REPLAYS, SAYS, SCENARIOS,
                                    SE3_CORE, SE3_GRIP, SENSORLESS, SERVO_CORE, SETUP, SHIELD, SHTP_CORE, SIGHT, SIMULATED,
                                    SITUATION, SMART, SOUND, SPREAD, STICTION, STRUCTURE, SUBSTRATE, SWEEP, SYSID, SYSID_LIVE, TERMS, TOLD, TURN_ENTRY,
                                    THERMAL_APP, THERMAL_CORE, TICK, TUNE, VAULT, VECTORIZED, VERIFIED, VIEWS_BUILT, VIEWS_ROOMS,
                                    VIEWS_CLOTHES, VIEWS_DEMO, VIEWS_FLYING, VIEWS_HOSES, VIEWS_INSET, VIEWS_QUAD,
                                    VIEWS_TERMINAL,
                                    VIEWS_QUAD_FLIGHT, VIEWS_SEGMENTS, WALKED, WASD, WAYFINDER, WBC, WBC_CORE, WEAR, WIRE, WIRE_MAP,
                                    WIRE_REQUESTS, WIRE_SHAPES, WORKFLOW, WORLD_CORE, WRENCH)
from tools.dev.suites_views import VIEWS      # every live view's suite, a file a subject


ROOT = Path(__file__).resolve().parents[2]           # host/

#: Where a run's parameters stand for its suites, as JSON or as given: `tools.sim.knobs` reads them there.
PARAMS_ENV = 'COAXIAL_PARAMS'

#: The structure family, first in every run: host/ holding together, the tree's shape, the
#: firmware and the host agreeing - one 17 k-token file before; every path on the atlas's trunk;
#: the robot's texts compiling and its law's code branchless; what its specs state compiled the same twice.
STRUCTURES = (STRUCTURE, LAYOUT, MIRRORS, WIRE_SHAPES, WIRE_REQUESTS, PROTOCOL_DOC, ATLAS,
              ORTHO_TEXTS) + METACOMPILERS

#: The subjects a change can be about: pick_tests.py asks the model to choose
#: from them, and each names one test_ollama_<tag>.py.
TAGS = {
    'tools': 'the tool surface: schemas, arguments, which tool answers what',
    'runner': 'the plan runner, the sandbox, and the test tooling itself',
    'prompt': 'SYSTEM, the per-turn hints, what the model is told',
    'link': 'the serial link: ports, probing, diagnosis, recovery',
    'render': 'how a result reaches the screen: columns, blocks, clipping',
    'bus': 'nodes, segments, unit ids, broadcast',
    'board': 'the board, its channels, its pins, the AFE',
    'reply': 'what an answer means: retypes, blank answers, nudges',
    'language': 'the session language, its lock, and the phrase table',
}

#: The ollama suites, a file a subject - 12 to 218 checks - a budget chooses among them.
OLLAMA = tuple('test_ollama_%s.py' % tag for tag in TAGS)

#: The arithmetic family, first on every machine and in every part of a gate - a part's runner its own processor:
#: what this machine computes (test_platform, each layer by its class) and the robot's own libm one set of bits under
#: one ulp (test_libm), before any suite whose outcome its arithmetic decides.
ARITHMETIC = (PLATFORM, LIBM)

#: The quad's suites: what a change to the quad reaches.
QUADS = (QUAD, QUAD_COURSE, VIEWS_QUAD, QUAD_PULL, SWEEP, TOLD, VIEWS_QUAD_FLIGHT,
         VIEWS_FLYING, VIEWS_INSET, STRUCTURE)

DEFAULT_SUITES = (STRUCTURES + (MODBUS_CORE, SHTP_CORE, DRIVE_CORE, DRIVE_OBSERVER, FILTER_CORE, THERMAL_CORE, THERMAL_APP,
                                DAQ_CORE, BOARD_MEM,
                                BOOT_CORE, BOOT_CLIENT, BOARD_IMAGE, WIRE_MAP,
                   CTRL_CORE, WORLD_CORE, SERVO_CORE, WALKED, WIRE, NATIVE, NATIVE_BODY, NATIVE_HEAT, NATIVE_SYSID, EMULATOR, BASELINES,
                   SENSORLESS,
                   BROKER, DAQ_API, CONTROLLER, GYNOID, SIGHT, RELIEF, CAMERA, GAZE, REACH, TERMS, GVS, REPLAYS, SCENARIOS, WBC,
                   WBC_CORE, LEAP, WASD, TURN_ENTRY, WRENCH, CHAIN, QP, SYSID, SYSID_LIVE, COMPILED, CORES_TOLD, QUICK, TICK, STICTION, VECTORIZED, LIBM, PLATFORM, PLACED, DEPENDS, SETUP, CI, CI_LEDGER, DESK, VERIFIED, WORKFLOW, SPREAD, CONTAINER_RELAY, SMART, PORTED, BORNE, REGISTRY, AFFORD, CLASSES, WEAR, ORTHO, POSTURES, FOURS, GROUNDWORK, SUBSTRATE, CRAWL, BEDSIDE, VAULT, BALLISTIC, DSP, KERNEL, SHIELD, WAYFINDER, SAYS, INTROSPECT, GATE, TUNE, FLOOR, SITUATION, BUSES, ERRANDS, DOCKS, CHAIR_SEATED, MOVE_HANDOVER, FLOOR_MOVES, ENGRAMS, HOTSWAP,
                   CYCLIC, QUAD, QUAD_PULL, FLEXED, BOARD_SINK, CRAFT_PARTS, CRAFTS_DRAWN, DUCTED, HELIQUAD, HELIQUAD_DRIVES, HELIQUAD_BUILT,
                   AERO_CORE, MPPI_CORE, SE3_CORE, SE3_GRIP, QUAD_STREAMS, QUAD_COURSE, SWEEP, TOLD, SOUND, HELI700, HELI700_FLOWN, FINGER, HANDS, HAND_SOLIDS, BOOT)
                  + VIEWS
                  + (RENDER, GROUND, PAINT) + OLLAMA
                  + (MCP, SIMULATED, PARITY,
                     BENCH))

#: The benchmarking suites (`run_tests.ps1 --bench`): what they time, timed at a benchmark's priority on the relay - each
#: suite's processes above normal, the host's other loads under them (`focus.relay`'s bench).
BENCHMARKS = (BENCH, PACE)

ALL_SUITES = DEFAULT_SUITES + (CONFORMANCE, LIVE_MODEL, LIVE_GYNOID, PACE)

#: Where each suite joins a tier, cheapest a check first (s a check: simulated 0.003,
#: ollama 0.019, core 0.03, parity 0.13, mcp 0.14, conformance 0.29, bench 5.0, live
#: 4.6). The ollama suites are in from the first tier, narrowed by their subject budget.
JOINS = (
    (10, SIMULATED),
    (12, DAQ_API),
    (12, CONTROLLER),
    (12, GYNOID),
    (12, SIGHT),
    (12, RELIEF),
    (12, CAMERA),
    (12, GAZE),
    (12, REACH),
    (12, TERMS),
    (12, GVS),
    (12, REPLAYS),
    (12, SCENARIOS),
    (12, WBC),
    (12, LEAP),
    (12, WASD),
    (12, TURN_ENTRY),
    (12, ORTHO),
    (12, POSTURES),
    (12, FOURS),
    (12, GROUNDWORK),
    (12, SUBSTRATE),
    (12, CRAWL),
    (12, BEDSIDE),
    (12, VAULT),
    (12, BALLISTIC),
    (12, DSP),
    (12, KERNEL),
    (12, SHIELD),
    (12, WAYFINDER),
    (1, SAYS),
    (2, INTROSPECT),
    (2, GATE),
    (12, TUNE),
    (12, FLOOR),
    (12, SITUATION),
    (12, BUSES),
    (12, WEAR),
    (12, ERRANDS),
    (12, DOCKS),
    (12, CHAIR_SEATED),
    (12, MOVE_HANDOVER), (12, FLOOR_MOVES),
    (12, ENGRAMS),
    (12, HOTSWAP),
    (12, WRENCH),
    (12, CHAIN),
    (12, CYCLIC),
    (12, QUAD),
    (12, QUAD_COURSE),
    (12, SWEEP),
    (12, TOLD),
    (12, SOUND),
    (12, FINGER),
    # The robot's build with hands given a bar, a mug and a bottle in its own world.
    (20, HANDS),
    # That hand as CAD solids against its physics.
    (20, HAND_SOLIDS),
    (12, QUAD_PULL),
    # A craft's frame that gives, its elements against theory; the board's heatsink, the crafts' shared parts in CAD; air through a duct: seconds each.
    (20, FLEXED),
    (20, BOARD_SINK),
    (20, CRAFT_PARTS),
    (20, DUCTED),
    # The crafts drawn of primitives held still; the heliquad's flight on its own rotors and on four boards; its solids, a kernel's minute and more.
    (20, CRAFTS_DRAWN),
    (20, HELIQUAD),
    (20, HELIQUAD_DRIVES),
    (20, HELIQUAD_BUILT),
    (12, QUAD_STREAMS),
    (12, BOOT),
    (15, MODBUS_CORE),
    (20, SHTP_CORE),
    # The control law against a motor model, and the commissioning against the
    # stand-in: a compiler and a few seconds, no cable.
    (20, DRIVE_CORE),
    (20, DRIVE_OBSERVER),
    # The anti-alias chain against the transfer function it was designed from,
    # and a tone fed through it: a compiler and a second.
    (20, FILTER_CORE),
    # The SOA envelope, same shape and same cost: a compiler and a second.
    (20, THERMAL_CORE),
    (20, THERMAL_APP),
    # The bootloader's core: a compiler and a second, and the one thing that
    # decides whether a blank node ever runs anything.
    (20, BOOT_CORE),
    (20, BOOT_CLIENT),
    # The image question on the same core: which image a board runs, and what each answer does to it.
    (20, BOARD_IMAGE),
    # The revisions' rule on the wire's kept maps: a reader of the C and a second.
    (20, WIRE_MAP),
    (20, CTRL_CORE),
    (20, WORLD_CORE),
    (20, SERVO_CORE),
    # The board's C, its stand-in, a live run and the rig in every state they come to: a compiler and a minute.
    (20, WALKED),
    (20, WBC_CORE),
    (20, SYSID), (20, SYSID_LIVE), (20, COMPILED), (20, CORES_TOLD), (20, QUICK), (20, TICK), (80, VECTORIZED), (20, LIBM), (20, PLATFORM), (80, STICTION), (20, PLACED), (20, DEPENDS), (20, SETUP), (20, CI), (20, CI_LEDGER), (20, DESK), (20, VERIFIED), (20, WORKFLOW), (20, SPREAD), (20, CONTAINER_RELAY), (20, SMART), (35, PORTED), (20, BORNE), (20, REGISTRY), (20, AFFORD), (20, CLASSES),
    (20, AERO_CORE),
    (20, MPPI_CORE),
    (20, SE3_CORE),
    (20, SE3_GRIP),
    (20, WIRE),
    (20, SENSORLESS),
    (35, PARITY),
    # Renode and the image: 47 s, 420 MB.
    (40, EMULATOR),
    # The baselines on Renode: an image built a commit, loaded, run against, cut, put back.
    (40, BASELINES),
    # The SIL/HIL engine, not a validation: a compiler and two seconds of real time.
    (40, NATIVE),
    (40, NATIVE_BODY),
    (40, NATIVE_HEAT),
    (40, NATIVE_SYSID),
    (45, MCP),
    (65, CONFORMANCE),

    # The bench guards the board's loop rates against a recorded baseline; the pace the robot's loop's, this
    # host's, a whole run's alone: its five errands one after another, 3-4 min.
    (70, BENCH),
    (100, PACE),
)

#: Where the live suite joins, and where it stops being one section. The live
#: suite is 4.6 seconds per check against conformance's 0.29 and simulated's
#: 0.003, so it is the last thing any budget buys.
LIVE_FROM = 75

#: Where the live suite runs whole, %.
LIVE_ALL_FROM = 95

#: The resolution a tier can be named at.
STEP = 5

#: Every tier that can be named, %.
TIERS = tuple(range(STEP, 101, STEP))


def plan_for(percent):
    """(suites, live sections) a percentage buys."""
    suites = list(STRUCTURES) + list(OLLAMA)
    suites += [name for at, name in JOINS if percent >= at]

    if percent >= LIVE_ALL_FROM:
        return tuple(suites), 'all'
    if percent >= LIVE_FROM:
        return tuple(suites), 'tools'
    return tuple(suites), None


# A cable is not a regression: every suite opens through open_session(), which
# probes and falls back to the stand-in, and says which it got. These three mean a board:
# parity compares one with the stand-in (the emulated image, in the firmware's CI), the bench
# times one; without, they skip.
NEEDS_BOARD = (CONFORMANCE, PARITY, BENCH)

#: Suites that time the link or hold the model on the card: the host to themselves - the bench
#: suite measures the link's own rates, conformance its frame gaps, the pace the robot's loop's.
ALONE = (BENCH, PACE, CONFORMANCE, LIVE_MODEL)

#: Suites that hold a board to the wall's time, a page drawing beside it: alone where the host
#: has four batons or fewer - CI's runner stood native's attitude page 4.7-8.3 s beside the
#: others while it drew on; the rotor demo's switches spent 16.3 % of their
#: margin where 20 is asked, a walking suite beside it (CI); a flight apart paced to the wall
#: dropped to 1.04-1.14 s of 1.5 s beside sharded mirrors and atlas on two cores.
REAL_TIME = (NATIVE, NATIVE_BODY, NATIVE_HEAT, NATIVE_SYSID, VIEWS_QUAD, VIEWS_DEMO,
             VIEWS_FLYING)
#: The most batons a host may have for a REAL_TIME suite to hold it alone.
ALONE_BATONS = 4

#: Suites that may reach the board's port: one at a time, beside the rest.
PORT = (MCP, PARITY)

#: Suites that run their tests through tools.dev.focus.chosen: past a slice of the run they go
#: on as shards side by side.
SHARDED = (SENSORLESS, CONTROLLER, GYNOID, ORTHO, SYSID, SYSID_LIVE, WEAR, SITUATION, SIMULATED, VIEWS_SEGMENTS,
           DAQ_API, VIEWS_QUAD, REPLAYS, SCENARIOS, ERRANDS, CHAIR_SEATED, MOVE_HANDOVER, FLOOR_MOVES, ENGRAMS, HOTSWAP, WASD, STRUCTURE,
           PORTED, MIRRORS, LEAP, TICK, STICTION, LIBM, COMPILED, WBC_CORE, SE3_GRIP,
           QP, FLOOR, CAMERA, SIGHT, RELIEF, GAZE, VIEWS_CLOTHES, VIEWS_HOSES, VIEWS_BUILT, VIEWS_ROOMS, VIEWS_TERMINAL, AEROBAT,
           HELICOPTER, TOLD)

#: Suite work estimates live in `tests/work.json` (`machine_detector.py`).
#: The emulator suite's groups, a Renode and a job each, each job's limit the whole suite's at the host's measured
#: pace (`runner.limit`): a fixed 480 s cut the board group, its core shared three ways.
EMULATOR_GROUPS = ('board', 'blank', 'bus', 'rate', 'conformance', 'fallback')
#: What a suite asks the relay with, a line of its own beside its tests: `RENODE = {word: machines}`.
ASKED_RE = re.compile(r'^RENODE = (\{.*\})$', re.M)


def alone(name, batons):
    """Whether suite `name` holds a host of `batons` alone: ALONE's, a REAL_TIME one at ALONE_BATONS or fewer."""
    return name in ALONE or (name in REAL_TIME and batons <= ALONE_BATONS)


def asked(path):
    """{word: machines} the suite at `path` asks the relay for, its RENODE line read, not run: the tests a word
    of its command line picks start a Renode of so many machines, a CPU thread each, whose cores the relay
    sends along with their job (`focus.run`) - let in when they fit the machine's width, so a job never waits
    for an emulator's cores while it holds its own - and whose suite runs its rest without them (`--but=word`,
    `focus.chosen`); {} where it asks none."""
    try:
        with open(path, encoding='utf-8') as f:
            said = ASKED_RE.search(f.read())
    except OSError:
        return {}
    return ast.literal_eval(said.group(1)) if said else {}

#: What a change to a page the world's heat is judged on reaches.
HEATED = (STRUCTURE, *VIEWS, NATIVE_HEAT, SIMULATED)

# Every this many commits, run the lot regardless of what changed.
FULL_EVERY = 10

#: Suites the map may settle alone: no board, no ollama - about 40 s together, so loading the 7.6 GB
#: model takes longer than the run, and an explicit import rule is the better answer.
CHEAP = frozenset({*STRUCTURES, SETUP, MODBUS_CORE, SHTP_CORE, DRIVE_CORE, DRIVE_OBSERVER, SENSORLESS,
                   SIMULATED, *VIEWS, RENDER, GROUND, PAINT})
