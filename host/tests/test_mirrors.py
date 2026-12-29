"""The host mirrors the firmware: subsystem calls resolve, limits live in one file, the mirrors agree."""
import ast
import glob
import importlib
import inspect
import io
import operator
import os
import re
import sys

from tools.dev.focus import chosen
from mirror_generated import (test_a_pelvis_is_held_as_written, test_board_schemes_are_spelt_once, test_docs_tell_names_their_modules_hold,
                              test_drive_defaults_mirror_firmware,
                              test_footprint_rows_hold_their_shape, test_generated_files_name_their_tools,
                              test_mppi_header_mirrors_python,
                              test_no_unjustified_magic_constants, test_static_compiler_and_generators,
                              test_suites_are_named_once)
from structure_kit import OP_CLASSES, REPO, Report, sources


def _subsystems():
    from coaxial.devices.board import Board
    return Board.parts()


#: Firmware fixed numbers owned by board_limits.h and comms_limits.h alone.
OWNED = ('_MAX_HZ', '_POLL_HZ', '_BUF', '_CARGO', '_RING', '_BAUD',
         '_WAIT_MS', '_SETTLE_US', '_QUIET_MS', '_HOLD_MS', '_STEP_MS',
         '_LEASE_MS', '_EVERY_MS', '_SETTLE_MS', '_DTG_MAX', '_MIN_NS',
         '_BITS_PER_CHAR', '_MAX_ADDITIONS')
LIMITS = ('board_limits.h', 'comms_limits.h')


#: Host-to-firmware macro mirrors: (module, name, C file, macro, host units per macro unit).
MIRRORS = (
    ('coaxial.model.thermal', 'WINDING_INTO_IRON', 'thermal/inc/thermal_run.h', 'THERMAL_WINDING_INTO_IRON', 1.0),
    ('coaxial.model.thermal', 'IDENT_MARGIN_FLOOR', 'comms/inc/board/thermal.h', 'BOARD_SOA_MARGIN_FLOOR_PPM', 1e-6),
    ('coaxial.simulated.values', 'ACCUMULATE_MAX', 'board/inc/board_limits.h', 'LIVE_MAX_ADDITIONS', 1.0),
    ('coaxial.acquire.daq', 'REPLY_ROOM', 'comms/src/cmd_daq.c', 'DAQ_REPLY_ROOM', 1.0),
    ('coaxial.acquire.bessel', 'MAX_BOXCAR', 'board/inc/board_limits.h', 'LIVE_MAX_ADDITIONS', 1.0),
    ('coaxial.simulated.values', 'RING_BYTES', 'board/inc/board_limits.h', 'DAQ_BYTES', 1.0),
    ('coaxial.devices.boot', 'CHUNK', 'boot/inc/boot.h', 'BOOT_CHUNK_BYTES', 1.0),
    ('coaxial.devices.angle', 'IDLE_HZ', 'board/inc/board_limits.h', 'ANGLE_IDLE_HZ', 1.0),
    ('coaxial.simulated.sensors', 'SPI4_KERNEL_HZ', 'board/native/native_io.c', 'SPI4_KERNEL_HZ', 1.0),
    ('coaxial.devices.angle', 'STALE_READS', 'board/src/board_angle.c', 'ANGLE_STALE', 1.0),
    ('tools.cores.native', 'HOST_QUIET_S', 'board/inc/board_limits.h', 'BOARD_POWER_HOST_QUIET_MS', 1e-3),
    ('coaxial.devices.gates', 'LEASE_S', 'board/inc/board_limits.h', 'BOARD_PWM_LEASE_MS', 1e-3),
    ('machine.process.fusa_bridge', 'DEFAULT_NODE_WATCHDOG_S', 'board/inc/board_limits.h', 'BOARD_PWM_LEASE_MS', 1e-3),
    ('coaxial.devices.gates', 'LEASE_MOST_S', 'board/inc/board_limits.h', 'BOARD_POWER_HOST_QUIET_MS', 1e-3),
    *(('coaxial.simulated.sto', k, 'board/src/board_sto.c', m, 1.0) for k, m in (
        ('BURST_EDGES', 'STO_DMA_EDGES'), ('BURST_REARM', 'STO_DMA_REARM'), ('BURST_HZ', 'STO_DMA_HZ'))),
    ('machine.stack.wbc', 'MU', 'wbc/inc/wbc.h', 'WBC_MU', 1.0),
    ('machine.stack.rounds', 'ROUNDS', 'wbc/inc/wbc.h', 'WBC_ROUNDS', 1.0),
    ('machine.stack.clipped', 'PAST', 'wbc/inc/wbc.h', 'WBC_PAST', 1.0),
    ('machine.stack.wrench', 'STANCE_DAMP', 'wbc/inc/wbc.h', 'WBC_STANCE_DAMP', 1.0),
    ('machine.stack.wrench', 'STANCE_DAMP', 'wbc/inc/wbc_step.h', 'WBC_STEP_STANCE_DAMP', 1.0),
    ('machine.stack.rounds', 'CHEST_COL', 'wbc/inc/wbc.h', 'WBC_CHEST_COL', 1.0),
    ('machine.stack.rounds', 'CHEST_COL', 'wbc/inc/wbc_step.h', 'WBC_STEP_CHEST_COL', 1.0),
    ('machine.stack.rounds', 'COM_GIVE', 'wbc/inc/wbc.h', 'WBC_COM_GIVE', 1.0),
    ('machine.stack.rounds', 'COM_GIVE', 'wbc/inc/wbc_step.h', 'WBC_STEP_COM_GIVE', 1.0),
    *(('machine.texts.ortho', k, 'wbc/inc/wbc_ortho.h', 'ORTHO_' + ('MODES' if k == 'N' else k), 1.0)
      for k in ('N', 'P', 'Z', 'K', 'D', 'AMP', 'PHASE', 'GAIN', 'HZ', 'ZMP', 'YAW', 'SLIDE', 'REST', 'REST_MS')),
    *(('coaxial.devices.boot', k, 'boot/inc/boot.h', m, 1.0) for k, m in (
        ('UID_BYTES', 'BOOT_UID_BYTES'), ('WORD', 'BOOT_WORD_BYTES'), ('HEADER', 'BOOT_HEADER_OFFSET'),
        ('MAGIC', 'BOOT_HEADER_MAGIC'), ('BLANK_UNIT', 'BOOT_UNIT'), ('RUN_BASE', 'BOOT_RUN_BASE'),
        ('RUN_BYTES', 'BOOT_RUN_BYTES'), ('STORE_BASE', 'BOOT_STORE_BASE'), ('STORE_BYTES', 'BOOT_STORE_BYTES'),
        ('SEAL_MAGIC', 'BOOT_SEAL_MAGIC'), ('PERSIST', 'BOOT_SEAL_PERSIST'), ('SECTOR', 'BOOT_SECTOR_BYTES'),
        ('RECORD_BASE', 'BOOT_RECORD_BASE'), ('RECORD_MAX', 'BOOT_RECORD_MAX'))),
    ('motor.pmsm', 'HALF_SQRT3', 'comms/inc/board_units.h', 'HALF_SQRT3_F', 1.0),
    ('motor.pmsm', 'TWO_PI', 'comms/inc/board_units.h', 'TWO_PI_F', 1.0),
    *(('motor.constants', k, 'comms/inc/board_units.h', m, 1.0) for k, m in (
        ('PI', 'PI_D'), ('PI', 'PI_F'), ('TAU', 'TAU_D'), ('HALF_PI', 'HALF_PI_D'), ('INV_TAU', 'INV_TAU_D'),
        ('E', 'EULER_E_D'), ('LN2', 'LN2_D'), ('SQRT2', 'SQRT2_D'), ('INV_SQRT2', 'INV_SQRT2_D'),
        ('SQRT3', 'SQRT3_D'), ('INV_SQRT3', 'INV_SQRT3_D'), ('DEG_TO_RAD', 'DEG_TO_RAD_D'),
        ('RAD_TO_DEG', 'RAD_TO_DEG_D'), ('KELVIN_AT_ZERO_C', 'KELVIN_AT_ZERO_C'),
        ('KELVIN_AT_ZERO_C', 'KELVIN_AT_ZERO_C_D'), ('STANDARD_GRAVITY', 'STANDARD_GRAVITY_D'),
        ('GAS_CONSTANT', 'GAS_CONSTANT_D'), ('AIR_GAS_CONSTANT', 'AIR_GAS_CONSTANT_D'),
        ('AIR_GAMMA', 'AIR_GAMMA_D'), ('COPPER_TEMPCO_PER_K', 'COPPER_TEMPCO_PER_K'))),
    ('tools.cores.sensed', 'P', 'wbc/inc/wbc_move.h', 'WBC_SENSED_PHASES', 1.0),
    ('tools.cores.sensed', 'Q', 'wbc/inc/wbc_move.h', 'WBC_SENSED_PARTS', 1.0),
    ('tools.cores.sensed', 'M', 'wbc/inc/wbc_move.h', 'WBC_SENSED_MOVED', 1.0),
    *(('machine.moves.scoot', k, 'wbc/inc/wbc_move.h', 'WBC_SCOOT_HOW_' + k, 1.0)
      for k in ('HELD', 'RATE', 'END', 'START', 'SETTING', 'EVEN', 'UNSEAT')),
    *(('machine.moves.scoot', k, 'wbc/inc/wbc_move.h', 'WBC_SCOOT_END_' + k, 1.0)
      for k in ('REACHED', 'BRACED', 'SET', 'STROKED', 'ASKING', 'OFF', 'LEANED')),
)


_NUMBER = re.compile(r'\b(0[xX][0-9a-fA-F]+|\d+(?:\.\d*)?(?:[eE][-+]?\d+)?)[uUlL]*[fF]?\b')


_ARITH = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
          ast.Div: operator.truediv, ast.UAdd: operator.pos, ast.USub: operator.neg}


def _arith(node):
    """A parsed expression of numbers and + - * /, evaluated; anything else raises."""
    if isinstance(node, ast.Expression):
        return _arith(node.body)
    if isinstance(node, ast.Constant) and type(node.value) in (int, float):
        return node.value
    if isinstance(node, ast.BinOp) and type(node.op) in _ARITH:
        return _ARITH[type(node.op)](_arith(node.left), _arith(node.right))
    if isinstance(node, ast.UnaryOp) and type(node.op) in _ARITH:
        return _ARITH[type(node.op)](_arith(node.operand))
    raise ValueError('not arithmetic: %s' % ast.dump(node))


def _defines(rel):
    """`#define NAME <number or arithmetic>` in one C file, evaluated -
    suffixes and a trailing comment stripped, anything else skipped."""
    found = {}
    with io.open(os.path.join(REPO, *rel.split('/')), encoding='utf-8') as fh:
        for line in fh:
            m = re.match(r'#define\s+(\w+)\s+(.+)', line)
            if not m:
                continue
            expr = _NUMBER.sub(r'\1', m.group(2).split('/*')[0].split('//')[0])
            if re.fullmatch(r'(0[xX][0-9a-fA-F]+|[\d.eE+\-*/() ])+', expr.strip()):
                found[m.group(1)] = _arith(ast.parse(expr.strip(), mode='eval'))
    return found


def _agree(host, target):
    return abs(host - target) <= 1e-6 * max(1.0, abs(target))


def test_subsystem_calls_resolve(r):
    """Every `board.X.y()` in this tree names a method X has."""
    known = _subsystems()

    # The stand-in too, and by the same names.
    from coaxial.rig import Coaxial63100, DaqView
    from coaxial.simulated import SimulatedSession
    stand_in = SimulatedSession().board
    # On a rig, `.daq` is its DaqView, which hands the rest to the rig itself.
    rig_views = {'daq': (DaqView, Coaxial63100)}

    wrong, missing = [], []
    for path, _, tree in sources():
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            call = node.func
            if not isinstance(call, ast.Attribute):
                continue
            owner = call.value
            if not isinstance(owner, ast.Attribute) or owner.attr not in known:
                continue
            on_board = hasattr(known[owner.attr], call.attr)
            if not on_board and not any(hasattr(c, call.attr)
                                        for c in rig_views.get(owner.attr, ())):
                wrong.append('%s:%d %s.%s'
                             % (path, node.lineno, owner.attr, call.attr))
            elif on_board and not hasattr(getattr(stand_in, owner.attr, None), call.attr):
                missing.append('%s:%d %s.%s'
                               % (path, node.lineno, owner.attr, call.attr))

    r.check('every board.X.y() names a method X has',
            not wrong, '; '.join(wrong[:4]))
    r.check('and the stand-in answers it too',
            not missing, '; '.join(missing[:4]))


def test_limits_live_in_one_file(r):
    """No fixed number is defined outside the two limits headers."""
    import glob

    stray = []
    for where in ('board/src/*.c', 'board/inc/*.h', 'comms/src/*.c',
                  'comms/inc/*.h', 'thermal/src/*.c', 'thermal/inc/*.h'):
        for path in glob.glob(os.path.join(REPO, *where.split('/'))):
            if os.path.basename(path) in LIMITS:
                continue
            with io.open(path, encoding='utf-8') as fh:
                for line in fh:
                    if not line.startswith('#define '):
                        continue
                    name = line.split()[1]
                    if any(name.endswith(tail) for tail in OWNED):
                        stray.append('%s: %s' % (os.path.basename(path), name))

    r.check('every fixed number is defined in a limits header only',
            not stray, '; '.join(stray[:4]))

    # The layering, which is the reason there are two.
    up = []
    for where in ('board/src/*.c', 'board/inc/*.h'):
        for path in glob.glob(os.path.join(REPO, *where.split('/'))):
            with io.open(path, encoding='utf-8') as fh:
                if '#include "comms_limits.h"' in fh.read():
                    up.append(os.path.basename(path))
    r.check('nothing in board/ includes the comms limits',
            not up, ', '.join(up))


def test_mirrors_agree(r):
    """The host's copies of firmware constants are the firmware's."""
    off = []
    for module, name, rel, macro, scale in MIRRORS:
        host = getattr(importlib.import_module(module), name)
        target = _defines(rel).get(macro)
        if target is None or not _agree(host, target * scale):
            off.append('%s.%s = %r, %s %s = %r' % (module, name, host, rel,
                                                   macro, target))
    r.check('every named mirror is the macro it names', not off,
            '; '.join(off[:3]) or '%d pairs' % len(MIRRORS))

    from coaxial.comm import protocol
    header = dict(_defines('comms/inc/cmd.h'), **_defines('boot/inc/boot.h'))
    devices = {k: v for k, v in header.items() if k.startswith('DEVICE_')}
    wrong = ['%s: cmd.h %d, protocol %r' % (k, v, getattr(protocol, k, None))
             for k, v in sorted(devices.items()) if getattr(protocol, k, None) != v]
    r.check('protocol.py numbers the devices as cmd.h does',
            len(devices) >= 11 and not wrong,
            '; '.join(wrong[:3]) or '%d devices' % len(devices))

    ops = {}
    for k, v in header.items():
        m = re.fullmatch(r'(\w+?)_OP_(\w+)', k)
        if m:
            ops.setdefault(m.group(1), {})[m.group(2)] = v
    wrong = []
    for prefix, table in sorted(ops.items()):
        cls = getattr(protocol, OP_CLASSES.get(prefix, ''), None)
        members = {m.name: m.value for m in cls} if cls else {}
        wrong += ['%s_OP_%s: cmd.h %d, %s %r' % (prefix, op, v, OP_CLASSES.get(prefix),
                                                 members.get(op))
                  for op, v in sorted(table.items()) if members.get(op) != v]
        wrong += ['%s.%s: no %s_OP_%s in cmd.h' % (OP_CLASSES.get(prefix), op, prefix, op)
                  for op in sorted(set(members) - set(table))]
    r.check('and every op by name and number, both ways',
            len(ops) >= 10 and not wrong,
            '; '.join(wrong[:3]) or '%d op tables' % len(ops))

    from coaxial.kalman import thermal_ident as mirror
    named = dict(_defines('thermal/src/thermal_ident.c'),
                 **_defines('thermal/inc/thermal_ident.h'))
    pairs = [(k, v, k.split('IDENT_', 1)[1]) for k, v in named.items()
             if 'IDENT_' in k and hasattr(mirror, k.split('IDENT_', 1)[1])]
    off = ['%s %r != thermal_ident.%s %r' % (k, v, n, getattr(mirror, n))
           for k, v, n in pairs if not _agree(getattr(mirror, n), v)]
    r.check("the identifier's constants are thermal_ident.c's, by name",
            len(pairs) >= 10 and not off,
            '; '.join(off[:3]) or '%d by name' % len(pairs))


def test_dimensions_page_is_the_drives(r):
    """docs/DIMENSIONS.md is what `tools/sim/dimensions.py` writes from the stock drives as stacked."""
    from machine.body import mechatronics
    from tools.sim import dimensions
    with open(dimensions.PAGE, encoding='utf-8') as fh:
        page = fh.read()
    live = dimensions.text()
    ok = page == live if mechatronics.ROBOT == mechatronics.STOCK else live.startswith('# Dimensions')
    r.check("the dimensions page is its tool's output", ok, 'python tools/sim/dimensions.py --write')


def test_the_bom_page_is_the_build(r):
    """docs/BOM.md is what `tools/sim/bom.py` writes from the stock build, its printed frame and its `[frame]`."""
    from machine.body import mechatronics
    from tools.sim import bom
    with open(bom.PAGE, encoding='utf-8') as fh:
        page = fh.read()
    live = bom.text()
    ok = page == live if mechatronics.ROBOT == mechatronics.STOCK else live.startswith('# Bill of materials')
    r.check("the bill of materials is its tool's output", ok, 'python tools/sim/bom.py --write')


def test_the_robots_manifest_is_its_build(r):
    """The robot's orthokinematic manifest is what `tools/cores/manifest.py` writes of its build's
    file and its figure, and its text compiles it; the robot's build names only the library's
    parts."""
    from machine.body import defrobot, mechatronics
    from machine.texts import ortho
    from machine.errors import MachineError
    from tools.cores import manifest
    with open(manifest.path(), encoding='utf-8') as f:
        page = f.read()
    r.check("the robot's manifest is its tool's output", page == manifest.text(), 'python tools/cores/manifest.py --write')
    read = defrobot.read()
    r.check('its text includes it: the robot\'s mass, its modes, its drives', read is not None
            and read['name'] == mechatronics.ROBOT and len(read['modes']) == ortho.N and 'left_knee' in read['drives'],
            read and (read['body'].get('mass'), len(read['drives'])))
    build, lib = mechatronics.robot(), mechatronics.library()
    r.check("each stack's motor, gearbox and inverter is the library's", all(
        named in lib[part] for stack in build['stacks'].values() for part, named in zip(mechatronics.PARTS, stack)))
    motors = mechatronics.toml(os.path.join(mechatronics.ROBOTS, mechatronics.ROBOT + '.toml'))['drives']['motors']
    motors['U9'] = ['knee']
    try:
        mechatronics.robot()
        refused = ''
    except MachineError as exc:
        refused = str(exc)
    finally:
        del motors['U9']
    r.check('a stack naming a part the library lacks is refused, the parts named',
            'U9 is no motor' in refused and 'MN6007' in refused, refused)
    import subprocess
    from concurrent.futures import ThreadPoolExecutor
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    others = [n for n in mechatronics.robots() if n != mechatronics.ROBOT]
    cmd = [sys.executable, '-X', 'utf8', '-c', 'from tools.cores import manifest\n'
           'raise SystemExit(0 if open(manifest.path(), encoding="utf-8").read() == manifest.text() else 1)']
    workers = max(1, min(len(others), 8, (os.cpu_count() or 2) // 2))
    # Bounded by the relay's job limit - the suite's measured work over the host's pace, the job's whole tree killed
    # at that limit (`runner.jobs`, `focus.run`) -, no wall cap of the test's own: a cold tree builds each build's
    # core, on the one core a relay's job holds 316 s for the seven, past the 300 s that crashed the suite.
    with ThreadPoolExecutor(max_workers=workers) as pool:
        runs = list(pool.map(lambda o: subprocess.run(
            cmd, cwd=host, env=dict(os.environ, COAXIAL_ROBOT=o, PYTHONPATH=host),
            capture_output=True, text=True), others))
    for other, run in zip(others, runs):
        r.check('%s\'s manifest is its tool\'s output under COAXIAL_ROBOT' % other, run.returncode == 0,
                run.stderr[-300:] or 'COAXIAL_ROBOT=%s python tools/cores/manifest.py --write' % other)
    import re

    def peaks(robot):
        with open(os.path.join(mechatronics.LISP, 'humanoid', 'builds', robot + '.manifest.lisp'), encoding='utf-8') as f:
            return {d: float(p) for d, p in re.findall(r'\(drive (\S+) .*?\(peak ([-\d.]+)\)', f.read())}
    robot_own, faster = peaks(mechatronics.BASE), peaks(mechatronics.BASE + '_performance')
    weaker = {d: (p, faster.get(d)) for d, p in robot_own.items() if faster.get(d, -1.0) < p}
    r.check('its performance build is no weaker than the robot\'s own at any drive', bool(robot_own) and not weaker, weaker)


ROSTER = (test_subsystem_calls_resolve, test_limits_live_in_one_file, test_mirrors_agree,
          test_dimensions_page_is_the_drives, test_the_bom_page_is_the_build,
          test_the_robots_manifest_is_its_build, test_static_compiler_and_generators,
          test_footprint_rows_hold_their_shape, test_generated_files_name_their_tools, test_suites_are_named_once,
          test_board_schemes_are_spelt_once, test_docs_tell_names_their_modules_hold,
          test_a_pelvis_is_held_as_written,
          test_mppi_header_mirrors_python, test_drive_defaults_mirror_firmware,
          test_no_unjustified_magic_constants)

def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
