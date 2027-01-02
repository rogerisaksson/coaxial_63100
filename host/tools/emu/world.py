"""A machine's world for the emulator: board/emu/worlds/<name>.json, as the plant's commands.

    python tools/emu/emulator.py --world quad --nodes 4    # four boards on the quad's rotors
    Coaxial63100(port='emulator://?world=ebike', ...)

A world names its body (ground, lift, vehicle) and a node a board: its motor, a profile in
coaxial/profiles (its `model` part, drive_model's terms), and its load (free, joint, rotor,
wheel). The world core's library (world/, built for this host) is what the emulated boards'
plants step (board/emu/Coaxial63100_Plant.cs); this module only reads the files and says them
to the monitor.
"""
import ctypes
import glob
import json
import math
import os
import shutil
import sys
import threading
import tomllib

from coaxial.model.thermal import BOARD_CAL_RISE_K
from coaxial.simulated.values import DCBUS_V
from tools import REPO
from tools.cores.build import OUT, cached
from tools.dev.conpty_input import STILL_ACTIVE

WORLDS = os.path.join(REPO, 'board', 'emu', 'worlds')
PROFILES = os.path.join(REPO, 'host', 'coaxial', 'profiles')
#: Where the plant hangs: TIM1_CH1, PE9.
PLANT = 'sysbus.gpioPortE.plant'
#: Where the STO chain hangs: KEEPALIVE, PA10.
STO = 'sysbus.gpioPortA.sto'
#: Where the front end hangs: AFE_ON, PB2.
AFE = 'sysbus.gpioPortB.afe'
#: The link a board without a world sits on, V: the stand-in's. A world names its own (`link`),
#: its motors' else.
LINK_VOLTS = DCBUS_V

#: The world core's library as every process's is copied from it (`library`): its name ahead of its sources' hash.
SHARED = 'world_shared'

SOURCES = [os.path.join(REPO, 'world', 'src', name)
           for name in ('world.c', 'world_emu.c', 'world_heat.c', 'world_sto.c', 'world_sto_circuit.c',
                        'world_parts.c',
                        'world_bno085.c')] + [
    os.path.join(REPO, 'drive', 'src', name)
    for name in ('drive.c', 'drive_mode.c', 'drive_rotor.c', 'drive_set.c', 'drive_math.c', 'drive_model.c',
                 'drive_observer.c',
                 'drive_thermal.c')] + [
    os.path.join(REPO, 'thermal', 'src', name)
    for name in ('thermal.c', 'thermal_power.c', 'thermal_ident.c',
                 'thermal_ident_shadow.c', 'thermal_app.c')]
INCLUDES = [os.path.join(REPO, part) for part in ('world/inc', 'drive/inc', 'thermal/inc', 'comms/inc')]

#: world.h's enums by the names the files use.
BODIES = {'ground': 0, 'lift': 1, 'vehicle': 2}
LOADS = {'free': 0, 'joint': 1, 'rotor': 2, 'wheel': 3}
#: The world as `machine/library/world.toml` states it, read as the file it is: the emulator comes to nothing
#: of the robot's body for it.
with open(os.path.join(REPO, 'host', 'machine', 'library', 'world.toml'), 'rb') as _f:
    _WORLD = tomllib.load(_f)
#: The thermistor a board without a world sits at, C: ambient (`world.toml`) plus the calibrated
#: passive rise (`coaxial.model.thermal.BOARD_CAL_RISE_K`), off the 10k/10k mid-scale blind spot.
IDLE_NTC_C = float(_WORLD['ambient_c']) + BOARD_CAL_RISE_K
#: What a file leaves out, in world.h's order: its gravity and its air the world's own (`world.toml`).
BODY = (('mass', 0.0), ('gravity', float(_WORLD['g_m_s2'])), ('slope_deg', 0.0), ('crr', 0.0), ('cda', 0.0),
        ('rho', float(_WORLD['air_kg_m3'])), ('rider', 0.0), ('kick', 0.0), ('duty', 0.0))
LOAD = (('gear', 1.0), ('inertia', 0.0), ('mass', 0.0), ('arm', 0.0), ('damping', 0.0),
        ('k_drag', 0.0), ('k_thrust', 0.0), ('radius', 0.0), ('angle_deg', 0.0))
MOTOR = ('r', 'ld', 'lq', 'lambda', 'pole_pairs', 'j', 'b', 'vdc', 'noise')


class BodyRow(ctypes.Structure):

    """world_body_t: its kind, then BODY's values."""

    _fields_ = [('kind', ctypes.c_uint8)] + [(name, ctypes.c_float) for name in (
        'mass', 'gravity', 'slope', 'crr', 'cda', 'rho', 'rider', 'period', 'duty')]


class LoadRow(ctypes.Structure):

    """world_load_t: its kind, LOAD's values, then the torque a page lays live."""

    _fields_ = [('kind', ctypes.c_uint8)] + [(name, ctypes.c_float) for name in (
        'gear', 'inertia', 'mass', 'arm', 'damping', 'k_drag', 'k_thrust', 'radius', 'angle', 'torque')]


class MotorRow(ctypes.Structure):

    """world_pmsm_t: MOTOR's values."""

    _fields_ = [(name, ctypes.c_float) for name in MOTOR]


def typed(lib):
    """`lib`, a world core's library, with its calls that take a row typed, each row's size held to the C's."""
    lib.emu_mirror_bytes.argtypes, lib.emu_mirror_bytes.restype = [ctypes.c_uint32], ctypes.c_uint32
    calls = ((lib.emu_world_body, [], BodyRow), (lib.emu_world_load, [ctypes.c_int], LoadRow),
             (lib.emu_plant_attach, [ctypes.c_int], MotorRow))
    for which, (call, lead, row) in enumerate(calls):
        if ctypes.sizeof(row) != lib.emu_mirror_bytes(which):
            raise RuntimeError('%s is %d bytes here and %d in world.h' % (
                row.__name__, ctypes.sizeof(row), lib.emu_mirror_bytes(which)))
        call.argtypes, call.restype = lead + [ctypes.POINTER(row)], None
    return lib


#: The heat step's row (world_emu.c's emu_heat_step): a thermal_load_t's fields in its order.
HEAT_IN = ('afe_on', 'switching', 'duty_u', 'duty_v', 'duty_w', 'sq_u', 'sq_v', 'sq_w',
           'link_volts', 'speed_rpm', 'airspeed_m_s', 'link_amps', 't_dead_s',
           'amps_u', 'amps_v', 'amps_w')


def heat_row(**given):
    """A heat step's row, `given` by HEAT_IN's names: the link's amps off the legs' (-1) unless
    given, the rest 0."""
    row = (ctypes.c_float * len(HEAT_IN))()
    row[HEAT_IN.index('link_amps')] = -1.0
    for name, value in given.items():
        row[HEAT_IN.index(name)] = value
    return row


def names():
    """The worlds there are."""
    return sorted(os.path.splitext(os.path.basename(p))[0]
                  for p in glob.glob(os.path.join(WORLDS, '*.json')))


def _contained(folder, name):
    """Resolve `name + '.json'` inside `folder`, refusing path traversal."""
    root = os.path.normcase(os.path.abspath(folder))
    path = os.path.abspath(os.path.join(folder, str(name) + '.json'))
    try:
        inside = os.path.commonpath([root, os.path.normcase(path)]) == root
    except ValueError:
        inside = False
    if not inside:
        raise ValueError('name %r escapes %s' % (name, os.path.basename(folder)))
    return path


def load(name):
    """A world by name, or a refusal naming them; a craft's (its `craft`) that craft's as this process flies it
    (`crafted`)."""
    path = _contained(WORLDS, name)
    if not os.path.exists(path):
        raise ValueError('no world %r - there are %s' % (name, ', '.join(names())))
    with open(path, encoding='utf-8') as f:
        world = json.load(f)
    return crafted(world) if 'craft' in world else world


def crafted(world) -> dict:
    """`world` its craft's (machine.aircraft.<craft>, its text COAXIAL_<CRAFT>'s): the body's mass its frame's, each
    rotor's thrust and drag its rotors', its inertia the file's at `inertia_r` by the fourth power of the craft's
    disc radius over it."""
    import importlib
    craft = importlib.import_module('machine.aircraft.' + world['craft'])

    def rotor(load):
        return dict(load, k_thrust=craft.K_THRUST, k_drag=craft.K_DRAG,
                    inertia=load['inertia'] * (craft.DISC_R / load['inertia_r']) ** 4)
    return dict(world, body=dict(world['body'], mass=craft.MASS_KG),
                nodes=[dict(n, load=rotor(n['load'])) if n.get('load', {}).get('kind') == 'rotor' else n
                       for n in world['nodes']])


def library():
    """The world core for this host under a name of this process's own, once a process: a Renode holding
    a library keeps it locked, and a body's limbs load the one. Built once for its sources' bytes
    (`build.cached`) and copied - compiled anew by every process it was 2.4 s of each one's first
    emulator, 27 % of a start among 28."""
    with _BUILDING:
        if not _BUILT:
            sweep()
            own = os.path.join(OUT, 'world_emu_%d%s' % (os.getpid(), '.dll' if os.name == 'nt' else '.so'))
            shutil.copyfile(cached(SOURCES, INCLUDES, SHARED)[0], own)
            _BUILT.append(own)
    return _BUILT[0]


def sweep():
    """The world libraries of processes that have ended, removed. Every one not locked was: Linux
    locks none, and a test group's sweep unlinked another's before its Renode loaded it - the
    Renode exited on a DllNotFoundException (CI)."""
    for path in glob.glob(os.path.join(REPO, 'build', 'hosttest', 'world_emu_*')):
        pid = os.path.splitext(os.path.basename(path))[0].rsplit('_', 1)[-1]
        if pid.isdigit() and not _running(int(pid)):
            try:
                os.remove(path)
            except OSError:
                pass                     # held by its Renode, still running


def _running_windows(pid):
    """Whether process `pid` runs, as Windows tells it."""
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.GetExitCodeProcess.argtypes = (wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD))
    kernel.GetExitCodeProcess.restype = wintypes.BOOL
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    kernel.CloseHandle.restype = wintypes.BOOL
    handle = kernel.OpenProcess(0x1000, False, pid)     # PROCESS_QUERY_LIMITED_INFORMATION
    if not handle:
        return ctypes.get_last_error() == 5             # known(Windows: ERROR_ACCESS_DENIED): another's
    code = wintypes.DWORD()
    known = kernel.GetExitCodeProcess(handle, ctypes.byref(code))
    kernel.CloseHandle(handle)
    return not known or code.value == STILL_ACTIVE


def _running(pid):
    """Whether process `pid` still runs: on Windows by its handle's exit code - os.kill there
    ends it - elsewhere by signal 0."""
    if sys.platform == 'win32':
        return _running_windows(pid)
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


_BUILT = []
#: One build a process: a quad's four Renodes laid side by side (`protocol_emulator.started`) built it four at
#: once, under one name.
_BUILDING = threading.Lock()


def decimal(value):
    """A number as the monitor reads one: no exponent - `2e-05` overflowed its
    integer tokenizer and Renode exited."""
    text = ('%.12f' % value).rstrip('0')
    return text + '0' if text.endswith('.') else text


def values(given, table):
    out = []
    for key, default in table:
        value = float(given.get(key, default))
        out.append(math.radians(value) if key.endswith('_deg') else value)
    return out


def motor(name, link=None):
    """A motor's MOTOR values off its profile, on `link` V where the world names one."""
    with open(_contained(PROFILES, name), encoding='utf-8') as f:
        model = dict(json.load(f)['model'])
    if link is not None:
        model['vdc'] = link
    return [float(model[key]) for key in MOTOR]


def mounted(world):
    """What a world has its boards mounted in (`thermal_app.APPLICATIONS`), still air unless
    it names one."""
    from coaxial.model.thermal_app import STILL
    return (world or {}).get('application', STILL)


def _node_motor(world, unit):
    """The motor profile name for `unit` (1-based) in `world`, or None."""
    nodes = (world or {}).get('nodes', ())
    if not nodes or unit < 1:
        return None
    if len(nodes) == 1:
        return nodes[0]['motor']
    return nodes[unit - 1]['motor'] if unit <= len(nodes) else None


def drive_params(world, unit):
    """The `drive` record for `unit` (1-based) in `world`, or {}."""
    motor = _node_motor(world, unit)
    if motor is None:
        return {}
    with open(_contained(PROFILES, motor), encoding='utf-8') as f:
        return dict(json.load(f)['drive'])


def model_params(world, unit):
    """The electrical `model` parameters for `unit` (1-based) in `world`, or {}. Mechanical
    inertia, damping and load are left out so the world's own plant load stays intact."""
    motor = _node_motor(world, unit)
    if motor is None:
        return {}
    with open(_contained(PROFILES, motor), encoding='utf-8') as f:
        model = dict(json.load(f)['model'])
    for mech in ('j', 'b', 'load'):
        model.pop(mech, None)
    if 'link' in (world or {}):
        model['vdc'] = float(world['link'])
    return model


def _set_up(world, lib, total):
    """The monitor's lines that lay the world itself for `total` nodes."""
    body = world.get('body', {})
    return ['%s World "%s" %d' % (PLANT, lib.replace(os.sep, '/'), total),
            '%s Body %d %s' % (PLANT, BODIES[body.get('kind', 'ground')],
                               ' '.join(decimal(v) for v in values(body, BODY)))]


def commands(world, node, lib, first, count=None, unit=None):
    """The monitor's lines for the board at `node` (0-based) in `world`: the world itself set
    up by the `first`; `unit` (1-based) picks this board's profile in a multi-node world."""
    nodes = world['nodes']
    repeat = len(nodes) == 1 and count and count > 1
    total = count if repeat else (count or len(nodes))
    out = _set_up(world, lib, total) if first else []
    slot = (unit - 1) if (unit is not None and len(nodes) > 1) else node
    if node >= total or slot >= len(nodes):
        return out
    spec = nodes[0] if len(nodes) == 1 else nodes[slot]
    load_ = spec.get('load', {})
    out += ['%s Node %d' % (PLANT, node),
            '%s Load %d %s' % (PLANT, LOADS[load_.get('kind', 'free')],
                               ' '.join(decimal(v) for v in values(load_, LOAD))),
            '%s Motor %s' % (PLANT, ' '.join(decimal(v) for v in motor(
                spec['motor'], world.get('link'))))]
    if 'link' in world:
        out.append('%s DcBusVolts %s' % (AFE, decimal(world['link'])))
    if 'application' in world:
        from coaxial.model.thermal_app import APPLICATIONS
        out.append('%s Application %d' % (PLANT, APPLICATIONS.index(world['application'])))
    return out
