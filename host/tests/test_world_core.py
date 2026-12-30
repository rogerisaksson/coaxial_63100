#!/usr/bin/env python3
"""The world core (world/): the loads a machine's motors turn and its body, against closed forms.
A board's heat and its STO chain against their circuits."""
import ctypes
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from coaxial.model.inverter import GATE_UVLO_V
from coaxial.simulated.values import DCBUS_V
from tools.cores.build import build, find_cc
from coaxial.model.thermal_app import APPLICATIONS
from tools.emu.world import INCLUDES, SOURCES, BodyRow, LoadRow, MotorRow, heat_row, typed

from test_modbus_core import Report

JOINT, ROTOR, WHEEL = 1, 2, 3
GROUND, LIFT, VEHICLE = 0, 1, 2
G = 9.81
TS = 20e-6
#: A motor the size of the board's: 7 pole pairs, 20 uH, 5 mV.s, a rotor of 2e-5 kg m^2.
MOTOR = (0.05, 20e-6, 25e-6, 5e-3, 7.0, 2e-5, 0.0, 24.0, 0.0)


def library():
    lib = typed(ctypes.CDLL(build(find_cc(), SOURCES, INCLUDES, 'world')[0]))
    f, i, d = ctypes.c_float, ctypes.c_int, ctypes.c_double
    lib.emu_world_reset.argtypes = [i]
    lib.emu_plant_step.argtypes = [i, f, f, f, i, f, ctypes.POINTER(f)]
    lib.emu_plant_state.argtypes = [i, ctypes.POINTER(f)]
    lib.emu_world_state.argtypes = [ctypes.POINTER(f)]
    lib.emu_world_motor.argtypes = [i, f, f]
    lib.emu_world_advance.argtypes = [d]
    lib.emu_heat_reset.argtypes = [i, f]
    lib.emu_heat_application.argtypes = [i, i]
    lib.emu_heat_step.argtypes = [i, f, ctypes.POINTER(f), ctypes.POINTER(f)]
    lib.emu_sto_reset.argtypes = [i]
    lib.emu_sto_step.argtypes = [i, f, ctypes.POINTER(f), i, ctypes.POINTER(f),
                                 ctypes.POINTER(f)]
    lib.emu_sto_held.argtypes, lib.emu_sto_held.restype = [i], i
    lib.emu_world_model.argtypes = [i, f, f, f]
    lib.emu_plant_reset.argtypes = [i]
    return lib


def coast(lib, unit, seconds):
    """`seconds` of periods with the gates off; the load's output each period."""
    out, state = (ctypes.c_float * 4)(), (ctypes.c_float * 3)()
    trace = []
    for _ in range(int(round(seconds / TS))):
        lib.emu_plant_step(unit, 0.5, 0.5, 0.5, 0, TS, out)
        lib.emu_plant_state(unit, state)
        trace.append(state[2])
    return trace


def test_a_joint_swings_as_a_pendulum(report, lib):
    """A link hanging from a geared joint, let go at 10 degrees: the period is the pendulum's,
    the rotor's inertia reflected through the gear."""
    gear, inertia, mass, arm = 50.0, 0.02, 1.0, 0.2
    lib.emu_world_reset(1)
    lib.emu_world_body(BodyRow(GROUND, 0.0, G, 0, 0, 0, 0, 0, 0, 0))
    lib.emu_world_load(0, LoadRow(JOINT, gear, inertia, mass, arm, 0.0, 0, 0, 0, math.radians(10)))
    lib.emu_plant_attach(0, MotorRow(*MOTOR))
    trace = coast(lib, 0, 3.0)
    crossings = [k for k in range(1, len(trace)) if trace[k - 1] > 0 >= trace[k]]
    period = (crossings[-1] - crossings[0]) * TS / (len(crossings) - 1) if len(crossings) > 1 else 0
    j = inertia + MOTOR[5] * gear * gear
    expect = 2 * math.pi * math.sqrt(j / (mass * G * arm))
    report.check('a joint swings at the pendulum\'s period, the rotor reflected',
                 abs(period / expect - 1) < 0.02, '%.4f s, the closed form %.4f s' % (period, expect))


def test_a_vehicle_rolls_back_down_its_slope(report, lib):
    """Two wheels, no friction, the gates off on 5 %: it rolls back at g sin(slope), the rotors'
    inertia added through the gear."""
    gear, radius, mass, slope = 10.0, 0.3, 100.0, math.atan(0.05)
    lib.emu_world_reset(2)
    lib.emu_world_body(BodyRow(VEHICLE, mass, G, slope, 0, 0, 1.2, 0, 0, 0))
    for unit in (0, 1):
        lib.emu_world_load(unit, LoadRow(WHEEL, gear, 0.0, 0, 0, 0.0, 0, 0, radius, 0))
        lib.emu_plant_attach(unit, MotorRow(*MOTOR))
    out, state = (ctypes.c_float * 4)(), (ctypes.c_float * 3)()
    for _ in range(int(1.0 / TS)):
        for unit in (0, 1):
            lib.emu_plant_step(unit, 0.5, 0.5, 0.5, 0, TS, out)
    lib.emu_plant_state(0, state)
    reflected = 2 * MOTOR[5] * gear * gear / (radius * radius)
    expect = -G * math.sin(slope) * mass / (mass + reflected)
    report.check('a vehicle rolls back down its slope at g sin(slope)',
                 abs(state[2] / expect - 1) < 0.02, '%.4f m/s after 1 s, the closed form %.4f'
                 % (state[2], expect))


def test_a_lift_climbs_on_its_thrust(report, lib):
    """Four rotors at a speed whose thrust is twice the weight: it climbs at g; below the
    weight it stays on the ground."""
    k_thrust, mass = 2e-5, 2.0
    lib.emu_world_reset(4)
    lib.emu_world_body(BodyRow(LIFT, mass, G, 0, 0, 0, 0, 0, 0, 0))
    for unit in range(4):
        lib.emu_world_load(unit, LoadRow(ROTOR, 1.0, 1e-4, 0, 0, 0.0, 0, k_thrust, 0, 0))
    body = (ctypes.c_float * 5)()
    omega = math.sqrt(2 * mass * G / (4 * k_thrust))
    for unit in range(4):
        lib.emu_world_motor(unit, 0.0, omega * 0.5)
    lib.emu_world_advance(1.0)
    lib.emu_world_state(body)
    grounded = body[0]
    for unit in range(4):
        lib.emu_world_motor(unit, 0.0, omega)
    lib.emu_world_advance(2.0)
    lib.emu_world_state(body)
    report.check('a lift holds on the ground below its weight, climbs at g on twice it',
                 grounded == 0.0 and abs(body[0] / (0.5 * G) - 1) < 0.01,
                 'ground %.3f m; %.3f m after 1 s, the closed form %.3f' % (grounded, body[0], 0.5 * G))


def test_the_heat_reads_as_its_observer_models_it(report, lib):
    """A board's heat, thermal.c's network: from the room, the MCU's die at its package, the
    A1335's over its node by its watts through R_th,JC at once - 0.13 W through 3.8 with AFE_ON."""
    load, seen = heat_row(afe_on=1.0), (ctypes.c_float * 3)()
    lib.emu_heat_reset(0, 25.0)
    lib.emu_heat_step(0, 0.1, load, seen)
    ntc, mcu, a1335 = seen
    report.check('the NTC starts at the room, the dies over it by their junctions',
                 abs(ntc - 25.0) < 0.01 and abs(mcu - ntc) < 0.1
                 and abs(a1335 - ntc - 0.13 * 3.8) < 0.1,
                 'NTC %.2f, MCU %.2f, A1335 %.2f C' % (ntc, mcu, a1335))
    for _ in range(1200):
        lib.emu_heat_step(0, 0.1, load, seen)
    report.check("two minutes on, the MCU's package has risen over its patch",
                 seen[1] - seen[0] > 10.0,
                 'MCU %.2f over the NTC' % (seen[1] - seen[0]))


def test_the_frame_flies_in_its_air(report, lib):
    """A board in its rotor's wash, its frame flown through the air (thermal_load_t's
    airspeed, the core's one fold): two minutes on its thermistor under one standing still."""
    rise = []
    for unit, m_s in ((0, 0.0), (1, 24.0)):
        load, seen = heat_row(afe_on=1.0, airspeed_m_s=m_s), (ctypes.c_float * 3)()
        lib.emu_heat_reset(unit, 25.0)
        lib.emu_heat_application(unit, APPLICATIONS.index('airstream'))
        for _ in range(1200):
            lib.emu_heat_step(unit, 0.1, load, seen)
        rise.append(seen[0] - 25.0)
    report.check('flown at 24 m/s its NTC risen less than standing',
                 0.0 < rise[1] < rise[0], 'still %.2f K, flown %.2f K' % tuple(rise))


#: The chain's circuit (electronic_simulations/sto, the STO and RS485 sheets): U4's VIT+ and
#: VIT-, Q10A's gate releasing FAULTOUT through U11, U11's 3.3 V into R34's 1.5k past its 16
#: ohm, U9's 15.5 V through 2 ohm into the drivers' 50, their UVLO; the link the bench's.
VIT_HI, VIT_LO, RELEASE_V = 3.1, 3.0, 1.55
FAULT_HIGH = 3.3 * 1500.0 / 1516.0
VGATE = 15.5 * 50.0 / 52.0
UVLO, LINK = GATE_UVLO_V, DCBUS_V
#: PA10's toggle, s: main()'s 200 kHz of edges.
EDGE_S = 5e-6
#: SysTicks a hold's window spans: world_sto.c's HOLD_WINDOW, 5 ms; two agreeing hold a regime.
WINDOW_TICKS = 5


class Chain:
    """One board's chain stepped as the emulator steps it: PA10 toggled between the calls."""

    def __init__(self, lib, unit=0):
        self.lib, self.unit, self.pin = lib, unit, False
        self.given = (ctypes.c_float * 6)(1.5, 5000.0, 0.0, LINK, 1.0, 0.0)
        self.pins = (ctypes.c_float * 5)()
        #: Whether each step held, its substeps skipped (`step`).
        self.held = []
        lib.emu_sto_reset(unit)

    def step(self, dt):
        """One step of `dt` s, PA10 as `given` says; its s of wall. Held where the chain was held
        before and after it: a step that drops the hold runs its substeps and holds again at a
        window's end at the earliest (world_sto_step)."""
        was = self.lib.emu_sto_held(self.unit)
        t0 = time.perf_counter()
        self.lib.emu_sto_step(self.unit, dt, self.given, 0, None, self.pins)
        took = time.perf_counter() - t0
        self.held.append(bool(was and self.lib.emu_sto_held(self.unit)))
        return took

    def run(self, seconds, volts=1.5, hz=5000.0, link=LINK, rail5=True, pump=True):
        """`seconds` on these inputs; (t, Cinj, Clevel, FAULTOUT, +15V7) at each step's end."""
        self.given[0], self.given[1], self.given[3] = volts, hz, link
        self.given[4] = 1.0 if rail5 else 0.0
        rows = []
        for k in range(int(round(seconds / EDGE_S))):
            self.given[5] = 1.0 if self.pin else 0.0
            self.step(EDGE_S)
            if pump:
                self.pin = not self.pin
            p = self.pins
            rows.append(((k + 1) * EDGE_S, p[0], p[1], p[3], p[4]))
        return rows


def first(rows, test):
    """The first time `test` holds of a row's (Cinj, Clevel, FAULTOUT, +15V7), s, or None."""
    return next((row[0] for row in rows if test(*row[1:])), None)


def test_the_pilot_releases_the_sto_chain(report, lib):
    """From rest, the master's pilot at 1.5 V and 5 kHz, the keepalive at 200 kHz: Cinj over
    U4's VIT+ and under the pump's 5 V, Clevel over Q10A's release and under D10's clamp at
    RESET (0.8 Cinj and a diode), FAULTOUT U11's, +15V7 U9's on the drivers' draw."""
    rows = Chain(lib).run(0.03)
    _, cinj, clevel, fault, vgate = rows[-1]
    report.check('the chain settles released: Cinj, Clevel, FAULTOUT, +15V7 where the parts put them',
                 VIT_HI <= cinj < 5.0 and RELEASE_V < clevel < 0.8 * cinj + 0.4
                 and abs(fault - FAULT_HIGH) < 0.01 and abs(vgate / VGATE - 1.0) < 0.01,
                 'Cinj %.3f, Clevel %.3f, FAULTOUT %.3f, +15V7 %.2f V' % (cinj, clevel, fault, vgate))
    released = first(rows, lambda c, l, f, g: f > FAULT_HIGH / 2)
    over = first(rows, lambda c, l, f, g: c >= VIT_HI)
    report.check("FAULTOUT rises U4's CT (216 us) after Cinj passes VIT+",
                 released is not None and over is not None and 0.15e-3 < released - over < 0.4e-3,
                 'Cinj over VIT+ at %s ms, FAULTOUT high at %s ms'
                 % tuple('%.2f' % (t * 1e3) if t else '-' for t in (over, released)))


def test_each_loss_trips_the_sto_chain(report, lib):
    """Released, then each input lost: the pilot (Cinj down C102's R96 || R43, 2.87 ms, to
    VIT-), +5 (U16B's output takes Cinj through D13), the keepalive (Clevel down R98 C106,
    0.185 ms), the link (PGD); +15V7 under UVLO C9 R28 ln(14.9 / 7.5) = 1.03 ms on."""
    for label, lost, within in (('the pilot', lambda c: c.run(0.01, volts=0.0), 2e-3),
                                ('+5', lambda c: c.run(0.01, rail5=False), 0.3e-3),
                                ('the keepalive', lambda c: c.run(0.01, pump=False), 0.3e-3),
                                ('the link', lambda c: c.run(0.01, link=15.0), 20e-6)):
        chain = Chain(lib)
        chain.run(0.03)
        rows = lost(chain)
        low = first(rows, lambda c, l, f, g: f < FAULT_HIGH / 2)
        unsupplied = first(rows, lambda c, l, f, g: g < UVLO)
        report.check('%s lost: FAULTOUT low within %.2f ms, +15V7 under UVLO within 1.2 ms of it'
                     % (label, within * 1e3),
                     low is not None and low <= within and unsupplied is not None
                     and unsupplied - low <= 1.2e-3,
                     'FAULTOUT low at %s ms, +15V7 under %.1f V at %s ms'
                     % ('%.3f' % (low * 1e3) if low else '-', UVLO,
                        '%.3f' % (unsupplied * 1e3) if unsupplied else '-'))


def test_the_pilot_window(report, lib):
    """What releases the chain on a clean bus: a pilot of 1.5 V from 3 to 10 kHz; 0.5 V under
    U16C's zero cross at 49.5 mV, 20 kHz past the 1 to 10 kHz band-pass."""
    seen = []
    for volts, hz, releases in ((1.5, 3000.0, True), (1.5, 10000.0, True), (0.5, 5000.0, False),
                                (1.5, 20000.0, False)):
        fault = Chain(lib).run(0.03, volts=volts, hz=hz)[-1][3]
        seen.append((volts, hz, fault, (fault > FAULT_HIGH / 2) == releases))
    report.check('the chain releases on the pilot the band-pass and the zero cross pass',
                 all(ok for *_, ok in seen),
                 ', '.join('%.1f V %.0f kHz -> %.2f V' % (v, hz / 1e3, f) for v, hz, f, _ in seen))


def test_the_sto_chain_holds_settled(report, lib):
    """Settled on a steady pilot and keepalive, the chain holds its outputs and skips its
    substeps; the pilot lost ends the hold and trips it as fast as ever. Each step's hold is the
    chain's own (`Chain.step`); the wall is said, never judged - a held step's is the call's,
    1.5 to 2.4 us on the desk, and the host's where its load takes the core: a held SysTick of a
    2-core runner's read over 20 us."""
    chain = Chain(lib)
    chain.run(0.03)
    steps = int(0.02 / EDGE_S)
    t0 = time.perf_counter()
    chain.run(0.02)
    wall = time.perf_counter() - t0
    settled = chain.held[-steps:]
    rows = chain.run(0.01, volts=0.0)
    low = first(rows, lambda c, l, f, g: f < FAULT_HIGH / 2)
    report.check('held, a step the call alone, its substeps skipped; the pilot lost trips it within 2 ms',
                 all(settled) and low is not None and low <= 2e-3,
                 '%d of %d steps held, %.1f us a step; FAULTOUT low %s ms after the pilot went'
                 % (sum(settled), steps, wall / steps * 1e6, '%.3f' % (low * 1e3) if low else '-'))
    # Idle: AFE_ON off, main() in WFI toggling PA10 a SysTick apart - down, and held down.
    def idle(steps):
        """`steps` of a SysTick each, PA10 toggled a step apart: whether each held, and their s."""
        spent = 0.0
        for _ in range(steps):
            chain.given[5] = 1.0 if chain.pin else 0.0
            spent += chain.step(1e-3)
            chain.pin = not chain.pin
        return chain.held[-steps:], spent

    # The regime's two windows, then held: a simulated second costs those ten SysTicks' substeps.
    chain.given[4] = 0.0
    ticks, second = idle(1000)
    report.check('idle with AFE_ON off, down and held: a simulated second held but its first two windows',
                 ticks == [False] * (2 * WINDOW_TICKS) + [True] * (1000 - 2 * WINDOW_TICKS)
                 and chain.pins[3] < FAULT_HIGH / 2,
                 'held from SysTick %s, %d held, %.1f ms; FAULTOUT %.2f V'
                 % (ticks.index(True) if True in ticks else '-', sum(ticks), second * 1e3, chain.pins[3]))
    # A frame heard idle, the master's pilot on the bus: main() out of WFI 2.3 ms (six bytes
    # and t3.5), PA10 at its pace, then asleep again - a disturbance, not a regime; the
    # recovery's and the check's steps, then held again.
    chain.given[0] = 1.5
    idle(20)
    t0 = time.perf_counter()
    chain.run(2.3e-3, rail5=False)
    ticks, _spent = idle(10)
    woke = time.perf_counter() - t0
    report.check('a frame heard idle: held again from the third SysTick after, down throughout',
                 ticks == [False] * 2 + [True] * 8 and chain.pins[3] < FAULT_HIGH / 2,
                 'held again from step %s, %d of 10 held; the wake and 10 ms after it %.1f ms, FAULTOUT %.2f V'
                 % (ticks.index(True) if True in ticks else '-', sum(ticks), woke * 1e3, chain.pins[3]))


def test_the_model_parameters_laid_live(report, lib):
    """emu_world_model updates J, b and load live: a load torque decelerates the coasting rotor,
    and J sets the effective inertia without the bench's flywheel."""
    lib.emu_world_reset(1)
    lib.emu_world_body(BodyRow(GROUND, 0.0, G, 0, 0, 0, 0, 0, 0, 0))
    lib.emu_world_load(0, LoadRow(ROTOR, 1.0, 8e-3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    lib.emu_plant_attach(0, MotorRow(*MOTOR))
    lib.emu_world_model(0, ctypes.c_float(2e-5), ctypes.c_float(1e-5), ctypes.c_float(0.02))
    out, state = (ctypes.c_float * 4)(), (ctypes.c_float * 3)()
    lib.emu_plant_step(0, 0.5, 0.5, 0.5, 0, TS, out)
    lib.emu_plant_state(0, state)
    w0 = state[1]
    for _ in range(500):
        lib.emu_plant_step(0, 0.5, 0.5, 0.5, 0, TS, out)
    lib.emu_plant_state(0, state)
    w1 = state[1]
    dw = w1 - w0
    report.check('model parameters J and load decelerate bare rotor at expected rate',
                 abs(dw - (-10.0)) < 0.5, 'dw = %.2f rad/s (expected -10.0)' % dw)
    lib.emu_plant_reset(0)
    lib.emu_plant_state(0, state)
    report.check('plant reset returns rotor to rest', abs(state[1]) < 1e-4, state[1])


def test_a_library_outlives_only_its_process(report, _lib):
    """The emulator's sweep (tools.emu.world): another process's world library stays while that
    process runs, an ended one's goes."""
    import subprocess
    from tools.cores.build import OUT
    from tools.emu import world
    with subprocess.Popen([sys.executable, '-c', 'pass']) as ended:
        ended.wait()
    running = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        ext = '.dll' if os.name == 'nt' else '.so'
        paths = [os.path.join(OUT, 'world_emu_%d%s' % (p.pid, ext)) for p in (running, ended)]
        for path in paths:
            with open(path, 'wb'):
                pass
        world.sweep()
        kept = [os.path.exists(path) for path in paths]
    finally:
        if running.poll() is None:
            running.kill()
        running.wait()
    world.sweep()
    report.check("a running process's library kept, an ended one's removed, then the other's",
                 kept == [True, False] and not os.path.exists(paths[0]), kept)


def test_a_header_beside_its_source_builds_anew(report, _lib):
    """The builder's digest (tools.cores.build.cached): a header beside a source, in no include folder, is read by
    its build - aero_bits.h by the robot's native board's -, so changed it is another library, the one before left while
    it is in use. In a folder of the check's own: no library of the tree's, none a run counts."""
    import tempfile
    from setup_warm_kit import own_folder
    from tools.cores.build import cached
    libs = []
    with tempfile.TemporaryDirectory() as folder, own_folder(folder):
        source, header = (os.path.join(folder, 'beside_probe' + end) for end in ('.c', '.h'))
        with open(source, 'w', encoding='utf-8') as f:
            f.write('#include "beside_probe.h"\nint beside_probe(void)\n{\n  return PROBE;\n}\n')
        for value in (1, 2):
            with open(header, 'w', encoding='utf-8') as f:
                f.write('#define PROBE %d\n' % value)
            libs.append(cached([source], [], 'beside_probe')[0])
        kept = [os.path.exists(lib) for lib in libs]
    report.check('its header changed, another library is built beside the first',
                 libs[0] != libs[1] and kept == [True, True], [os.path.basename(lib) for lib in libs] + kept)


def test_mujoco_s_version_is_a_flag(report, _lib):
    """The builder's MuJoCo flags (tools.cores.build.mujoco_headers): its headers' version is one, so the robot's
    whole-body core, which reads MuJoCo's data through them, is built anew as a pull moves MuJoCo's pin."""
    from tools.cores.build import mujoco_headers
    flags = mujoco_headers()
    if not flags:
        print('  no MuJoCo here: no flags of it')
        return
    import importlib
    mujoco = importlib.import_module('mujoco')
    report.check("the version of the MuJoCo that runs is among its headers' flags",
                 '-DMUJOCO_HEADER=%d' % mujoco.mj_version() in flags, flags)


def test_world_drives_pass_matches_serial(report, _lib):
    """Batched `world_drives_pass` across four disjoint slots and duplicate slots matches
    `world_drive_pass` bit for bit."""
    from tools.cores import stand
    slib = stand.library()
    ts, periods = 20e-6, 100
    speeds = (120.0, 240.0, 360.0, 480.0)
    par_slots, ser_slots = (40, 41, 42, 43), (44, 45, 46, 47)
    for slot in par_slots + ser_slots:
        slib.world_drive_init(slot, ts)
    c_slots = (ctypes.c_int * 4)(*par_slots)
    c_moe = (ctypes.c_uint8 * 4)(1, 1, 0, 1)
    c_sup = (ctypes.c_uint8 * 4)(1, 1, 1, 1)
    c_spd = (ctypes.c_float * 4)(*speeds)
    c_out = (ctypes.c_double * 20)()
    c_tr = (ctypes.c_uint32 * 4)()
    told = stand.Drives(c_slots, c_moe, c_sup, c_spd, c_out, c_tr)
    ser_out = (ctypes.c_double * 5)()
    apart = 0
    for _ in range(8):
        slib.world_drives_pass(told, 4, periods)
        for k, slot in enumerate(ser_slots):
            tr = slib.world_drive_pass(slot, periods, bool(c_moe[k]), bool(c_sup[k]), speeds[k], ser_out)
            apart += (tr != c_tr[k]) or any(ser_out[j] != c_out[5 * k + j] for j in range(5))
    dup_slots = (ctypes.c_int * 2)(48, 48)
    slib.world_drive_init(48, ts)
    slib.world_drive_init(49, ts)
    d_moe, d_sup, d_spd = (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_float * 2)(200.0, 200.0)
    d_out, d_tr = (ctypes.c_double * 10)(), (ctypes.c_uint32 * 2)()
    slib.world_drives_pass(stand.Drives(dup_slots, d_moe, d_sup, d_spd, d_out, d_tr), 2, periods)
    for k in range(2):
        tr = slib.world_drive_pass(49, periods, True, True, 200.0, ser_out)
        apart += (tr != d_tr[k]) or any(ser_out[j] != d_out[5 * k + j] for j in range(5))
    report.check('world_drives_pass matches serial world_drive_pass bit for bit', apart == 0, '%d apart' % apart)


def main():
    report = Report()
    if find_cc() is None:
        print('no C compiler: the world core cannot be built here')
        print('\n0 passed, 0 failed')
        return 0
    lib = library()
    for test in (test_a_joint_swings_as_a_pendulum, test_a_vehicle_rolls_back_down_its_slope,
                 test_a_lift_climbs_on_its_thrust, test_the_heat_reads_as_its_observer_models_it,
                 test_the_frame_flies_in_its_air, test_the_pilot_releases_the_sto_chain, test_each_loss_trips_the_sto_chain,
                 test_the_pilot_window, test_the_sto_chain_holds_settled,
                 test_the_model_parameters_laid_live,
                 test_a_library_outlives_only_its_process, test_a_header_beside_its_source_builds_anew,
                 test_mujoco_s_version_is_a_flag, test_world_drives_pass_matches_serial):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, lib)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
