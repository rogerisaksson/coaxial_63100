"""A craft's flight stepped apart as the robot's body is: in its own process, played back by its page.

The flight's boards, its sky, its law and its card stepped STEP_S at a time (`machine.process.apart`), paced
to the wall and no further than its lead past what the page has shown; each step said as the page draws
it: the frame, its rotors, the flight's instruments. The page plays them back steady
(`terminal.views.playback`, `blend`): in real time or slower, never run ahead.

    flying = Flying(machine.aircraft.helicopter, terminal.views.helicopter.flight, 2)
    said = flying.first()                  # the states said before the first frame
    said = flying.said()                   # since the last; the page shows them and says so:
    flying.shown(t)
    flying.send(reset=True) | flying.send(wind=True)
    flying.close()
"""
import importlib
import math
import os
import sys
import time
import traceback
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.errors import RigError
from machine.process import apart
from machine.aircraft import aerobatics, aerokin, flightpack, gimbal, grounds, pull, weather
from machine.rig.modes import EMULATED, SIMULATED
from terminal.views.quad import flight as qflight

#: The flight's loop's least turn while it waits, s.
REST_S = 0.004

#: What a state carries of a rotor, of the flight and of its air: what the page draws.
ROTOR = ('w', 'angle', 'amps', 'fault', 'budget', 'board_c', 'cooling', 'ident')
FLIGHT = ('stage', 'apex', 'share', 'over', 'lap', 'row', 'cells', 'peak', 'controls', 'wreck',
          'crashes')
AIR = ('kind', 'kept', 'for', 'come', 'blows', 'wind', 'steady')

#: The most the page waits for the flight's first state, s: a spawned interpreter, MuJoCo and
#: the boards' libraries or Renode limbs loaded.
FIRST_S = 120.0


def _copy(val):
    if isinstance(val, dict):
        return {k: _copy(v) for k, v in val.items()}
    if isinstance(val, list):
        return [_copy(v) for v in val]
    if isinstance(val, tuple):
        return tuple(_copy(v) for v in val)
    return val.copy() if hasattr(val, 'copy') else val


def snap_cut(camera, now, chased, near_m, base_yaw, chase_pitch, side_pitch):
    """Snap chase/spectator camera cleanly across a stunt<->course scene cut."""
    yaw_c = (math.degrees(math.atan2(now['heading'][1], now['heading'][0])) + 180.0) % 360.0
    camera.update(reach=near_m, yaw=yaw_c if chased else base_yaw,
                  pitch=chase_pitch if chased else side_pitch, lens=1.0, t=None)
    camera.pop('gaze', None)


def park(rotors):
    """Shut every rotor completely off (0 rpm, 0 A, stationary blades) without disturbing thermal state."""
    for r in rotors:
        board = r['rig'].board
        board.ctrl.off()
        board.ctrl.drop()
        board.drive.off()
        board.drive.model.reset()
        board.drive.set_theta(0.0)
        r.update(w=0.0, w_hat=0.0, iq=0.0, amps=0.0, ask=0.0, cut=True, spin_t=None)


def board_airflow(rotor, through):
    """Effective airflow across the 17 g board heatsink strip (m/s): flight airspeed plus rotor wash."""
    from coaxial.model import thermal_app
    rpm = abs(float(rotor.get('w') or 0.0)) * 60.0 / math.tau
    wash = thermal_app.WASH_M_S_PER_KRPM[thermal_app.APPLICATIONS.index(qflight.APPLICATION)] * rpm / 1000.0
    return math.hypot(max(0.0, float(through)), wash)


def step_sink(rotor, amps, volts, dt, through, cooling, switching=True):
    """Step a rotor board's 17 g finned aluminium heatsink strip in combined flight airspeed and wash."""
    if 'cooling' not in rotor:
        return
    from machine.body import heat as mheat
    mheat.step_board_cooling(
        rotor['cooling'], amps, volts, dt, board_airflow(rotor, through), cooling, switching=switching)


def parked(rotors, sky, flight, dt, craft=None):
    """Hold the craft dead-off and stationary on the pad while advancing pack, weather, and thermal observers."""
    if craft is None:
        from machine.aircraft import quad as craft
    if any(not r['cut'] for r in rotors):
        park(rotors)
    cells, air = flight['cells'], flight.get('air')
    flightpack.drawn(cells, 0.0, dt)
    told, through = weather.airspeeds(sky.state(False), air)
    for r in rotors:
        heat = r['rig'].board.thermal
        heat.airspeed(told, truth=through)
        heat.fast_forward(dt * heat.HASTE, live=True)
        step_sink(r, 0.0, cells['volts'], dt * heat.HASTE, through, craft.COOLING, switching=False)
    if air is not None:
        weather.blown(air, dt)


def start_s(rotor):
    """Open-loop stepper ramp duration scaled by rotor inertia so pull-out torque margin matches the quad."""
    rm = rotor.get('rotor', pull.ROTOR)
    return qflight.START_S * max(1.0, rm.j / pull.ROTOR.j)


def spun(rotor):
    """A rotor from rest to its idle, its board's loop on it there: started as a stepper is -
    its vector turned up to the idle -, the law's estimate on the back-EMF by the time the
    loop has it."""
    from coaxial.control.motion import started
    from machine.aircraft import quad
    board, idle = rotor['rig'].board, quad.IDLE_RAD_S * rotor['pairs']
    drive, loop = board.drive, board.ctrl
    loop.off()
    loop.drop()
    started(drive, lambda seconds: (drive.paced(seconds), drive.state()), qflight.START_A, idle,
            start_s(rotor))
    loop.rows([(0.0, quad.IDLE_RAD_S)])
    loop.on()
    rotor.update(ask=quad.IDLE_RAD_S, cut=False)


def start_step(rotors, sky, flight, dt, craft=None):
    """Advance sensorless open-loop align+ramp from 0 rpm in real-time `dt` increments without blocking."""
    from coaxial.control.motion import SETTLE_S
    if craft is None:
        from machine.aircraft import quad as craft
    idle_w = float(craft.IDLE_RAD_S)
    cells, air, watts = flight['cells'], flight.get('air'), 0.0
    for r in rotors:
        board = r['rig'].board
        drive, loop = board.drive, board.ctrl
        rm = r.get('rotor', pull.ROTOR)
        if not r['cut']:
            qflight.turned(r, dt)
            watts += qflight.stated(r)
            drive.model.configure(b=rm.b, vdc=cells['volts'], load=rm.drag * r['w'] * abs(r['w']))
            continue
        idle, ramp_s = idle_w * r['pairs'], start_s(r)
        st = r.get('spin_t')
        if st is None:
            loop.off()
            loop.drop()
            drive.model.configure(b=rm.b, load=0.0, vdc=cells['volts'])
            drive.write(id_ref=qflight.START_A, iq_ref=0.0, theta=drive.state()['theta_hat'],
                        omega_target=idle, accel=idle / (0.75 * ramp_s))
            drive.hold()
            st = 0.0
        nxt = st + dt
        if st < ramp_s <= nxt:
            drive.paced(ramp_s - st)
            drive.write(id_ref=0.0)
            drive.on('sensorless')
            if nxt - ramp_s > 1e-9:
                drive.paced(nxt - ramp_s)
            motor = drive.model.read()
            r['w'], r['w_hat'] = motor['omega'] / r['pairs'], (motor.get('omega_hat') or 0.0) / r['pairs']
            r['angle'] = (r['angle'] + r['w'] * dt) % qflight.ANGLE_WRAP
        else:
            qflight.turned(r, dt)
        watts += qflight.stated(r)
        load = rm.drag * r['w'] * abs(r['w']) if nxt >= ramp_s else 0.0
        drive.model.configure(b=rm.b, vdc=cells['volts'], load=load)
        r['spin_t'] = nxt
        if nxt >= ramp_s + SETTLE_S - 1e-9:
            loop.rows([(0.0, idle_w)])
            loop.on()
            r.update(ask=idle_w, cut=False, spin_t=None)
    flightpack.drawn(cells, watts, dt)
    told, through = weather.airspeeds(sky.state(False), air)
    for r in rotors:
        heat = r['rig'].board.thermal
        heat.airspeed(told, truth=through)
        heat.fast_forward(dt * heat.HASTE, live=True)
        step_sink(r, r.get('amps') or 0.0, cells['volts'], dt * heat.HASTE, through, craft.COOLING)
    if air is not None:
        weather.blown(air, dt)


def arm_emulated(rig, clock=1, warm_s=100.0, room='bench', rotor_m=None):
    """Arm an emulated STM32H753 board (`emulator://`) for flight and pair it with a local C
    stand-in slot for 1 kHz inner substeps."""
    from coaxial.comm.hostclock import clock_of
    from coaxial.control.commission import Commissioning
    from coaxial.control.motion import started
    from coaxial.simulated.sto import PILOT_VOLTS
    from machine.aircraft import pull, quad
    from machine.rig.controller import Feedback
    from machine.rig.parts import Gain, Slew, SpeedPI
    rotor_m = rotor_m or pull.ROTOR
    board, drive = rig.board, rig.board.drive
    board.thermal.configure(application=qflight.APPLICATION, clock=clock, margin_floor=1.0)
    board.thermal.situation(room or 'bench')
    board.afe.on()
    rig.pilot(PILOT_VOLTS)
    clock_of(rig).sleep(qflight.STO_SETTLE_S)
    board.gate_drivers.clear()
    rig.gates.on()
    drive.configure(profile=qflight.PROFILE)
    drive.configure(drv_i_max=pull.I_WEP, drv_i_trip=qflight.I_TRIP)
    drive.model.configure(j=rotor_m.j, b=rotor_m.b, load=0.0, vdc=flightpack.open_volts(1.0))
    drive.configure(source='model')
    Commissioning(rig).gains()
    params = drive.params()
    pairs = max(1.0, params.get('motor_pole_pairs') or 1.0)
    kt = 1.5 * pairs * (params.get('motor_lambda') or 0.002)
    board.ctrl.load(Feedback(SpeedPI(qflight.SPEED_HZ, pull.I_WEP, kt, rotor_m.j, rotor_m.b, rotor_m.drag),
                             prefilter=Slew(pull.slew(pull.I_WEP, math.inf, rotor_m)), measure=Gain(1.0 / pairs)))
    board.ctrl.wire('omega_hat', 'iq_ref', qflight.LOOP_HZ)
    board.ctrl.off()
    board.ctrl.drop()
    started(drive, clock_of(rig).sleep, qflight.START_A, quad.IDLE_RAD_S * pairs, qflight.START_S)
    board.ctrl.rows([(0.0, quad.IDLE_RAD_S)])
    board.ctrl.on()
    sim = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        rotor = qflight.arm(sim, clock=clock, warm_s=warm_s, room=room, rotor_m=rotor_m)
    except BaseException:
        with suppress(Exception):
            sim.close()
        raise
    rotor.update(emu=rig, origin=rig.origin)
    return rotor


def _warm_tracks(flown, flight=None):
    """Pre-build cached `sweep`, `course`/`airfield` splines, and speed profiles during boot."""
    from machine.aircraft import course, sweep
    card = getattr(flown, 'CARD', ())
    if any(row[0] == 'sweep' for row in card):
        sweep.track()
    fld = getattr(flown, 'FIELD', None)
    if fld is not None and hasattr(fld, 'track'):
        fld.track()
    for row in card:
        if 'lapped' in str(row[4]).split():
            ways = getattr(row[1], 'ways', None)
            if fld is None and (ways is None or isinstance(ways, tuple)):
                tr = course.track() if ways is None else course.track(ways)
                if flight is not None:
                    q_sp = course.SPHERE_QUANT_M_S2
                    sphere = round(float(flight['pull']) / q_sp) * q_sp
                    course.braked(tr['laid'], sphere, course.BRAKE, course.swing())
            break


def _wait_kept(*objs):
    """Wait for any in-flight `kept` DLL loads already started by `bodied.Compiled.__init__` on `objs`."""
    from tools.cores import bodied, kept
    for obj in objs:
        if obj is None or not hasattr(obj, '__dict__'):
            continue
        for part in vars(obj).values():
            if not isinstance(part, bodied.Compiled):
                continue
            kept.warm(part)
            key = kept._key(part)
            with kept._HELD_LOCK:
                entries = list(kept._HELD.get(key, ()))
            for entry in entries:
                if len(entry) == 4 and not entry[3]['done'].is_set():
                    entry[3]['done'].wait()


def _warm_core(core, sky, law, flight, rotors=()):
    """Bind compiled `bodied`/`aero`/`stand` C libraries, `pull.links` tables, and cooling imports at boot."""
    from coaxial.model import thermal_app
    from machine.body import heat as mheat
    from tools.cores import stand
    _ = (thermal_app.APPLICATIONS, mheat.step_board_cooling)
    stand.library()
    seen_rm = set()
    for r in rotors:
        rm = r.get('rotor', pull.ROTOR)
        if rm not in seen_rm:
            seen_rm.add(rm)
            pull.links(rm)
    _wait_kept(core, sky)
    frame = sky.state(False)
    if hasattr(core, '_step'):
        for _ in range(2):
            along = core.plan(law, aerobatics.PRESSED, frame, qflight.STEP_S, flight['pull']) if hasattr(core, 'plan') else None
            core.step(law, aerobatics.PRESSED, frame, qflight.TICK_S, flight['pull'], along=along)
        core.reset()
        law.clear()
        law.update(aerokin.fresh())
    elif hasattr(core, 'step') and hasattr(core, 'reset') and hasattr(core, 'out'):
        from machine.aircraft import quad, senses
        from tools.cores import aero
        told = senses.told(None, frame)
        pay = aero.payload(aerokin.step(law, aerobatics.PRESSED, told, qflight.TICK_S, flight['pull'],
                                        tuple(core.out.head)))
        idle_f = [quad.K_THRUST * quad.IDLE_RAD_S * quad.IDLE_RAD_S] * 4
        rd = aero.reading(told, idle_f, idle_f, idle_f, qflight.TICK_S, into=getattr(core, 'read', None))
        for _ in range(2):
            core.step(pay, rd)
        core.reset()
        law.clear()
        law.update(aerokin.fresh())
    air_w = weather.air()
    if hasattr(sky, '_rotors'):
        for _ in range(2):
            sky.step((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), qflight.TICK_S, air_w, driven=True)
        sky.reset()
    elif hasattr(sky, '_step'):
        for _ in range(2):
            sky.step([0.0] * max(4, len(rotors)), qflight.TICK_S, air_w)
        sky.reset()


class Flight:

    """A craft's flight as `apart.paced` steps it: its time `t`, its `epoch` - begun again each
    reset -, a command applied, a step of STEP_S, its state `said`."""

    def __init__(self, craft, flown, count, port=None):
        self.flown, self.rotors = flown, []
        emu = str(port or '').startswith('emulator://')
        bus = 'emulator://?nodes=%d' % count if port == 'emulator://' else str(port)
        try:
            models = getattr(craft, 'DRIVE_ROTORS', (getattr(craft, 'ROTOR', pull.ROTOR),) * count)
            for u in range(1, count + 1):
                rig = (Coaxial63100(port=bus, unit=u, execution_mode=EMULATED).open()
                       if emu else Coaxial63100(execution_mode=SIMULATED).open())
                try:
                    self.rotors.append(flown.arm(rig, rotor_m=models[u - 1]))
                except BaseException:
                    with suppress(Exception):
                        rig.close()
                    raise
            self.sky = craft.Sky(grounds.world(getattr(flown, 'FIELD', None)))
        except BaseException:
            self.close()
            raise
        self.route, self.law, self.flight = aerobatics.routine(flown.CARD), aerokin.fresh(), flown.fresh()
        self.t, self.epoch, self.aim, self.frame = 0.0, 0, gimbal.REST, self.sky.state()
        self.origin = self.rotors[0].get('origin') or self.rotors[0]['rig'].origin
        _warm_tracks(flown, self.flight)
        _warm_core(self.flight['core'], self.sky, self.law, self.flight, self.rotors)

    def apply(self, command):
        """{'reset': True}: the flight begun again on its spot, a new epoch; {'wind': True}: the
        air it flies in kept."""
        flight = self.flight
        if command.get('wind'):
            weather.kept(flight['air'])
        if command.get('reset'):
            self.sky.reset()
            self.route.pop('lap', None)
            self.route.update(aerobatics.routine(self.flown.CARD), at=self.t)
            self.flown.begun(self.law, flight)
            self.flown.reset(self.rotors)
            flight['cells'].update(flightpack.pack())
            flight.update(apex=0.0, share=1.0, over=0.0, gone=0.0, stood=0.0, wreck=None)
            self.frame, self.epoch = self.sky.state(), self.epoch + 1

    def step(self):
        """A step of STEP_S, its frame and the carried camera's aim after it; nothing left out
        of the pace."""
        for self.t, self.frame in self.flown.passed(self.rotors, self.sky, self.route, self.law,
                                                    self.flight, self.t, qflight.STEP_S):
            self.aim = gimbal.step(self.aim, self.frame['turn'], self.frame['vel'], qflight.STEP_S)
        return 0.0

    def said(self, _ratio, _headroom=1.0):
        """The flight as the page draws it, copied whole: its process goes on stepping."""
        air = self.flight.get('air') or {}
        return {'t': self.t, 'epoch': self.epoch, 'frame': self.frame, 'aim': self.aim,
                'heading': tuple(self.law['heading']), 'lined': qflight.lined(self.route),
                'origin': self.origin,
                'rotors': [_copy({k: r.get(k) for k in ROTOR}) for r in self.rotors],
                'flight': _copy(dict({k: self.flight.get(k) for k in FLIGHT},
                                     air={k: air.get(k) for k in AIR}))}

    def close(self):
        """The flight's drives off, gates off, its stand-ins and emulated boards closed."""
        for rotor in self.rotors:
            for rig in (rotor.get('emu'), rotor['rig']):
                if rig is not None:
                    with suppress(RigError):
                        rig.board.drive.off()
                        rig.gates.off()
                    rig.close()


def run(commands, states, shown, craft, flown, count, setup=None, port=None):
    """The flight apart (`apart.paced`), no further than its lead past what the page has `shown`;
    `setup` (a function, its arguments) run on its flight's module first; its own prints kept
    off the page's terminal, a fault said as {'error': its trace}."""
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    os.dup2(null, 2)
    os.close(null)
    with open(os.devnull, 'w', encoding='utf-8') as sink:
        sys.stdout = sys.stderr = sink
        flight = None
        try:
            flown = importlib.import_module(flown)
            if setup is not None:
                setup[0](flown, *setup[1])
            flight = Flight(importlib.import_module(craft), flown, count, port=port)
            apart.paced(flight, commands, states, shown=shown, rest_s=REST_S)
        except Exception:
            apart.put(states, {'error': traceback.format_exc()})
        finally:
            if flight is not None:
                flight.close()


class Flying(apart.Apart):

    """A craft's flight apart (`run`) for its page: the states it has said since asked, the first
    awaited, what the page has shown told it, keys sent it; `setup` (a function, its arguments)
    run on its flight's module in its process before it flies - a card, a pack of its own."""

    def __init__(self, craft, flown, count, setup=None, port=None):
        super().__init__(run, craft.__name__, flown.__name__, count, setup, port, states=64, shown=0.0)

    def said(self):
        """Every state said since the last asked; a fault in the flight raised as RuntimeError."""
        out = []
        self.latest(into=out)
        for state in out:
            if 'error' in state:
                raise RuntimeError('the flight: ' + state['error'].strip().splitlines()[-1])
        return out

    def first(self, wait_s=FIRST_S):
        """The states said up to the first, waited for `wait_s` s at the most."""
        until = time.monotonic() + wait_s
        while time.monotonic() < until:
            out = self.said()
            if out:
                return out
            if not self.alive():
                raise RuntimeError('the flight ended before it said a state')
            time.sleep(0.02)
        raise RuntimeError('the flight said nothing in %.0f s' % wait_s)


def _blend_heading(ha, hb, k):
    """Shortest-arc blend between two 2D heading vectors `(hx, hz)`."""
    a0 = math.atan2(float(ha[1]), float(ha[0]))
    a1 = math.atan2(float(hb[1]), float(hb[0]))
    ang = a0 + math.remainder(a1 - a0, math.tau) * k
    return (math.cos(ang), math.sin(ang))


def _blend_aim(aa, ab, k):
    """Smooth gimbal `(pan, tilt, roll)` blend with wrapped shortest-arc pan."""
    pan = float(aa[0]) + math.remainder(float(ab[0]) - float(aa[0]), math.tau) * k
    tilt = float(aa[1]) + (float(ab[1]) - float(aa[1])) * k
    if len(aa) > 2 and len(ab) > 2:
        return (pan, tilt, float(aa[2]) + (float(ab[2]) - float(aa[2])) * k)
    return (pan, tilt)


def blend(a, b, k):
    """The frame, heading, gimbal aim, controls, and rotors `k` of the way from state `a` to `b`:
    places, speeds and the turn - made a rotation again - between them, a rotor's angle on at its
    speed; across a reset or mode cut, `b`."""
    if a['epoch'] != b['epoch'] or a.get('lined') != b.get('lined'):
        return {}
    fa, fb = a['frame'], b['frame']
    frame = dict(fb)
    for key in ('h', 'v', 'a', 'at', 'vel', 'spin', 'acc'):
        frame[key] = fa[key] + (fb[key] - fa[key]) * k
    frame['turn'] = rotation(fa['turn'] + (fb['turn'] - fa['turn']) * k)
    ca, cb = fa.get('controls'), fb.get('controls')
    if ca is not None and cb is not None and len(ca) == len(cb):
        frame['controls'] = tuple(float(x) + (float(y) - float(x)) * k for x, y in zip(ca, cb))
    span = (b['t'] - a['t']) * k
    rotors = []
    for ra, rb in zip(a['rotors'], b['rotors']):
        w_a, w_b = ra['w'], rb['w']
        upd = {'w': w_a + (w_b - w_a) * k,
               'angle': (ra['angle'] + 0.5 * (w_a + w_b) * span) % qflight.ANGLE_WRAP}
        if 'amps' in ra and 'amps' in rb and ra['amps'] is not None and rb['amps'] is not None:
            upd['amps'] = ra['amps'] + (rb['amps'] - ra['amps']) * k
        rotors.append(dict(rb, **upd))
    out = {'frame': frame, 'rotors': rotors}
    if 'heading' in a and 'heading' in b and a['heading'] is not None and b['heading'] is not None:
        out['heading'] = _blend_heading(a['heading'], b['heading'], k)
    if 'aim' in a and 'aim' in b and a['aim'] is not None and b['aim'] is not None:
        out['aim'] = _blend_aim(a['aim'], b['aim'], k)
    return out


def rotation(m):
    """The rotation nearest the 3x3 `m`."""
    import numpy as np
    u, _s, vt = np.linalg.svd(m)
    return u @ vt
