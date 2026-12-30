"""The demo's own drive: its cycle on the speed loop, the burst, the load."""
import math

from coaxial.devices.drive import SETPOINTS
from machine.rig.parts import SpeedPI
from motor.pmsm import RAD_S_PER_RPM

_SETPOINT_SCALES = dict(SETPOINTS)


def forget_written(view):
    """Clear cached wire-quantized setpoints so the next write lands unconditionally."""
    view.pop('_written', None)


def _quant(name, value):
    """Wire-quantized integer for setpoint `name`."""
    return int(round(value * _SETPOINT_SCALES.get(name, 1.0)))


def _write(drive, view, **values):
    """Send only setpoints whose wire-quantized integer differs from the last written value."""
    cache = view.setdefault('_written', {})
    changed, quant = {}, {}
    for name, value in values.items():
        raw = _quant(name, value)
        if cache.get(name) != raw:
            changed[name] = value
            quant[name] = raw
    if not changed:
        return
    drive.write(**changed)
    cache.update(quant)


#: The heavy start (B, and every BURST_EVERY_S on the stand-in): 80 A for 1 s, bounded by
#: heat, not the clamp - on 24 V in still air 43 A took the switches to 0.82 of their span
#: warm.
BURST_A = 80.0

BURST_S = 1.0

#: The start's ramp, rad/s2.
BURST_ACCEL = 12000.0

#: After the heavy start, the burn: 3 s at 20 A against BURST_LOAD_NM at half the
#: no-load speed, where back-EMF times current reaches the kW bar.

BURST_HOLD_S = 3.0

#: The burn's current, A.
BURST_HOLD_A = 20.0

#: Sized so the burn settles at half the no-load speed (torque x fade =
#: b w + load): 0.8 N.m sat at 778 of 3902 rpm, 0.42 sits near 1950.
BURST_LOAD_NM = 0.42

#: The load loop: 30 A peak, 40 s period (the legs' constant is seconds,
#: the board's minutes), rewritten when it moves 0.2 A.
LOAD_PEAK_A = 30.0

#: The load's round, s.
LOAD_PERIOD_S = 40.0

#: The change the load is written at, A.
LOAD_GRAIN = 0.2

#: An emulated board's world takes the stage's torque when it moves this far, N m: a monitor's
#: round trip a frame on Renode.
WORLD_GRAIN_NM = 0.01
#: What takes a no-load speed in rpm to half of it in turns a second: the burn's.
HALF_RPM_HZ = 120.0
#: The motor's flux linkage where the board tells none, Wb.
LAMBDA_WB = 0.005


def no_load_rpm(view):
    """What the link will spin this motor to with nothing on the shaft."""
    params = view['params']
    lam = params.get('motor_lambda') or 0.0
    pairs = max(1.0, params.get('motor_pole_pairs') or 1.0)
    vdc = (view['state'] or {}).get('vdc') or 0.0
    if lam <= 0.0 or vdc <= 0.0:
        return 0.0
    return vdc / (math.sqrt(3.0) * lam) / pairs * 60.0 / math.tau


def lay(rig, view, torque):
    """`torque` against the shaft, N m, and nothing else on it: the stand-in's model's load, or
    an emulated board's world's (`world_load`)."""
    if view['source'] == 'model':
        rig.board.drive.model.configure(load=torque)
    else:
        world_load(view, torque, 0.0)


def world_load(view, torque, drag):
    """The demo's loads on an emulated board's world, as the stand-in's model takes them off the
    page: the propeller its `drag` on the world's own shaft, the stage's torque laid when either
    moves a grain. Without them native's demo drew the flywheel's current alone."""
    laid = view.get('world_drag')
    was_torque, was_drag = view.get('world_laid', (math.inf, math.inf))
    if laid is None or (abs(torque - was_torque) < WORLD_GRAIN_NM and drag == was_drag):
        return
    laid(drag, torque)
    view['world_laid'] = (torque, drag)


def heavy_start(rig, view):
    """A second at the clamp, then the burn."""
    drive = rig.board.drive
    pairs = max(1.0, view['params'].get('motor_pole_pairs') or 1.0)
    left = view['burst_until'] - view['clock'].now()
    if left > BURST_HOLD_S:
        # Breaking away: everything the clamp allows, at the top of the speed
        # range, and no load in the way of it.
        lay(rig, view, 0.0)
        _write(drive, view, id_ref=0.0, iq_ref=BURST_A, accel=BURST_ACCEL,
               omega_target=no_load_rpm(view) / 60.0 * math.tau * pairs)
        view['iq'] = BURST_A
        return
    # Burning: half the no-load speed, and a load to make the volts and the
    # amps happen at the same time.
    lay(rig, view, BURST_LOAD_NM)
    _write(drive, view, id_ref=0.0, iq_ref=BURST_HOLD_A, accel=BURST_ACCEL,
           omega_target=no_load_rpm(view) / HALF_RPM_HZ * math.tau * pairs)
    view['iq'] = BURST_HOLD_A


#: What drove the shaft the frame before, one of four: nothing, the board off; the burst; a burst the board went off
#: amid; the demo's own - its load, its cycle, or the page's current alone.
UNDRIVEN, BURST, CUT, DEMO = 'undriven', 'burst', 'cut', 'demo'


def driven(was, on: bool, bursts: bool):
    """What drives the shaft this frame, `was` the frame before: the board `on` or off, the burst's time running
    (`bursts`) or not. A burst the board goes off amid is over (CUT): it is not taken up again, and its end is handed
    on once, as the board comes on (tests/walked_rotor_kit.py)."""
    if not on:
        return CUT if was in (BURST, CUT) else UNDRIVEN
    return BURST if bursts and was != CUT else DEMO


def turn_the_handle(rig, view):
    """Whichever of the three is driving this frame, and only one of them: what drove the frame before is one value
    (`driven`). Kept as a flag the burst set and its end cleared, a burst the board went off amid was still on when the
    board came on 20 s later: its 80 A were written at once, with nothing else driving to take them off."""
    was, now = view.get('driving', UNDRIVEN), view['clock'].now()
    view['driving'] = at = driven(was, view['state']['mode'] != 'off', now < view['burst_until'])
    if at != DEMO:
        # another has the shaft, or none: the cycle's stage is entered anew once the demo drives again, its loop afresh.
        # Left as they were through a burst, the loop went on from the current it held before 80 A had spun the rotor up
        view['entered'] = None
    if at in (UNDRIVEN, CUT):
        forget_written(view)
        view.update({'burst_until': min(view['burst_until'], now), 'iq': 0.0} if at == CUT else {})
        return
    if at == BURST:
        heavy_start(rig, view)
        return
    if was in (BURST, CUT):
        lay(rig, view, 0.0)
        _write(rig.board.drive, view, id_ref=0.0, iq_ref=view['iq'])
    if view['load']:
        load_loop(rig, view)
    if view['spin']:
        sweep(rig, view)
    else:
        view['entered'] = None


def load_loop(rig, view):
    """D current up and back down, continuously, the shape the speed loop
    has.
    """
    now = view['clock'].now()
    phase = ((now - view['load_at']) % LOAD_PERIOD_S) / LOAD_PERIOD_S
    ramp = 2.0 * phase if phase < 0.5 else 2.0 * (1.0 - phase)
    view['load_amps'] = LOAD_PEAK_A * ramp
    view['load_rising'] = phase < 0.5
    # Only when it has moved enough to matter: a setpoint is a round trip, and
    # one a frame against a board is the link's whole budget.
    if abs(view['load_amps'] - view['load_written']) >= LOAD_GRAIN:
        view['load_written'] = view['load_amps']
        _write(rig.board.drive, view, id_ref=view['load_amps'])


#: The load stage's torque as the q amps it takes: 20 A, still air's continuous, left the
#: dyno's switches at 0.57 of their span on its sink at 63 V.
LOAD_A = 40.0

#: A joint's load held on the vector, q amps - gravity at the end of a limb, the rotor a few
#: degrees off its angle under HOLD_A - and a servo's as it moves, its mass and friction: some
#: current through the phases for the thermal observer to follow.
JOINT_LOAD_A = 8.0
SERVO_LOAD_A = 8.0


#: The demo in segments: an application each, its stages
#: driven by the speed loop, a held vector or one stepped. A stage: its segment, its name,
#: seconds, the speed it ramps to - rpm, None: no current, the rotor on its drag - the load on
#: the stand-in's shaft in q amps, and how: 'free' the unloaded rotor spooled at the clamp, no
#: propeller - SPIN, the special case - 'speed' the loop against the propeller and the load,
#: spooled at SPOOL_RPM_S at most, 'hold' a held vector, 'step' one stepped. On the demo's
#: flywheel (J 8e-3, b 5e-4) a coast of J/b = 16 s. The stages were 0.4 s at their shortest,
#: QUAD's stabs, 49 changes a minute and the current 48 A apart between two frames there; a
#: second and more now, 20 a minute at most. A spin's up 4 s: the board's envelope, its clock
#: at haste, throttles a spool at the clamp, and at 3.5 one ended still drawing 13 A.
CYCLE = (
    ('SPIN', 'align', 1.5, 0.0, 0.0, 'hold'),
    ('SPIN', 'up', 4.0, 3300.0, 0.0, 'free'),
    ('SPIN', 'coast', 4.0, None, 0.0, 'free'),
    ('SPIN', 'brake', 3.0, 0.0, 0.0, 'free'),
    ('SPIN', 'up', 4.0, -3300.0, 0.0, 'free'),
    ('SPIN', 'coast', 4.0, None, 0.0, 'free'),
    ('SPIN', 'brake', 3.0, 0.0, 0.0, 'free'),
    ('DYNO', 'spool', 5.0, 1500.0, 0.0, 'speed'),
    ('DYNO', 'load', 12.0, 1500.0, LOAD_A, 'speed'),
    ('DYNO', 'release', 5.0, 0.0, 0.0, 'speed'),
    ('SERVO', 'move', 3.0, 900.0, SERVO_LOAD_A, 'speed'),
    ('SERVO', 'stop', 3.0, 0.0, 0.0, 'speed'),
    ('SERVO', 'move', 3.0, -900.0, SERVO_LOAD_A, 'speed'),
    ('SERVO', 'stop', 3.0, 0.0, 0.0, 'speed'),
    ('STEPPER', 'hold', 1.0, 0.0, 0.0, 'hold'),
    ('STEPPER', 'steps', 5.0, 2.0, 0.0, 'step'),
    ('STEPPER', 'back', 5.0, -2.0, 0.0, 'step'),
    ('FIXED WING', 'climb', 10.0, 2200.0, 0.0, 'speed'),
    ('FIXED WING', 'cruise', 4.0, 2200.0, 0.0, 'speed'),
    ('FIXED WING', 'blip', 1.5, 2700.0, 0.0, 'speed'),
    ('FIXED WING', 'cruise', 3.0, 2200.0, 0.0, 'speed'),
    ('FIXED WING', 'glide', 4.0, None, 0.0, 'speed'),
    ('FIXED WING', 'land', 4.0, 0.0, 0.0, 'speed'),
    ('QUAD', 'spool', 5.0, 2000.0, 0.0, 'speed'),
    ('QUAD', 'stab', 1.5, 2400.0, 0.0, 'speed'),
    ('QUAD', 'hover', 3.0, 2000.0, 0.0, 'speed'),
    ('QUAD', 'stab', 1.5, 1400.0, 0.0, 'speed'),
    ('QUAD', 'hover', 3.0, 2000.0, 0.0, 'speed'),
    ('QUAD', 'land', 5.0, 0.0, 0.0, 'speed'),
    ('JOINT', 'hold', 8.0, 0.0, JOINT_LOAD_A, 'hold'),
)

#: The demo's reference is stepped this long at the most, s: a frame later than it is time the
#: reference never turned, the board's law running on under it.
STEP_MOST_S = 0.25

#: Where the demo starts: a segment's name, or None for the cycle's first (`--segment`).
START_AT = None

#: A stepper's step, electrical degrees, the share of its interval the vector eases over and the
#: current it is held on, A. 15 mechanical degrees - 105 electrical, past the 90 where the held
#: vector's torque turns - lost the rotor: 180 asked, 580 turned, and the way back went on
#: forward; the stand-in's rotor damps at 0.002 of critical, so a step set down whole rings on.
#: A servo's stop takes 858 rpm through the 10 A clamp at zero in 1.4 s: at 1.0 s
#: the first ended at 167 rpm.
STEP_E_DEG = 45.0
STEP_EASE = 0.3
STEP_A = 12.0

#: A propeller on the shaft through the loaded stages, torque k w|w|: this at the cycle's top,
#: 3 300 rpm. At 2.0 the 10 A under SEND_FROM spooled DYNO's rotor to 97 rad/s and no further,
#: its clamp never opened; 0.8 left the scenarios light at 24 V.
PROP_KW = 1.2

#: A ramp takes this share of its stage, and the speed holds for the rest.
RAMP_SHARE = 0.67

#: How a ramp spools, shares of it: its acceleration up from none over SPOOL_RISE - slow, then
#: faster and faster - held, and eased off over SPOOL_LAND onto its speed. At a constant rate
#: the current stepped on at the first frame (488 rpm/s at 0.25 s), the lag held under the 10 A
#: clamp through zero caught up at 1 379 rpm/s where it opened, and the top stopped dead: on
#: and off.
SPOOL_RISE, SPOOL_LAND = 0.5, 0.15
SPOOL_PEAK = 1.0 / (1.0 - 0.5 * (SPOOL_RISE + SPOOL_LAND))

#: A loaded spool's peak acceleration, rpm/s - its ramp stretched past the stage's share to keep
#: under it: QUAD's 0.4 s stabs ran 2 413 rpm/s and swung the feed-forward 48 A a frame - and
#: the unloaded spin's ramp, s, SPIN's: shorter than the clamp can follow, spooled at the clamp.
SPOOL_RPM_S = 800.0
FREE_RAMP_S = 1.0

#: The no-load speed where the record gives none to work it out from, rpm.
TOP_RPM = 3800.0

#: The first stage's pull onto the frame at 0, A: the estimate starts on its polarity.
HOLD_A = 12.0

#: The speed loop's bandwidth, Hz - a third of a feed pass's phase at 20 a second, where 3 Hz
#: was one - and its current through zero speed, A: a 10 A reversal held on the emulated
#: flywheel, the clamp through zero ran it to 1e5 rad/s. The drive's clamp past SEND_FROM
#: times the back-EMF's w_hi, where the estimate is the back-EMF's.
SPEED_HZ = 1.0
SPIN_A = 10.0
SEND_FROM = 1.5

#: An estimate past this share of the no-load speed is lost: the link cannot spin the motor
#: there.
LOST = 1.5


def speed(view):
    """The drive's own estimate, rad/s electrical: what it steers by. The chain beside it lost
    lock at the clamp's acceleration on the emulated flywheel and read 0 at 2 500."""
    return (view.get('state') or {}).get('omega_hat') or 0.0


def start_of(segment):
    """Seconds into the cycle a segment begins, 0 for None."""
    at = 0.0
    for stage in CYCLE:
        if stage[0] == segment:
            return at
        at += stage[2]
    return 0.0


def stage_at(view, now):
    """The stage `now` is in: its index, segment, name, seconds into it, its length, the speed it
    ramps to (rpm, or None), its load and how it is driven."""
    total = sum(stage[2] for stage in CYCLE)
    into = (now - view['spin_at'] + start_of(START_AT)) % total
    for index, (segment, name, seconds, rpm, load, how) in enumerate(CYCLE):
        if into < seconds:
            return index, segment, name, into, seconds, rpm, load, how
        into -= seconds
    segment, name, seconds, rpm, load, how = CYCLE[-1]
    return len(CYCLE) - 1, segment, name, seconds, seconds, rpm, load, how


def prop_k():
    """The propeller's k, N m per (rad/s)^2: PROP_KW at the cycle's top."""
    top = max(abs(stage[3] or 0.0) for stage in CYCLE) * RAD_S_PER_RPM
    return PROP_KW * 1e3 / top ** 3


def spool(x):
    """The share of a ramp's speed change made `x` of the way through it: its acceleration up
    from none over SPOOL_RISE, held, and eased off over SPOOL_LAND."""
    x, rise, land, peak = min(1.0, max(0.0, x)), SPOOL_RISE, SPOOL_LAND, SPOOL_PEAK
    if x < rise:
        return peak * x * x / (2.0 * rise)
    if x < 1.0 - land:
        return peak * (0.5 * rise + x - rise)
    return 1.0 - peak * (1.0 - x) ** 2 / (2.0 * land)


def _loop(view):
    """The speed loop the demo steps: the PI on the estimate after the spooled reference,
    mechanical rad/s in, q amps out - designed on the rotor the demo turns (`view['j']`,
    `view['b']`), the propeller fed forward where the stand-in carries one."""
    p = view['params']
    kt = 1.5 * max(1.0, p.get('motor_pole_pairs') or 1.0) * (p.get('motor_lambda') or LAMBDA_WB)
    return {'pi': SpeedPI(SPEED_HZ, SPIN_A, kt, view['j'], view['b'],
                          prop_k() if view['source'] == 'model' or view.get('world_drag')
                          else 0.0)}


#: The stage a demo is in (`view['entered']`: its index, whether the speed loop has run in it) before it enters one.
NOWHERE = None, False


def _entered(drive, view, stage, w_hat, now, kt):
    """The demo come to another `stage` (`stage_at`): its load, the drive's mode, the vector held, the spool from the
    rotor's speed `w_hat`."""
    index, segment, name, _into, _seconds, _rpm, load, how = stage
    pi, (_was, ran) = view['speed_loop']['pi'], view.get('entered') or NOWHERE
    view['entered'], view['stage'], view['segment'] = (index, False), name, segment
    view['stage_load'], view['load_full'] = 0.0, load * kt
    mode = 'sensorless' if how in ('speed', 'free') else 'hold'
    moved = mode != view.get('stage_mode')
    if moved:
        forget_written(view)
    if moved and mode == 'hold':
        drive.hold()
    elif moved:
        drive.on('sensorless')
    view['stage_mode'] = mode
    # A vector held or stepped from where the rotor stands; the cycle's first pulls it onto
    # the frame at 0, the estimate starting on its polarity.
    view['held_theta'] = (0.0 if index == 0
                          else (view.get('state') or {}).get('theta_hat') or 0.0)
    # From where the rotor is: the spool from its speed, its clock at 0. The PI keeps its
    # integrator from a stage it ran in - reset at each stage, the current it carried
    # dropped at every change - and starts afresh after a hold or a coast.
    view['spool_from'], view['spool_x'] = w_hat, 0.0
    if moved or not ran:
        pi.reset()
        pi.was = w_hat
    view['speed_at'] = now


def _laden(drive, view, how, rpm, w_hat, pairs):
    """The stage's load and the propeller's drag on the shaft: the model's, or the emulated board's world's."""
    if how == 'hold':
        view['stage_load'] = view.get('load_full', 0.0)       # gravity's: whatever the speed
    elif rpm:
        # The stage's load grows with the rotor's speed to its stage's, a dynamometer's: laid on
        # whole at the stage's start, a rotor the up left under the clamp's step - 10 A through
        # zero - lost to it and ran backwards, -635 rpm on a loaded host. Eased by
        # the envelope's derate, as an operator backs a brake off a throttled board: held whole,
        # the clamp's dip slowed the rotor under SEND_FROM, its 10 A short of the load there.
        view['stage_load'] = view.get('load_full', 0.0) * min(
            1.0, abs(w_hat) / (abs(rpm) * RAD_S_PER_RPM)) * float(
                (view.get('budget') or {}).get('derate', 1.0))
    # The propeller on the loaded stages, fed forward in the loop as well; SPIN's rotor free.
    drag = view['speed_loop']['pi'].load_k = 0.0 if how == 'free' else prop_k()
    if view['source'] == 'model':
        # The propeller at the shaft's own speed, and the stage's load on top: the model's
        # load opposes positive turning, so the propeller's sign is the speed's.
        w = drive.model.read()['omega'] / pairs
        drive.model.configure(load=drag * w * abs(w) + view.get('stage_load', 0.0))
    else:
        world_load(view, view.get('stage_load', 0.0), drag)
    view['drag'] = drag


def _turned_by_hand(drive, view, how, rpm, into, pairs):
    """The vector held where the stage began, or stepped from there."""
    if how == 'hold':
        _write(drive, view, id_ref=HOLD_A, iq_ref=0.0, omega_target=0.0, theta=view['held_theta'])
        view['iq'] = 0.0
        return
    # A step a time: the vector eased over STEP_EASE of its interval, then held - a
    # stepper's staircase, microstepped at the page's rate.
    turn = rpm or 0.0
    every = STEP_E_DEG / max(1e-6, abs(turn) * 6.0 * pairs)
    k, part = divmod(into / every, 1.0)
    eased = min(1.0, part / STEP_EASE)
    steps = k + eased * eased * (3.0 - 2.0 * eased)
    _write(drive, view, id_ref=STEP_A, iq_ref=0.0, omega_target=0.0,
           theta=view['held_theta'] + math.copysign(
               math.radians(STEP_E_DEG) * steps, turn))
    view['iq'] = 0.0


def _coasting(drive, view, w_hat):
    """Let go: no torque, the bridge still switching - the rotor on its drag and the
    propeller, the observer on the back-EMF. With the stage off the emulated board's
    estimate fell from 3 308 to 238 rpm while the flywheel turned on, and stuck there
    through the brake. The spool and the PI ride the estimate to the brake."""
    view['spool_from'] = view['speed_loop']['pi'].was = w_hat
    _write(drive, view, id_ref=0.0, iq_ref=0.0)
    view['iq'] = 0.0


def _spooled(drive, view, stage, w_hat, dt, kt):
    """The reference on towards the `stage`'s speed and the loop's current after it."""
    index, _segment, _name, _into, seconds, rpm, _load, how = stage
    # The spool's clock waits for the rotor: on while the reference leads the estimate by less
    # than the error that alone commands the loop's reach. On regardless, the lag held under the
    # 10 A through zero came back at 2 110 rpm/s where the clamp opened.
    pi, w0, x = view['speed_loop']['pi'], view.get('spool_from', w_hat), view.get('spool_x', 0.0)
    w1 = rpm * RAD_S_PER_RPM
    ramp = (FREE_RAMP_S if how == 'free' else
            max(RAMP_SHARE * seconds, SPOOL_PEAK * abs(w1 - w0) / (SPOOL_RPM_S * RAD_S_PER_RPM)))
    w_ref = w0 + (w1 - w0) * spool(x)
    if abs(w_ref - w_hat) < pi.limit * kt / (math.tau * SPEED_HZ * view['j']):
        view['spool_x'] = x + dt / ramp
    view['iq'] = pi.step(dt, setpoint=w_ref, measured=w_hat)['command'] if dt else view['iq']
    view['entered'] = index, True
    _write(drive, view, id_ref=0.0, iq_ref=view['iq'])


def sweep(rig, view):
    """The demo, a stage at a time: the reference ramped to the stage's speed and the loop's q
    current after it, no current while the rotor coasts, and the stage's load on the stand-in's
    shaft. The first stage holds the rotor onto the frame at 0; after it the drive is
    sensorless."""
    drive, now, p = rig.board.drive, view['clock'].now(), view['params']
    stage = stage_at(view, now)
    pairs = max(1.0, p.get('motor_pole_pairs') or 1.0)
    top = (no_load_rpm(view) or TOP_RPM) * RAD_S_PER_RPM
    w_hat = speed(view) / pairs
    pi = (view.get('speed_loop') or view.setdefault('speed_loop', _loop(view)))['pi']
    kt = 1.5 * pairs * (p.get('motor_lambda') or LAMBDA_WB)
    through = SEND_FROM * (p.get('drv_w_hi') or 0.0) / pairs
    pi.limit = SPIN_A if abs(w_hat) < through else max(SPIN_A, p.get('drv_i_max') or SPIN_A)
    if abs(w_hat) > LOST * top and stage[-1] in ('speed', 'free'):
        # The demo's operator: the estimate lost, the cycle again from the pull onto the frame.
        view['said'] = 'estimate lost at %.0f rpm - aligned again' % (w_hat / RAD_S_PER_RPM)
        view['spin_at'], view['entered'] = now + start_of(START_AT), None
        stage = stage_at(view, now)
    if stage[0] != (view.get('entered') or NOWHERE)[0]:
        _entered(drive, view, stage, w_hat, now, kt)
    dt = min(STEP_MOST_S, max(0.0, now - view.get('speed_at', now)))
    view['speed_at'] = now
    _index, _segment, _name, into, _seconds, rpm, _load, how = stage
    _laden(drive, view, how, rpm, w_hat, pairs)
    if how in ('hold', 'step'):
        _turned_by_hand(drive, view, how, rpm, into, pairs)
    elif rpm is None:
        _coasting(drive, view, w_hat)
    else:
        _spooled(drive, view, stage, w_hat, dt, kt)
