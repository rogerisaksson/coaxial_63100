"""A rotor's drive through a flight, where it stands one value: at rest, being started, driven or free.

    drives.put(rotor)                              # its craft put on its pad: at rest, however it turned
    drives.rested(rotor, volts, dt)                # on the pad a pass: let run down, then at rest
    drives.spooled(rotor, volts, dt, idle)         # ... started where it turns, driven once its loop has it at `idle`
    drives.freed(rotor)                            # its bridge carries nothing: run down on its propeller's drag
    drives.turned(rotor, dt)                       # the board's model a pass on: how the rotor turns, what the board says
    drives.hosted(rotor, dt)                       # the board's own seconds and its stage's lease, the flight its host

`rotor['run']` is REST, a `Start` so many seconds long, DRIVEN or FREE: at rest it is started, started it is driven,
driven or started it is freed, free it runs down to rest or, slow enough to be caught, is started where it turns; and its
craft put on its pad it is at rest. Told by two flags - its loop cut, its start's clock - a rotor being started was said
to be cut with 15 A through it, struck then it was driven on, and one cut in the air was at its idle a pass after.
"""
import math

from coaxial.control import motion
from machine.aircraft import pull, quad
from tools.cores.stand import ANGLE_WRAP

#: Where a rotor's drive stands, but for a start's own (`Start`).
REST, DRIVEN, FREE = 'at rest', 'driven', 'free'
#: A start's current, A; how long a quad's vector needs to be turned up, s, and the least any is given; the share of that an arming's turns up in; a rotor at rest, rad/s.
START_A, START_S, EASY_S, TURNED_UP, STILL_RAD_S = 15.0, 0.4, 0.74, 0.75, 0.5
#: How long the start's current is let go in, s; the least of its mean pace a vector is hurried on by, a share; a rotor's loop's ticks a second.
FADED_S, LEAST_EASED, LOOP_HZ = 0.3, 0.05, 1000
#: What rubs in an outrunner of these crafts' size as it turns with nothing driving it, its bearings, its iron and a gear's teeth, N m: assumed.
RUBS_NM = 0.05


class Start(float):

    """A rotor being started, so many seconds into it: its vector turned up open loop to the idle."""


def put(rotor):
    """`rotor`'s craft put on its pad: at rest - no speed, no current, its bridge off -, its board's heat its own."""
    board = rotor['rig'].board
    board.ctrl.off()
    board.ctrl.drop()
    board.drive.off()
    board.drive.model.reset()
    board.drive.set_theta(0.0)
    rotor.update(w=0.0, w_hat=0.0, iq=0.0, amps=0.0, ask=0.0, run=REST)


def freed(rotor):
    """A rotor driven, or being started, let go: its loop off, no current asked of its bridge - asked to a stand through its
    loop, a sensorless rotor hunted about it at 17 A -, its estimate kept on it for the start that catches it."""
    run, board = rotor['run'], rotor['rig'].board
    if run in (REST, FREE):
        return
    board.ctrl.off()
    board.drive.write(id_ref=0.0, iq_ref=0.0)
    if isinstance(run, Start):
        board.drive.on('sensorless')
    rotor.update(ask=0.0, run=FREE)


def pulled(rotor, nm):
    """A `rotor` led by its torque alone, N m at its shaft: its speed's loop off, its current asked."""
    board = rotor['rig'].board
    board.ctrl.off()
    board.drive.write(id_ref=0.0, iq_ref=nm / rotor.get('rotor', pull.ROTOR).kt)


def _laid(rotor, volts, loaded=True, rubs=0.0):
    """The rotor's model laid for a pass."""
    rm, w = rotor.get('rotor', pull.ROTOR), rotor['w']
    rotor['rig'].board.drive.model.configure(b=rm.b, vdc=volts, load=rm.drag * w * abs(w) * loaded + rubs)


def hosted(rotor, dt):
    """A rotor's board `dt` s on by the flight, its host: told its seconds, its stage's lease (gate op 11) renewed. A pass
    lays its asks in the loop itself (`stand.drives_pass`), no write the board hears: unrenewed, the lease ran out 5 s of
    the wall after the arming, and at the next look the stage dropped - 50 A through a rotor whose heat was told none."""
    board = rotor['rig'].board
    board.host_clock.sleep(dt)
    stage = board.gate_drivers      # the stand-in's own hook, no verb of a board's (`test_subsystem_calls_resolve`)
    stage.renew()


def stated(rotor):
    """What a rotor's board says of itself: its fault, its currents; the watts its stage takes (`pull.watts`)."""
    now = rotor['rig'].board.drive.state()
    iq = now.get('iq') or 0.0
    rotor.update(fault=now.get('fault'), iq=iq, amps=math.hypot(now.get('id') or 0.0, iq))
    return pull.watts(rotor['w'], iq, rotor['amps'], rotor.get('rotor', pull.ROTOR))


def turned(rotor, dt):
    """A rotor `dt` s on by the flight's clock - not the wall's."""
    drive = rotor['rig'].board.drive
    drive.paced(dt)
    motor = drive.model.read()
    w = motor['omega'] / rotor['pairs']
    rotor.update(w=w, w_hat=(motor.get('omega_hat') or 0.0) / rotor['pairs'], angle=(drive._mech - rotor['zero']) % ANGLE_WRAP)
    return stated(rotor)


def stuck(rotor, volts, dt, rubs=0.0):
    """One not driven falls."""
    if rotor['run'] != DRIVEN or rotor['fault'] is not None:
        fallen(rotor, volts, dt, rubs)
        return
    _laid(rotor, volts, rubs=rubs)
    turned(rotor, dt)


def fallen(rotor, volts, dt, rubs=0.0):
    """A rotor let go of a pass."""
    freed(rotor)
    rm = rotor.get('rotor', pull.ROTOR)
    stops = rm.j * rotor['w'] / dt                          # what rubs brings it to a stand, and never round the other way
    _laid(rotor, volts, rubs=max(-RUBS_NM - rubs, min(RUBS_NM + rubs, stops)))
    turned(rotor, dt)


def standing(rotors):
    """Whether every rotor stands."""
    return all(rotor['run'] == REST for rotor in rotors)


def rested(rotor, volts, dt):
    """A rotor on its pad a pass: at rest, or let run down to it."""
    if rotor['run'] == REST:
        return
    fallen(rotor, volts, dt)
    if abs(rotor['w']) <= STILL_RAD_S:
        put(rotor)


def start_s(rotor):
    """How long a rotor's vector is turned up, s: a quad's, by the rotor's inertia, its pull-out torque's margin the same or more."""
    return max(EASY_S, START_S * rotor.get('rotor', pull.ROTOR).j / pull.ROTOR.j)


def _begun(rotor, amps, volts):
    """A start's first: `amps` of d current on a vector that stands where the rotor does."""
    drive, loop = rotor['rig'].board.drive, rotor['rig'].board.ctrl
    loop.off()
    loop.drop()
    _laid(rotor, volts, False)
    drive.write(id_ref=amps, iq_ref=0.0, theta=drive.state()['theta_hat'])
    drive.hold()
    rotor.update(run=Start(0.0), lent=amps)


def eased(share):
    """(how far on a start is at `share` of its time, how fast that goes): no jerk at either end."""
    x = min(1.0, max(0.0, share))
    return x * x * (3.0 - 2.0 * x), 6.0 * x * (1.0 - x)


def asked(rotor, speed, seconds):
    """A rotor's loop asked `speed`, rad/s, in `seconds`: rows along the line from its last ask, none for the same again."""
    was, rotor['ask'], n = rotor['ask'], speed, max(1, round(seconds * LOOP_HZ))
    if speed != was:
        rotor['rig'].board.ctrl.rows([(1.0 / LOOP_HZ, was + (speed - was) * (k + 1.0) / n) for k in range(n)])


def _turned_up(rotor, now, dt, to):
    """A pass `dt` s long of the vector's way up to `to`, rad/s, `now` s into the start."""
    up_s = start_s(rotor)
    rotor['rig'].board.drive.write(omega_target=to * rotor['pairs'], accel=max(eased((now - 0.5 * dt) / up_s)[1], LEAST_EASED) * to * rotor['pairs'] / up_s)


def _caught(rotor):
    """The estimate taken for the vector, the start's current still on it, and the speed's loop closed where the rotor turns."""
    loop, drive = rotor['rig'].board.ctrl, rotor['rig'].board.drive
    drive.on('sensorless')
    w = (drive.state()['omega_hat'] or 0.0) / rotor['pairs']
    rotor.update(ask=w, caught=w)
    loop.rows([(0.0, w)])
    loop.on()


def _led(rotor, now, dt, idle):
    """A pass of a rotor its loop has: on to `idle` no faster than it was turned up, the start's current let go over FADED_S."""
    since, goes = now - start_s(rotor), idle - rotor['caught']
    takes = max(FADED_S, eased(0.5)[1] * abs(goes) * start_s(rotor) / idle)
    rotor['rig'].board.drive.write(id_ref=rotor['lent'] * (1.0 - eased(since / FADED_S)[0]))
    asked(rotor, rotor['caught'] + goes * eased(since / takes)[0], dt)
    return since >= takes


def spooled(rotor, volts, dt, idle):
    """A rotor on its way to `idle`, rad/s, a pass: its vector turned up open loop, then its own loop's, driven once it is there."""
    drive = rotor['rig'].board.drive
    amps = pull.caught(rotor['w'], rotor.get('rotor', pull.ROTOR), START_A, drive.params()['drv_w_hi'])
    if rotor['run'] == DRIVEN or (rotor['run'] == FREE and amps > pull.I_MAX):
        _laid(rotor, volts)
        turned(rotor, dt)
        return
    if not isinstance(rotor['run'], Start):
        _begun(rotor, amps, volts)
    was, up_s = rotor['run'], start_s(rotor)
    now = Start(was + dt)
    if was < up_s:
        _turned_up(rotor, now, dt, min(idle, quad.IDLE_RAD_S))
    there = was >= up_s and _led(rotor, now, dt, idle)
    _laid(rotor, volts, was >= up_s)
    turned(rotor, dt)
    if was < up_s <= now:
        _caught(rotor)
    rotor['run'] = DRIVEN if there else now


def run_up(rotor, volts, dt, up):
    """A driven rotor on from its idle a pass, no faster than `up` has it (`machine.aircraft.runup.Up`), to its top."""
    asked(rotor, min(up.top, rotor['ask'] + up.quick(rotor['ask']) * dt), dt)
    _laid(rotor, volts)
    turned(rotor, dt)


def started(rotor, idle):
    """A rotor started from rest and driven at `idle`, rad/s, its board's own seconds passed on it: an arming's, all at once."""
    drive, loop = rotor['rig'].board.drive, rotor['rig'].board.ctrl
    loop.off()
    loop.drop()
    motion.started(drive, lambda seconds: (drive.paced(seconds), drive.state()), START_A, idle * rotor['pairs'], start_s(rotor))
    loop.rows([(0.0, idle)])
    loop.on()
    rotor.update(ask=idle, run=DRIVEN)
