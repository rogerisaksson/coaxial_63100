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
from coaxial.control.motion import SETTLE_S
from machine.aircraft import pull, quad
from tools.cores.stand import ANGLE_WRAP

#: Where a rotor's drive stands, but for a start's own (`Start`).
REST, DRIVEN, FREE = 'at rest', 'driven', 'free'
#: A rotor is started on this current, A, its vector turned up to the idle over this long, s, a quad's; the share of that
#: the vector turns up in; a free rotor this slow is at rest, rad/s.
START_A, START_S, TURNED_UP, STILL_RAD_S = 15.0, 0.4, 0.75, 0.5
#: What rubs in an outrunner of these crafts' size as it turns with nothing driving it, its bearings, its iron and a gear's teeth, N m: assumed.
RUBS_NM = 0.05
#: Two seconds this near one another are one.
NOW_S = 1e-9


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


def _laid(rotor, volts, loaded=True, rubs=0.0):
    """The rotor's model laid for a pass: its propeller's drag where it is `loaded`, what `rubs` in its bearings and its gear, N m, the pack's bus at
    `volts`."""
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
    """A rotor `dt` s on by the flight's clock - not the wall's: the pass's seconds, however late -: its speed as it turns
    and as its board estimates it, one read of its model, its shaft from where it was armed, and what its board says (`stated`)."""
    drive = rotor['rig'].board.drive
    drive.paced(dt)
    motor = drive.model.read()
    w = motor['omega'] / rotor['pairs']
    rotor.update(w=w, w_hat=(motor.get('omega_hat') or 0.0) / rotor['pairs'], angle=(drive._mech - rotor['zero']) % ANGLE_WRAP)
    return stated(rotor)


def stuck(rotor, volts, dt, rubs=0.0):
    """A pass of a rotor whose craft has struck and whose board does not know yet: its loop at the speed it was asked, against what its blades hit, `rubs` N m. One
    not driven falls."""
    if rotor['run'] != DRIVEN or rotor['fault'] is not None:
        fallen(rotor, volts, dt, rubs)
        return
    _laid(rotor, volts, rubs=rubs)
    turned(rotor, dt)


def fallen(rotor, volts, dt, rubs=0.0):
    """A rotor let go of a pass: run down on its propeller's drag, on `rubs` N m that its blades hit, and to a stand on what rubs always: on the drag alone, that
    goes by its speed's square, a helicopter's head crept on for more than a minute."""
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
    """How long a rotor's vector is turned up, s: a quad's, by the rotor's inertia, its pull-out torque's margin the same."""
    return START_S * max(1.0, rotor.get('rotor', pull.ROTOR).j / pull.ROTOR.j)


def _begun(rotor, amps, idle, volts):
    """A start's first: `amps` of d current on a vector turned up from where the rotor stands to `idle`, rad/s electrical."""
    drive, loop = rotor['rig'].board.drive, rotor['rig'].board.ctrl
    loop.off()
    loop.drop()
    _laid(rotor, volts, False)
    drive.write(id_ref=amps, iq_ref=0.0, theta=drive.state()['theta_hat'], omega_target=idle,
                accel=idle / (TURNED_UP * start_s(rotor)))
    drive.hold()
    rotor['run'] = Start(0.0)


def _driven(rotor, idle):
    """The rotor's loop closed on it at `idle`, rad/s."""
    loop = rotor['rig'].board.ctrl
    loop.rows([(0.0, idle)])
    loop.on()
    rotor.update(ask=idle, run=DRIVEN)


def spooled(rotor, volts, dt, idle):
    """A rotor on its way to `idle`, rad/s, a pass: started as a stepper is - its vector turned up to the idle, a quad's at the
    most, then the law's estimate on its back-EMF - and driven once its loop has it, that takes it the rest of the way; one
    that turns too fast to be caught on the flight's clamp run down first; a driven one kept there."""
    drive = rotor['rig'].board.drive
    amps = pull.caught(rotor['w'], rotor.get('rotor', pull.ROTOR), START_A, drive.params()['drv_w_hi'])
    if rotor['run'] == DRIVEN or (rotor['run'] == FREE and amps > pull.I_MAX):
        _laid(rotor, volts)
        turned(rotor, dt)
        return
    if not isinstance(rotor['run'], Start):
        _begun(rotor, amps, min(idle, quad.IDLE_RAD_S) * rotor['pairs'], volts)
    was, up_s, left = rotor['run'], start_s(rotor), dt
    now = Start(was + dt)
    if was < up_s <= now:
        turned(rotor, up_s - was)
        drive.write(id_ref=0.0)
        drive.on('sensorless')
        left = now - up_s
    turned(rotor, left)
    _laid(rotor, volts, now >= up_s)
    rotor['run'] = now
    if now >= up_s + SETTLE_S - NOW_S:
        _driven(rotor, idle)


def started(rotor, idle):
    """A rotor started from rest and driven at `idle`, rad/s, its board's own seconds passed on it: an arming's, all at once."""
    drive, loop = rotor['rig'].board.drive, rotor['rig'].board.ctrl
    loop.off()
    loop.drop()
    motion.started(drive, lambda seconds: (drive.paced(seconds), drive.state()), START_A, idle * rotor['pairs'], start_s(rotor))
    _driven(rotor, idle)
