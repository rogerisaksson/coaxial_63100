"""The 3D helicopter in MuJoCo (`Sky`), and the frame every two-drive craft lays in it (`init_sky`)."""
import math

from machine import libm
from machine.aircraft import compile as aircraft_compile, pull, quad, servoed
from machine.aircraft.helicopter.airframe import (BODY_CDA, DISC_M, DRIVE_ROTORS, FOOT_M, GRAZE_M, K_CYC, K_DRAG, K_TAIL,
                                                  MAIN_GEAR, RHO, ROTOR_DRAGS, ROTOR_R, ROTOR_TURNS, SKID_M, TAIL_M,
                                                  rotor_drag, rotor_thrust, drive_loads, mjcf)
from machine.aircraft.quad import STEP_S
from machine.aircraft.weather import wind_at


#: What a blade's tip gives of how hard it bears on the ground against its way, and the way it does that whole from, m/s (`design.HELI_TIP_MU`); how long
#: what that holds its drive by is reckoned over, s: a step of the page's.
_TIP_MU, _SLIPS_M_S = (aircraft_compile.part('mujoco')[key] for key in ('blade_mu', 'blade_slips_m_s'))
BRAKED_S = 0.02
#: So little holds nothing back, N m.
NO_BRAKE_NM = 1e-6
#: Nothing drags: the push on the frame in the world, N, and its turn about its middle, N m; and what holds the head back, N m.
UNDRAGGED, UNPRESSED = (0.0,) * 6, (0.0, (0.0, 0.0, 0.0))


def init_sky(sky, xml, rest, touch=None):
    quad.Sky.__init__(sky, xml=xml, rest=rest, touch=touch)
    sky.speeds, sky.controls = (0.0,) * len(sky._turns), (0.0, 0.0, 0.0, 0.0)
    sky.rack = servoed.Rack(aircraft_compile.part('servos')[sky._kind])


class Sky(quad.Sky):

    """The 3D helicopter in MuJoCo on the floor among `things`."""

    _force_key, _disc = 'tail', (DISC_M, ROTOR_R)
    _rotors, _loads = DRIVE_ROTORS, staticmethod(drive_loads)
    #: Which drive turns each rotor (the law's speed slots), and each rotor's drag a unit of its drive's.
    _turns, _drags = ROTOR_TURNS, ROTOR_DRAGS
    #: The craft whose servos it carries (`compile.part('servos')`), and those servos (`init_sky`).
    _kind = 'helicopter'
    rack: servoed.Rack
    #: What the plant's cyclic and tail give of the torque their build states, about x, y and z: a worn head's.
    gives = (1.0, 1.0, 1.0)
    #: Which way its head goes round its axis; that gear, and its drive's drag, N m a (rad/s)^2; what its tips on the ground push the frame by and turn it,
    #: what they hold the head back by now, and what of that its drive carries (`loads`).
    _way, _gear_drag = 1.0, (MAIN_GEAR, K_DRAG)
    dragged, brake, carries = UNDRAGGED, 0.0, 0.0
    #: What of its energy its head gives each turn once it has struck and its blades whip what lies about, a share (`terminal.views.helicopter.wreck`).
    whips = 0.03
    #: Whether its blades are on (`bladed`), 1 or 0.
    whole = 1.0

    def __init__(self, things=()):
        setattr(self, self._force_key, 0.0)
        init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc': GRAZE_M})

    def bladed(self, whole, _heads=()):
        """Whether its blades are on, that bear it where its disc comes on something and hold its frame against turning over: by a whole head's a wreck stood
        upright on its skids."""
        self.model.geom('disc').contype = self.model.geom('disc').conaffinity = int(whole)
        self.whole = float(whole)

    def reset(self, at=(0.0, 0.0)):
        if self.whips:
            self.bladed(True)
        super().reset(at)
        setattr(self, self._force_key, 0.0)
        self.speeds, self.controls = (0.0,) * len(self._turns), (0.0, 0.0, 0.0, 0.0)
        self.dragged, self.brake, self.carries = UNDRAGGED, 0.0, 0.0
        self.rack.reset()

    def state(self, copy=True):
        out = super().state(copy)
        out[self._force_key] = getattr(self, self._force_key)
        out['speeds'] = self.speeds
        out['controls'] = self.controls
        return out

    def turning(self, speeds):
        """The drives' speeds as their boards read them now, the state's from here: a law told the last
        step's flew a pass on thrust 20 ms old - a rotor spooling 2 700 rad/s^2 read as 1.5 m/s of wind."""
        self.speeds = tuple(float(w) for w in speeds)

    def loads(self) -> tuple[float, ...]:
        """What its drives' rotors carry now of their own drag, on the controls its servos stand at; the first what its tips on the ground hold it by."""
        first, *rest = self._loads(self.controls, getattr(self, 'share', 1.0))
        return (first + self._held(), *rest)

    def _held(self):
        """What its tips on the ground hold its drive by, over that one's drag at its speed."""
        gear, drag = self._gear_drag
        return self.carries / (gear * drag * max(libm.sq(self.speeds[0]), 1.0))

    def _tip(self, place):
        """(where the `place` on a blade is off its hub, m; how fast that goes there, m/s), in the world: with the frame, and round with the head."""
        xm, qp, turn, up = self._xm, self._qp, self._way * self.speeds[0] / self._gear_drag[0], self._disc[0]
        rx, ry, rz = place[0] - qp[0] - up * xm[1], place[1] - qp[1] - up * xm[4], place[2] - qp[2] - up * xm[7]
        _x, _z, u, w = quad.Sky._rubbed(self, place)
        return (rx, ry, rz), (u + turn * (xm[4] * rz - xm[7] * ry), self._qv[1] + turn * (xm[7] * rx - xm[1] * rz), w + turn * (xm[1] * ry - xm[4] * rx))

    def _rubbed(self, place):
        """A blade's tip on the floor at `place` (`quad.Sky._rubbed`), going there at the head's own speed besides."""
        _off, (u, _v, w) = self._tip(place)
        return place[0], place[2], u, w

    def _pressed(self, shape):
        """(how hard the frame's `shape` bears on what it touches now, N; the middle of that, m, as (x, y, z)), by its name; none and nowhere where it touches
        nothing."""
        con, held = self.data.contact, self.data.efc_force
        on = self.model.geom(shape).id
        borne = [(float(held[at]), x, y, z) for (one, other), at, (x, y, z) in zip(con.geom.tolist(), con.efc_address.tolist(), con.pos.tolist())
                 if on in (one, other) and at >= 0]
        newton = sum(n for n, _x, _y, _z in borne)
        by = 1.0 / max(newton, 1e-12)
        return newton, tuple(sum(row) for row in zip(*((n * by * x, n * by * y, n * by * z) for n, x, y, z in borne))) if borne else (0.0, 0.0, 0.0)

    def _scrubbed(self, dt):
        """What its blades' tips on the ground do to it from here, off the simulator's last step of `dt` s: against their way, _TIP_MU of how hard they bear.
        That pulls at the hub, a lever's length over the frame's middle, and holds the head back; none of it in the air."""
        newton, place = self._pressed('disc') if self.data.ncon else UNPRESSED
        self.dragged, self.brake = self._held_by(newton, place) if newton > 0.0 else (UNDRAGGED, 0.0)
        self.carries += (self.brake - self.carries) * min(1.0, dt / BRAKED_S)
        self.carries *= float(abs(self.carries) > NO_BRAKE_NM)

    def _held_by(self, newton, place):
        """(the push on the frame, N, and the turn about its middle, N m, in the world; what holds the head back, N m) of tips that bear `newton` at `place`."""
        up, (rx, ry, rz), (u, v, w) = self._disc[0], *self._tip(place)
        across, along, ahead = self._xm[1], self._xm[4], self._xm[7]
        by = -_TIP_MU * newton / max(_SLIPS_M_S, math.sqrt(u * u + v * v + w * w))
        fx, fy, fz = by * u, by * v, by * w
        turned = (up * (along * fz - ahead * fy), up * (ahead * fx - across * fz), up * (across * fy - along * fx))
        about = (ry * fz - rz * fy) * across + (rz * fx - rx * fz) * along + (rx * fy - ry * fx) * ahead
        return (fx, fy, fz, *turned), -self._way * about

    def _unpack_and_wind(self, command, dt, air, driven=False):
        """Unpack `command`, a speed a rotor (`_turns`) and four controls, into `controls` and rotor `speeds` (each
        drive stepped through its own inertia under the loads of the rotors it turns, via `pull.spin`, unless already
        `driven` by board stand-ins), returning
        `(speeds, controls, (wx, wy, wz), along, v_horiz)` at the current pose."""
        many = len(self._turns)
        c = tuple(float(x) for x in command[:many + 4])
        if len(c) < many + 4:
            c = c + (0.0,) * (many + 4 - len(c))
        self.controls = self.rack.step(c[many:], dt)
        if driven:
            self.speeds = c[:many]
        else:
            scales, turns = self._loads(self.controls, getattr(self, 'share', 1.0)), self._turns
            loads = [0.0] * len(self._rotors)
            for k, d in enumerate(turns):
                loads[d] += scales[k] * self._drags[k]
            loads[turns[0]] += self._held()
            ws = [self.speeds[turns.index(d)] for d in range(len(self._rotors))]
            n = max(1, int(round(dt / STEP_S)))
            sub = dt / n
            for _ in range(n):
                ws = [pull.spin(w, c[turns.index(d)], sub, r, ld)
                      for d, (w, r, ld) in enumerate(zip(ws, self._rotors, loads))]
            self.speeds = tuple(ws[d] for d in turns)
        qv, xm = self._qv, self._xm
        h = self._qp[1] - self.rest
        if air is not None:
            w0, e0 = wind_at(air['wind'], h, air['steady']), wind_at(air['eddies'][0], h)
            wx, wy, wz = w0[0] + e0[0], w0[1] + e0[1], w0[2] + e0[2]
        else:
            wx = wy = wz = 0.0
        vx, vy, vz = qv[0] - wx, qv[1] - wy, qv[2] - wz
        along = vx * xm[1] + vy * xm[4] + vz * xm[7]
        return self.speeds, self.controls, (wx, wy, wz), along, math.hypot(vx, vz)

    def ground(self, ask):
        """The craft's disc's thrust's share over the floor (`quad.ground`): the disc `_disc` (its middle
        up the frame's axis, its radius, m), its thrust along that axis or against it as `ask`."""
        middle, radius = self._disc
        up = (self._xm[4], -self._xm[4])[int(ask < 0.0)]
        return quad.ground((self._qp[1] + self._xm[4] * middle) / up if up > 0.0 else 0.0, radius)

    def step(self, command, dt, air=None, driven=False):
        (w_m, w_t), (coll, cyc_p, cyc_r, tail_p), (wx, wy, wz), along, vh = self._unpack_and_wind(
            command, dt, air, driven)
        self.lift = rotor_thrust(coll, along, vh, w_m)
        lift = self.lift * self.ground(self.lift)
        self.tail = f_t = K_TAIL * w_t * w_t * tail_p
        ab0 = self.gives[0] * (K_CYC * w_m * w_m * cyc_p)
        ab1 = self.gives[1] * (TAIL_M * f_t) - rotor_drag(coll, cyc_p, cyc_r, w_m)
        ab2 = self.gives[2] * (K_CYC * w_m * w_m * cyc_r)
        dk, n = 0.5 * RHO * BODY_CDA, max(1, int(round(dt / STEP_S)))
        for _ in range(n):
            self._substep(f_t, lift, wx, wy, wz, dk, ab0, ab1=ab1 - self.brake, ab2=ab2, **self._wrench())
            self._scrubbed(dt / n)

    def thrown(self, push, off, _head=0):
        """The frame hit once by its own blades: `push` N s in the world, `off` its hub, m, the world's ways."""
        body, up, xm = 1, self._disc[0], self._xm
        kg, about = self.model.body_mass[body], self.model.body_inertia[body]
        (px, py, pz), (rx, ry, rz) = push, (off[0] + up * xm[1], off[1] + up * xm[4], off[2] + up * xm[7])
        mx, my, mz = ry * pz - rz * py, rz * px - rx * pz, rx * py - ry * px
        (ux, uy, uz, wx, wy, wz), (jx, jy, jz) = self._qv[:6], about
        self.data.qvel[:6] = (ux + px / kg, uy + py / kg, uz + pz / kg, wx + (xm[0] * mx + xm[3] * my + xm[6] * mz) / jx,
                              wy + (xm[1] * mx + xm[4] * my + xm[7] * mz) / jy, wz + (xm[2] * mx + xm[5] * my + xm[8] * mz) / jz)

    def _wrench(self):
        """What its tips on the ground pull its frame by, as a step is told it (`quad.Sky._substep`)."""
        return dict(zip(('px', 'py', 'pz', 'tx', 'ty', 'tz'), self.dragged))

