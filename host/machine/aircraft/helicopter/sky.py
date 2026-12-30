"""The 3D helicopter in MuJoCo (`Sky`), and the frame every two-drive craft lays in it (`init_sky`)."""
import math

from machine.aircraft import compile as aircraft_compile, pull, quad, servoed
from machine.aircraft.helicopter.airframe import (BODY_CDA, DISC_M, DRIVE_ROTORS, FOOT_M, GRAZE_M, K_CYC, K_TAIL,
                                                  MAIN_GEAR, RHO, ROTOR_DRAGS, ROTOR_R, ROTOR_TURNS, SKID_M, TAIL_M,
                                                  rotor_drag, rotor_thrust, drive_loads, mjcf)
from machine.aircraft.quad import STEP_S
from machine.aircraft.weather import wind_at


def init_sky(sky, xml, rest, touch=None):
    quad.Sky.__init__(sky, xml=xml, rest=rest, touch=touch)
    sky.speeds, sky.controls = (0.0, 0.0), (0.0, 0.0, 0.0, 0.0)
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

    def __init__(self, things=()):
        setattr(self, self._force_key, 0.0)
        init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc': GRAZE_M})

    def reset(self, at=(0.0, 0.0)):
        super().reset(at)
        setattr(self, self._force_key, 0.0)
        self.speeds, self.controls = (0.0, 0.0), (0.0, 0.0, 0.0, 0.0)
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
        """What its drives' rotors carry now of their own drag, on the controls its servos stand at."""
        return self._loads(self.controls, getattr(self, 'share', 1.0))

    def _rubbed(self, place):
        """A blade's tip on the floor at `place` (`quad.Sky._rubbed`), going there at the head's own speed besides."""
        x, z, u, w = super()._rubbed(place)
        xm, qp, turn = self._xm, self._qp, self.speeds[0] / MAIN_GEAR
        rx = place[0] - qp[0] - DISC_M * xm[1]
        ry = place[1] - qp[1] - DISC_M * xm[4]
        rz = place[2] - qp[2] - DISC_M * xm[7]
        return x, z, u + turn * (xm[4] * rz - xm[7] * ry), w + turn * (xm[1] * ry - xm[4] * rx)

    def _unpack_and_wind(self, command, dt, air, driven=False):
        """Unpack 6-element `command` into `controls` and rotor `speeds` (each drive stepped through its
        own inertia under the loads of the rotors it turns (`_turns`), via `pull.spin`, unless already
        `driven` by board stand-ins), returning
        `((w0, w1), controls, (wx, wy, wz), along, v_horiz)` at the current pose."""
        c = tuple(float(x) for x in command[:6])
        if len(c) < 6:
            c = c + (0.0,) * (6 - len(c))
        self.controls = self.rack.step(c[2:], dt)
        if driven:
            self.speeds = c[:2]
        else:
            scales, turns = self._loads(self.controls, getattr(self, 'share', 1.0)), self._turns
            loads = [0.0] * len(self._rotors)
            for k, d in enumerate(turns):
                loads[d] += scales[k] * self._drags[k]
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
        dk = 0.5 * RHO * BODY_CDA
        for _ in range(max(1, int(round(dt / STEP_S)))):
            self._substep(f_t, lift, wx, wy, wz, dk, ab0, ab1=ab1, ab2=ab2)

