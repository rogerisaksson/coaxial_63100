"""The heliquad in MuJoCo (`Sky`): four rotors of variable pitch, each in its own air."""
import math

from machine.aircraft import quad
from machine.aircraft.helicopter import sky as hsky
from machine.aircraft.heliquad.airframe import (BODY_CDA, COLL_RAD, DISC_M, DRIVE_ROTORS, FOOT_M, GEAR, GRAZE_M, RHO, ROTOR_AT, ROTOR_DRAGS,
                                                ROTOR_R, ROTOR_TURNS, SHAFTS, SKID_M, SPINS, STILL, drive_loads, mjcf, pitches, pushed, rotored)
from machine.aircraft.heliquad.arms import Arms
from machine.aircraft.quad import STEP_S
from machine.aircraft.weather import wind_at


class Sky(hsky.Sky):

    """The heliquad in MuJoCo on the floor among `things`."""

    _force_key, _disc, _kind = 'ahead', (DISC_M, ROTOR_R), 'heliquad'
    _rotors, _loads = DRIVE_ROTORS, staticmethod(drive_loads)
    _turns, _drags = ROTOR_TURNS, ROTOR_DRAGS
    #: What the drives' loads are told besides the controls: the air each disc met last, and the motors' speed.
    share = STILL
    #: A wreck's blades whip nothing about: its four heads stop as they strike.
    whips = 0.0

    def __init__(self, things=()):
        self.ahead, self.gave = 0.0, Arms()
        hsky.init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc%d' % k: GRAZE_M for k in range(len(ROTOR_AT))})

    def reset(self, at=(0.0, 0.0)):
        super().reset(at)
        self.gave.reset()

    def _rubbed(self, place):
        """A blade's tip on the floor at `place` (`quad.Sky._rubbed`), going there at its own rotor's speed besides: the rotor's whose hub is nearest, that turns against its drag
        on the frame."""
        x, z, u, w = quad.Sky._rubbed(self, place)
        off, rows = [p - q for p, q in zip(place, self._qp)], self._turn.tolist()

        def far(hub):
            """(`place` from a rotor's `hub`, the world's axes), m."""
            return [o - sum(r * h for r, h in zip(row, hub)) for o, row in zip(off, rows)]
        reach, shaft, spin, speed = min(((far(hub), shaft, spin, speed) for hub, shaft, spin, speed in zip(ROTOR_AT, SHAFTS, SPINS, self.speeds)),
                                        key=lambda row: sum(v * v for v in row[0]))
        (rx, ry, rz), (ax, ay, az), turn = reach, (sum(r * s for r, s in zip(row, shaft)) for row in rows), -spin * speed / GEAR
        return x, z, u + turn * (ay * rz - az * ry), w + turn * (ax * ry - ay * rx)

    def state(self, copy=True):
        """`helicopter.Sky.state`'s, its 'speeds' what the four turn at together, a law's two slots; each drive's own 'drives', and the
        'pitch' its servo holds its blades at, rad."""
        out = super().state(copy)
        out['pitch'] = [COLL_RAD * p for p in pitches(self.controls)]
        mean = math.sqrt(sum(w * w for w in self.speeds) / len(self.speeds))
        out['drives'], out['speeds'] = self.speeds, (mean, mean)
        if copy:                                                    # a picture's: how far the arms have given at each hub
            out['flex'] = self.gave.told()
        return out

    def _airs(self, wind, air):
        """The air through each disc along its shaft, m/s: the frame's own way there, turning, against the `wind` and, past the
        first's that `wind` has, that disc's own eddy."""
        xm, h = self._xm, self._qp[1] - self.rest
        vx, vy, vz, wx, wy, wz = self._qv[:6]
        gx, gy, gz = (v - w for v, w in zip((vx, vy, vz), wind))
        (_xx, upx, onx), (_yx, upy, ony), (_zx, upz, onz) = xm[:3], xm[3:6], xm[6:9]
        uy, uz = upx * gx + upy * gy + upz * gz, onx * gx + ony * gy + onz * gz
        felt = [wind_at(eddy, h) for eddy, _at in zip(air['eddies'], ROTOR_AT)] if air is not None else [(0.0, 0.0, 0.0)] * len(ROTOR_AT)
        first, out = felt[0], []
        for (x, y, z), (_ax, ay, az), eddy in zip(ROTOR_AT, SHAFTS, felt):
            ex, ey, ez = (a - b for a, b in zip(first, eddy))
            ey, ez = upx * ex + upy * ey + upz * ez, onx * ex + ony * ey + onz * ez
            out.append((uy + wz * x - wx * z + ey) * ay + (uz + wx * y - wy * x + ez) * az)
        return out

    def step(self, command, dt, air=None, driven=False):
        speeds, controls, wind, _along, across = self._unpack_and_wind(command, dt, air, driven)
        xm, height = self._xm, self._qp[1]
        rx, ry, rz = xm[3:6]
        up = ry if controls[0] >= 0.0 else -ry                     # each disc's own height over the floor, along its wake
        near = [quad.ground((height + rx * x + ry * y + rz * z) / up if up > 0.0 else 0.0, ROTOR_R) for x, y, z in ROTOR_AT]
        shafts, spots, goes = self.gave.stands()
        airs = [through + go for through, go in zip(self._airs(wind, air), goes)]
        rows = rotored(speeds, controls, airs, across, near)
        push, moment, self.lift = pushed(rows, shafts, spots)
        steps = max(1, int(round(dt / STEP_S)))
        self.gave.step(rows, speeds, self._qv[3:6], steps)
        self.share = (airs, across, sum(speeds) / len(speeds))
        self.ahead, dk = push[2], 0.5 * RHO * BODY_CDA
        ab0, ab1, ab2 = (g * m for g, m in zip(self.gives, moment))
        for _ in range(steps):
            aside, lift, _ahead = push
            ax, ay, az = (self.ahead * r for r in (xm[2], xm[5], xm[8]))
            self._substep(aside, lift, *wind, dk, ab0, ab1=ab1, ab2=ab2, px=ax, py=ay, pz=az)
