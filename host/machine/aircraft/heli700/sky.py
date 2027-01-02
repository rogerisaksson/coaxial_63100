"""The 700 class helicopter in MuJoCo: a hingeless head, what turns in its frame, its tail.

    sky = Sky(things)           # the helicopters' (`helicopter.sky.Sky`), its own disc, drive, servos and hull
"""
import math
from typing import Any

from machine.aircraft import helicopter
from machine.aircraft.heli_form import form
from machine.aircraft.heli700.airframe import (BACK, BODY_CDA, DISC_M, DRIVE_ROTORS, FOOT_M, GATHERS, GRAZE_M, K_DRAG, K_TAIL, MAIN_GEAR, RHO, ROTOR_DRAGS, ROTOR_R, ROTOR_TURNS,
                                               SKID_M, STILL, TAIL_M, drive_loads, gyred, held_back, mast_moment, mjcf, rotor_drag, rotor_thrust, washed)
from machine.aircraft.helicopter.sky import init_sky
from machine.aircraft.quad import STEP_S


def _fin():
    """(its middle behind the head's, m; what it holds the wind by, N s^2/m^2 a radian).
    known(form: a thin plate's lift by its span over its chord, Helmbold)"""
    pairs = list(zip(form.FIN, form.FIN[1:] + form.FIN[:1]))
    cells = [az * by - bz * ay for (az, ay), (bz, by) in pairs]
    area = 0.5 * sum(cells)
    back = sum((a[0] + b[0]) * cell for (a, b), cell in zip(pairs, cells)) / (6.0 * area)
    spans = max(y for _z, y in form.FIN) - min(y for _z, y in form.FIN)
    aspect = spans * spans / abs(area)
    return -back, 0.5 * RHO * abs(area) * math.tau * aspect / (2.0 + math.sqrt(4.0 + aspect * aspect))


#: The fin, that is all there is to hold its nose to the wind with its tail rotor gone.
FIN_M, FIN_HOLDS = _fin()
#: What may be lost of it.
TAIL = 'tail'


class Sky(helicopter.Sky):

    """The 700 class helicopter in MuJoCo on the floor among `things`."""

    _disc, _kind = (DISC_M, ROTOR_R), 'heli700'
    _rotors, _loads, _turns, _drags = DRIVE_ROTORS, staticmethod(drive_loads), ROTOR_TURNS, ROTOR_DRAGS
    _way, _gear_drag = -1.0, (MAIN_GEAR, K_DRAG)
    #: What the drives' loads are told besides the controls (`loads`): the air the main rotor met last, and its motor's speed.
    share: Any = STILL
    #: The moment its head's blades have on the mast now, about x and z, N m, and its motor's speed a step ago, rad/s.
    mast, w_was = (0.0, 0.0), 0.0
    #: What of it is lost, TAIL or None.
    lost = None

    def __init__(self, things=()):
        setattr(self, self._force_key, 0.0)
        init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc': GRAZE_M})

    def reset(self, at=(0.0, 0.0)):
        super().reset(at)
        self.share, self.mast, self.w_was, self.lost = STILL, (0.0, 0.0), 0.0, None

    def lose(self, what):
        """The part `what` of it lost now: TAIL, its tail rotor's blades."""
        self.lost = what

    def rests(self):
        """The rotors run down, or are started, while the craft stands and nothing of it is stepped."""
        super().rests()
        self.w_was = 0.0

    def state(self, copy=True):
        """The helicopters', and what of it is lost."""
        out = super().state(copy)
        out['lost'] = self.lost
        return out

    def loads(self) -> tuple[float, ...]:
        """What each drive carries now of its own rotor's drag, on the controls its servos stand at."""
        head, tail = self._loads(self.controls, self.share)
        carried = tuple(zip((head, tail * float(self.lost is None)), self._drags, self._turns))
        return tuple(sum(scale * drag for scale, drag, by in carried if by == d) + self._held() * float(d == self._turns[0]) for d in range(len(self._rotors)))

    def wash(self):
        """The air its disc drives over its board now, m/s."""
        return washed(self.lift, self.share[0])

    def step(self, command, dt, air=None, driven=False):
        (w_m, w_t), (coll, cyc_p, cyc_r, tail_p), (wx, wy, wz), along, vh = self._unpack_and_wind(
            command, dt, air, driven)
        self.lift, self.share = rotor_thrust(coll, along, vh, w_m), (along, vh, w_m)
        lift = self.lift * self.ground(self.lift)
        self.tail = f_t = K_TAIL * w_t * w_t * tail_p * float(self.lost is None)
        # the frame is what the motor pushes off: the air's hold of the head, and what the head and the can gather speed by
        about = (rotor_drag(coll, cyc_p, cyc_r, w_m, along, vh) + GATHERS * float(self.w_was > 0.0) * (w_m - self.w_was) / dt
                 - self.gives[1] * (TAIL_M * f_t))                                     # behind, a push across turns the nose back
        asked, self.w_was, n = (self.gives[0] * cyc_p, self.gives[2] * cyc_r), w_m, max(1, int(round(dt / STEP_S)))
        for _ in range(n):
            self._borne(asked, w_m, dt / n, (f_t, lift, wx, wy, wz, 0.5 * RHO * BODY_CDA), about)
        on_boom = -self.mast[0] > held_back(self.lift, w_m, BACK) > 0.0                 # its blades' tips are on its own boom
        self.hit = 'boom' if self.hit is None and on_boom else self.hit

    def _fins(self, wx, wy, wz):
        """What its fin is pushed across by in the wind past it, N."""
        xm, qv = self._xm, self._qv
        u, v, w = qv[0] - wx, qv[1] - wy, qv[2] - wz
        across = u * xm[0] + v * xm[3] + w * xm[6] - FIN_M * qv[4]
        ahead = u * xm[2] + v * xm[5] + w * xm[8]
        return -FIN_HOLDS * math.sqrt(across * across + ahead * ahead) * across

    def _borne(self, asked, w_m, dt, pushed, about):
        """One of the simulator's own steps, `dt` s."""
        ahead, up, roll, (f_t, lift, wx, wy, wz, dk) = self._qv[3], self._qv[4], self._qv[5], pushed
        if self.lost:
            f_t = self._fins(wx, wy, wz)
            about -= FIN_M * f_t
        self.mast = lets, rolls = tuple(self.whole * part for part in mast_moment(self.mast, asked, (ahead, roll), w_m, dt))
        x, y, z = gyred((ahead, up, roll), w_m)
        self._substep(f_t, lift, wx, wy, wz, dk, lets + x, ab1=about + self.brake + y, ab2=rolls + z, **self._wrench())
        self._scrubbed(dt)

