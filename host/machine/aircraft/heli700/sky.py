"""The 700 class helicopter in MuJoCo: a hingeless head, what turns in its frame, its tail.

    sky = Sky(things)           # the helicopters' (`helicopter.sky.Sky`), its own disc, drive, servos and hull
"""
from typing import Any

from machine.aircraft import helicopter
from machine.aircraft.heli700.airframe import (BACK, BODY_CDA, DISC_M, DRIVE_ROTORS, FOOT_M, GATHERS, GRAZE_M, K_DRAG, K_TAIL, MAIN_GEAR, RHO, ROTOR_DRAGS, ROTOR_R, ROTOR_TURNS,
                                               SKID_M, STILL, TAIL_M, drive_loads, gyred, held_back, mast_moment, mjcf, rotor_drag, rotor_thrust, washed)
from machine.aircraft.helicopter.sky import init_sky
from machine.aircraft.quad import STEP_S


class Sky(helicopter.Sky):

    """The 700 class helicopter in MuJoCo on the floor among `things`: the frame is what its motor pushes off, its blades go their own way as a gyroscope does."""

    _disc, _kind = (DISC_M, ROTOR_R), 'heli700'
    _rotors, _loads, _turns, _drags = DRIVE_ROTORS, staticmethod(drive_loads), ROTOR_TURNS, ROTOR_DRAGS
    _way, _gear_drag = -1.0, (MAIN_GEAR, K_DRAG)
    #: What the drives' loads are told besides the controls (`loads`): the air the main rotor met last, and its motor's speed.
    share: Any = STILL
    #: The moment its head's blades have on the mast now, about x and z, N m, and its motor's speed a step ago, rad/s.
    mast, w_was = (0.0, 0.0), 0.0

    def __init__(self, things=()):
        setattr(self, self._force_key, 0.0)
        init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc': GRAZE_M})

    def reset(self, at=(0.0, 0.0)):
        super().reset(at)
        self.share, self.mast, self.w_was = STILL, (0.0, 0.0), 0.0

    def rests(self):
        """The rotors run down, or are started, while the craft stands and nothing of it is stepped: what they gather meanwhile is none of its next step's. Reckoned from
        its landing's 2 600 rad/s to its next spool's idle in one tick, the push off its motor threw it off its pad."""
        super().rests()
        self.w_was = 0.0

    def loads(self) -> tuple[float, ...]:
        """What each drive carries now of its own rotor's drag, on the controls its servos stand at: every rotor's it turns, the head's held by its tips on the ground."""
        carried = tuple(zip(self._loads(self.controls, self.share), self._drags, self._turns))
        return tuple(sum(scale * drag for scale, drag, by in carried if by == d) + self._held() * float(d == self._turns[0]) for d in range(len(self._rotors)))

    def wash(self):
        """The air its disc drives over its board now, m/s."""
        return washed(self.lift, self.share[0])

    def step(self, command, dt, air=None, driven=False):
        (w_m, w_t), (coll, cyc_p, cyc_r, tail_p), (wx, wy, wz), along, vh = self._unpack_and_wind(
            command, dt, air, driven)
        self.lift, self.share = rotor_thrust(coll, along, vh, w_m), (along, vh, w_m)
        lift = self.lift * self.ground(self.lift)
        self.tail = f_t = K_TAIL * w_t * w_t * tail_p
        # the frame is what the motor pushes off: the air's hold of the head, and what the head and the can gather speed by
        about = (rotor_drag(coll, cyc_p, cyc_r, w_m, along, vh) + GATHERS * float(self.w_was > 0.0) * (w_m - self.w_was) / dt
                 - self.gives[1] * (TAIL_M * f_t))                                     # behind, a push across turns the nose back
        asked, self.w_was, n = (self.gives[0] * cyc_p, self.gives[2] * cyc_r), w_m, max(1, int(round(dt / STEP_S)))
        for _ in range(n):
            self._borne(asked, w_m, dt / n, (f_t, lift, wx, wy, wz, 0.5 * RHO * BODY_CDA), about)
        on_boom = -self.mast[0] > held_back(self.lift, w_m, BACK) > 0.0                 # its blades' tips are on its own boom
        self.hit = 'boom' if self.hit is None and on_boom else self.hit

    def _borne(self, asked, w_m, dt, pushed, about):
        """One of the simulator's own steps, `dt` s: its blades on the mast for the cyclic `asked`, what turns in the frame, and what it is `pushed` by, N, and
        turned `about` its mast by, N m."""
        ahead, up, roll, (f_t, lift, wx, wy, wz, dk) = self._qv[3], self._qv[4], self._qv[5], pushed
        self.mast = lets, rolls = tuple(self.whole * part for part in mast_moment(self.mast, asked, (ahead, roll), w_m, dt))
        x, y, z = gyred((ahead, up, roll), w_m)
        self._substep(f_t, lift, wx, wy, wz, dk, lets + x, ab1=about + self.brake + y, ab2=rolls + z, **self._wrench())
        self._scrubbed(dt)

