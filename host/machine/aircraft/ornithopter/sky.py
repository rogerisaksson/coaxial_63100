"""The ornithopter in MuJoCo: its four wings flapping, folding, in the air."""
import math

from machine.aircraft.helicopter import sky as hsky
from machine.aircraft.ornithopter.airframe import (AFT_Z, BEAT_PULSE, DRIVES, FOOT_M, FORE_Z, GEAR_RATIO,
                                                   K_PITCH, K_ROLL, K_YAW, RHO, SHOULDER_Y, SKID_M,
                                                   WING_SPAN, flap_thrust, wing_cda, wing_drag, drive_loads, mjcf)
from machine.aircraft.quad import STEP_S


class Sky(hsky.Sky):

    """The 4-wing Dune ornithopter in MuJoCo on the floor among `things`."""

    _force_key, _disc = 'yaw_force', (SHOULDER_Y, WING_SPAN)
    _kind, whips = 'ornithopter', 0.0
    _rotors, _loads = tuple(model for _name, model in DRIVES), staticmethod(drive_loads)
    _turns, _drags = (0, 1), (1.0, 1.0)

    def __init__(self, things=()):
        self.yaw_force, self.phase = 0.0, 0.0
        hsky.init_sky(self, mjcf(things), SKID_M + FOOT_M)

    def reset(self, at=(0.0, 0.0)):
        """Return the ornithopter to its claws on its spot, still, nothing struck."""
        super().reset(at)
        self.phase = 0.0

    def state(self, copy=True):
        out = super().state(copy)
        out['phase'] = self.phase
        return out

    def step(self, command, dt, air=None, driven=False):
        """Step `dt` s under `command` `(w_fore, w_aft, stroke, pitch_tilt, roll_diff, yaw_twist)`."""
        (w_f, w_a), (stroke, pitch_t, roll_d, yaw_t), (wx, wy, wz), along, vh = self._unpack_and_wind(
            command, dt, air, driven)
        w_sq = 0.5 * (w_f * w_f + w_a * w_a)
        w_eq = math.sqrt(w_sq)
        self.lift = flap_thrust(stroke, along, vh, w_eq)
        lift = self.lift * self.ground(self.lift)
        self.yaw_force = f_yaw = K_YAW * w_a * w_a * yaw_t
        ab0 = self.gives[0] * (K_PITCH * w_sq * pitch_t)
        ab1 = self.gives[1] * f_yaw - wing_drag(stroke, pitch_t, roll_d, w_eq)
        ab2 = self.gives[2] * (K_ROLL * w_sq * roll_d)
        dk = 0.5 * RHO * wing_cda(stroke)
        beat, rock = w_eq / GEAR_RATIO, 0.5 * lift * BEAT_PULSE * (FORE_Z - AFT_Z)
        for _ in range(max(1, int(round(dt / STEP_S)))):
            self.phase = (self.phase + beat * STEP_S) % math.tau
            self._substep(0.0, lift, wx, wy, wz, dk, ab0 + rock * math.cos(2.0 * self.phase), ab1=ab1, ab2=ab2)

