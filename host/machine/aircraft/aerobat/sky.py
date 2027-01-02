"""The 3D aerobatic monoplane in MuJoCo: its propeller, its surfaces in the propwash, its wing."""
import math

from machine.aircraft.aerobat.airframe import (AT_REST, DRIVES, FOOT_M, GEAR_BITS, HEAVE_DAMP, K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, LEG_DAMP, LEG_SAG_M,
                                               PROP_R, PROP_Z, RHO, ROTOR_DRAGS, ROTOR_TURNS, RUNWAY_RAD,
                                               SKID_M, WING, aero_cda,
                                               aero_inflow, prop_drag, drive_loads, mjcf, slipstream)
from machine.aircraft import touched
from machine.aircraft.helicopter import sky as hsky
from machine.aircraft.quad import STEP_S
from machine.aircraft.wingborne import PITCH_REST, wing_substep
from tools.cores import bodied


class Sky(hsky.Sky):

    """The 3D aerobatic monoplane in MuJoCo on the floor among `things`."""

    _force_key, _disc = 'rudder_force', (PROP_Z, PROP_R)
    _kind, whips, skids_go, parts_go = 'aerobat', 0.0, touched.Wheeled(GEAR_BITS, LEG_SAG_M, LEG_DAMP + HEAVE_DAMP), touched.SCRAPES
    _rotors, _loads = tuple(model for _name, model in DRIVES), staticmethod(drive_loads)
    _turns, _drags, _rests = ROTOR_TURNS, ROTOR_DRAGS, AT_REST

    def __init__(self, things=()):
        self.rudder_force, self.wing = 0.0, WING
        hsky.init_sky(self, mjcf(things), SKID_M + FOOT_M, {'hstab': math.inf, 'vfin': math.inf})
        self._wing_step = bodied.on_body(wing_substep, 'wing_substep', tuple(range(1, 9)))
        self._rest_pose()

    def _rest_pose(self):
        """The aerobat on its wheels at the runway's end, its nose up the runway."""
        cy, sy = math.cos(0.5 * RUNWAY_RAD), math.sin(0.5 * RUNWAY_RAD)
        cx, sx = math.cos(0.5 * PITCH_REST), math.sin(0.5 * PITCH_REST)
        self.data.qpos[3:7] = (cy * cx, cy * sx, sy * cx, -sy * sx)
        self._mj.mj_forward(self.model, self.data)

    def reset(self, at=(0.0, 0.0)):
        """The aerobat on its wheels at the spot, still, nothing struck."""
        super().reset(at)
        self._rest_pose()

    def turning(self, speeds):
        """The propeller's speed as its board reads it now, and the static thrust that speed gives."""
        super().turning(speeds)
        self.lift = K_THRUST * self.speeds[0] * self.speeds[0]

    def step(self, command, dt, air=None, driven=False):
        """Step `dt` s under `command` `(w_prop, w_prop, throttle, elev, ail, rud)`: the aerobat's propeller's
        pitch fixed, its thrust its speed's through its inflow, its surfaces in its slipstream - the
        ailerons about its nose against the propeller's torque, the rudder about its yaw."""
        (w_p, _w_s), (throt, elev, ail, rud), (wx, wy, wz), along, vh = self._unpack_and_wind(
            command, dt, air, driven)
        signed_along = along if throt >= 0.0 else -along
        self.lift, self.share = K_THRUST * w_p * w_p, aero_inflow(signed_along, vh, w_p)
        lift = self.lift * self.share * self.ground(1.0) * throt
        q_s = slipstream(along, self.lift * self.share)
        self.rudder_force = tau_rud = K_YAW_Q * q_s * rud
        ab0 = self.gives[0] * (K_PITCH_Q * q_s * elev)
        ab1 = self.gives[1] * (K_ROLL_Q * q_s * ail) - prop_drag(self.share, elev, ail, w_p)
        ab2 = self.gives[2] * tau_rud
        dk, d = 0.5 * RHO * aero_cda(elev, ail), self.data
        for _ in range(max(1, int(round(dt / STEP_S)))):
            self._wing_step(self, lift, wx, wy, wz, dk, ab0, ab1, ab2)
            if d.ncon and self.hit is None:
                self.hit = self._struck(d)

