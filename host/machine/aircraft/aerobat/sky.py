"""The 3D aerobatic monoplane in MuJoCo: its propeller, its surfaces in the propwash, its wing."""
import math

from machine.aircraft.aerobat.airframe import (AT_REST, DRIVES, FOOT_M, GEAR_BITS, HEAVE_DAMP, K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, LEG_DAMP, LEG_SAG_M,
                                               PROP_R, PROP_Z, RHO, ROTOR_DRAGS, ROTOR_TURNS, RUNWAY_RAD,
                                               SKID_M, WING, aero_cda,
                                               aero_inflow, prop_drag, drive_loads, mjcf, slipstream)
from machine.aircraft import touched
from machine.aircraft.aerobat.torn import LEFT, SHARE, SNAPS_NS, SNAPS_S, Fallen
from machine.aircraft.helicopter import sky as hsky
from machine.aircraft.quad import STEP_S
from machine.aircraft.wingborne import PITCH_REST, wing_substep
from tools.cores import bodied


#: A whole craft's (`_halved`).
WHOLE = 1.0, 0.0, 0.0, 0.0, 0.0


def _halved(left, both, lift):
    """(what share of its wing is `left`, how far out, m; what its one aileron pushes along the belly, N; what of the roll
    of `both`, N m, is gone, and what the propeller's `lift`, N, off its middle yaws it by, N m)."""
    push = -SHARE * both / (left.arm + left.off)
    return SHARE, left.aside, push, -left.arm * push - both, -left.off * lift


class Sky(hsky.Sky):

    """The 3D aerobatic monoplane in MuJoCo on the floor among `things`."""

    _force_key, _disc = 'rudder_force', (PROP_Z, PROP_R)
    _kind, whips, skids_go, parts_go = 'aerobat', 0.0, touched.Wheeled(GEAR_BITS, LEG_SAG_M, LEG_DAMP + HEAVE_DAMP), touched.SCRAPES
    _rotors, _loads = tuple(model for _name, model in DRIVES), staticmethod(drive_loads)
    _turns, _drags, _rests = ROTOR_TURNS, ROTOR_DRAGS, AT_REST
    #: The side its wing stands on alone, 1 or -1, or None: whole; the half torn off it.
    stands, fallen = None, None

    def __init__(self, things=()):
        self.rudder_force, self.wing = 0.0, WING
        hsky.init_sky(self, mjcf(things), SKID_M + FOOT_M, {'hstab': math.inf, 'vfin': math.inf})
        self._wing_step = bodied.on_body(wing_substep, 'wing_substep', tuple(range(1, 12)))
        body, mine = self.frame, sorted(self._mine)
        self._whole = [(row, at, row[at].copy()) for row, at in ((self.model.body_mass, body), (self.model.body_inertia, body), (self.model.geom_pos, mine), (self.model.geom_size, mine))]
        self._rest_pose()

    def _rest_pose(self):
        """The aerobat on its wheels at the runway's end, its nose up the runway."""
        cy, sy = math.cos(0.5 * RUNWAY_RAD), math.sin(0.5 * RUNWAY_RAD)
        cx, sx = math.cos(0.5 * PITCH_REST), math.sin(0.5 * PITCH_REST)
        self.data.qpos[3:7] = (cy * cx, cy * sx, sy * cx, -sy * sx)
        self._mj.mj_forward(self.model, self.data)

    def reset(self, at=(0.0, 0.0)):
        """The aerobat on its wheels at the spot, still, nothing struck, its wing whole."""
        if self.stands is not None:
            self._weighed(None)
        self.fallen = None
        super().reset(at)
        self._rest_pose()

    def _weighed(self, stands):
        """The body with its wing on the side that `stands` alone, or whole again: what it weighs, and what of it may touch, about its own middle now."""
        model, data, self.stands = self.model, self.data, stands
        for row, at, was in self._whole:
            row[at] = was
        boxes = int(self._mj.mjtDisableBit.mjDSBL_MIDPHASE)                # the shapes' boxes were laid about its middle as it was built
        model.opt.disableflags = model.opt.disableflags & ~boxes | boxes * int(stands is not None)
        kept = data.qpos.copy(), data.qvel.copy(), data.qacc_warmstart.copy()
        if stands is not None:
            left, wing = LEFT[stands], model.geom('wing').id
            model.body_mass[self.frame], model.body_inertia[self.frame] = left.mass, left.inertia
            model.geom_size[wing][0] *= SHARE
            model.geom_pos[wing][0] = stands * model.geom_size[wing][0]
            model.geom_pos[sorted(self._mine), 0] -= left.off
            (span, nose, belly), (_wx, wy, wz) = self._turn.T, kept[1][3:6]
            kept[0][:3] += left.off * span
            kept[1][:3] += left.off * (wz * nose - wy * belly)
        self._mj.mj_setConst(model, data)
        data.qpos[:], data.qvel[:], data.qacc_warmstart[:] = kept
        self._mj.mj_forward(model, data)

    def lose(self, _what, side=1.0):
        """Half its wing torn off now, the one out along its `side`, 1 or -1."""
        self.fallen = Fallen(side, self._at, self._turn, self._vel, self._spin)
        self._weighed(-side)

    def state(self, copy=True):
        """The helicopters', which side its wing `stands` on alone, or None, where the half torn off is, and how hard that knocked it, N s."""
        out, half = super().state(copy), self.fallen
        out['stands'], out['fallen'] = self.stands, half and (half.at, half.turn)
        out['knocked'] = SNAPS_NS * float(half is not None and half.old < SNAPS_S + 0.5 * STEP_S)
        return out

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
        if self.fallen is not None:
            self.fallen.step(dt)
        signed_along = along if throt >= 0.0 else -along
        self.lift, self.share = K_THRUST * w_p * w_p, aero_inflow(signed_along, vh, w_p)
        lift = self.lift * self.share * self.ground(1.0) * throt
        q_s = slipstream(along, self.lift * self.share)
        self.rudder_force = tau_rud = K_YAW_Q * q_s * rud
        ab0 = self.gives[0] * (K_PITCH_Q * q_s * elev)
        ab1 = self.gives[1] * (K_ROLL_Q * q_s * ail) - prop_drag(self.share, elev, ail, w_p)
        ab2 = self.gives[2] * tau_rud
        share, aside, push, rolls, yaws = WHOLE if self.stands is None else _halved(LEFT[self.stands], self.gives[1] * (K_ROLL_Q * q_s * ail), lift)
        ab1, ab2 = ab1 + rolls, ab2 + yaws
        dk, d = 0.5 * RHO * aero_cda(elev, ail), self.data
        for _ in range(max(1, int(round(dt / STEP_S)))):
            self._wing_step(self, lift, wx, wy, wz, dk, ab0, ab1, ab2, share, aside, push)
            if d.ncon and self.hit is None:
                self.hit = self._struck(d)

