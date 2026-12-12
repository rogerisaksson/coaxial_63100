"""Model servos as bought (`library/servos.toml`): a spec on a craft's bus, and a bank's twin.

    rate, stall, band, frame = rc_servo.at(mechatronics.library()['servos']['BLS272SV'], 7.4)
    bank = rc_servo.Bank([rate] * 3, [stall] * 3, [band] * 3, [frame] * 3)
    out = bank.step(dt, commands, loads)        # world/src/world_servo.c's columns, bit for bit

Each servo holds the command its last PWM frame brought, stays where it is while the command is
within half its dead band, and turns toward it at its no-load speed less what its load takes on
the line to its stall torque, either way. A servo's speed and torque on a bus lie on the line
between its datasheet's two voltages - a motor's speed with its voltage -, held at their ends.
"""
import math


def at(spec, volts):
    """(no-load speed rad/s, stall torque N m, dead band rad, frame s) of servo `spec` on a `volts`
    bus: its two datasheet points' line, held at their ends."""
    lo, hi = (float(v) for v in spec['volts'])
    k = min(1.0, max(0.0, (float(volts) - lo) / (hi - lo)))
    rates = [math.radians(60.0) / float(s) for s in spec['seconds_60deg']]
    stalls = [float(t) for t in spec['stall_nm']]
    return (rates[0] + k * (rates[1] - rates[0]), stalls[0] + k * (stalls[1] - stalls[0]),
            math.radians(float(spec['dead_band_deg'])), 1.0 / float(spec['frame_hz']))


class Bank:

    """A bank of servos in float32, its columns stepped as world_servo_step steps them; the first
    step takes the command."""

    def __init__(self, rate, stall, band, frame, at_rad=None):
        import numpy as np
        f32 = np.float32
        self.rate, self.stall = np.asarray(rate, f32), np.asarray(stall, f32)
        self.band, self.frame = np.asarray(band, f32), np.asarray(frame, f32)
        self.pos = np.zeros_like(self.rate) if at_rad is None else np.asarray(at_rad, f32).copy()
        self.held, self.since = self.pos.copy(), self.frame.copy()

    def step(self, dt, cmd, load):
        """`dt` s on under commands `cmd`, rad, and loads `load`, N m: the outputs, rad."""
        import numpy as np
        f32 = np.float32
        dt = f32(dt)
        cmd, load = np.asarray(cmd, f32), np.asarray(load, f32)
        since = self.since + dt
        due = since >= self.frame
        self.held = np.where(due, cmd, self.held)
        self.since = np.where(due, since - self.frame, since)
        e = self.held - self.pos
        speed = self.rate * np.maximum(f32(0.0), f32(1.0) - np.abs(load) / self.stall)
        reach = speed * dt
        step = np.minimum(np.maximum(e, -reach), reach)
        self.pos = self.pos + np.where(np.abs(e) > f32(0.5) * self.band, step, f32(0.0))
        return self.pos.copy()
