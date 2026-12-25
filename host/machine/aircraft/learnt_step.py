"""Each axis's share of its torque learnt in flight off the spin observer, and the travel asking it.

    more, lag, turn_hat = learnt_step.learnt_np(more, lag, ref, turn_hat, act, live, dt, wo_turn=..., ...)
    cyc = learnt_step.travel_np(tau / k_cyc, 1.0 + more)       # a control's travel on an axis giving its share

A craft's law takes its actuators as its build states them; a worn swash, a slack tail belt or a weak aileron gives a
share of that. The spin observer's disturbance (`so3_step.observe_wind_spin_np`'s `turn_hat`) answers the shortfall
through its two lags; laid along the turn the reference asks of the actuators, through the same two lags, it is
that share past 1 (`learnt_np`). The observer, the allocation and the target's bounds take the share
(`helicopter.step`, `ornithopter.step`, `aerobat.step`); `helicopter.kit.learnt` and `travel` are the scalar twins.
"""


def learnt_np(more, lag, ref, turn_hat, act, live, dt, *, wo_turn, wo_wind, adapt, margin, cap):
    """Each axis's share of its torque learnt off its spin observer: `(more, lag, turn_hat)` a pass `dt` on. `more`
    (3) is the share past 1; `lag` (12) the turn `ref` the reference asks of the actuators, rad/s^2 - a rotor craft's
    fed-forward turn: less the torque its observer knows besides theirs (a rotor's drag), that model's own miss read
    the 3D helicopter's healthy tail 0.71 -, through the observer's two lags at `wo_turn` and that at rest
    (`wo_wind`), then `turn_hat` at that rest. The observer's `turn_hat` less its rest, laid along the turn so lagged,
    less its rest, is what the share lacks - with its rest, a standing torque the law knows nothing of (an inverted
    hurricane's, growing with its speed) read the 3D helicopter's healthy tail 0.84 off one entry -: the share goes
    there at `wo_wind`^2 / `wo_turn`, a turn of 1 / sqrt(`adapt`) rad/s^2
    followed whole, within `margin` of 1; what it takes of the actuators' turn `act` leaves `turn_hat` in the
    same pass. Where not `live` all stands, and an axis's share where its `turn_hat` stands at its `cap`: cut there it
    is not what turns the craft - a knife edge's held roll pinned it and the aileron read 1.9."""
    from machine.aircraft.aerobatics import CAP_LO, CAP_SPAN
    from machine.aircraft.so3_step import ease_np
    import numpy as np
    come, stand = np.minimum(1.0, dt * wo_turn), np.minimum(1.0, dt * wo_wind)
    one = lag[0:3] + come * (ref - lag[0:3])
    two = lag[3:6] + come * (one - lag[3:6])
    rest = lag[6:9] + stand * (two - lag[6:9])
    along = two - rest
    still = lag[9:12] + stand * (turn_hat - lag[9:12])
    was = 1.0 + more
    gate = 1.0 - ease_np((np.abs(turn_hat) - CAP_LO * cap) / (CAP_SPAN * cap))
    held = np.clip(
        was + gate * (dt * (wo_wind * wo_wind / wo_turn) * adapt) * along
        * ((turn_hat - still) / (1.0 + adapt * along * along)), 1.0 / margin, margin)
    on = live > 0.5
    return (np.where(on, held - 1.0, more), np.where(on, np.concatenate([one, two, rest, still]), lag),
            np.where(on, turn_hat - (held - was) * act, turn_hat))


def travel_np(ask, gives):
    """A control's travel for the travel `ask` its build's torque would take, on an axis giving `gives` of it: an axis
    giving more is asked as much less; one giving less is asked more while it has travel left, all of 1 / `gives`
    about its middle and no more than `ask` at its end - asked past its end it stood there, the loop as stiff as
    built on an actuator that was not."""
    import numpy as np
    left = np.maximum(0.0, 1.0 - np.abs(ask))
    return np.clip(ask * np.where(gives >= 1.0, 1.0 / gives, 1.0 + (1.0 / gives - 1.0) * left), -1.0, 1.0)
