"""A gait's rows on the robot's table: begun from rest or a stand, or after a brake out of another.

    gait_rows.start_mode(g, by, entry, at)                          # a mode's rows from `at`, init_walk first where it takes one
    gait_rows.brake_and_switch(g, by, entry, t0, spd, back_now)     # braked, then stood or the gait's rows
    gait_rows.retarget_brake(g, by, entry, spd, t0)                 # a brake under way led into another gait

What a gait said asks of them is `gaits.heard_say`'s, split from there; a stop's stand is said once the robot has
halted (`gaits.halted`).
"""
import math
from machine import blas
from machine.body import gait, peripherals
from machine.law import latent, modal, se2
from machine.process import braking, sprung
from machine.texts import ortho

SE2 = gait.table('se2')
TICK_S = float(peripherals.bus()['lockstep_s'])

TURN_GAITS = ('turn_left', 'turn_right', 'spin_left', 'spin_right')
STRAFE_GAITS = ('strafe_left', 'strafe_right')
SPIN_GAITS = ('spin_left', 'spin_right')
LAT_SPIN = STRAFE_GAITS + SPIN_GAITS

#: The robot has halted after a stop's brake: slower than HALT_M_S along its way with both soles touching
#: (`leap.TOUCH_N`); its stand is said then, or at the brake's doubled horizon unmet. Each sole at a quarter of the
#: robot's weight instead waited out the horizon: stopped, it rests 43 N on one sole and 251 on the other.
HALT_M_S = float(gait.table('drives')['halt_m_s'])


def sync_nominal_twist(g, name):
    """The robot's twist told the gait `name`'s own where no key or errand tells it one (`se2.NOMINAL_TWIST`)."""
    from machine.senses import touch
    if not g.get('_twist_active') and name != 'hop':
        g['governed'] = g['asked'] = se2.NOMINAL_TWIST.get(name, (0.0, 0.0, 0.0))
        g['twist'] = touch.against(g, g['governed'])


def _start_hop(g, by, entry, at):
    from machine.moves import leap
    wire, names, dur, dt_load_ms = leap.standing_leap(entry[1], g['fr'], float(g.get('_hop_charge', 0.0)))
    g['st'][latent.THETA] = ((SE2['hop_phase_lead'] - dt_load_ms * 0.001) % 1.0) * math.tau
    g['_jump_t0'], g['_jump_throw'], g['_jump_until'], g['_leap'] = at, at + dt_load_ms * 0.001, at + dur, False
    sprung.said(g, 'hop', wire, names, at=at, reset=True)
    if 'stand' in by:
        sprung.said(g, *by['stand'], at=at + dur + SE2['hop_stand_pad_s'], reset=True)


def ahead(g):
    """The angle init_walk wakes the robot's rhythm at (`latent.THETA0`): half a turn, its right sole's swing
    first, where that sole stands ahead of the left along the robot's way by more than its ZMP's margin in a sole
    (`poise.MARGIN_M`, the kernel's lock margin); else naught, the left's first. The sole behind stands, the
    robot's centre of mass ahead of its ZMP: 3 s after a stop that left the right sole 84 mm ahead the left swung
    first, the robot's weight onto the sole ahead put its ZMP 78 mm before its centre of mass, which went back
    0.05 m/s, and its first stride peaked 0.30 m/s, 0.3 m/s at 1.145 s; the left 101.5 mm ahead and first, 0.665 s."""
    from machine.law import poise, stride
    soles = blas.mm(g['y'][modal.SOLE].reshape(2, 3), g['fr'][modal.ROT].reshape(3, 3).T)
    return math.pi * float(soles[1, stride.ALONG] - soles[0, stride.ALONG] > poise.MARGIN_M)


def start_mode(g, by, entry, at):
    """A mode's rows from `at`: a hop's, else its own after init_walk's or the sway's where it takes one."""
    name = g['active_entry'] = entry[0]
    g[braking.KEY] = braking.NONE
    sync_nominal_twist(g, name)
    if name == 'hop':
        return _start_hop(g, by, entry, at)
    iw = by['init_walk'][1][:ortho.ROW.size] if 'init_walk' in by else None
    skip_iw = (name in TURN_GAITS and g.get('_twist_active')) or name == 'sway' or name in se2.RESET_MODES
    use_iw = name in se2.INIT_GAITS and iw is not None and not skip_iw
    use_sway = name == 'step' and 'sway' in by
    if use_sway:
        sprung.said(g, *by['sway'], at=at)
    if use_iw:
        sprung.said(g, 'init_walk', iw, ('init_walk',), at=at, reset=True)
        g['st'][latent.THETA0] = ahead(g)
    elif name in SPIN_GAITS:
        # its inner sole lifted first, whichever way round: the right's lifted first both ways, a turn to the left past a
        # quarter threw the robot up to 2.05 m aside and fell it, 2 of 15 (findings/spots.md)
        g['st'][latent.THETA0] = math.pi * float(name == 'spin_left')
    dt_lead = SE2['sway_lead_s'] if use_sway else (se2.init_lead(g) if use_iw else 0.0)
    sprung.said(g, *entry, at=at + dt_lead, reset=(name in se2.RESET_MODES))


def on_walk(entry):
    """The rows gait `entry` goes on by in a stride begun: the walk's own there (`se2.WALK_ON_WIRE`), else its own."""
    return ('walk', se2.WALK_ON_WIRE, ('walk',)) if entry[0] == 'walk' else entry


def cut(g, at):
    """The robot's rows and their labels past `at`, s, let go."""
    g['tab'] = g['tab'][g['tab'][:, latent.AT] <= at]
    g['labels'] = [(w, n) for w, n in g['labels'] if w <= at]


def _stand_after(g, by, entry, t_base, spd, bf, retarget):
    """A brake's end in a stand: the stand itself, or a gait off the stand's way, said after it (`_finish_brake`)."""
    name = entry[0]
    ts, tg = se2.stand_lead(spd)
    t_s = max(t_base + TICK_S, float(g['st'][latent.T0]) + float(g['st'][latent.BLEND])) if retarget else (t_base + ts)
    dt_after = max(SE2['retarget_pad_s'], tg - ts) if retarget else (tg - ts)
    if name == 'stand' or (name in SPIN_GAITS and spd >= HALT_M_S):
        # said once the robot has halted (`halted`), the clock its fallback: on the clock the stand took
        # the robot at 0.5-0.9 m/s after a stop re-pressed into, the trailing sole bearing 0-40 N, and the
        # robot went over the leading foot (the stutter's third stop, 5 of 9 starts); the capture point
        # lies past REACH_M above 1.2 m/s, so its brake takes the steps it takes
        g[braking.KEY] = braking.of(g)._replace(was=bf, halt=(t_s, max(t_s + ts, t_base + tg)),
                                                then=None if name == 'stand' else (entry, dt_after))
        return None
    sprung.said(g, *by['stand'], at=t_s, reset=True)
    start_mode(g, by, entry, at=t_s + dt_after)
    if retarget:
        g[braking.KEY] = braking.Brake(was=bf)
    return None


def _finish_brake(g, by, entry, t_base, spd, bf, retarget=False):
    """What the brake begun at `t_base` out of the gait `bf` leads to: a stand, or the gait's rows at the brake's end."""
    name = entry[0]
    if name == 'stand' or name not in (sprung.FWD_GAITS + sprung.BACK_GAITS) or name in SPIN_GAITS:
        return _stand_after(g, by, entry, t_base, spd, bf, retarget)
    if not retarget:
        g['st'][latent.NOW][latent.GAIN] = max(float(g['st'][latent.NOW][latent.GAIN]), SE2['brake_gain_floor'])
    t_sw = t_base + se2.brake_lead(spd, float(name in sprung.BACK_GAITS))
    nxt = on_walk(entry)
    if (name == 'jog' or (name in se2.INIT_GAITS and bf in LAT_SPIN)) and 'init_walk' in by:
        sprung.said(g, 'init_walk', by['init_walk'][1][:ortho.ROW.size], ('init_walk',), at=t_sw, reset=True)
        return sprung.said(g, *nxt, at=t_sw + se2.init_lead(g))
    return sprung.said(g, *nxt, at=t_sw, reset=True)


def brake_and_switch(g, by, entry, t0, spd, back_now):
    """The robot's brake said at `t0` out of the gait it goes in, then what `entry` asks (`_finish_brake`)."""
    import numpy as np
    # the gait the robot brakes from, for a key pressed again in the brake (`gaits.heard_say`'s splice)
    bf = g.get('active_entry')
    g[braking.KEY] = braking.of(g)._replace(was=bf, halt=None, then=None)
    g['active_entry'] = entry[0]
    brake = np.frombuffer(sprung.BRAKE_BACK_WIRE if back_now else sprung.BRAKE_WIRE, latent.WIRE).copy()
    brake['blend'] = round(1e3 * se2.braked(spd))
    if bf in STRAFE_GAITS:
        lead = 0 if bf == 'strafe_left' else 1
        wide_open = float(g['a'][modal.SWINGS][lead]) > 0.5 and float(g['a'][modal.STANCE][lead]) < 0.5
        brake['p'][:, ortho.AMP + modal.LATERAL] = 0.0
        brake['blend'] = int(SE2['strafe_wide_ms'] if wide_open else SE2['strafe_narrow_ms'])
    sprung.said(g, 'brake', brake.tobytes(), ('brake',), at=t0, reset=True)
    return _finish_brake(g, by, entry, t0, spd, bf)


def retarget_brake(g, by, entry, spd, t0=None):
    """The brake the robot is in led into `entry`: started at `t0` where given and no stand is to come, else its stand
    awaited and the gait said after it, or the brake finished anew from now."""
    was, name = braking.of(g), entry[0]
    bf = was.was
    t_st = (min((w for w, n in g['labels'] if n == 'stand' and w > g.get('t_law', g['t'])), default=None)
            if was.halt is None else None)
    if t0 is not None and t_st is None:
        sprung.dropped(g)
        return start_mode(g, by, entry, at=t0)
    cut(g, max(t_st, g['t']) + 1e-4 if t_st is not None else g['t'])
    g[braking.KEY], g['active_entry'] = was._replace(then=None), name
    sync_nominal_twist(g, name)
    if t_st is not None:
        if name != 'stand':
            ts, tg = se2.stand_lead(spd)
            start_mode(g, by, entry, at=max(t_st, g['t']) + max(SE2['retarget_pad_s'], tg - ts))
        g[braking.KEY] = braking.of(g)._replace(was=bf)
        return None
    g[braking.KEY] = was._replace(halt=None, then=None)
    return _finish_brake(g, by, entry, g['t'], spd, bf, retarget=True)
