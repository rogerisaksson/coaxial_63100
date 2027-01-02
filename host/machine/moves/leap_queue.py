"""Live gait-queue charge scaling and stride-hop scheduling for the robot's leaps."""
import math

from machine import libm


def _drawn(new, tab, now, held):
    """(the rows of `new` still to come, those down to the row `held` drawn over from `tab`'s as `now` goes, the first's number)."""
    from machine.law import latent
    past = int((new[:held + 1, latent.AT] <= now).sum())
    down = new[past:held + 1]
    was = tab[tab[:, latent.AT] > now][:len(down), latent.VALS]
    gone = ((down[:, latent.AT] - now) / (down[-1, latent.AT] - now))[:, None]
    down[:, latent.VALS] = was + libm.sq(gone) * (down[:, latent.VALS] - was)
    return new[past:], past


def _labelled(g, rows, names, first, *, t0, until, shift):
    """The robot's labels as its leap's `rows` are laid from its `first` on: those before `t0` kept, those past `until` `shift` s later."""
    from machine.law import latent
    from machine.moves import leap
    kept = [(w, n) for w, n in g['labels'] if w < t0 - 1e-4 or (w <= t0 + 1e-4 and first)]
    hop = [(float(w), names[i + first] if i + first < len(names) else 'rest') for i, w in enumerate(rows[:, latent.AT])]
    after = [(w + shift, n) for w, n in g['labels'] if w > until + leap.LEAP_GAIT['tail_eps_s']]
    # the old ones kept to 16, as `se2.said` keeps them: all to 16 dropped the hop's load and throw, the robot did
    # 'rest' through them, and the page's Space said a new hop on its
    return kept[-int(leap.LEAP_GAIT['kept_labels']):] + hop + after


def update_leap_charge(g, by, walk_on_wire, ch):
    """Stretch and scale the active leap trajectory in `g['tab']` while in the `load` phase."""
    import numpy as np
    from machine.law import latent
    from machine.moves import leap
    cfg = leap.LEAP_GAIT
    t_throw, t0 = g.get('_jump_throw', 0.0), g.get('_jump_t0', 0.0)
    if g['t'] >= t_throw - cfg['load_cutoff_s'] or 'hop' not in by or t0 <= 0.0:
        return
    in_stride = bool(g.get('_leap'))
    wire, names, dur, dt_load_ms = (leap.stride_leap(g['fr'], *g['_leap_at']) if in_stride
                                    else leap.standing_leap(by['hop'][1], g['fr'], ch))
    new = latent.table(wire, t0, g['rest'])
    # in stride the robot's first row's unsaid stay so, its rhythm runs on
    new[0, latent.VALS] = np.where((new[0, latent.SAID] > 0.5) | in_stride, new[0, latent.VALS], g['rest'])
    new[0, latent.SAID] = np.maximum(new[0, latent.SAID], float(not in_stride))
    started = g['t'] >= t0 - 1e-4
    sinks, held = started and not in_stride, names.index('throw') - 1
    if sinks and g['t'] >= new[held, latent.AT]:
        return
    old_until, new_until = g.get('_jump_until', t0 + dur), t0 + dur
    dt_shift = new_until - old_until
    before = g['tab'][g['tab'][:, latent.AT] < t0 - 1e-4].copy()
    after = g['tab'][g['tab'][:, latent.AT] > old_until + cfg['tail_eps_s']].copy()
    after[:, latent.AT] += dt_shift
    hop_rows, first = _drawn(new, g['tab'], g['t'], held) if sinks else (new[int(started):], int(started))
    g['tab'] = np.concatenate([before, hop_rows, after])
    g['labels'] = _labelled(g, hop_rows, names, first, t0=t0, until=old_until, shift=dt_shift)
    g['_jump_until'], g['_jump_throw'] = new_until, t0 + dt_load_ms * 0.001


def jog_resume_entry(by):
    import numpy as np
    from machine.law import latent
    from machine.moves import leap
    rj = np.frombuffer(by['jog'][1], latent.WIRE)[:1].copy()
    r1 = np.frombuffer(by['jog'][1], latent.WIRE)[1]
    rj['p'][0, ~np.isnan(r1['p'])] = r1['p'][~np.isnan(r1['p'])]
    rj['at'], rj['blend'] = (0,), (int(leap.LEAP_GAIT['jog_resume_ms']),)
    return ('jog', rj.tobytes(), ('run',))


def _resume_gait(g, by, prev, in_fwd, t_go, walk_on_wire, said_fn):
    from machine.moves import leap
    from machine.texts import ortho
    if prev == 'stand':
        return
    iw = by['init_walk'][1][:ortho.ROW.size] if (in_fwd and 'init_walk' in by) else None
    if iw is not None:
        said_fn(g, 'init_walk', iw, ('init_walk',), at=t_go, reset=True)
    t_gait = t_go + (leap.LEAP_GAIT['init_walk_s'] if iw is not None else 0.0)
    entry = (('walk', walk_on_wire, ('walk',)) if prev == 'walk'
             else (jog_resume_entry(by) if (prev == 'jog' and 'jog' in by) else by.get(prev)))
    if entry is not None:
        said_fn(g, *entry, at=t_gait)


def _going(g, back_now, gaits, eps):
    """The gait the robot leaps out of: the one it goes in, else the one its twist tells, 'stand' with none past `eps`."""
    from machine.law import se2
    if max(abs(float(v)) for v in g.get('twist', (0.0, 0.0, 0.0))) <= eps:
        return 'stand'
    if g.get('active_entry') in gaits:
        return g.get('active_entry')
    if not g.get('_twist_active'):
        return 'stand'
    return 'walk_back' if back_now else 'jog' if g.get('asked', (0.0,))[0] > se2.MARCH_FROM else 'walk'


def _lands(g, in_fwd):
    """The seconds to the landing (`stride.beat`) of the sole that swings, or as a walk wakes will, `in_fwd`; else 0."""
    from machine.law import latent, modal, se2, stride
    from machine.moves import leap
    out, a = g['out'], g['a']
    phi_w = stride.swings(out[latent.SWAY][modal.DRIVE], float(out[latent.TURNS]), a[modal.GOING])
    _st, _way, _sw, phi, _at, on, _off, u, _fl, swung = stride.beat(
        out[latent.SWAY][modal.DRIVE], out[latent.PSI][modal.DRIVE], out[latent.SWAY][modal.LATERAL],
        out[latent.PSI][modal.LATERAL], float(out[latent.TURNS]), a[modal.SWINGS], a[modal.NEED], at=a[modal.SOLED], lead=a[modal.LEAD],
        split=a[modal.SPLIT], begun=a[modal.BEGUN], stood=a[modal.STANCE], phi_w=phi_w)
    wakes = se2.doing(g) == 'init_walk' and min(g['loads']) > leap.TOUCH_N
    left = (phi < -phi_w) * 0.5 * (1.0 - phi / phi_w) if wakes else on * (1.0 - u) * (1.0 - a[modal.BEGUN])
    return float(left.max()) / float(swung) if in_fwd and float(swung) > 0.5 else 0.0


def _braked(g, by, t0, back_now, said_fn, *, ts, dt_stand):
    """The brake's row said at `t0`, the stand's after it where the robot knows one."""
    import numpy as np
    from machine.law import latent
    brake = np.frombuffer(g.get('_brake_back_wire', g['_brake_wire']) if back_now else g['_brake_wire'], latent.WIRE).copy()
    brake['blend'] = round(1e3 * ts)
    said_fn(g, 'brake', brake.tobytes(), ('brake',), at=t0, reset=True)
    if 'stand' in by:
        said_fn(g, *by['stand'], at=t0 + dt_stand, reset=True)


def _told_after(g, by, prev, t_res, cfg, *, said_fn, walk_on_wire):
    """What the robot does after a standing leap that ends at `t_res`: stands, then goes on as it went (`prev`), each
    its pad in `cfg` (`leap.LEAP_GAIT`) on."""
    g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
    if 'stand' in by:
        said_fn(g, *by['stand'], at=t_res + cfg['stand_pad_s'], reset=True)
    _resume_gait(g, by, prev, False, t_res + cfg['resume_pad_s'], walk_on_wire, said_fn)


def stride_hop(g, by, t0, spd, back_now, fwd_gaits, back_gaits, *, said_fn, walk_on_wire):
    """Queue `hop` at `t0`: striding, the gather as the robot's swinging sole lands (`stride.beat`: the
    share of its swing left at its rhythm's rate), the leap, the gait resumed."""
    from machine.law import latent, modal, se2
    from machine.moves import leap
    cfg, tw = leap.LEAP_GAIT, g.get('twist', (0.0, 0.0, 0.0))
    prev = _going(g, back_now, fwd_gaits + back_gaits, cfg['twist_eps'])
    flat = abs(float(g['fr'][modal.FLOOR]) - float(g.get('floor0', 0.0))) < cfg['flat_m']
    in_fwd = (prev in ('walk', 'jog') and not back_now and flat
              and abs(float(tw[1])) < cfg['tw_eps'] and abs(float(tw[2])) < cfg['tw_eps'])
    moving = in_fwd or prev != 'stand' or spd > cfg['moving_m_s']
    t0 = t0 + _lands(g, in_fwd)
    ts, tg = se2.stand_lead(spd)
    w_fast = max(0.0, min(1.0, (float(spd) - cfg['fast_lo_m_s']) / cfg['fast_span_m_s']))
    dt_stand = max(cfg['stand_base_s'] + cfg['stand_fast_s'] * w_fast, ts)
    dt_b = max(cfg['brake_base_s'] + cfg['brake_fast_s'] * w_fast, tg) * float(moving and not in_fwd)
    if dt_b > 0.0 and '_brake_wire' in g:
        _braked(g, by, t0, back_now, said_fn, ts=ts, dt_stand=dt_stand)
    t_hop, ch = t0 + dt_b, float(g.get('_hop_charge', 0.0))
    # going on the robot's way it leaps in its stride, its rhythm on (`ballistic.bound`); else stands and hops
    g['_leap_at'] = (float(g['out'][latent.TURNS]), g['st'][latent.TO].copy(), 'run' if prev == 'jog' else prev)
    wire, names, dur, dt_load_ms = (leap.stride_leap(g['fr'], *g['_leap_at']) if in_fwd
                                    else leap.standing_leap(by['hop'][1], g['fr'], ch))
    if dt_b == 0.0 and not in_fwd:
        g['st'][latent.THETA] = ((cfg['phase_lead'] - dt_load_ms * 0.001) % 1.0) * math.tau
    said_fn(g, 'hop', wire, names, at=t_hop, reset=not in_fwd)
    t_res = t_hop + dur
    g['_jump_t0'], g['_jump_throw'], g['_jump_until'] = t_hop, t_hop + dt_load_ms * 0.001, t_res
    g['_leap'], g['active_entry'] = in_fwd, prev
    if not in_fwd:
        _told_after(g, by, prev, t_res, cfg, said_fn=said_fn, walk_on_wire=walk_on_wire)
