"""The insert's phase margin (`monitor-discrete-phase-margin`): the robot's return ratio, locked in.

    probe = margin.laid()                    # the text's probe frequencies and window, at rest
    d = margin.injected(probe, t, amps)      # the probe's sine at `t`, `amps` N m: its frequency's turn
    margin.step(probe, u, c, t, dt)          # a pass: the torque the robot's drive was given (u), its loop's own (c)
    got = margin.read(probe)                 # {hz, gain_db, phase_deg, margin_deg}: L = -C / U at each
    kd, gamma = margin.derated(got)          # the text's rollback of K_d and the barrier's gamma
    margin.monitor(g)                        # the live loop monitor on `g`, rolling back K_d and gamma as it goes

The loop broken at the robot's drive's torque, the probe's sine injected there (u = c + d). The probe's frequencies
in turn, each DWELL_S; a quadrature lock-in on the one whose turn it is: u and c each times cos and
sin of 2 pi f t, each product through a first-order leak of the text's window (`demod-window-ms`),
taken as its turn ends - the four at once beat 7-8 Hz apart through that leak, 9 % of each in the
others'. On the live loop (`monitor`, `before_drive`, `after_advance`), the probe rides the 1 kHz C pass
(`wbc_beat_drive`) directly on `world.motor` (u) and `u - d` (c) at an amplitude clearing gearbox play and
walking gait floor, reversing carrier polarity across each turn's midpoint (`HALF_S`) aligned to the latched
stride lag (`LAG_CAP`) over two whole-cycle Hann windows (`HANN_WINS_S`) so periodic gait harmonics cancel
constructively without cancelling `u`. Where |L| is past -3 dB - the loop at or past its crossover - and
180 + arg L under the text's margin, the law's K_d, the drive observer's bandwidth `wo`, and the barrier's
gamma are rolled back monotonically to no further than their floors (`roll_back`).
"""
import math

from machine import libm
from machine.texts import kernel

_PROBE = kernel.node('monitor-discrete-phase-margin', 'phase-margin')
#: The probe's frequencies, Hz; its demodulation's window, s; the margin it keeps, deg.
HZ = tuple(_PROBE['probe-frequencies-hz'])
WINDOW_S = 1e-3 * _PROBE['demod-window-ms']
MARGIN_DEG = _PROBE['min-phase-margin-deg']
#: ln 10, the robot's libm's: a gain in dB is 20 log(gain) / LN10.
LN10 = libm.log(10.0)
#: A frequency's turn, s: its leak settled to e^-6 of a step.
DWELL_S = 6.0 * WINDOW_S
#: The floors K_d and gamma are rolled back to.
KD_FLOOR = _PROBE['on-margin-deficit']['min-kd-scale-floor']
GAMMA_FLOOR = _PROBE['on-margin-deficit']['min-gamma-scale-floor']
#: The gain past which the loop is at its crossover, dB.
NEAR_DB = -3.0
#: Settling before the loop's phase-margin monitor injects its first tone, s.
SETTLE_S = 1.0
#: Probe sine amplitude on a rigid drive, N m.
AMPS = 0.5
#: Probe amplitude factor over a sprung gearbox's mesh friction, clearing its play.
PLAY_SHARE = 1.5
#: A walking loop's sweeps heard before a rollback and kept, how many of their scatters it falls short by.
STRODE, KEPT, SURE = 3, 8, 2.0
#: Driven joints the loop's monitor sweeps in turn.
PROBED = ('left_ankle', 'left_knee', 'left_hip', 'left_shoulder', 'spine')
#: Duration of one joint's four-frequency sweep, s.
CYCLE_S = len(HZ) * DWELL_S
#: Latent oscillator gain from which stride lag subtraction is engaged.
RHYTHM_ON = 0.5
#: Motor-to-probe phasor share below which a fed tone failed to reach the drive.
DEAD_SHARE = 1e-3
#: Half-turn duration for constructive bipolar carrier reversal, s.
HALF_S = 0.5 * DWELL_S
#: Transient settling at the start of each half-turn before Hann integration, s.
SETTLE_HALF_S = 0.13
#: Target span of each half-turn's whole-cycle Hann window, s.
HANN_HALF_S = 0.60
#: Exact integer-cycle Hann window durations for each `HZ` tone, s.
HANN_WINS_S = tuple(round(HANN_HALF_S * f) / f for f in HZ)
#: Ring-buffer capacity holding one prior stride of 1 kHz motor torques, ticks.
LAG_CAP = 1500
#: Floor on latent stride frequency when latching a turn's stride lag, Hz.
MIN_STRIDE_HZ = 0.75


def laid():
    """A probe's state: the turning frequency's phasors of u and c (re, im each), each frequency's
    taken at its turn's end."""
    return {'u': [0.0, 0.0], 'c': [0.0, 0.0], 'turn': 0, 'taken': [None] * len(HZ)}


def _turn(t):
    return int(t // DWELL_S) % len(HZ)


def injected(probe, t, amps):
    """The probe's sine at `t` s, `amps` N m, at the frequency whose turn it is."""
    return amps * libm.sin(2.0 * math.pi * HZ[_turn(t)] * t)


def step(probe, u, c, t, dt):
    """`probe` a pass of `dt` s on: `u` the torque the robot's drive was given at `t`, `c` its loop's
    own; a turn ended, its phasors taken and the next's begun at rest."""
    k = _turn(t)
    if k != probe['turn']:
        probe['taken'][probe['turn']] = (complex(*probe['u']), complex(*probe['c']))
        probe['u'], probe['c'], probe['turn'] = [0.0, 0.0], [0.0, 0.0], k
    leak, w = min(1.0, dt / WINDOW_S), 2.0 * math.pi * HZ[k] * t
    co, si = libm.cos(w), -libm.sin(w)
    pu, pc = probe['u'], probe['c']
    pu[0] += leak * (u * co - pu[0])
    pu[1] += leak * (u * si - pu[1])
    pc[0] += leak * (c * co - pc[0])
    pc[1] += leak * (c * si - pc[1])


def read(probe):
    """[{hz, gain_db, phase_deg, margin_deg}] of each frequency taken: L = -C / U; -1 where U lost a fed probe."""
    out = []
    for f, got in zip(HZ, probe['taken']):
        u_ph, c_ph = got if got else (0.0j, 0.0j)
        d_ph = u_ph - c_ph
        dead = abs(d_ph) > 0.0 and abs(u_ph) < DEAD_SHARE * abs(d_ph)
        L = (-1.0 + 0.0j) if dead else (-c_ph / u_ph if abs(u_ph) > 0.0 else 0.0j)
        phase = math.degrees(libm.arctan2(L.imag, L.real))
        out.append({'hz': f, 'gain_db': 20.0 * libm.log(max(abs(L), 1e-300)) / LN10, 'phase_deg': phase,
                    'margin_deg': 180.0 + phase if phase <= 0.0 else phase - 180.0})
    return out


def loops(rows):
    """[complex]: the return ratio of each of `rows` (`read`'s) as they tell its gain and phase."""
    turned = [libm.sincos(math.radians(r['phase_deg'])) for r in rows]
    return [libm.power(10.0, r['gain_db'] / 20.0) * complex(cosine, sine) for r, (sine, cosine) in zip(rows, turned)]


def doubted(sweeps):
    """[{gain_db, margin_deg}] a tone of a walking loop's `sweeps` (`read`'s, each): their mean loop's, its gain as low and its margin
    as wide as SURE times its scatter leaves them - one sweep in a walk lies 3 dB and 25 deg off the next."""
    out = []
    for rows in zip(*sweeps):
        each = loops(rows)
        mean = sum(each) / len(each)
        off = SURE * math.sqrt(sum(libm.sq(x.real - mean.real) + libm.sq(x.imag - mean.imag) for x in each) / (len(each) * (len(each) - 1)))
        size, told = max(abs(mean), 1e-300), read({'taken': [(1.0 + 0.0j, -mean)]})[0]
        out.append({'gain_db': 20.0 * libm.log(max(size - off, 1e-300)) / LN10,
                    'margin_deg': told['margin_deg'] + math.degrees(libm.arcsin(min(1.0, off / size)))})
    return out


def derated(got):
    """(K_d's scale, gamma's): each the least over the probes at or past crossover of their margin's
    share of the text's, no lower than its floor; 1 where every margin holds."""
    share = min([max(0.0, g['margin_deg']) / MARGIN_DEG for g in got if g['gain_db'] > NEAR_DB] + [1.0])
    return max(KD_FLOOR, min(1.0, share)), max(GAMMA_FLOOR, min(1.0, share))


def amplitude(joint, boxed=None):
    """Probe sine amplitude on `joint`, N m: `AMPS` rigid, at least `PLAY_SHARE` times the gearbox's mesh
    friction (`drives.mesh`) when boxed (`physics.BOXED` when `boxed` is None)."""
    if boxed is None:
        from machine.world import physics
        boxed = physics.BOXED > 0.0
    if not boxed:
        return AMPS
    from machine.body import drives
    return max(AMPS, PLAY_SHARE * drives.mesh(joint))


def _kd_base(g):
    """Capture unscaled damping gains and drive observer bandwidth on `g` once so rollbacks scale from baseline."""
    base = g.get('_kd_base')
    if base is not None:
        return base
    from machine.law import supervisor
    from machine.stack import wbc as law_wbc
    solves = []
    for solve in g.get('solves', ()):
        args = getattr(solve, 'args', ())
        k = args[0] if args else None
        if k is not None and hasattr(k, 'posture_kd'):
            solves.append((float(k.posture_kd[1]), float(k.swing_kd[1]), float(k.turn_kd[1]),
                           float(k.hand_kd[1]), float(k.chain_posture_kd), float(k.chain_turn_kd)))
        else:
            solves.append(None)
    braced = g.get('braced')
    brace_kd = float(braced.s.kd1) if braced is not None and hasattr(braced, 's') else float(law_wbc.POSTURE_KD[1])
    drives_t = g.get('drives')
    drv_p = drives_t[0] if drives_t else None
    drv_kd = float(drv_p.posture_kd) if drv_p is not None and hasattr(drv_p, 'posture_kd') else float(supervisor.POSTURE_KD)
    base_wo = float(g['wo']) if 'wo' in g else 0.0
    base = (tuple(solves), brace_kd, drv_kd, base_wo)
    g['_kd_base'] = base
    return base


def roll_back(g, kd, gamma):
    """Scale the robot's law damping `K_d`, drive observer `wo`, and capture-point barrier `gamma`."""
    from machine.law import barrier
    base_solves, base_brace, base_drive, base_wo = _kd_base(g)
    kd_s, gam_s = float(kd), float(gamma)
    g['kd_scale'], g['gamma_scale'], g['gamma'] = kd_s, gam_s, barrier.GAMMA * gam_s
    for solve, saved in zip(g.get('solves', ()), base_solves):
        args = getattr(solve, 'args', ())
        k = args[0] if args and saved is not None else None
        if saved is not None and k is not None and hasattr(k, 'posture_kd'):
            p_kd, s_kd, t_kd, h_kd, cp_kd, ct_kd = saved
            k.posture_kd[1], k.swing_kd[1] = p_kd * kd_s, s_kd * kd_s
            k.turn_kd[1], k.hand_kd[1] = t_kd * kd_s, h_kd * kd_s
            k.chain_posture_kd, k.chain_turn_kd = cp_kd * kd_s, ct_kd * kd_s
    braced = g.get('braced')
    if braced is not None and hasattr(braced, 's'):
        braced.s.kd1 = base_brace * kd_s
    drives_t = g.get('drives')
    if drives_t and hasattr(drives_t[0], 'posture_kd'):
        drives_t[0].posture_kd = base_drive * kd_s
    if 'wo' in g:
        g['wo'] = base_wo * kd_s
    body = g.get('body')
    if body is not None:
        body.kd_scale = kd_s
    m = g.get('margin')
    if m is not None:
        m['kd'], m['gamma'] = kd_s, gam_s
    return kd_s, gam_s


def monitor(g, joints=PROBED, amps=None):
    """Attach the live phase-margin monitor on `g` for `joints`, rolling back `K_d`, `wo`, and `gamma` from baseline."""
    from machine.body.figure import JOINTS
    if g.get('kd_scale', 1.0) != 1.0 or g.get('gamma_scale', 1.0) != 1.0:
        roll_back(g, 1.0, 1.0)
    g.pop('_kd_base', None)
    names = tuple(joints)
    drv_list = list(g['joints'])
    j_idx = tuple(JOINTS.index(nm) for nm in names)
    d_idx = tuple(drv_list.index(j) for j in j_idx)
    amp_vals = tuple(amplitude(nm) if amps is None else float(amps) for nm in names)
    walk_vals = tuple(amplitude(nm, True) if amps is None else float(amps) for nm in names)
    n = len(names)
    m = {'names': names, 'amps': amps, 'j': j_idx, 'drv': d_idx, 'amp': amp_vals, 'walk_amp': walk_vals,
         't0': float(g['t']) + SETTLE_S, 'slot': -1, 'turn': -1, 'window': 'empty',
         'lag': 0, 'tlag': HALF_S, 'u': [0.0, 0.0], 'c': [0.0, 0.0],
         'taken': [[None] * len(HZ) for _ in range(n)], 'heard': [[] for _ in range(n)], 'got': {}, 'kd': 1.0, 'gamma': 1.0,
         'ubuf': [[0.0] * LAG_CAP for _ in range(n)], 'cbuf': [[0.0] * LAG_CAP for _ in range(n)],
         'tbuf': [[-1] * LAG_CAP for _ in range(n)], 'head': 0, 'count': 0}
    g['margin'] = m
    roll_back(g, 1.0, 1.0)
    probe = g.get('_probe')
    if probe is not None:
        probe[0].value, probe[1].value = -1, 0.0
    return m


def walks(g):
    """Whether the robot's rhythm is on."""
    from machine.law import latent
    return float(g['st'][latent.NOW][latent.GAIN]) >= RHYTHM_ON


def before_drive(g):
    """Arm the 1 kHz C probe channel on `g` before `motion.drives` when the live monitor is active: the pass's
    turn and bipolar carrier coordinates for `after_advance`, None where nothing is fed."""
    m, probe = g.get('margin'), g.get('_probe')
    if m is None or probe is None or not m['names']:
        return None
    from machine.law import se2
    probe_at, probe_nm = probe
    t_now = float(g['t'])
    active = (t_now >= m['t0'] and g.get('played') is None
              and not g.get('programs') and se2.limp(g) == 0.0)
    if not active:
        probe_at.value, probe_nm.value = -1, 0.0
        return None
    t_rel = t_now - m['t0']
    slot = int(t_rel // CYCLE_S) % len(m['names'])
    turn = int((t_rel % CYCLE_S) // DWELL_S) % len(HZ)
    tau_in = (t_rel % CYCLE_S) - turn * DWELL_S
    first = tau_in < HALF_S
    sign = 1.0 if first else -1.0
    phase_t = tau_in if first else tau_in - m['tlag']
    s_in = tau_in if first else tau_in - HALF_S
    amp = (m['walk_amp'] if walks(g) else m['amp'])[slot]
    d = sign * amp * libm.sin(math.tau * HZ[turn] * phase_t)
    probe_at.value, probe_nm.value = m['drv'][slot], d
    return slot, turn, tau_in, d, sign, phase_t, s_in


def _turn_taken(m, prev_slot, prev_turn, g):
    """A turn's window taken, and with the last of them the loop's margin read and its gains rolled back by it - walking, by what
    its sweeps tell together (`doubted`)."""
    taken = m['taken'][prev_slot]
    taken[prev_turn] = (complex(m['u'][0], m['u'][1]), complex(m['c'][0], m['c'][1]))
    if any(x is None for x in taken):
        return
    got = m['got'][m['names'][prev_slot]] = read({'taken': taken})
    m['taken'][prev_slot] = [None] * len(HZ)
    heard = m['heard'][prev_slot] = [*m['heard'][prev_slot], got][-KEPT:] if walks(g) else []
    if 0 < len(heard) < STRODE:
        return
    kd_n, gam_n = derated(doubted(heard) if heard else got)
    roll_back(g, min(m['kd'], kd_n), min(m['gamma'], gam_n))


def _commit_turn(m, g, prev_slot, prev_turn):
    """Record finished turn phasors and monotonically roll back `K_d`, `wo`, and `gamma` once a sweep completes."""
    if prev_slot >= 0 and prev_turn >= 0 and m['window'] == 'filling':
        _turn_taken(m, prev_slot, prev_turn, g)
    m['u'], m['c'], m['window'] = [0.0, 0.0], [0.0, 0.0], 'empty'


def _enter_turn(m, g, slot, turn, tau_in, dt):
    """Advance `m` onto `(slot, turn)` and latch one gait stride's integer tick lag when walking."""
    from machine.law import latent
    _commit_turn(m, g, m['slot'], m['turn'])
    m['slot'], m['turn'] = slot, turn
    st = g['st']
    if walks(g):
        hz_g = max(float(st[latent.NOW][latent.HZ]), MIN_STRIDE_HZ)
        lag = min(int(round(1.0 / (hz_g * dt))), LAG_CAP - 1)
        m['lag'], m['tlag'] = lag, lag * dt
    else:
        m['lag'], m['tlag'] = 0, HALF_S
    if tau_in > SETTLE_HALF_S:
        m['window'] = 'spoilt'


def _differenced(m, slot, turn, u, c):
    """Subtract one prior stride's torque on `slot` when walking so periodic gait harmonics cancel."""
    lag = m['lag']
    if lag <= 0 or m['count'] < lag:
        return u, c
    pidx = (m['head'] - lag) % LAG_CAP
    if m['tbuf'][slot][pidx] == turn:
        return u - m['ubuf'][slot][pidx], c - m['cbuf'][slot][pidx]
    base = m['cbuf'][slot][pidx]
    return u - base, c - base


def _record_ring(m, g, active_slot, active_turn, d):
    """Push this pass's motor and feedback torques for all monitored joints into the 1 kHz stride ring."""
    head = m['head']
    w_mot = g['world'].motor
    for idx, (ub, cb, tb, jw) in enumerate(zip(m['ubuf'], m['cbuf'], m['tbuf'], m['j'])):
        uj = float(w_mot[jw])
        on_slot = idx == active_slot
        ub[head] = uj
        cb[head] = uj - d if on_slot else uj
        tb[head] = active_turn if on_slot else -1
    m['head'] = (head + 1) % LAG_CAP
    m['count'] += 1


def _turn_summed(g, m, fed, dt):
    """The answer and what was put in (`fed`) summed over the turn's Hann window."""
    slot, turn, _tau_in, d, sign, phase_t, s_in = fed
    u = float(g['world'].motor[m['j'][slot]])
    du, dc = _differenced(m, slot, turn, u, u - d)
    wf = HANN_WINS_S[turn]
    if SETTLE_HALF_S <= s_in < SETTLE_HALF_S + wf:
        s = s_in - SETTLE_HALF_S
        w_h = sign * (0.5 - 0.5 * libm.cos(math.tau * s / wf)) * (0.5 * dt / wf)
        ang = math.tau * HZ[turn] * phase_t
        co, si = libm.cos(ang) * w_h, -libm.sin(ang) * w_h
        m['u'][0] += du * co
        m['u'][1] += du * si
        m['c'][0] += dc * co
        m['c'][1] += dc * si
        m['window'] = 'filling'


def after_advance(g, dt, fed):
    """Update the live phase-margin monitor on `g` right after `world.advance()`, `fed` what `before_drive`
    gave this pass. A turn's Hann windows are empty, filling, or spoilt by a pass nothing was fed in."""
    m = g.get('margin')
    if m is None or not m['names']:
        return
    if fed is None and m['window'] == 'filling':
        m['u'], m['c'], m['window'] = [0.0, 0.0], [0.0, 0.0], 'spoilt'
    if fed is None:
        _record_ring(m, g, -1, -1, 0.0)
        return
    slot, turn, tau_in, d = fed[:4]
    if slot != m['slot'] or turn != m['turn']:
        _enter_turn(m, g, slot, turn, tau_in, dt)
    if m['window'] != 'spoilt':
        _turn_summed(g, m, fed, dt)
    _record_ring(m, g, slot, turn, d)
