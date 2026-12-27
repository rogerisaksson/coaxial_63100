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
(`wbc_beat_drive`) at an amplitude clearing gearbox play (`amplitude`), inner drive feedback is separated
from the outer gait command (`c_law`) and unprobed stride-phase periodic torque (`BINS`), and each turn
integrates over an exact integer-cycle Hann window (`HANN_S`) after settling (`SETTLE_DWELL_S`). L = -C / U
the ratio of their phasors. Where |L| is past -3 dB - the loop at or past its crossover - and 180 + arg L
under the text's margin, K_d and gamma are scaled down by the margin's share of it, no further than their
floors (`roll_back`).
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
#: Driven joints the loop's monitor sweeps in turn.
PROBED = ('left_ankle', 'left_knee', 'left_hip', 'left_shoulder', 'spine')
#: Duration of one joint's four-frequency sweep, s.
CYCLE_S = len(HZ) * DWELL_S
#: Transient settling within each frequency turn before Hann integration, s.
SETTLE_DWELL_S = 2.0 * WINDOW_S
#: Integer-cycle Hann integration window within each turn, s.
HANN_S = 4.0 * WINDOW_S
#: Stride-phase bins around [0, 2 pi) holding an unprobed stride's inner drive torque.
BINS = 128
#: Latent oscillator gain from which stride revolutions are tracked.
RHYTHM_ON = 0.5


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
    """[{hz, gain_db, phase_deg, margin_deg}] of each frequency taken: L = -C / U."""
    out = []
    for f, got in zip(HZ, probe['taken']):
        u_ph, c_ph = got if got else (0.0j, 0.0j)
        L = -c_ph / u_ph if abs(u_ph) > 0.0 else 0.0j
        phase = math.degrees(libm.arctan2(L.imag, L.real))
        out.append({'hz': f, 'gain_db': 20.0 * libm.log(max(abs(L), 1e-300)) / LN10, 'phase_deg': phase,
                    'margin_deg': 180.0 + phase if phase <= 0.0 else phase - 180.0})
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
    """Capture unscaled scalar damping gains on `g` once so repeated rollbacks scale from baseline."""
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
    base = (tuple(solves), brace_kd, drv_kd)
    g['_kd_base'] = base
    return base


def roll_back(g, kd, gamma):
    """Scale the robot's law damping `K_d` by `kd` and capture-point barrier `gamma` by `gamma`."""
    from machine.law import barrier
    base_solves, base_brace, base_drive = _kd_base(g)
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
    m = g.get('margin')
    if m is not None:
        m['kd'], m['gamma'] = kd_s, gam_s
    return kd_s, gam_s


def monitor(g, joints=PROBED, amps=None):
    """Attach the live phase-margin monitor on `g` for `joints`, rolling back `K_d` and `gamma` from baseline."""
    from machine.body.figure import JOINTS
    names = tuple(joints)
    drv_list = list(g['joints'])
    j_idx = tuple(JOINTS.index(nm) for nm in names)
    d_idx = tuple(drv_list.index(j) for j in j_idx)
    amp_vals = tuple(amplitude(nm) if amps is None else float(amps) for nm in names)
    n = len(names)
    m = {'names': names, 'amps': amps, 'j': j_idx, 'drv': d_idx, 'amp': amp_vals,
         't0': float(g['t']) + SETTLE_S, 'slot': 0, 'turn': 0, 'window': 'empty',
         'u': [0.0, 0.0], 'c': [0.0, 0.0], 'taken': [[None] * len(HZ) for _ in range(n)],
         'got': {}, 'kd': 1.0, 'gamma': 1.0,
         'prev': [[0.0] * BINS for _ in range(n)], 'curr': [[0.0] * BINS for _ in range(n)],
         'hprev': [[False] * BINS for _ in range(n)], 'hcurr': [[False] * BINS for _ in range(n)],
         'theta': None}
    g['margin'] = m
    roll_back(g, 1.0, 1.0)
    probe = g.get('_probe')
    if probe is not None:
        probe[0].value, probe[1].value = -1, 0.0
    return m


def before_drive(g):
    """Arm the 1 kHz C probe channel on `g` before `motion.drives` when the live monitor is active: (the
    monitor's time, the torque fed) of this pass for `after_advance`, None where nothing is fed."""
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
    d = m['amp'][slot] * libm.sin(math.tau * HZ[turn] * t_rel)
    probe_at.value, probe_nm.value = m['drv'][slot], d
    return t_rel, d


def _flush_stride(m):
    """Commit completed stride's unprobed bins into the previous-stride table."""
    for pt, ct, hp, hc in zip(m['prev'], m['curr'], m['hprev'], m['hcurr']):
        for b, (val, has_c, old, has_p) in enumerate(zip(ct, hc, pt, hp)):
            if has_c:
                pt[b] = 0.5 * (old + val) if has_p else val
                hp[b] = True
            hc[b] = False


def _gait_base(m, g, skip_slot):
    """Update unprobed joints' stride-phase inner torque tables and return the active slot's periodic baseline."""
    from machine.law import latent
    st = g['st']
    if float(st[latent.NOW][latent.GAIN]) < RHYTHM_ON:
        m['theta'] = None
        return 0.0
    theta = float(st[latent.THETA])
    prev_theta = m['theta']
    if prev_theta is not None and theta < prev_theta - math.pi:
        _flush_stride(m)
    m['theta'] = theta
    pos = (theta / math.tau) * BINS
    b0 = int(pos) % BINS
    b1 = (b0 + 1) % BINS
    fr = pos - int(pos)
    kept_j, eso2, bus_g = g['drives'][1]['jeff'], g['eso'][2], g['bus'][2]['given']
    for idx, j_drv in enumerate(m['drv']):
        if idx != skip_slot:
            jj, e2, bg = float(kept_j[j_drv]), float(eso2[j_drv]), float(bus_g[j_drv])
            m['curr'][idx][b0], m['hcurr'][idx][b0] = -jj * e2 + bg, True
    if skip_slot < 0:
        return 0.0
    hp, pt = m['hprev'][skip_slot], m['prev'][skip_slot]
    if hp[b0] and hp[b1]:
        return (1.0 - fr) * pt[b0] + fr * pt[b1]
    return pt[b0] if hp[b0] else 0.0


def _commit_turn(m, g, prev_slot, prev_turn):
    """Record finished turn phasors and roll back `K_d` and `gamma` once a joint's sweep completes."""
    if m['window'] == 'filling':
        m['taken'][prev_slot][prev_turn] = (complex(m['u'][0], m['u'][1]), complex(m['c'][0], m['c'][1]))
    m['u'], m['c'], m['window'] = [0.0, 0.0], [0.0, 0.0], 'empty'
    taken = m['taken'][prev_slot]
    if all(x is not None for x in taken):
        m['got'][m['names'][prev_slot]] = read({'taken': taken})
        rows = [row for rows in m['got'].values() for row in rows]
        kd, gamma = derated(rows)
        roll_back(g, kd, gamma)


def after_advance(g, dt, fed):
    """Update the live phase-margin monitor on `g` right after `world.advance()`, `fed` what `before_drive`
    gave this pass. A turn's Hann window is empty, filling, or spoilt by a pass nothing was fed in: a spoilt one is
    not taken."""
    m = g.get('margin')
    if m is None or not m['names']:
        return
    if fed is None:
        _gait_base(m, g, -1)
        if m['window'] == 'filling':
            m['u'], m['c'], m['window'] = [0.0, 0.0], [0.0, 0.0], 'spoilt'
        return
    t_rel, d = fed
    slot = int(t_rel // CYCLE_S) % len(m['names'])
    turn = int((t_rel % CYCLE_S) // DWELL_S) % len(HZ)
    if slot != m['slot'] or turn != m['turn']:
        _commit_turn(m, g, m['slot'], m['turn'])
        m['slot'], m['turn'] = slot, turn
    c0 = _gait_base(m, g, slot)
    if m['window'] == 'spoilt':
        return
    j_world, j_drv = m['j'][slot], m['drv'][slot]
    u = float(g['world'].motor[j_world])
    c = u - d
    c_fb = -float(g['drives'][1]['jeff'][j_drv]) * float(g['eso'][2, j_drv]) + float(g['bus'][2]['given'][j_drv])
    c_law = c - c_fb
    du, dc = (u - c_law) - c0, (c - c_law) - c0
    tau_in = t_rel - int(t_rel // DWELL_S) * DWELL_S
    if tau_in >= SETTLE_DWELL_S:
        s = min(tau_in - SETTLE_DWELL_S, HANN_S)
        w_h = (0.5 - 0.5 * libm.cos(math.tau * s / HANN_S)) * (dt / HANN_S)
        ang = math.tau * HZ[turn] * t_rel
        co, si = libm.cos(ang) * w_h, -libm.sin(ang) * w_h
        u_acc, c_acc = m['u'], m['c']
        u_acc[0] += du * co
        u_acc[1] += du * si
        c_acc[0] += dc * co
        c_acc[1] += dc * si
        m['window'] = 'filling'
