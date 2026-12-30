"""What a craft's law reads of its frame: its IMU, an RTK receiver on the bus, a star camera.

    eyes = senses.eyes(seed)                 # the instruments, none read yet
    seen = senses.read(eyes, state, dt)      # the frame `dt` s on as they give it
    seen = senses.seen(eyes, state)          # as last read, nothing stepped
    seen = senses.told(eyes, state, dt)      # either, or the truth where `eyes` is None

The IMU is the board's BNO085, its gyro off as its datasheet spreads it - offset, scale, cross-axis - and
its filter (`ins`) learning that passively as the program turns the craft: the speed's error and the attitude's
are the filter's, drawn in at each RTK speed fix and each heading the magnetometer reads; the place's is the
speed's carried on, pulled in by a fix's steady gain against the error it was taken at. The receiver is a
Modbus RTU slave on its 10 Mbit RS485 bus, the star camera its stand-in where the signal is lost. On the
helicopter's gusty program the place held 2-4 cm with signal; the first pirouette, flown before the gyro is
learnt, turned the heading 1.5-4.6 deg off, every figure after within half a degree. A gust is felt at once in
the specific force; the instruments set how well the frame holds its place.
"""
import collections
import math
import random

from machine.aircraft import compile as aircraft_compile, ins
from machine import sown

_INS = aircraft_compile.part('instruments')

#: The attitude as an RTK-aided INS holds it, tilted ATT_RAD rms: the speed's drift on gravity the place's fix
#: gain is laid for (`world.toml` `[instruments]`); the gyro and its filter `ins`'s.
ATT_RAD = _INS['att_rad']
#: The RTK receiver's fix: a second, s behind, its place's noise, m rms, its speed's, m/s.
GNSS = _INS['gnss']
#: The star camera's attitude: a second, s behind, rad rms.
STAR = _INS['star']
#: The signal lost about every LOSE_S, for LOST_S.
LOSE_S, LOST_S = _INS['lose_s'], _INS['lost_s']
#: The seconds of the estimate kept to meet a late fix.
KEEP_S = _INS['keep_s']
#: How fast a height goes wrong with no signal, m/s (findings/told.md).
ADRIFT_M_S = 0.045
GRAVITY = _INS['gravity']
KALMAN_ITERS, OUTAGE_JITTER = int(_INS['kalman_iters']), _INS['outage_jitter']
#: The sources the diagrams' cards name: the wire's device 14, the flying pages' worker, the aerobat's observer.
AERO_CMD, FLYING, AEROBAT_OBSERVER = 'cmd_aero.c', 'views/flying.py', 'aerobat/observer.py'


def _gains(rate, pos_m, vel_m, acc):
    """The steady gains of a Kalman filter on place and speed fixed `rate` a second with `pos_m`
    and `vel_m` of noise, its speed off by `acc` m/s^2 held a fix: 2x2, (place, speed) of the
    misses (place, speed)."""
    t, q = 1.0 / rate, acc * acc
    q = ((q * t ** 4 / 4.0, q * t ** 3 / 2.0), (q * t ** 3 / 2.0, q * t * t))
    p, k = ((pos_m * pos_m, 0.0), (0.0, vel_m * vel_m)), []
    for _ in range(KALMAN_ITERS):
        m = ((p[0][0] + 2.0 * t * p[0][1] + t * t * p[1][1] + q[0][0], p[0][1] + t * p[1][1] + q[0][1]),
             (p[0][1] + t * p[1][1] + q[1][0], p[1][1] + q[1][1]))
        s = (m[0][0] + pos_m * pos_m, m[0][1], m[1][0], m[1][1] + vel_m * vel_m)
        det = s[0] * s[3] - s[1] * s[2]
        inv = ((s[3] / det, -s[1] / det), (-s[2] / det, s[0] / det))
        k = [[m[r][0] * inv[0][c] + m[r][1] * inv[1][c] for c in range(2)] for r in range(2)]
        p = tuple(tuple(m[r][c] - k[r][0] * m[0][c] - k[r][1] * m[1][c] for c in range(2)) for r in range(2))
    return k


#: The fixes' gains: the speed off by the tilt on gravity.
GAINS = _gains(GNSS[0], GNSS[2], GNSS[3], GRAVITY * ATT_RAD)


def eyes(seed=1, lose=True):
    """A craft's instruments, none read yet - the place's error 'p', the gyro and its filter 'nav' (`ins`) -;
    its signal lost now and then where `lose`."""
    dice = random.Random(seed)
    return {'dice': dice, 't': 0.0, 'p': [0.0] * 3, 'nav': ins.laid(dice), 'was': None,
            'hist': collections.deque(), 'fixes': collections.deque(), 'gnss': 0.0, 'star': 0.0,
            'lost': False, 'adrift': 0.0, 'until': sown.uniform(dice, *OUTAGE_JITTER) * LOSE_S if lose else math.inf,
            'seen': None}


def _fixed(eyes, t):
    """The fixes due by `t` laid on the errors, each against what they were when it was taken: the place's
    by the fix's steady gain, carried on to now; the speed's and the attitude's by the filter (`ins`)."""
    hist, fixes, nav, kpp = eyes['hist'], eyes['fixes'], eyes['nav'], GAINS[0][0]
    while fixes and fixes[0][0] <= t + 1e-12:
        _due, took, fp, fv, cam = fixes.popleft()
        then = next((h for h in reversed(hist) if h[0] <= took + 1e-9), hist[0])
        if cam is not None:
            ins.sighted(nav, [e - c for e, c in zip(then[3], cam)], STAR[2])
            continue
        ins.fixed(nav, [v - w for v, w in zip(then[2], fv)], GNSS[3])
        eyes['adrift'] *= 1.0 - kpp
        dp = [kpp * (f - x) for f, x in zip(fp, then[1])]
        for h in [h for h in hist if h[0] > took] + [(t, eyes['p'], None, None)]:
            h[1][:] = [x + a for x, a in zip(h[1], dp)]


def _signalled(eyes, t):
    """The receiver's signal lost or found again as its time is up."""
    dice = eyes['dice']
    if t >= eyes['until']:
        eyes['lost'] = not eyes['lost']
        eyes['until'] = t + (sown.uniform(dice, *LOST_S) if eyes['lost'] else sown.uniform(dice, *OUTAGE_JITTER) * LOSE_S)


def _taken(eyes, t):
    """The fix due now taken, to come in later: the star camera's attitude where the signal is lost, else the receiver's
    place and speed and the magnetometer's heading."""
    dice, g = eyes['dice'], eyes['dice'].gauss
    if eyes['lost'] and t >= eyes['star']:
        rate, behind, cam = STAR
        eyes['star'] = t + 1.0 / rate
        eyes['fixes'].append((t + behind, t, (), (), [cam * g(0.0, 1.0) for _ in range(3)]))
    elif not eyes['lost'] and t >= eyes['gnss']:
        rate, behind, pos_m, vel_m = GNSS
        eyes['gnss'] = t + 1.0 / rate
        eyes['fixes'].append((t + behind, t, [pos_m * g(0.0, 1.0) for _ in range(3)],
                              [vel_m * g(0.0, 1.0) for _ in range(3)], None))
        ins.headed(eyes['nav'], dice)


def read(eyes, state, dt):
    """The frame `state` (`Sky.state`) as its instruments give it `dt` s on: its attitude and rates the
    gyro's as its filter has it, its place, speed and height the estimate's, 'lost' the signal; the rest
    its own."""
    turn = [[float(c) for c in r] for r in state['turn']]
    vel = [float(x) for x in state['vel']]
    dice, nav = eyes['dice'], eyes['nav']
    was = eyes['was'] or vel
    t = eyes['t'] = eyes['t'] + dt
    _signalled(eyes, t)
    # The specific force in the world, m/s^2.
    f = [(c - w) / dt + GRAVITY * (a == 1) for a, (c, w) in enumerate(zip(vel, was))]
    eyes['was'] = vel
    ins.carried(nav, turn, state['spin'], f, dice, dt)
    v, err, p = [float(x) for x in nav['x'][ins.V]], [float(x) for x in nav['x'][ins.TH]], eyes['p']
    p[:] = [x + w * dt for x, w in zip(p, v)]
    eyes['adrift'] += float(eyes['lost']) * ADRIFT_M_S * dt
    hist = eyes['hist']
    hist.append((t, list(p), v, err))
    while hist[0][0] < t - KEEP_S:
        hist.popleft()
    _taken(eyes, t)
    _fixed(eyes, t)
    v, (x, y, z) = [float(w) for w in nav['x'][ins.V]], [float(e) for e in nav['x'][ins.TH]]
    t0, t1, t2 = turn[0], turn[1], turn[2]
    turn_out = [
        [t0[0] - z * t1[0] + y * t2[0], t0[1] - z * t1[1] + y * t2[1], t0[2] - z * t1[2] + y * t2[2]],
        [z * t0[0] + t1[0] - x * t2[0], z * t0[1] + t1[1] - x * t2[1], z * t0[2] + t1[2] - x * t2[2]],
        [-y * t0[0] + x * t1[0] + t2[0], -y * t0[1] + x * t1[1] + t2[1], -y * t0[2] + x * t1[2] + t2[2]],
    ]
    seen = dict(state, at=[float(c) + d for c, d in zip(state['at'], p)], lost=eyes['lost'], adrift=eyes['adrift'],
                vel=[c + d for c, d in zip(vel, v)], h=float(state['h']) + p[1], v=vel[1] + v[1],
                turn=turn_out, spin=[float(w) for w in ins.rates(nav, state['spin'], dice, dt)])
    eyes['seen'] = seen
    return seen


def seen(eyes, state):
    """The frame as last read (`read`), nothing stepped; as it is where nothing was read yet."""
    return eyes['seen'] if eyes['seen'] is not None else dict(state, lost=False)


def told(eyes, state, dt=0.0):
    """The frame as a law reads it on `eyes`: `dt` s on (`read`), as last read at none (`seen`);
    its truth where `eyes` is None."""
    if eyes is None:
        return state
    return read(eyes, state, dt) if dt else seen(eyes, state)


def _bus_row_svg(k, title, mbps, nodes):
    """Bus `k`'s row of the diagram, its trunk and its nodes' cards; known(form: the row's lines, boxes and text, px)."""
    y0, col = 112 + k * 108, ('#38bdf8', '#a78bfa', '#34d399', '#f472b6', '#fbbf24')[k % 5]
    out = [
        '<g font-family="monospace">',
        '<path d="M 220 280 L 250 %d" stroke="%s" stroke-width="2.5" fill="none"/>' % (y0 + 28, col),
        '<line x1="250" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="3" stroke-dasharray="6,3"/>'
        % (y0 + 28, 260 + len(nodes) * 134, y0 + 28, col),
        '<rect x="250" y="%d" width="215" height="20" rx="4" fill="#0f172a" stroke="%s" stroke-width="1.2"/>' % (y0, col),
        '<text x="258" y="%d" fill="%s" font-size="11" font-weight="bold">BUS %d: %s (%.0f Mbit/s)</text>'
        % (y0 + 14, col, k + 1, title, mbps),
    ]
    for u, (name, sub, spec, active) in enumerate(nodes, 1):
        nx, fill = 260 + (u - 1) * 134, ('#1e293b' if active else '#0f172a')
        out += [
            '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1.8"/>' % (nx + 60, y0 + 28, nx + 60, y0 + 40, col),
            '<rect x="%d" y="%d" width="124" height="54" rx="5" fill="%s" stroke="%s" stroke-width="1.3"/>' % (nx, y0 + 40, fill, col),
            '<text x="%d" y="%d" fill="#f8fafc" font-size="10" font-weight="bold">#%d %s</text>' % (nx + 6, y0 + 54, u, name),
            '<text x="%d" y="%d" fill="#94a3b8" font-size="9">%s</text>' % (nx + 6, y0 + 69, sub),
            '<text x="%d" y="%d" fill="%s" font-size="9">%s</text>' % (nx + 6, y0 + 83, col, spec),
        ]
    return '\n'.join(out + ['</g>'])


def _bus_nodes(reg, *, aero_af, heli_af, orni_af):
    """((a bus's name, its nodes' cards (name, register, what it drives, whether it stands in the loop))): a bus a craft,
    its drives and servos from register `reg` on, and the avionics'."""
    from machine.aircraft import flightpack, pull, quad
    q_names = (('rotor_fl', 'rotor_fr', 'rotor_rr', 'rotor_rl') if quad.ROTORS == 4
               else tuple('rotor_%02d' % i for i in range(quad.ROTORS)))
    quad_nodes = [(n, 'r%02d / reg %#06x' % (i, reg + 2 * i), '63100 / %.0f-%.0f A' % (pull.I_MAX, pull.I_WEP), True)
                  for i, n in enumerate(q_names)]
    heli_nodes = [
        ('main_drive', 'd00 / reg %#06x' % reg, '63100 / %.0f rad/s, tail on its belt' % heli_af.GOV_RAD_S, True),
        ('swash_coll', 's00 / reg %#06x' % (reg + 2), 'pitch +/-%.1f deg' % heli_af.COLL_DEG, True),
        ('swash_cyc', 's01 / reg %#06x' % (reg + 4), 'tilt +/-%.0f deg' % heli_af.CYC_DEG, True),
        ('tail_servo', 's02 / reg %#06x' % (reg + 6), 'yaw +/-%.0f deg' % heli_af.TAIL_DEG, True),
    ]
    orni_nodes = [
        ('fore_drive', 'd00 / reg %#06x' % reg, '63100 / %.0f rad/s' % orni_af.GOV_RAD_S, True),
        ('aft_drive', 'd01 / reg %#06x' % (reg + 2), '63100 / 1:%.1f gear' % orni_af.GEAR_RATIO, True),
        ('wing_stroke', 's00 / reg %#06x' % (reg + 4), 'flap +/-%.0f deg' % orni_af.STROKE_DEG, True),
        ('wing_pitch', 's01 / reg %#06x' % (reg + 6), 'twist +/-%.0f deg' % orni_af.PITCH_DEG, True),
        ('wing_fold', 's02 / reg %#06x' % (reg + 8), 'sweep %.0f deg' % orni_af.FOLD_DEG, True),
    ]
    aero_nodes = [
        ('prop_drive', 'd00 / reg %#06x' % reg, '63100 / %.0f rad/s' % aero_af.W_TOP, True),
        ('elevator', 's00 / reg %#06x' % (reg + 2), '3D +/-%.0f deg' % aero_af.ELEV_DEG, True),
        ('ailerons', 's01 / reg %#06x' % (reg + 4), '3D +/-%.0f deg' % aero_af.AIL_DEG, True),
        ('rudder', 's02 / reg %#06x' % (reg + 6), '3D +/-%.0f deg' % aero_af.RUD_DEG, True),
    ]
    sense_nodes = [
        ('bno085_imu', 'ins: 9 axes', 'gyro learnt in flight', True),
        ('rtk_gnss', 'senses.GNSS', '%.0f Hz / %.0f cm rms' % (GNSS[0], GNSS[2] * 100.0), True),
        ('star_cam', 'senses.STAR', '%.0f Hz dead-reckon' % STAR[0], False),
        ('flightpack', '%dS LiPo bus' % flightpack.PACK_CELLS, '%.0f V / %.2f ohm' % (flightpack.open_volts(1.0), flightpack.PACK_OHM), True),
        ('device_14', AERO_CMD, '%.0f Hz C11 core' % (1.0 / quad.STEP_S), True),
    ]
    return (('quad', quad_nodes), ('helicopter', heli_nodes), ('ornithopter', orni_nodes),
            ('aerobat', aero_nodes), ('avionics', sense_nodes))


def aircraft_bus_layout_svg():
    """Render the live 10 Mbit/s RS485 Modbus RTU aircraft drive, servo & avionics bus topology
    as a deterministic SVG diagram for `docs/architecture/aircraft_bus_layout.svg`."""
    from machine.senses import edge
    from machine.rig import rtu
    from machine.aircraft import flightpack, pull, quad
    from machine.aircraft.aerobat import airframe as aero_af
    from machine.aircraft.helicopter import airframe as heli_af
    from machine.aircraft.ornithopter import airframe as orni_af
    mbps = edge.BAUD / 1e6
    buses = _bus_nodes(rtu.SETPOINT_REG, aero_af=aero_af, heli_af=heli_af, orni_af=orni_af)
    banks = ('SETPOINT %#06x' % rtu.SETPOINT_REG, 'KP       %#06x' % rtu.KP_REG,
             'FEED     %#06x' % rtu.FEED_REG, 'LIMIT    %#06x' % rtu.LIMIT_REG,
             'STATE    %#06x' % rtu.STATE_REG, 'AERO_OP  0x000e')
    head = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1220 665" width="100%" height="100%">',
        '<rect width="1220" height="665" rx="10" fill="#020617"/>',
        '<g font-family="monospace">',
        '<text x="24" y="34" fill="#f8fafc" font-size="16" font-weight="bold">'
        'COAXIAL 63100 -- %.0f Mbit/s RS485 Modbus RTU Aircraft Drive, Servo &amp; Avionics Buses (4 Airframes, %d SIL Drives)</text>' % (mbps, quad.ROTORS + len(heli_af.DRIVES) + len(orni_af.DRIVES) + len(aero_af.DRIVES)),
        '<text x="24" y="54" fill="#94a3b8" font-size="11">'
        'Generated from machine.aircraft.senses (GNSS=%.0f Hz, STAR=%.0f Hz), machine.aircraft.pull (I_MAX=%.0f A), flightpack (%dS %.0f V), and craft airframes</text>'
        % (GNSS[0], STAR[0], pull.I_MAX, flightpack.PACK_CELLS, flightpack.open_volts(1.0)),
        '<rect x="20" y="160" width="200" height="245" rx="8" fill="#0f172a" stroke="#38bdf8" stroke-width="2"/>',
        '<text x="32" y="186" fill="#38bdf8" font-size="12" font-weight="bold">FLIGHT LAW &amp; MASTER</text>',
        '<text x="32" y="204" fill="#e2e8f0" font-size="10">aero/ + SO(3) craft laws</text>',
        '<text x="32" y="220" fill="#94a3b8" font-size="10">CoaxialDrives (240-500 Hz)</text>',
        '<line x1="32" y1="232" x2="208" y2="232" stroke="#334155" stroke-width="1"/>',
        '<text x="32" y="250" fill="#f8fafc" font-size="10" font-weight="bold">Modbus &amp; Wire Banks:</text>',
    ] + ['<text x="32" y="%d" fill="#cbd5e1" font-size="10">%s</text>' % (268 + i * 18, b) for i, b in enumerate(banks)] + ['</g>']  # known(form: the lines of text, px)
    rows = [_bus_row_svg(k, name, mbps, nodes) for k, (name, nodes) in enumerate(buses)]
    return '\n'.join(head + rows + ['</svg>\n'])


def layer_row_svg(k, title, cards):
    """Layer `k`'s row of a stack diagram, its trunk and its cards; known(form: the row's lines, boxes and text, px)."""
    y_line, col = 130 + k * 114, ('#38bdf8', '#a78bfa', '#34d399', '#fbbf24', '#f472b6')[k % 5]
    y_tag, y_card = y_line - 28, y_line + 12
    out = [
        '<g font-family="monospace">',
        '<path d="M 225 295 L 255 %d" stroke="%s" stroke-width="2.5" fill="none"/>' % (y_line, col),
        '<line x1="255" y1="%d" x2="1256" y2="%d" stroke="%s" stroke-width="3" stroke-dasharray="6,3"/>' % (y_line, y_line, col),
        '<rect x="255" y="%d" width="350" height="20" rx="4" fill="#0f172a" stroke="%s" stroke-width="1.2"/>' % (y_tag, col),
        '<text x="263" y="%d" fill="%s" font-size="11" font-weight="bold">LAYER %d: %s</text>' % (y_tag + 14, col, k + 1, title),
    ]
    for u, (head, l1, l2, l3) in enumerate(cards, 1):
        nx = 265 + (u - 1) * 200
        out += [
            '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1.8"/>' % (nx + 92, y_line, nx + 92, y_card, col),
            '<rect x="%d" y="%d" width="184" height="62" rx="5" fill="#1e293b" stroke="%s" stroke-width="1.3"/>' % (nx, y_card, col),
            '<text x="%d" y="%d" fill="#f8fafc" font-size="10" font-weight="bold">#%d %s</text>' % (nx + 8, y_card + 14, u, head),
            '<text x="%d" y="%d" fill="#94a3b8" font-size="9">%s</text>' % (nx + 8, y_card + 29, l1),
            '<text x="%d" y="%d" fill="#cbd5e1" font-size="9">%s</text>' % (nx + 8, y_card + 43, l2),
            '<text x="%d" y="%d" fill="%s" font-size="9">%s</text>' % (nx + 8, y_card + 56, col, l3),
        ]
    return '\n'.join(out + ['</g>'])


def _software_layers(quad_hz):
    """((a layer's title, its modules' cards (name, what it is, how, what it gives))) of the aircraft's stack, the quad's pass
    at `quad_hz`."""
    from machine.aircraft import flightpack, pull, quad
    from machine.aircraft.aerobat import airframe as aero_af
    from machine.aircraft.helicopter import airframe as heli_af
    return (
        ('terminal, views &amp; flight worker (60 Hz)', (
            ('show_&lt;craft&gt;.py', 'quad / heli / orni / aerobat', 'chase &amp; spectator cam', 'out: mode, weather, card'),
            (FLYING, 'Flying subprocess worker', 'playback.py LAG_S = 60 ms', 'in: 60 Hz state snapshots'),
            ('aerolisp.py &amp; *.lisp', '4 craft manifests + shared', 'stream_inject &amp; defblock', 'out: CompiledAeroPayload'),
            ('grounds &amp; airfield', 'gates, limbo, hoop, slalom', 'L1 arcs &amp; sweep.py', 'out: laid lines &amp; solids'),
            ('coaxial/ &amp; rig.py', '0x6E wire / device 14 aero', 'motion.spun &amp; started', 'Kalman &amp; thermal twin'),
        )),
        ('sensing, weather &amp; observers (240-%d Hz)' % quad_hz, (
            ('senses.py (eyes)', 'BNO085 IMU + %.0f Hz RTK' % GNSS[0], 'ins.py: gyro learnt in flight', 'out: seen(at,vel,turn,spin)'),
            ('weather.py (wind_at)', 'Dryden gusts &amp; eddies', 'calm / breeze / gale / tour', 'out: air(wx, wy, wz)'),
            ('aero.c ESO (quad)', '3-axis attitude &amp; pull ESO', 'wind vs push separation', 'in: aero_sense_t (%d Hz)' % quad_hz),
            ('observer.py (heli/orni)', 'SO(3) turn_eso (wo=%.0f)' % heli_af.WO_TURN, 'pull_eso &amp; wind_eso', 'in: seen &amp; controls (240 Hz)'),
            (AEROBAT_OBSERVER, 'SO(3) turn_eso (wo=%.0f)' % aero_af.WO_TURN, 'slipstream &amp; pull_eso', 'out: d_tau, d_pull'),
        )),
        ('outer guidance &amp; setpoint (240-%d Hz)' % quad_hz, (
            ('aerobatics.py &amp; cards', 'HOVER + figure setpoints', 'routines &amp; gate courses', 'out: row(pos,vel,lean,rates)'),
            ('aerokin.py (vacuum)', 'branch-free quad kinematics', 'collective + tilt + rates', 'out: AeroPayload (%d Hz)' % quad_hz),
            ('course.py &amp; airfield.py', 'L1 arc guidance &amp; gates', 'knife_pass &amp; rolling_harrier', 'out: path row &amp; trigger'),
            ('wingborne.py (plane)', 'monotone pre-stall + plate', '10-step alpha &amp; harrier roll', 'out: alpha, r_wing, want_up'),
            ('Core.setpoint / kit.py', 'outer SE(3) reference loop', 'plan, yawed &amp; _smooth_target', 'out: r_des, w_ff, f_des'),
        )),
        ('inner dynamic SE(3) control &amp; allocation (240-%d Hz)' % quad_hz, (
            ('aero.c &amp; aero_turn.c', 'branch-free C11 core', 'impedance + CPG oscillator', 'tilt-prioritized SO(3) wrench'),
            ('aero_share.c &amp; pull.py', 'active-set thrust share', '%.0f A / %.0f A WEP reach' % (pull.I_MAX, pull.I_WEP), 'out: %dx rotor rad/s' % quad.ROTORS),
            ('helicopter/law.py (se3)', 'collective + cyclic swash', 'tail anti-torque + piro', 'out: coll, cyc_p, cyc_r, tail'),
            ('ornithopter/law.py (se3)', 'stroke + pitch + roll_d', 'dive wing fold &amp; soar', 'out: 4x flapping controls'),
            ('aerobat/law.py (se3)', 'propeller + slipstream tail', 'WING.trimmed &amp; se3mpc blend', 'out: pitch, elev, ail, rud'),
        )),
        ('compiled C, MuJoCo sky &amp; 63100 drives (1 kHz)', (
            ('tools.cores.bodied', 'compiled craft step_arrays', 'quad &amp; wing MuJoCo substeps', '0 direct qpos/qvel writes'),
            ('quad/heli/orni/aerobat', 'MuJoCo 6-DOF rigid body', 'skids, wheels &amp; contacts', 'out: state(at,vel,turn,spin)'),
            ('CoaxialDrives &amp; motion', '2-%dx 63100 FOC boards' % quad.ROTORS, 'theta_hat phase-locked spin', 'out: actual rotor speeds'),
            ('flightpack.py (%dS LiPo)' % flightpack.PACK_CELLS, '%.1f V open, %.2f ohm sag' % (flightpack.open_volts(1.0), flightpack.PACK_OHM), 'regenerative braking charge', 'out: bus volts &amp; amps'),
            ('STM32H743 &amp; Stand-In', '35 kHz FOC + cmd_aero.c', 'native:// &amp; emulator://', 'see: aircraft_bus_layout.svg'),
        )),
    )


def aircraft_software_layout_svg():
    """Render the live 5-layer aircraft flight control & simulation architecture as a deterministic
    SVG diagram for `docs/architecture/aircraft_software_layout.svg`."""
    from machine.aircraft import flightpack, pull, quad
    quad_hz = round(1.0 / quad.STEP_S)
    shared = (
        ('#38bdf8', 'cmd / frames  IPC (60 Hz)'),
        ('#a78bfa', 'seen[state]   senses.told'),
        ('#a78bfa', 'air[wx,wy,wz] weather.wind_at'),
        ('#34d399', 'payload[66B]  aerolisp/aerokin'),
        ('#34d399', 'alpha, pull   wingborne.plane'),
        ('#fbbf24', 'acc, target_R helicopter.kit'),
        ('#fbbf24', 'w[%d], ctrl[4] aero/ &amp; laws' % quad.ROTORS),
        ('#f472b6', 'bodied C      substep &amp; step_arrays'),
        ('#f472b6', '%dS %.0f V LiPo  %.0f-%.0f A 63100' % (flightpack.PACK_CELLS, flightpack.open_volts(1.0), pull.I_MAX, pull.I_WEP)),
    )
    layers = _software_layers(quad_hz)
    head = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 685" width="100%" height="100%">',
        '<rect width="1280" height="685" rx="10" fill="#020617"/>',
        '<g font-family="monospace">',
        '<text x="24" y="34" fill="#f8fafc" font-size="16" font-weight="bold">'
        'COAXIAL 63100 -- Aircraft Flight Stack &amp; Real-Time SO(3) Control Architecture</text>',
        '<text x="24" y="54" fill="#94a3b8" font-size="11">'
        '5-Layer Pipeline: Terminal UI (60 Hz) &lt;-&gt; Sensing &amp; Weather &lt;-&gt; Trajectory &amp; Wingborne &lt;-&gt; SO(3) Laws (240-%d Hz) &lt;-&gt; C Harness &amp; 63100 Drives</text>' % quad_hz,
        '<rect x="20" y="150" width="205" height="295" rx="8" fill="#0f172a" stroke="#38bdf8" stroke-width="2"/>',
        '<text x="32" y="176" fill="#38bdf8" font-size="12" font-weight="bold">FLIGHT ORCHESTRATOR</text>',
        '<text x="32" y="194" fill="#e2e8f0" font-size="10">views.flying / apart</text>',
        '<text x="32" y="210" fill="#94a3b8" font-size="10">Sky + Law + CoaxialDrives</text>',
        '<line x1="32" y1="222" x2="213" y2="222" stroke="#334155" stroke-width="1"/>',
        '<text x="32" y="240" fill="#f8fafc" font-size="10" font-weight="bold">Shared State &amp; Payloads:</text>',
    ] + ['<text x="32" y="%d" fill="%s" font-size="9">%s</text>' % (258 + i * 18, c, t) for i, (c, t) in enumerate(shared)] + [  # known(form: the lines of text, px)
        '<text x="32" y="424" fill="#94a3b8" font-size="9">0 direct qpos/qvel hacks</text>',
        '</g>',
    ]
    rows = [layer_row_svg(k, title, cards) for k, (title, cards) in enumerate(layers)]
    return '\n'.join(head + rows + ['</svg>\n'])

