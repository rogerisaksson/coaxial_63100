"""The frame's core (aero/) on a rigid body in a vacuum, or in a wind: a suite's rig."""
import math

#: A vacuum's pass, s: fine enough that the pass itself is no part of what is measured.
FINE = 0.0002


def hover(k=5000.0, d=80.0, extra='', blend=0, sequence=1, pitch='0deg', roll='0deg',
          thrust='9.81'):
    """A payload: level - or `pitch`, `roll` - on the collective `thrust`, `k` and `d` on the
    tilt's modes, `extra` blocks after."""
    from machine.aircraft import aerolisp
    from tools.cores import aero
    return aero.payload(aerolisp.compiled(
        '(stream_inject (sequence_id %d) (blend_duration %dms) (latent_targets '
        '(mode_collective_thrust %s) (mode_attitude_pitch %s) (mode_attitude_roll %s) '
        '(mode_yaw_rate 0rad_s)) (impedance (stiffness mode_attitude_pitch %g) '
        '(stiffness mode_attitude_roll %g) (damping global %g)) %s)'
        % (sequence, blend, thrust, pitch, roll, k, k, d, extra))[0])


def asks():
    """(payloads, readings) a core is stepped through, each over each, to show a pass costs
    the same whatever it is asked: the power loop's four streams and its first again; the
    frame level at rest, tilted and turning, on its back, its rotors' reach shut, and nothing
    given over a pass of 20 ms."""
    from machine.aircraft import aerolisp, intents, pull, quad
    flown = aerolisp.compiled(intents.POWER_LOOP, {
        'MAX_SYS_THRUST': pull.thrust(pull.top(1.0, pull.I_MAX)) / quad.MASS_KG})
    hover_n, c, s = quad.MASS_KG * quad.GRAVITY / 4.0, math.cos(0.7), math.sin(0.7)
    level = {'r': (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), 'spin': (0.0, 0.0, 0.0),
             'vel': (0.0, 0.0, 0.0), 'height': 1.5, 'given': [hover_n] * 4, 'lo': [0.8] * 4,
             'hi': [50.0] * 4, 'dt': 0.002}
    return flown + flown[:1], (
        level,
        dict(level, r=(1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c), spin=(2.0, -1.5, 3.0),
             vel=(5.0, -2.0, 8.0), height=6.0, given=(3.0, 9.0, 12.0, 1.0)),
        dict(level, r=(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0), spin=(-9.0, 0.3, 0.1),
             vel=(0.0, -12.0, 3.0), height=20.0),
        dict(level, lo=[hover_n] * 4, hi=[hover_n] * 4),
        dict(level, given=[0.0] * 4, lo=[0.0] * 4, hi=[0.0] * 4, dt=0.02))


def params():
    """`machine.aircraft.quad`'s frame as a board is laid it (`coaxial.devices.aero.Aero.lay`): its
    params by name."""
    from tools.cores import aero
    frame = aero.frame()
    return {field[0]: getattr(frame, field[0]) if isinstance(getattr(frame, field[0]), float)
            else list(getattr(frame, field[0])) for field in aero.Params._fields_}


def _ctypes(values):
    """{name: its values} as a struct's keywords: one a number, more an array of floats."""
    import ctypes
    return {name: v[0] if len(v) == 1 else (ctypes.c_float * len(v))(*v)
            for name, v in values.items()}


def beside(laid):
    """A host core on the frame as a board has it laid (`Aero.lay`'s answer)."""
    from tools.cores import aero
    return aero.Core(aero.Params(**_ctypes(laid)))


def read(had):
    """A reading as a board had it (`Aero.step`'s `read`), the host core's."""
    from tools.cores import aero
    return aero.In(**_ctypes({name: v if isinstance(v, list) else [v]
                              for name, v in had.items()}))


class Vacuum:

    """The frame as a rigid body with nothing on it but its rotors' thrusts and gravity -
    and a push, m/s^2 in the world, and a twist, N m about its axes, where a test lays one;
    in a `wind`, m/s in the world, the air's drag and its rotors' loss to it with them, as
    the frame's own sizes have them - in none, its core is told of no air. The thrusts asked
    are given a pass on; `slew`: no faster than a rotor's speed changes, rad/s^2."""

    def __init__(self, dt=FINE, slew=None, height=5.0, wind=None):
        import numpy as np
        from machine.aircraft import quad
        from tools.cores import aero
        self.np, self.quad, self.aero = np, quad, aero
        params = aero.frame()
        self.air = (params.drag, params.inflow) if wind is not None else (0.0, 0.0)
        params.drag, params.inflow = self.air
        self.wind = np.array(wind if wind is not None else (0.0, 0.0, 0.0))
        self.core, self.dt, self.slew = aero.Core(params), dt, slew
        self.turn, self.spin, self.vel = np.eye(3), np.zeros(3), np.zeros(3)
        self.height, self.clock = height, 0.0
        self.given = [quad.MASS_KG * quad.GRAVITY / 4.0] * 4
        self.push, self.twist = np.zeros(3), np.zeros(3)

    def tilted(self, about, rad):
        """The frame turned `rad` about its own axis `about` (0 its wing, 2 its nose)."""
        self.turn = self.turn @ self._turned(about, rad)

    def _turned(self, about, rad):
        np = self.np
        c, s = math.cos(rad), math.sin(rad)
        a, b = (about + 1) % 3, (about + 2) % 3
        out = np.eye(3)
        out[a, a], out[a, b], out[b, a], out[b, b] = c, -s, s, c
        return out

    def state(self):
        return {'turn': self.turn, 'spin': self.spin, 'vel': self.vel, 'h': self.height}

    def step(self, payload):
        """One pass on `payload`: the core's answer."""
        np, quad, dt = self.np, self.quad, self.dt
        if self.slew is None:
            lo, hi = [0.0] * 4, [200.0] * 4
        else:
            w = [math.sqrt(f / quad.K_THRUST) for f in self.given]
            lo = [quad.K_THRUST * max(0.0, x - self.slew * dt) ** 2 for x in w]
            hi = [quad.K_THRUST * (x + self.slew * dt) ** 2 for x in w]
        out = self.core.step(payload, self.aero.reading(self.state(), self.given, lo, hi, dt))
        self.given = [float(f) for f in out.thrust]
        still = self.vel - self.wind
        through = float(still @ self.turn[:, 1])
        thrusts = [f - self.air[1] * math.sqrt(f) * through for f in self.given]
        lift = sum(thrusts)
        torque = np.array([
            -sum(f * z for f, (_x, z) in zip(thrusts, quad.ROTOR_AT)),
            sum(f * s for f, s in zip(self.given, quad.SPIN)) * quad.K_DRAG / quad.K_THRUST,
            sum(f * x for f, (x, _z) in zip(thrusts, quad.ROTOR_AT))]) + self.twist
        inertia = np.array(quad.INERTIA)
        self.spin = self.spin + dt * (torque - np.cross(self.spin, inertia * self.spin)) / inertia
        for about in range(3):
            self.turn = self.turn @ self._turned(about, self.spin[about] * dt)
        acc = (lift / quad.MASS_KG * self.turn[:, 1] - np.array([0.0, quad.GRAVITY, 0.0])
               + self.push - self.air[0] * float(np.linalg.norm(still)) * still)
        self.vel = self.vel + dt * acc
        self.height += dt * self.vel[1]
        self.clock += dt
        return out

    def nose(self):
        """The nose's rise, rad."""
        return math.asin(max(-1.0, min(1.0, self.turn[1][2])))


def check_aerobat_speed_bank(report):
    """Out of a turn at 12-19 m/s the aerobat levels within 2 deg; straight in gusts within 5 deg."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    dt, sr, cr = 1.0 / 120.0, math.sin(airfield.RUNWAY_RAD), math.cos(airfield.RUNWAY_RAD)
    cy, sy = math.cos(0.5 * airfield.RUNWAY_RAD), math.sin(0.5 * airfield.RUNWAY_RAD)
    cx, sx = math.cos(0.25 * math.pi), math.sin(0.25 * math.pi)
    base = dict(aerobatics.HOVER, height=4.0, lean=50.0, home=0.0, lined=0.0, pace=4.0)

    def spawn(sp, along_rw):
        sky, core, law = aerobat.Sky(), aerobat.Core(), aerokin.fresh()
        sky.data.qpos[0:3] = (0.0, 4.0 + sky.rest, 0.0)
        sky.data.qpos[3:7] = (cy * cx, cy * sx, sy * cx, -sy * sx) if along_rw else (cx, sx, 0.0, 0.0)
        vx, vz = (sp * sr, sp * cr) if along_rw else (0.0, sp)
        sky.data.qvel[0:3] = (vx, 0.0, vz)
        sky._mj.mj_forward(sky.model, sky.data)
        sky.speeds, core.airborne, core.wingborne, core.wing_air = (500.0, 400.0), True, 1.0, 1.0
        law['heading'], law['spot'], law['speed'] = ((cr, sr) if along_rw else (1.0, 0.0)), [0.0, 0.0], (vx, vz)
        return sky, core, law

    def bank(turn):
        return math.degrees(math.atan2(float(turn[1][0]), -float(turn[1][2])))

    step_over, laid_over, gust_bank = [], [], []
    raw_t, st_t = airfield.laid((0.0, 0.0), (50.0, (180.0, 15.0), 80.0))
    trk_t = tuple(p + (4.0, 0.0) for p in raw_t)
    for sp in (12.0, 16.0, 19.0):
        sky, core, law = spawn(sp, False)
        w_deg, tb, eb = math.degrees(sp / 15.0), [], []
        for i in range(int(8.5 / dt)):
            st = sky.state()
            ans = core.step(law, dict(base, speed=sp, turn=w_deg if 2.0 <= i * dt < 5.0 else 0.0), st, dt, aerobat.PULL_MAX)
            sky.step(ans.speeds + ans.controls, dt)
            if i * dt >= 3.0:
                (tb if i * dt < 5.0 else eb).append(bank(st['turn']))
        step_over.append(max(-(1.0 if sum(tb) >= 0.0 else -1.0) * b for b in eb))
        sky, core, law = spawn(sp, True)
        k_c, tb, eb = 0, [], []
        for _ in range(int(12.5 / dt)):
            st = sky.state()
            k_c, s_c, rate = airfield.followed(trk_t, k_c, aerokin.seen(law, st, dt, aerobat.PULL_MAX, aerobat.PULL_MAX), False)
            ans = core.step(law, dict(base, speed=sp, turn=math.degrees(rate)), st, dt, aerobat.PULL_MAX)
            sky.step(ans.speeds + ans.controls, dt)
            if st_t[1] + 5 <= s_c <= st_t[2] - 5:
                tb.append(bank(st['turn']))
            elif st_t[2] + 1 < s_c < len(trk_t) - 5:
                eb.append(bank(st['turn']))
        laid_over.append(max(-(1.0 if sum(tb) >= 0.0 else -1.0) * b for b in eb))
    trk_s = tuple(p + (4.0, 0.0) for p in airfield.laid((0.0, 0.0), (450.0,))[0])
    for sp in (16.0, 19.0):
        for sd in (1, 3, 7):
            sky, core, law = spawn(sp, True)
            air = weather.air(sd, 'gusty')
            k_c, mb = 0, 0.0
            for i in range(int(16.0 / dt)):
                weather.blown(air, dt)
                st = sky.state()
                k_c, _, rate = airfield.followed(trk_s, k_c, aerokin.seen(law, st, dt, aerobat.PULL_MAX, aerobat.PULL_MAX), False)
                ans = core.step(law, dict(base, speed=sp, turn=math.degrees(rate)), st, dt, aerobat.PULL_MAX)
                sky.step(ans.speeds + ans.controls, dt, air)
                if i * dt >= 8.0:
                    mb = max(mb, abs(bank(st['turn'])))
            gust_bank.append(mb)
    report.check('aerobat exits turns within 2 deg of level at 12-19 m/s and holds straight within 5 deg in gusts',
                 max(step_over) < 2.0 and max(laid_over) < 2.0 and max(gust_bank) < 5.0,
                 'step %.2f, laid %.2f, gust %.2f deg' % (max(step_over), max(laid_over), max(gust_bank)))


def check_aerobat_gusty_landings(report):
    """Aerobat touches under 0.5 m/s within 0.5 m of centreline and stops on runway in still, constant and gusty air."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    dt, tick = 0.02, 0.002
    rc, rs = math.cos(airfield.RUNWAY_RAD), math.sin(airfield.RUNWAY_RAD)
    card = (
        ('idle', aerobatics.DOWN, 1.0, 0.0, 'fit'),
        ('spool', aerobatics.PRESSED, 2.0, 2.0, ''),
        ('circuit', airfield.circuit, 0.0, 0.0, 'circled'),
        ('final', airfield.approach, 0.0, 0.0, 'flared'),
        ('land', aerobatics.PRESSED, 12.0, 0.0, ''),
    )
    rows = []
    for kind, sd in ((None, 0), ('constant', 1), ('gusty', 2), ('gusty', 6), ('gusty', 9), ('gusty', 12)):
        sky, core, law = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh()
        sky.stand(False)
        route, air = aerobatics.routine(card), weather.air(sd, kind) if kind else None
        stages, touches = [], []
        for k in range(int(75.0 / dt)):
            st = sky.state()
            route['seen'] = dict(aerokin.seen(law, st, dt, aerobat.COURSE_SPHERE, aerobat.PULL_MAX), spent=False)
            stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
            if not stages or stages[-1] != stage:
                stages.append(stage)
            along = core.plan(law, row, st, dt, aerobat.COURSE_SPHERE)
            for _ in range(10):
                ans = core.step(law, row, sky.state(), tick, aerobat.COURSE_SPHERE, None, along)
                if air is not None:
                    weather.blown(air, tick)
                sky.step(ans.speeds + ans.controls, tick, air)
            st = sky.state()
            if stage == 'land' and st['h'] < 0.03:
                x, z = float(st['at'][0]), float(st['at'][2])
                touches.append((abs(x * rc - z * rs), st['v']))
            if sky.hit is not None or (len(stages) > 3 and stage == 'idle'):
                break
        st = sky.state()
        ahead = float(st['at'][0]) * rs + float(st['at'][2]) * rc
        ac, touch = max((a for a, _v in touches), default=9.9), min((v for _a, v in touches), default=-9.9)
        ok = (sky.hit is None and bool(touches) and ac < 0.50 and touch > -0.50
              and stages[-2:] == ['land', 'idle'] and st['h'] < 0.025 and math.hypot(*st['vel']) < 0.03
              and airfield.RUNWAY_ALONG[0] < ahead < airfield.RUNWAY_ALONG[1])
        rows.append((kind or 'still', sd, ok, round(touch, 3), round(ac, 3), round(ahead, 1)))
    report.check('aerobat lands under 0.5 m/s within 0.5 m of centreline and stops on runway in still and gusty wind',
                 all(r[2] for r in rows), str(rows))


#: The helicopter's card on a tail giving 0.7 of its torque, the law learning: how near its share is read, and the
#: most its attitude may miss, deg rms - 2.95 learnt, 4.82 with none on its 3D card (`tools.sim.learnt_crafts`).
TAIL_TOLD, TAIL_MISS_DEG = 0.05, 3.5


def _learnt(job):
    """A kind's card on a plant of `learnt_crafts.CASES` in a process of its own."""
    from tools.sim import learnt_crafts
    return learnt_crafts.flown(job[0], learnt_crafts.CASES[job[1]])


def test_the_crafts_learn_their_shares(report):
    """The helicopter as built and on a tail giving 0.7 of its torque, the ornithopter on a stroke plane's tilt and
    difference giving 0.7 (`learnt_step`): each lands, its shares read within TAIL_TOLD, the weak tail's attitude
    within TAIL_MISS_DEG."""
    import multiprocessing
    from concurrent.futures import ProcessPoolExecutor
    jobs = (('helicopter', 'as built'), ('helicopter', 'y 0.7'), ('ornithopter', 'x z 0.7'))
    with ProcessPoolExecutor(len(jobs), mp_context=multiprocessing.get_context('spawn')) as pool:
        built, tail, orni = pool.map(_learnt, jobs)
    want = ((built, (1.0, 1.0, 1.0)), (tail, (1.0, 0.7, 1.0)), (orni, (0.7, 1.0, 0.7)))
    off = max(abs(got - share) for row, shares in want for got, share in zip(row['share'], shares))
    report.check('the helicopter and the ornithopter learn their actuators\' shares in flight, each landed',
                 all(row['landed'] for row, _shares in want) and off < TAIL_TOLD and tail['miss'] < TAIL_MISS_DEG,
                 'shares %s, the weak tail\'s miss %.2f deg' % (
                     ' / '.join(' '.join('%.2f' % x for x in row['share']) for row, _s in want), tail['miss']))


#: A payload's bit `aero.h`'s AERO_WHOLE, and a wind whose push on the frame is over its weight, m/s.
WHOLE, GALE = 1 << 2, (16.0, 0.0, 0.0)


def _asked(bits, value, wind=None, seconds=0.002):
    """(the frame's speeds along the floor, m/s, a pass each, the core's last answer) of a hover with the constraints'
    `bits` set and `value` in the first one's place."""
    frame, payload, out, speeds = Vacuum(dt=0.002, wind=wind), hover(), None, []
    payload.constraints |= bits
    payload.constraint[0] = value
    for _ in range(round(seconds / frame.dt)):
        out = frame.step(payload)
        speeds.append(math.hypot(frame.vel[0], frame.vel[2]))
    return speeds, out


def test_a_lines_force_is_taken_whole(report):
    """`aero.h`'s AERO_WHOLE: in a wind that pushes more than the frame's weight the force asked is kept, the air taken out of
    it whole - the frame no faster once the wind is learnt -, where a hover's lean lets it go on; and what is asked besides
    is lift along the axis as it points, no torque with it - none of it where the value is a height to hold."""
    from machine.aircraft import quad
    kept, let = (speeds[-1] - speeds[len(speeds) // 3] for speeds in (
        _asked(bits, math.nan, GALE, 3.0)[0] for bits in (WHOLE, 0)))
    report.check('in a wind of %.0f m/s, over 2 s once the wind is learnt: asked whole the frame gains under 0.05 m/s; a '
                 'hover over 0.5' % GALE[0], abs(kept) < 0.05 and let > 0.5, '%+.3f m/s, %+.2f' % (kept, let))
    none, more, both, held = (list(_asked(bits, value)[1].asked) for bits, value in (
        (WHOLE, 0.0), (WHOLE, 2.0), (WHOLE | 1, 2.0), (1, 2.0)))
    report.check('2 m/s^2 besides: that lift more, no torque; a height held is read as the height',
                 abs(more[0] - none[0] - 2.0 * quad.MASS_KG) < 1e-3
                 and max(abs(a - b) for a, b in zip(more[1:], none[1:])) < 1e-6 and both == held,
                 '%.3f N for %.3f; %.3f and %.3f held' % (more[0], none[0], both[0], held[0]))


def _adapted(job):
    """A card's flight on weak rotors in a process of its own (`tools.sim.adapted.flown`): the show's, or the leans' alone."""
    from machine.aircraft import aerobatics
    from tools.sim import adapted
    shares, learnt, thrown = job
    return adapted.flown(shares, learnt, limit=70.0, card=adapted.THROWN if thrown else aerobatics.CARD)


def test_a_weak_rotor_is_learnt(report):
    """The full card flown on a rotor giving 0.6 of the thrust its speed gives as laid, at the pace that leaves its line, the
    core told nothing: nothing struck, and `aero_learn.c` comes to hold that rotor's share of the others' within a tenth
    of it; thrown from lean to lean it does too, and the tilt misses its asked axis less than with no learning; on rotors
    as laid the shares stay where they are."""
    import multiprocessing
    from concurrent.futures import ProcessPoolExecutor
    from tools.cores import aero
    weak, laid = (0.6, 1.0, 1.0, 1.0), (1.0, 1.0, 1.0, 1.0)
    aero.ensure()
    with ProcessPoolExecutor(4, mp_context=multiprocessing.get_context('spawn')) as pool:
        show, still, off, on = pool.map(_adapted, [
            (weak, aero.ADAPT, False), (laid, aero.ADAPT, False), (weak, 0.0, True), (weak, aero.ADAPT, True)])
    for flown, row in (('in the show', show), ('thrown from lean to lean', on)):
        found = row['share'][0] / (sum(row['share'][1:]) / 3.0)
        report.check("a rotor giving 0.6 of its thrust, %s: its share of the others' learnt within a tenth, nothing struck"
                     % flown, aero.ADAPT > 0.0 and abs(found - 0.6) < 0.1 and not row['hit'],
                     '%.2f, the four %s, %d stages in %.1f s' % (found, ' '.join('%.2f' % x for x in row['share']),
                                                                 row['stages'], row['seconds']))
    report.check('the tilt misses its asked axis less for it', on['miss'] < off['miss'],
                 '%.2f deg rms of %.2f with none learnt' % (on['miss'], off['miss']))
    report.check('rotors as laid keep their shares', max(abs(x - 1.0) for x in still['share']) < 0.05,
                 ' '.join('%.2f' % x for x in still['share']))
