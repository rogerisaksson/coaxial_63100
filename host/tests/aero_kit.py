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


def check_rotary_overshoot_and_speed(report):
    """Quad, helicopter and ornithopter exit turns, stop a turn in the hover, brake from 10 m/s, and reverse +8/-8 m/s
    without overshoot or slowing their 0->8 m/s rise."""
    from machine.aircraft import aerobatics, aerokin, helicopter, ornithopter
    from tools.sim import streams

    def hover_start(kind):
        if kind == 'quad':
            fl, law, dt = streams.Flight(), aerokin.fresh(), 0.01
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0)
            for _ in range(int(3.0 / dt)):
                streams.flew(fl, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
            return fl.sky, fl, law, 0.0, dt
        mod = helicopter if kind == 'heli' else ornithopter
        sky, core, law, pm, dt = mod.Sky(), mod.Core(), aerokin.fresh(), mod.PULL_MAX, 1.0 / 120.0
        row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0)
        for _ in range(int(3.0 / dt)):
            ans = core.step(law, row, sky.state(), dt, pm)
            sky.step(ans.speeds + ans.controls, dt)
        return sky, core, law, pm, dt

    def tick(kind, sky, core, law, row, dt, pm):
        if kind == 'quad':
            streams.flew(core, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
            return core.sky.state()
        st = sky.state()
        ans = core.step(law, row, st, dt, pm)
        sky.step(ans.speeds + ans.controls, dt)
        return st

    te_over, snap_m, rev_over, t90_s, nose_over, nose_off = {}, {}, {}, {}, {}, {}
    for kind in ('quad', 'heli', 'orni'):
        sky, core, law, pm, dt = hover_start(kind)
        base = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=8.0, home=0.0, lean=20.0)
        tb, eb = [], []
        for i in range(int(8.0 / dt)):
            t = i * dt
            st = tick(kind, sky, core, law, dict(base, turn=80.0 if 2.0 <= t < 5.0 else 0.0), dt, pm)
            c, s = law['heading']
            ax = st['turn'][:, 1]
            bk = math.degrees(math.atan2(float(ax[0]) * c - float(ax[2]) * s, float(ax[1])))
            if 3.0 <= t < 5.0:
                tb.append(bk)
            elif 5.0 <= t < 8.0:
                eb.append(bk)
        trim = sum(eb[-int(1.0 / dt):]) / int(1.0 / dt)      # the bank it settles at: its tail's drift held
        te_over[kind] = max(-(1.0 if sum(tb) >= 0.0 else -1.0) * (b - trim) for b in eb)

        sky, core, law, pm, dt = hover_start(kind)
        zs = []
        for i in range(int(7.0 / dt)):
            t = i * dt
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=10.0 if t < 3.0 else 0.0, home=0.0, lean=20.0)
            st = tick(kind, sky, core, law, row, dt, pm)
            if t >= 3.0:
                zs.append(float(st['at'][2]))
        ip = zs.index(max(zs))
        snap_m[kind] = max(zs) - min(zs[ip:])

        sky, core, law, pm, dt = hover_start(kind)
        vf, vr = [], []
        for i in range(int(4.0 / dt)):
            t = i * dt
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=8.0 if t < 2.0 else -8.0, home=0.0, lean=20.0)
            st = tick(kind, sky, core, law, row, dt, pm)
            (vf if t < 2.0 else vr).append(float(st['vel'][2]))
        rev_over[kind] = max(max(vf) - 8.0, -8.0 - min(vr))
        t90_s[kind] = next((i * dt for i, v in enumerate(vf) if v >= 7.2), 9.9)

        sky, core, law, pm, dt = hover_start(kind)
        ns = []
        for i in range(int(3.0 / dt)):
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, home=0.0, lean=20.0, turn=90.0 if i * dt < 0.5 else 0.0)
            st = tick(kind, sky, core, law, row, dt, pm)
            ns.append(math.degrees(math.atan2(float(st['turn'][0][2]), float(st['turn'][2][2]))))
        nose_over[kind] = max(ns) - ns[-1]

        sky, core, law, pm, dt = hover_start(kind)
        off = 0.0
        for i in range(int(3.0 / dt)):
            ramp = max(0.0, min(1.0, i * dt / 0.5, (2.0 - i * dt) / 0.5))
            st = tick(kind, sky, core, law, dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0, turn=120.0 * ramp), dt, pm)
            c, s = law['heading']
            off = max(off, abs(math.degrees(math.atan2(s * float(st['turn'][2][2]) - c * float(st['turn'][0][2]),
                                                       c * float(st['turn'][2][2]) + s * float(st['turn'][0][2])))))
        nose_off[kind] = off

    report.check('quad, helicopter and ornithopter exit turns, brake and reverse with minimal overshoot and full speed',
                 max(te_over.values()) < 2.0 and max(snap_m.values()) < 0.15
                 and max(rev_over.values()) < 0.15 and max(t90_s.values()) <= 0.62,
                 'te %s deg, snap %s m, rev %s m/s, t90 %s s' % (
                     {k: round(v, 2) for k, v in te_over.items()},
                     {k: round(v, 3) for k, v in snap_m.items()},
                     {k: round(v, 2) for k, v in rev_over.items()},
                     {k: round(v, 3) for k, v in t90_s.items()}))
    report.check("a turn of 45 degrees asked of the quad's hover at 90 deg/s: its nose under 2 degrees past where it ends",
                 nose_over['quad'] < 2.0, 'past its end %s deg' % {k: round(v, 2) for k, v in nose_over.items()})
    report.check("a turn ramped to 120 deg/s and back on the quad's spot: its nose within 3 degrees of its heading",
                 nose_off['quad'] < 3.0, 'off its heading %s deg' % {k: round(v, 2) for k, v in nose_off.items()})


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


def check_rotary_lqr_hold(report):
    """CARE LQR hold drives a 4 m hover step quickly with zero overshoot and holds gusty hover tightly."""
    from machine.aircraft import aerobatics, aerokin, helicopter, ornithopter, weather
    from tools.sim import streams

    def setup(kind, air=None):
        if kind == 'quad':
            fl, law, dt = streams.Flight(air=air), aerokin.fresh(), 0.01
            def step_q(row):
                streams.flew(fl, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
                return fl.sky.state()
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=12.0)
            for _ in range(int(3.0 / dt)):
                step_q(row)
            return step_q, dt
        mod = helicopter if kind == 'heli' else ornithopter
        sky, core, law, pm, dt = mod.Sky(), mod.Core(), aerokin.fresh(), mod.PULL_MAX, 1.0 / 120.0
        def step_so3(row):
            if air is not None:
                weather.blown(air, dt)
            ans = core.step(law, row, sky.state(), dt, pm)
            sky.step(ans.speeds + ans.controls, dt, air)
            return sky.state()
        row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=12.0)
        for _ in range(int(3.0 / dt)):
            step_so3(row)
        return step_so3, dt

    t90, over, gust_pos, gust_h = {}, {}, {}, {}
    for kind in ('quad', 'heli', 'orni'):
        step_fn, dt = setup(kind)
        row = dict(aerobatics.HOVER, height=2.5, pace=10.0, x=0.0, z=4.0, home=1.0, lean=12.0)
        t90_k, ov_k = 9.9, -9.0
        for i in range(int(4.5 / dt)):
            st = step_fn(row)
            z = float(st['at'][2])
            if t90_k > 9.0 and z >= 3.6:
                t90_k = (i + 1) * dt
            ov_k = max(ov_k, z - 4.0)
        t90[kind], over[kind] = t90_k, ov_k

        air = weather.air(3, 'gusty')
        step_fn, dt = setup(kind, air=air)
        hrow = dict(aerobatics.HOVER, height=2.5, pace=4.0, x=0.0, z=0.0, home=1.0, lean=12.0)
        pmx, hmx = 0.0, 0.0
        for i in range(int(3.5 / dt)):
            st = step_fn(hrow)
            pmx = max(pmx, math.hypot(float(st['at'][0]), float(st['at'][2])))
            hmx = max(hmx, abs(float(st['h']) - 2.5))
        gust_pos[kind], gust_h[kind] = pmx, hmx

    report.check('CARE LQR drives fast overshoot-free 4 m steps and holds gusty hover within 20 mm',
                 t90['quad'] <= 1.70 and t90['heli'] <= 1.95 and t90['orni'] <= 1.95
                 and max(over.values()) <= 0.015 and max(gust_pos.values()) <= 0.020
                 and max(gust_h.values()) <= 0.015,
                 't90 %s s, over %s m, gust %s m, h %s m' % (
                     {k: round(v, 2) for k, v in t90.items()},
                     {k: round(v, 3) for k, v in over.items()},
                     {k: round(v, 3) for k, v in gust_pos.items()},
                     {k: round(v, 3) for k, v in gust_h.items()}))


#: The helicopter's card on a tail giving 0.7 of its torque, the law learning: how near its share is read, and the
#: most its attitude may miss, deg rms - 2.95 learnt, 4.82 with none on its 3D card (`tools.sim.learnt_crafts`).
TAIL_TOLD, TAIL_MISS_DEG = 0.05, 3.5


def _learnt(job):
    """A kind's card on a plant of `learnt_crafts.CASES` in a process of its own."""
    from tools.sim import learnt_crafts
    return learnt_crafts.flown(job[0], learnt_crafts.CASES[job[1]])


def check_crafts_learnt(report):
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
