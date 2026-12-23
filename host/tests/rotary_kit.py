"""The rotary crafts' shared tests: turn exits, the hold, and the cards flown on their decks."""
import math

#: The seeds an air is flown from, and the stages outside a card's figures: the floor's own and its stop over it.
DECK_SEEDS = (1, 2)
FLOOR = ('idle', 'spool', 'lift', 'descend', 'land')
STOPS = ('burn', 'hold')


def test_rotary_overshoot_and_speed(report):
    """Quad, helicopter and ornithopter exit turns, brake and reverse with minimal overshoot and full speed."""
    check_rotary_overshoot_and_speed(report)


def test_rotary_lqr_step_and_gust(report):
    """CARE LQR hold drives fast overshoot-free 4 m steps and holds gusty hover tightly across rotary crafts."""
    check_rotary_lqr_hold(report)


def test_the_cards_keep_their_decks(report):
    """The helicopter's and the ornithopter's cards in every air from DECK_SEEDS (`tools.sim.decked`), a process a
    flight: nothing struck and every flight landed; no point of the craft - the disc's tip or the tail as the frame
    is turned, a wing's tip at the bottom of its stroke - under the floor's mark in a figure, nor on the floor in the
    burn's stop; every catch ended on the height its text asks."""
    from machine.aircraft import helicopter, ornithopter, weather
    from tools.sim import decked
    crafts = (('helicopter', helicopter), ('ornithopter', ornithopter))
    got = decked.flights([(kind, air, seed) for kind, _craft in crafts for air in weather.AIR for seed in DECK_SEEDS])
    for kind, craft in crafts:
        flown = [f for f in got if f['kind'] == kind]
        rows = [row for f in flown for row in f['rows']]
        bad = [(f['air'], f['seed'], f['hit'] or 'not landed') for f in flown if f['hit'] or not f['landed']]
        low = min((row['low'] for row in rows if row['name'] not in FLOOR + STOPS), default=math.nan)
        stop = min((row['low'] for row in rows if row['name'] in STOPS), default=math.nan)
        off = max((abs(row['hend'] - row['ask']) for row in rows if row['name'] == 'catch'), default=math.nan)
        report.check("the %s's card, %d flights in %d airs: nothing struck, every one landed; no point of it under "
                     "the floor's mark, %.2f m, in a figure, the burn's stop half of it clear; every catch within "
                     '5 cm of its height' % (kind, len(flown), len(weather.AIR), craft.FLOOR_M),
                     not bad and low >= craft.FLOOR_M and stop >= 0.5 * craft.FLOOR_M and off <= 0.05,
                     '%s; the lowest %.3f m in a figure, %.3f m in the stop; a catch %.3f m off at the most' % (
                         bad[:3] or 'all landed', low, stop, off))


def check_rotary_overshoot_and_speed(report):
    """Quad, helicopter and ornithopter exit turns, stop a turn in the hover, brake from 10 m/s, and reverse +8/-8 m/s
    without overshoot or slowing their 0->8 m/s rise: the quad a pass of 10 ms, the helicopter and the ornithopter on
    their page's steps (`flights.stepped`), each pass read at its own time."""
    from machine.aircraft import aerobatics, aerokin, helicopter, ornithopter
    from tools.sim import flights, streams

    def hover_start(kind):
        """(sky, core, law, pull, a step, a pass of it), s, 3 s into a hover."""
        if kind == 'quad':
            fl, law, dt = streams.Flight(), aerokin.fresh(), 0.01
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0)
            for _ in range(int(3.0 / dt)):
                streams.flew(fl, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
            return fl.sky, fl, law, 0.0, dt, dt
        mod = helicopter if kind == 'heli' else ornithopter
        sky, core, law, pm = mod.Sky(), mod.Core(), aerokin.fresh(), mod.PULL_MAX
        row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0)
        for _ in range(round(3.0 / flights.STEP_S)):
            for _pass in flights.stepped(sky, core, law, row, pm):
                pass
        return sky, core, law, pm, flights.STEP_S, flights.TICK_S

    def tick(kind, sky, core, law, row, dt, pm):
        """A step of `dt` s on `row`: the frame as each of its passes read it."""
        if kind == 'quad':
            streams.flew(core, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
            return [core.sky.state()]
        return [st for st, _ans in flights.stepped(sky, core, law, row, pm)]

    te_over, snap_m, rev_over, t90_s, nose_over, nose_off = {}, {}, {}, {}, {}, {}
    for kind in ('quad', 'heli', 'orni'):
        sky, core, law, pm, step, dt = hover_start(kind)
        base = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=8.0, home=0.0, lean=20.0)
        tb, eb, n = [], [], 0
        for k in range(round(8.0 / step)):
            for st in tick(kind, sky, core, law, dict(base, turn=80.0 if 2.0 <= k * step < 5.0 else 0.0), step, pm):
                t, n = n * dt, n + 1
                c, s = law['heading']
                ax = st['turn'][:, 1]
                bk = math.degrees(math.atan2(float(ax[0]) * c - float(ax[2]) * s, float(ax[1])))
                if 3.0 <= t < 5.0:
                    tb.append(bk)
                elif 5.0 <= t < 8.0:
                    eb.append(bk)
        second = round(1.0 / dt)
        trim = sum(eb[-second:]) / second      # the bank it settles at: its tail's drift held
        te_over[kind] = max(-(1.0 if sum(tb) >= 0.0 else -1.0) * (b - trim) for b in eb)

        sky, core, law, pm, step, dt = hover_start(kind)
        zs, n = [], 0
        for k in range(round(7.0 / step)):
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=10.0 if k * step < 3.0 else 0.0, home=0.0, lean=20.0)
            for st in tick(kind, sky, core, law, row, step, pm):
                t, n = n * dt, n + 1
                if t >= 3.0:
                    zs.append(float(st['at'][2]))
        ip = zs.index(max(zs))
        snap_m[kind] = max(zs) - min(zs[ip:])

        sky, core, law, pm, step, dt = hover_start(kind)
        vf, vr, n = [], [], 0
        for k in range(round(4.0 / step)):
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, speed=8.0 if k * step < 2.0 else -8.0, home=0.0, lean=20.0)
            for st in tick(kind, sky, core, law, row, step, pm):
                t, n = n * dt, n + 1
                (vf if t < 2.0 else vr).append(float(st['vel'][2]))
        rev_over[kind] = max(max(vf) - 8.0, -8.0 - min(vr))
        t90_s[kind] = next((i * dt for i, v in enumerate(vf) if v >= 7.2), 9.9)

        sky, core, law, pm, step, dt = hover_start(kind)
        ns = []
        for k in range(round(3.0 / step)):
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, home=0.0, lean=20.0, turn=90.0 if k * step < 0.5 else 0.0)
            for st in tick(kind, sky, core, law, row, step, pm):
                ns.append(math.degrees(math.atan2(float(st['turn'][0][2]), float(st['turn'][2][2]))))
        nose_over[kind] = max(ns) - ns[-1]

        sky, core, law, pm, step, dt = hover_start(kind)
        off = 0.0
        for k in range(round(3.0 / step)):
            ramp = max(0.0, min(1.0, k * step / 0.5, (2.0 - k * step) / 0.5))
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=20.0, turn=120.0 * ramp)
            for st in tick(kind, sky, core, law, row, step, pm):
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


def check_rotary_lqr_hold(report):
    """CARE LQR hold drives a 4 m hover step quickly with zero overshoot and holds gusty hover tightly: the quad a pass
    of 10 ms, the helicopter and the ornithopter on their page's steps (`flights.stepped`), each pass read."""
    from machine.aircraft import aerobatics, aerokin, helicopter, ornithopter, weather
    from tools.sim import flights, streams

    def setup(kind, air=None):
        """(a step's frames as each of its passes left it, a step, a pass of it), s, 3 s into a hover."""
        if kind == 'quad':
            fl, law, dt = streams.Flight(air=air), aerokin.fresh(), 0.01
            def step_q(row):
                streams.flew(fl, {'seen': {'pitch': math.inf}}, law, row, dt, 1.0)
                return [fl.sky.state()]
            row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=12.0)
            for _ in range(int(3.0 / dt)):
                step_q(row)
            return step_q, dt, dt
        mod = helicopter if kind == 'heli' else ornithopter
        sky, core, law, pm = mod.Sky(), mod.Core(), aerokin.fresh(), mod.PULL_MAX
        def step_so3(row):
            return [sky.state() for _pass in flights.stepped(sky, core, law, row, pm, air)]
        row = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=12.0)
        for _ in range(round(3.0 / flights.STEP_S)):
            step_so3(row)
        return step_so3, flights.STEP_S, flights.TICK_S

    t90, over, gust_pos, gust_h = {}, {}, {}, {}
    for kind in ('quad', 'heli', 'orni'):
        step_fn, step, dt = setup(kind)
        row = dict(aerobatics.HOVER, height=2.5, pace=10.0, x=0.0, z=4.0, home=1.0, lean=12.0)
        t90_k, ov_k, n = 9.9, -9.0, 0
        for _ in range(round(4.5 / step)):
            for st in step_fn(row):
                n += 1
                z = float(st['at'][2])
                if t90_k > 9.0 and z >= 3.6:
                    t90_k = n * dt
                ov_k = max(ov_k, z - 4.0)
        t90[kind], over[kind] = t90_k, ov_k

        air = weather.air(3, 'gusty')
        step_fn, step, dt = setup(kind, air=air)
        hrow = dict(aerobatics.HOVER, height=2.5, pace=4.0, x=0.0, z=0.0, home=1.0, lean=12.0)
        pmx, hmx = 0.0, 0.0
        for _ in range(round(3.5 / step)):
            for st in step_fn(hrow):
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
