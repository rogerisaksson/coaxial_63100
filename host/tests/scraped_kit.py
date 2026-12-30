"""The helicopter's blades on the runway, what a tip gives, and its tail in its pirouetting flips."""
import math

#: The airs the runs are flown in, their seeds; the least a run's tips are down, times; how far across the weave swings to
#: each side, m; how long at the most a pirouetting figure may stand the tail at its stop, a share of it.
AIRS, TOUCHES, SWUNG_M, STOPPED = (('still', 1), ('gusty', 4), ('constant', 2)), 2, 0.6, 0.05


def flown(craft, card, air, seed, until, top, *, more=lambda _sky, _core, _ans: (), most_s=60.0):
    """[(stage, along, across the runway, m, its lowest point, m, whether a tip is on the runway, the tail's pitch)] a pass of
    the `craft`'s `card` from the spot its first row stands on to its stage `until`, its drive's pull `top`, m/s^2, and what it struck; a
    pass's row goes on with what `more` tells of the sky, the law and its answer; `most_s` of it at the most."""
    from machine.aircraft import aerobatics, aerokin, airfield, senses, weather
    from tools.sim import decked, flights
    blows, eyes = None if air == 'still' else weather.air(seed, air), senses.eyes(seed)
    sky, core, route, rows = craft.Sky(), craft.Core(), aerobatics.routine(card), []
    law, dt = aerokin.stood(sky, card[0][1]), flights.STEP_S
    have = aerokin.HEADROOM * min(craft.PULL_MAX, top)
    s, c = math.sin(airfield.RUNWAY_RAD), math.cos(airfield.RUNWAY_RAD)
    for k in range(int(most_s / dt)):
        route['seen'] = dict(aerokin.seen(law, senses.told(eyes, sky.state(False)), dt, have, top), spent=False)
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        if stage == until or sky.hit:
            break
        for state, ans in flights.stepped(sky, core, law, row, have, blows, eyes=eyes):
            x, z, low = float(state['at'][0]), float(state['at'][2]), decked.lowest(sky)
            rows.append((stage, x * s + z * c, x * c - z * s, low, low <= 0.0, ans.controls[3], *more(sky, core, ans)))
    return rows, sky.hit


def _flown(card, air, seed, until):
    """`flown` of the 550 class helicopter."""
    from machine.aircraft import helicopter
    return flown(helicopter, card, air, seed, until, helicopter.K_THRUST * helicopter.W_TOP ** 2 / helicopter.MASS_KG)


def test_the_helicopter_scrapes_its_blades_down_the_runway(report):
    """The helicopter's page's show from the pad through its two runs: a side-on tic-toc walked down the runway past the spectator, a weave
    back up it to either side of its line, a blade's tip on the runway again and again in both, and nothing struck."""
    from machine.aircraft import helicopter
    from machine.aircraft.helicopter import scraped
    from terminal.views.helicopter import flight
    for air, seed in AIRS:
        rows, hit = _flown(flight.CARD, air, seed, 'pirouette')
        toc, weave = ([r for r in rows if r[0] == name] for name in ('tic-toc run', 'blade scrape'))
        downs = [sum(b[4] and not a[4] for a, b in zip(run, run[1:])) for run in (toc, weave)]
        deep = -min((r[3] for r in rows if r[0] not in ('idle', 'spool', 'lift')), default=math.nan)
        report.check('%s air: from the pad, walked down the runway in a tic-toc and woven back up it, tips down in both and '
                     'no deeper than they give' % air,
                     hit is None and bool(toc and weave) and toc[0][1] >= scraped.FROM_M - 1.0 and toc[-1][1] <= scraped.TO_M
                     and max(abs(r[2]) for r in toc) <= 0.6 and weave[-1][1] >= scraped.HOME_M - 0.2
                     and min(r[2] for r in weave) <= -SWUNG_M and max(r[2] for r in weave) >= SWUNG_M
                     and min(downs) >= TOUCHES and 0.0 < deep < helicopter.airframe.GRAZE_M,
                     'struck %s; tips down %s times, %.3f m deep; the tic-toc %s, the weave %s m across' % (
                         hit, downs, deep, [round(r[1], 1) for r in (toc[0], toc[-1])] if toc else None,
                         [round(f(r[2] for r in weave), 2) for f in (min, max)] if weave else None))


def test_a_blades_tip_gives_so_far(report):
    """The helicopter on edge with its low tip in the runway: a graze told where and how fast, no strike, as deep as the
    blade cones; deeper, a strike."""
    from machine.aircraft import helicopter
    from machine.aircraft.helicopter import airframe
    sky, seen = helicopter.Sky(), []
    turn = 0.5 * math.pi

    def put(height, over):
        """What the helicopter has struck, and its scrapes, at `height` m leant `over` rad."""
        sky.reset()
        sky.speeds = (600.0, 600.0)
        sky.data.qpos[1] = height
        sky.data.qpos[3:7] = (math.cos(0.5 * over), 0.0, 0.0, math.sin(0.5 * over))
        sky._mj.mj_forward(sky.model, sky.data)
        return sky._struck(sky.data), sky.state()['scrapes']
    for deep in (-0.01, 0.4 * airframe.GRAZE_M, 1.5 * airframe.GRAZE_M):
        seen.append(put(airframe.ROTOR_R - deep, turn))
    fast = math.hypot(*seen[1][1][0][3:]) if seen[1][1] else math.nan
    report.check('a tip clear of the runway is nothing, one in it a scrape at its own speed, one past what it gives a strike',
                 [hit for hit, _s in seen] == [None, None, 'floor'] and not seen[0][1] and len(seen[1][1]) == 1
                 and abs(fast - 600.0 / airframe.MAIN_GEAR * airframe.ROTOR_R) < 2.0,
                 '%s, the tip at %.0f m/s' % ([hit for hit, _s in seen], fast))
    report.check('the canopy on the runway is a strike', put(0.05, 0.0)[0] == 'floor')


def test_a_tip_on_the_ground_drags(report):
    """A helicopter leant over with its low tip in the runway, its head turning: that is pulled against the tip's way by a share of how hard it bears there, its head
    held back by that pull a blade out, its drive loaded by as much through its gear; clear of the ground it is as it was, to the bit."""
    import importlib
    from machine.aircraft import compile as aircraft_compile
    mu = aircraft_compile.part('mujoco')['blade_mu']
    for kind in ('helicopter', 'heli700'):
        craft, airframe = (importlib.import_module('machine.aircraft.' + name) for name in (kind, kind + '.airframe'))
        w, over = airframe.GOV_RAD_S, 0.5 * math.pi

        def put(deep):
            """The craft after 10 ms with its low tip `deep` m in the ground, what that bears, its drives' loads before and after."""
            sky = craft.Sky()
            sky.reset()
            sky.data.qpos[1] = airframe.ROTOR_R - deep
            sky.data.qpos[3:7] = (math.cos(0.5 * over), 0.0, 0.0, math.sin(0.5 * over))
            sky._mj.mj_forward(sky.model, sky.data)
            speeds = tuple(w * by for by in (1.0, getattr(airframe, 'TAIL_GEAR', 1.0)))
            sky.speeds, was = speeds, sky.loads()
            for _ in range(5):
                sky.step((*speeds, 0.0, 0.0, 0.0, 0.0), 0.002, None, True)
            return sky, sky._pressed('disc')[0], was, sky.loads()
        sky, bears, was, now = put(0.4 * airframe.GRAZE_M)
        pulled, turned = sky.dragged[:3], sky.dragged[3:]
        _x, _z, u, z_w = sky.scrapes[-1][1:]
        against = -(pulled[0] * u + pulled[2] * z_w) / max(math.hypot(u, z_w) * math.hypot(*pulled), 1e-12)
        report.check('%s: a tip in the runway pulls its craft against its own way by %.2f of how hard it bears' % (kind, mu),
                     bears > 1.0 and abs(math.hypot(*pulled) - mu * bears) < 1e-6 * bears and against > 0.999, '%.1f N of %.1f, %.4f against it' % (math.hypot(*pulled), bears, against))
        out = sky.brake / math.hypot(*pulled)
        report.check('... holds its head back a blade out, and that head turns the craft about its middle',
                     0.98 * airframe.ROTOR_R < out < 1.02 * airframe.ROTOR_R and abs(math.hypot(*turned) - math.hypot(*pulled) * airframe.DISC_M) < 0.02 * math.hypot(*pulled),
                     '%.1f N m, %.3f m out' % (sky.brake, out))
        carries = (now[0] - was[0]) * airframe.K_DRAG * w * w * airframe.MAIN_GEAR
        report.check('... and its drive carries it', 0.1 * sky.brake < carries < 1.01 * sky.brake, '%.2f N m of %.2f after 10 ms' % (carries, sky.brake))
        sky, bears, was, now = put(-0.05)
        report.check('... none of it clear of the ground', bears == 0.0 and sky.brake == 0.0 and not any(sky.dragged) and was == now, (bears, sky.brake))

def test_the_tail_holds_its_pirouettes(report):
    """The helicopter's pirouetting flips and its scoop out of inverted: the tail's blade short of its stall at its stop, and
    hardly ever at it. Pitched 16 degrees it stood there 21 % of the flips."""
    from machine.aircraft import aerobatics, helicopter
    from machine.aircraft.helicopter import airframe
    st = helicopter.STUNTS
    card = (('idle', aerobatics.DOWN, 0.5, 0.0, 'fit'), ('spool', aerobatics.PRESSED, 1.5, 1.5, ''), ('lift', st['launch'], 1.0, 1.0, ''),
            ('hover', st['hover'], 0.5, 0.5, 'held'), ('flip-in', st['snap_in'], 0.25, 0.0, ''), ('inverted', st['smack'], 0.9, 0.3, ''),
            ('scoop', st['scoop'], 0.25, 0.0, ''), ('piro-flips', st['piro_flips'], 1.0, 0.0, ''), ('catch', st['catch'], 0.5, 0.0, 'held'),
            ('end', st['hover'], 9.0, 0.0, 'held'))
    rows, hit = _flown(card, 'still', 1, 'end')
    turned = [abs(r[5]) for r in rows if r[0] in ('scoop', 'piro-flips')]
    stopped = sum(t >= 0.999 for t in turned) / max(1, len(turned))
    w = airframe.GOV_RAD_S
    spare = airframe.TAIL_M * airframe.K_TAIL * w * w / airframe.rotor_drag(1.0, 0.0, 0.0, w)
    report.check('the tail at its stop no more than %.0f %% of the scoop and the pirouetting flips, twice the main rotor\'s whole '
                 'torque in it' % (100.0 * STOPPED), hit is None and bool(turned) and stopped <= STOPPED and spare >= 2.0,
                 '%.1f %% of %d passes, %.1f times; struck %s' % (100.0 * stopped, len(turned), spare, hit))
