"""The heliquad with a part of a rotor lost as it flies, nobody telling it, and its way home."""
import math

#: Each loss: what, of which rotor, how high and how far from home, m, which way home lies, deg, in what air (a kind of `weather`, a seed).
LOSSES = (('rod', 0, 18.0, 30.0, 90.0, ('gusty', 1)), ('rod', 3, 4.0, 25.0, 300.0, (None, 0)), ('blades', 2, 12.0, 30.0, 300.0, ('gusty', 3)), ('blades', 1, 20.0, 25.0, 120.0, (None, 0)))
#: How soon it has to know which part of which rotor, s; how near home it stands then, m, how hard it may come down, m/s, what its bows stand; for how long it is watched, s, and flown before
#: anything breaks, s.
KNOWS_S, HOME_M, LANDS_M_S, WATCHED_S, BEFORE_S = 0.05, 1.5, 2.46, 60.0, 1.0
#: What blades that tear out shake the nearest board's instruments by at the least, m/s^2: whole rotors do by 1.9 (`sky.UNEVEN_M_S2`), a rod that snaps by a tenth of theirs.
RATTLES_M_S2 = 60.0


def flown(what, k, height, far, bearing, blows):
    """What came of the part `what` of the rotor `k` lost `height` m up and `far` m from home, `bearing` deg round: {'said' (s after, what, which) or None, 'hit', 'off' m from home, 'falls' m/s as it
    touched, 'stands' s, 'shakes' the hardest its instruments were shaken after it, m/s^2}."""
    from machine.aircraft import aerokin, heliquad, senses, weather
    from machine.aircraft.heliquad import airframe
    from tools.sim import flights
    air, seed = blows
    sky, core, law = heliquad.Sky(), heliquad.Core(), aerokin.fresh()
    sky.reset((0.0, 0.0))
    sky.data.qpos[1] = height + sky.rest
    sky._mj.mj_forward(sky.model, sky.data)
    sky.turning((airframe.GOV_RAD_S,) * airframe.ROTORS)
    blowing, eyes = (weather.air(seed, air), senses.eyes(seed)) if air else (None, None)
    row, out = dict(heliquad.STUNTS['hover'], height=height), {'said': None, 'hit': None, 'falls': 0.0, 'shakes': 0.0}

    def on():
        """A step of its flight: each pass's state."""
        return [state for state, _answer in flights.stepped(sky, core, law, row, heliquad.PULL_MAX, blowing, eyes=eyes)]
    for _ in range(int(BEFORE_S / flights.STEP_S)):
        on()
    if core.lame is not None:
        return dict(out, said=(-1.0, core.lame.what, core.lame.k), off=math.inf, stands=0.0)
    x, _y, z = sky.state()['at']
    core.home = home = float(x) + far * math.sin(math.radians(bearing)), float(z) + far * math.cos(math.radians(bearing))
    sky.lose(what, k)
    seconds, touched = 0.0, False
    while seconds < WATCHED_S and sky.hit is None and not (core.lame and core.lame.done):
        states = on()
        seconds += flights.STEP_S
        out['said'] = out['said'] or ((seconds, core.lame.what, core.lame.k) if core.lame else None)
        out['shakes'] = max(out['shakes'], *(max(state['shakes']) for state in states))
        if not touched and float(states[-1]['h']) < 0.05:
            touched, out['falls'] = True, -min(float(state['vel'][1]) for state in states)
    x, _y, z = sky.state()['at']
    return dict(out, hit=sky.hit, off=math.hypot(float(x) - home[0], float(z) - home[1]), stands=core.lame.stands if core.lame else 0.0)


def test_a_lost_rotor_is_told_and_flown_home(report):
    """A rod and a rotor's blades lost in still and in gusty air, from four metres up to twenty: it knows which part of which rotor, and stands on its bows after it."""
    for what, k, height, far, bearing, blows in LOSSES:
        got = flown(what, k, height, far, bearing, blows)
        name = 'its %s of rotor %d lost %.0f m up in %s air' % (what, k, height, blows[0] or 'still')
        report.check('%s: it knows' % name, got['said'] is not None and got['said'][1:] == (what, k) and 0.0 < got['said'][0] <= KNOWS_S, str(got['said']))
        report.check('... and comes down whole at home', got['hit'] is None and got['stands'] > 0.0 and got['off'] < HOME_M and got['falls'] < LANDS_M_S,
                     'struck %s, %.1f m off, down at %.1f m/s' % (got['hit'], got['off'], got['falls']))
        report.check('... what broke shook its instruments', (got['shakes'] > RATTLES_M_S2) == (what == 'blades'), '%.1f m/s^2' % got['shakes'])
