"""A step placed from rest (`machine.law.placing`): a flight climbed so, a stop on it, what is asked."""
import math

import numpy as np

#: The flight told is climbed within this, s; a stop told at this, s.
CLIMBED_S, STOPPED_S = 24.0, 4.0
#: The law's passes from one held against its python to the next.
TWINS = 167
#: The twist kept while steps are placed: the pace is the steps' own.
ON, STOP = (0.5, 0.0, 0.0), (0.0, 0.0, 0.0)


def _climbs(stop=None, until=CLIMBED_S):
    """(the robot's session, each sole's height over the first floor, m, what `landed.py` counts, whether the robot had to catch itself, whether the law in
    C asks what its python does): the flight told climbed from a stand by placed steps, told to stop at `stop` s."""
    from machine.law import impedance, modal
    from machine.process import worker
    from machine.world import floor, physics
    from tools.sim import landed, scenarios
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    scenarios.placed(s, 'stairs')
    g, read, need, twins, begun = s['g'], landed.Read(), 0.0, [], False
    worker.apply(s, {'floor': floor.told_stairs()})
    while g['t'] < until and s['fallen_at'] is None and s['epoch'] == 0:
        if g['t'] >= 1.0 and not begun:
            begun, g['climb'] = True, (ON, g['n'])
        if stop is not None and g.get('climb') is not None and g['t'] >= stop:
            g['climb'] = (STOP, g['n'])
        worker.stepped(s)
        if g['n'] % g['every']:
            continue                                        # the law's own passes alone: the stance is laid in them
        read(s)
        need = max(need, float(g['a'][modal.NEED]) * float(g['a'][modal.PLACING] > 0.0))
        if g['n'] % (TWINS * g['every']) == 0:
            ours, theirs = np.array(g['a'], float), np.array(g['a'], float)
            told = [np.array(g[part], float) for part in ('out', 'y', 'fr')]
            g['impedance'](*told, ours)
            impedance.ask(*told, theirs)
            twins.append(np.array_equal(ours, theirs))
        if begun and g['climb'] is None:
            break
    counts, _rows = landed.counted(*read.arrays(math.inf))
    return s, np.round(read.rows[-1][3], 2).tolist(), counts, need, all(twins)


def test_a_flight_is_climbed_a_step_at_a_time(report):
    """The flight told, five risers of 0.15 m, climbed from a stand before it: each sole lands on the level it is aimed at and by the floor's push, none is
    let go and stood again where it was, the robot never has to catch itself, and both stand on the top. The law in C asks what its python
    does, bit for bit, in every place the step comes to."""
    from machine.process import worker
    s, soles, counts, need, twins = _climbs()
    fell, t = s['fallen_at'], float(s['g']['t'])
    worker.close_session(s)
    report.check('the flight is climbed from a stand and both soles are on its top', fell is None and min(soles) >= 0.74, '%s at %.1f s, fell %s' % (soles, t, fell))
    report.check('no push of a riser is taken for a landing, no sole lands off its level, none flickers',
                 (counts['face'], counts['off level'], counts['let and back'], counts['landings']) == (0, 0, 0, counts['landings']) and counts['landings'] >= 6, str(counts))
    report.check('the robot never has to catch itself', need < 1.0, '%.2f' % need)
    report.check('the law in C asks what its python does, bit for bit', twins, '')


def test_a_stop_on_the_flight_closes_its_step(report):
    """Told to stop with a sole on each of two treads the robot brings the lower one up beside the other and stands: left there, that sole was drawn
    back along its tread and off its edge, 4 stops of 12."""
    from machine.process import worker
    s, soles, _counts, need, _twins = _climbs(stop=STOPPED_S)
    fell = s['fallen_at']
    worker.close_session(s)
    report.check('stopped on the flight both soles come to stand on one tread', fell is None and soles[0] == soles[1] and 0.1 < soles[0] < 0.7 and need < 1.0,
                 '%s, fell %s, need %.2f' % (soles, fell, need))


def test_the_centre_goes_as_the_pendulum_lets_it(report):
    """The centre's target between two soles a tread apart: the pressure its going asks for lies within half the box of the sole it leaves or of the
    one it goes to, all the way; and over one sole it does not wait for the centre, while over two its pace is none 3 cm ahead of it."""
    from machine.law import modal, placing, poise
    om, dt = math.sqrt(modal.G / 0.9), 0.003
    leaves, goal = np.array([0.0, 0.095]), np.array([0.3, -0.095])
    x, rate, off, passes = leaves.copy(), np.zeros(2), 0.0, 0
    while np.linalg.norm(goal - x) > 1e-3 and passes < 2000:
        was = rate
        x, rate = placing._centred(x, rate, goal, leaves, at=x, alone=0.0, om=om, dt=dt)
        press = x - (rate - was) / dt / (om * om)
        off = max(off, min(np.max(np.abs(press - sole) / poise.EXTENT) for sole in (leaves, goal))
                  if np.dot(press - leaves, press - goal) > 0.0 else 0.0)
        passes += 1
    report.check('the pressure asked lies between the two soles or within half the box of one', off <= 1.05 * placing.HOLDS,
                 '%.2f of a box past a sole, %.2f s' % (off, passes * dt))
    ahead = np.array([placing.LEADS_M, 0.0])
    waits = [float(np.linalg.norm(placing._centred(x, np.zeros(2), leaves, goal, at=x + ahead, alone=alone, om=om, dt=dt)[1])) for alone in (0.0, 1.0)]
    report.check('the target waits for the centre while both soles bear, and not over one', waits[0] == 0.0 < waits[1], str(waits))


def test_what_a_twist_is_on_a_flight(report):
    """A twist told ahead from a stand goes to the placed steps on a flight's treads and before a flight the eyes laid; before a flight told, walking, turning or
    past the last riser it is the gait's; told while steps are placed any twist waits for them."""
    from machine.law import modal
    from machine.way import flight
    laid = flight.laid((0.0, 0.0, 0.0, 1.0), [(-2.0, 0.0), (0.3, 0.0), (0.3, 0.15), (0.6, 0.15), (0.6, 0.3), (2.0, 0.3)])

    def told(tw, at, *, seen=None, walks=False, placed=0.0):
        a = np.zeros(modal.ASK)
        a[modal.STANCE], a[modal.PLACING] = 1.0, placed
        g = {'flight': laid, 'floor_seen': seen, '_twist_active': walks, 'est': {'pos': (0.0, 0.9, at)}, 'a': a, 'n': 0}
        return flight.asked(g, tw), g['climb']
    turn = (0.5, 0.0, 0.5)
    got = {'seen': told(ON, 0.0, seen=0.0), 'on a tread': told(ON, 0.45), 'told': told(ON, 0.0), 'walking': told(ON, 0.0, seen=0.0, walks=True),
           'turning': told(turn, 0.0, seen=0.0), 'past it': told(ON, 0.9, seen=0.0), 'while placed': told(turn, 0.45, placed=2.0)}
    want = {'seen': (STOP, (ON, 0)), 'on a tread': (STOP, (ON, 0)), 'told': (ON, None), 'walking': (ON, None), 'turning': (turn, None),
            'past it': (ON, None), 'while placed': (STOP, (turn, 0))}
    report.check('each twist is the steps\' or the gait\'s as said', got == want, str({k: got[k] for k in got if got[k] != want[k]}))


TESTS = (test_a_flight_is_climbed_a_step_at_a_time, test_a_stop_on_the_flight_closes_its_step, test_the_centre_goes_as_the_pendulum_lets_it,
         test_what_a_twist_is_on_a_flight)
