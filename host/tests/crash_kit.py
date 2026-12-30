"""A helicopter struck: thrown over by its first blade, its head stuck on a while, its clatter heard."""
import math

import numpy as np

#: When the 700 is thrown down, s, how fast, m/s, and rolled, rad/s; how long the wreck is looked at, s; it lies over by then, its up at the most, and its head is still
#: this long before it is put back, s.
DOWN_S, FALLS_M_S, ROLLS_RAD_S, WRECK_S, OVER, STILL_S = 6.0, 6.0, 6.0, 4.0, 0.6, 0.1
#: What a film of one has: its knocks a second, the least and the most; how much further apart the widest tenth of them are than the middle one, times.
KNOCKS, APART = (12.0, 90.0), 2.0
#: What breaks is heard as a noise, a hit as a knock: the quietest third of so long a stretch, s, over so many Hz, is up so many times on the last one's and no
#: less than so much of the strike's own.
BREAK_S, QUIETEST, BREAK_HZ, BREAK_UP, BREAK_OF = 0.05, 30, 4000.0, 1.6, 0.2
#: How often something breaks after the strike, the least and the most, and for how much of the time the blades turn: a few, one by one. As a carpet of them
#: they were 10 to 14, 48 to 100 % of the time; with none, 1. How many knocks come after the last at the least.
BREAKS, BREAKING, ONWARD = (2, 6), 0.4, 5
#: A knock is so much over the middle of what is heard, times, and no nearer the last than so, s; the loudness is read so finely, s; what of the sound knocks, over so many Hz.
OVER_REST, NEAREST_S, FINE_S, HIGH_HZ = 2.2, 0.004, 0.0005, 900.0


def _struck():
    """[(s since the strike, head rpm, how upright, the drive's run, the state as its sound is told it)] of a wreck on the page's board."""
    from coaxial.audio import told
    from machine.aircraft import heli700
    from terminal.views.heli700 import flight
    from terminal.views.quad import flying
    f, struck, rows = flying.Flight(heli700, flight, len(flight.ROTORS)), None, []
    try:
        while struck is None or f.t < struck + WRECK_S - 0.02:
            f.step()
            if struck is None and f.t > DOWN_S:
                f.sky.data.qvel[1], f.sky.data.qvel[3:6] = -FALLS_M_S, (0.0, 0.0, ROLLS_RAD_S)
            struck = f.t if struck is None and f.flight['wreck'] is not None else struck
            if struck is not None:
                rows.append((f.t - struck, f.rotors[0]['w'] / heli700.MAIN_GEAR * 60.0 / math.tau, f.sky.state(False)['turn'][1][1], f.rotors[0]['run'], told.raw(f.said(None), 0)))
            assert f.t < 3.0 * DOWN_S, 'the craft struck nothing'
    finally:
        f.close()
    return rows


def _heard(rows):
    """The wreck's sound from 5 m off, one channel, as the page's score makes it."""
    from coaxial.audio import fields, score, voiced
    from tools.cores import sound
    voice = voiced.voice('heli700')
    engine = fields.outdoors('heli700', voiced.engine(voice.hubs, body=voice.body))
    played, out, begun = score.Score(engine, voice), [], rows[0][4][0]
    x, _y, z = rows[0][4][2:5]
    frame = lambda wall: [wall, begun + wall, 0.0, x, 1.7, z + 5.0, 1.0, 0.0, 0.0]
    told = 0
    for k in range(int((rows[-1][0] - 0.3) * sound.RATE / sound.BLOCK)):
        wall = k * sound.BLOCK / sound.RATE
        fresh = [row[4] for row in rows[told:] if row[4][0] < begun + wall + 0.25]
        told += len(fresh)
        played.took(fresh, [frame(wall + 0.03)])
        played.block(wall)
        out.append(np.array(engine.out))
    return np.concatenate(out).reshape(-1, 2).mean(axis=1), sound.RATE


def _high(x, rate, over=HIGH_HZ):
    """How loud what is `over` so many Hz is, each FINE_S."""
    high = np.fft.irfft(np.fft.rfft(x) * (np.fft.rfftfreq(len(x), 1.0 / rate) > over), len(x))
    fine = int(rate * FINE_S)
    return np.sqrt((high[:len(high) // fine * fine].reshape(-1, fine) ** 2).mean(axis=1))


def _knocks(loud):
    """When it knocks, s: where it stands up out of the middle of the half second about it."""
    wide, found = int(0.25 / FINE_S), []
    for k in np.flatnonzero((loud[1:-1] > loud[:-2]) & (loud[1:-1] >= loud[2:])) + 1:
        if loud[k] > OVER_REST * np.median(loud[max(0, k - wide):k + wide]) and (not found or k - found[-1] > NEAREST_S / FINE_S):
            found.append(k)
    return np.array(found) * FINE_S


def _breaks(loud, till):
    """When something breaks after the strike, s, and for how much of the time `till` then that is heard, a share."""
    fine = int(BREAK_S / FINE_S)
    floor = np.percentile(loud[:len(loud) // fine * fine].reshape(-1, fine), QUIETEST, axis=1)
    on = floor > BREAK_OF * floor[0]
    return (np.flatnonzero(on[1:] & (floor[1:] > BREAK_UP * floor[:-1])) + 1) * BREAK_S, on[:int(till / BREAK_S)].mean()


def test_a_helicopter_that_strikes_clatters(report):
    """The page's 700 thrown at the floor: over on its side by its own blade, its motor on a while longer; a few things break, one by one, and its blades whip on at
    no beat till they stand."""
    from terminal.views.helicopter import wreck
    from terminal.views.quad import drives
    rows = _struck()
    lies = min(up for t, _rpm, up, _run, _raw in rows if t > 1.0)
    report.check('its first blade throws it over', lies < OVER, 'up %.2f' % lies)
    on = [t for t, _rpm, _up, run, _raw in rows if run == drives.DRIVEN]
    report.check('its drive is on a while after, then let go', abs(max(on) - wreck.STUCK_S) < 0.1, '%.2f s' % max(on))
    still = min((t for t, rpm, *_rest in rows if abs(rpm) < 1.0), default=math.inf)
    report.check('its head comes to a stand before it is put back', still < WRECK_S - STILL_S, '%.2f s' % still)
    heard = _heard(rows)
    knocks = _knocks(_high(*heard))
    whips = knocks[knocks < wreck.STUCK_S]
    gaps, often = np.diff(whips), len(whips) / wreck.STUCK_S
    report.check('its blades knock as often as a film of one has it', KNOCKS[0] < often < KNOCKS[1], '%.0f a second' % often)
    report.check('and at no beat', np.percentile(gaps, 90) > APART * np.median(gaps), '%.0f ms, the widest tenth %.0f' % (1e3 * np.median(gaps), 1e3 * np.percentile(gaps, 90)))
    breaks, breaking = _breaks(_high(*heard, BREAK_HZ), still)
    report.check('a few things break after the strike, one by one', BREAKS[0] <= len(breaks) <= BREAKS[1] and breaking < BREAKING,
                 'at %s s, heard %.0f %% of the time' % (' '.join('%.2f' % s for s in breaks), 100.0 * breaking))
    onward = int((knocks > breaks[-1] + 2.0 * BREAK_S).sum()) if len(breaks) else 0
    report.check('and its blades whip on after the last of them', onward >= ONWARD, '%d knocks more' % onward)
