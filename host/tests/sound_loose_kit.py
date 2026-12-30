"""What rattles, grinds, hums or falls still on a craft: a bare blade, a slack belt, a tip, a canopy.

The 700 on `tools/sim/soundbench.py`'s own ground, an ear that is not getting used to it, as tests/test_sound.py, whose kit this is."""
import math

import numpy as np

from coaxial.audio import acoustics, fields, laws, loose, told, voiced
from machine.aircraft.heli700 import airframe as heli700
from tools.cores import sound, sound_loose
from tools.sim import soundbench as bench

#: The 700's motor governed, rad/s, what it takes, A; a lean its tips reach the pad at with its middle well over that, rad; where it is heard.
GOVERNED, AMPS, LEANS = 2334.0, 30.0, 0.5
EAR = (-6.0, 1.7, -6.0, math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0, 0.0, 0.0)


def _heard(voice, pose, seconds=1.5, seed=1):
    """What of the craft of `voice` is heard as it is told, `pose(t)`: (how high its middle is, its lean, its motor's rad/s, its collective, its tail's pitch, how
    fast it flies ahead, m/s); after half a second, and its luck."""
    engine = fields.outdoors('heli700', voiced.engine(voice.hubs, voiced.air()._replace(rise=0.0, fall=0.0, level=0.01), seed, voice.body))
    ear, out, said = sound.alike(EAR), [], 0
    for k in range(round(seconds * 100)):
        while said * bench.STATE_S < 0.01 * k + bench.AHEAD_S:
            high, lean, turns, pitch, tail, ahead = (*pose(said * bench.STATE_S), 0.0, 0.0)[:6]
            turn = (1.0, 0.0, 0.0, 0.0, math.cos(lean), math.sin(lean), 0.0, -math.sin(lean), math.cos(lean))
            engine.said(sound.alike(voice.row([said * bench.STATE_S, 0.0, 0.0, high, 0.0, *(0.0,) * 3, *turn, 0.0, 0.0, ahead, pitch, 0.0, 0.0, tail, 0.0,
                                               turns, AMPS, *(0.0,) * 6, *bench.ALONE])))
            said += 1
        engine.block(0.01 * k, 0.01 * (k + 1), ear, ear)
        out.append(np.array(engine.out, float))
    return np.concatenate(out).reshape(-1, 2)[round(0.5 * sound.RATE):, 0]


def _treble(x):
    return bench.level_db(x, 3000.0)


def test_a_bare_blade_falls_still(r):
    """A blade that bears nothing hisses less the slower it goes, its flow smooth to its edge; one that bears its craft as before."""
    part = voiced.voice('heli700').made[0].part
    def share(turns, newtons):
        tip = turns * part.reach_m
        return 20.0 * math.log10(acoustics.tripped(sound.OUT * tip, part.chord_m, newtons, part.blade_m2, tip, laws.RHO))
    bare, borne = [share(turns, 0.0) for turns in (245.0, 122.0)], [share(turns, 63.0) for turns in (245.0, 122.0)]
    r.check('a bare head at half its speed has a smooth flow', bare[0] > -3.5 and bare[1] < -14.0, '%.1f dB governed, %.1f at half' % tuple(bare))
    r.check('... and one that bears its craft none', min(borne) > -1.5, '%.1f and %.1f dB' % tuple(borne))


def _loosened(voice, pose, seconds=1.5, seed=1):
    """(what is loose on the craft of `voice` alone, all else), as it is told, `pose(t)`."""
    tight = voice._replace(hubs=tuple(hub._replace(loose=sound_loose.Loose()) for hub in voice.hubs))
    rest = _heard(tight, pose, seconds, seed)
    return _heard(voice, pose, seconds, seed) - rest, rest


def test_what_is_loose_rattles(r):
    """A lead in the canopy strikes as the head's turns pass its own swing, a belt's slack strand as the tail's do: there, and not beside it; each flight has its
    own luck, the same luck the same bits; under a rotor that bears all of it is lost."""
    voice = voiced.voice('heli700')
    lone = [voice._replace(hubs=tuple(hub._replace(loose=hub.loose._replace(clicks=0.0, shakes=0.0, screw=0.0) if h == k else sound_loose.Loose())
                                      for h, hub in enumerate(voice.hubs))) for k in (0, 1)]
    turns = [math.tau * lone[0].hubs[0].loose.strand.hz * heli700.MAIN_GEAR, math.tau * lone[1].hubs[1].loose.strand.hz / heli700.TAIL_GEAR]
    def passes(craft, w, by):                                     # what shakes it, its turns from a tenth under `by` of `w` to a tenth over that
        return np.abs(_loosened(craft, lambda t: (0.15, 0.0, w * by * (0.9 + 0.08 * t), 0.0), 2.5)[0]).max()
    for name, craft, w in (('lead', lone[0], turns[0]), ("belt's slack strand", lone[1], turns[1])):
        there, beside = passes(craft, w, 1.0), passes(craft, w, 0.7)
        r.check('a %s strikes as what shakes it turns as often as it swings' % name, there > 0.0 and there > 30.0 * beside, '%.1e there, %.1e at 0.7 of it' % (there, beside))
    slack, taut = (np.abs(_loosened(lone[1], lambda _t, tail=pitch: (3.0, 0.0, GOVERNED, 0.3, tail), seed=3)[0]).max() for pitch in (1.0, 0.1))
    r.check('... and as the tail pulls it slack at once', slack > 0.0 and slack > 30.0 * taut, '%.1e at the whole pitch, %.1e in a hover' % (slack, taut))

    def starts(t):
        return 0.15, 0.0, GOVERNED * min(1.0, 0.15 + 0.25 * t), 0.0
    (one, _rest), (same, _), (other, _) = (_loosened(voice, starts, 3.0, seed) for seed in (1, 1, 7))
    r.check('the same with the same luck, another way with another', bool((one == same).all()) and np.abs(one - other).max() > 0.5 * np.abs(one).max(), '')
    flies = _loosened(voice, lambda _t: (3.0, 0.0, GOVERNED, 0.3))
    r.check('... and lost under a rotor that bears', _treble(flies[0]) < _treble(flies[1]) - 12.0, '%.1f dB under' % (_treble(flies[1]) - _treble(flies[0])))
    engine, _voice = told.heard_by('heli700')
    r.check('a flight has an engine of its own', engine is not None, '')


def test_a_belt_hangs_by_its_pull(r):
    """The 700's belt as its form has it: a strand's swing off its pull and its weight, slack where the tail's wheel pulls twice what it is held taut by."""
    belt, strand = loose.BELT_700, voiced.voice('heli700').hubs[1].loose.strand
    r.check('its strands have room in the boom, more to one another than to its wall', 0.004 < belt.rooms[0] < belt.rooms[1] < 0.025, '%.1f and %.1f mm' % tuple(1e3 * v for v in belt.rooms))
    r.check('it swings as a string does', math.isclose((2.0 * belt.free_m * strand.hz) ** 2 * belt.kg_m, belt.taut, rel_tol=1e-9), '%.1f Hz' % strand.hz)
    r.check('... and hangs slack on a pull twice its own', math.isclose(strand.slacks * 2.0 * belt.taut * belt.wheel_m, 1.0, rel_tol=1e-9),
            '%.2f N m at the tail' % (2.0 * belt.taut * belt.wheel_m))


def test_a_canopy_hums_by_the_wind(r):
    """A canopy hums a quarter of a wave high, loudest in the wind its scoops' holes shed as often in; a gust has a wind louder and higher at once."""
    voice = voiced.voice('heli700')
    _pa, _by, _hz, _hz_by, _chord, at = voice.hollow
    still = voice._replace(hollow=(0.0, *voice.hollow[1:]))
    def hums(m_s):
        flown = lambda _t: (6.0, 0.0, 0.0, 0.0, 0.0, m_s)       # noqa: E731 - its rotors still, the wind alone
        return _heard(voice, flown, 2.0) - _heard(still, flown, 2.0)
    best = hums(at)
    tone = float(np.fft.rfftfreq(len(best), 1.0 / sound.RATE)[np.abs(np.fft.rfft(best * np.hanning(len(best)))).argmax()])
    want = laws.C / (4.0 * tone)
    r.check('its hum is a quarter of a wave as long as it is', 0.40 < want < 0.60, '%.0f Hz, %.2f m' % (tone, want))
    r.check('... loudest for its loudness in the wind it sings best in', loose.sung(at, at) == 1.0 and loose.sung(0.5 * at, at) < 0.5 and loose.sung(2.0 * at, at) < 0.5, '%.0f m/s' % at)
    rod = still._replace(rods=((0.02, 0.6, 0.3),))
    blows = _heard(rod, lambda _t: (6.0, 0.0, 0.0, 0.0, 0.0, 20.0), 16.0)
    wide = 7200
    power = np.abs(np.fft.rfft(blows[:len(blows) // wide * wide].reshape(-1, wide) * np.hanning(wide), axis=1)) ** 2
    f = np.fft.rfftfreq(wide, 1.0 / sound.RATE)
    band = (f > 60.0) & (f < 1500.0)
    loud, high = np.log(power[:, band].sum(1)), np.log((power[:, band] * f[band]).sum(1) / power[:, band].sum(1))
    alike = float(np.corrcoef(loud, high)[0, 1])
    r.check('a gust has a wind louder and higher', alike > 0.0, '%.2f alike over %d stretches' % (alike, len(loud)))


def test_a_tip_grinds_where_it_reaches_the_ground(r):
    """A head that leans has its tips by the ground twice a turn: over it they are silent, in it they grind, as hard as they are deep, and once a blade."""
    voice = voiced.voice('heli700')
    hub = voice.hubs[0]
    def leant(deep):
        high = hub.radius * math.sin(LEANS) - hub.at[1] * math.cos(LEANS) - deep
        return _heard(voice, lambda _t: (high, LEANS, GOVERNED, 0.2))
    over, brushes, grinds = leant(-0.02), leant(0.003), leant(0.02)
    r.check('over the ground a tip is silent, in it it grinds', _treble(brushes) > _treble(over) + 1.0 and _treble(grinds) > _treble(over) + 7.0,
            '%.1f dB 2 cm over, %.1f 3 mm in, %.1f 2 cm in' % tuple(map(_treble, (over, brushes, grinds))))
    f = np.fft.fftfreq(len(grinds), 1.0 / sound.RATE)
    loud = np.abs(np.fft.ifft(np.where(f > 6000.0, 2.0 * np.fft.fft(grinds), 0.0))) ** 2
    passes = 2.0 * GOVERNED / heli700.MAIN_GEAR / math.tau
    turn = np.exp(-2j * math.pi * passes * np.arange(len(loud)) / sound.RATE)
    r.check('... twice a turn', 2.0 * abs(np.sum(loud * turn)) / loud.sum() > 0.6, '%.2f of it at %.0f a second' % (2.0 * abs(np.sum(loud * turn)) / loud.sum(), passes))


TESTS = [test_a_bare_blade_falls_still, test_what_is_loose_rattles, test_a_belt_hangs_by_its_pull, test_a_canopy_hums_by_the_wind,
         test_a_tip_grinds_where_it_reaches_the_ground]
