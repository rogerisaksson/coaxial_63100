"""What stands about a craft held to geometry and measurements: walls, ground, wind, trees, a head.

One source on `tools/sim/soundbench.py`'s motor, an ear that is not getting used to it, as tests/test_sound.py, whose kit this is."""
import functools
import math
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from coaxial.audio import acoustics, fields, laws, score, voiced
from tools.cores import sound
from tools.sim import soundbench as bench

#: So quiet an ear's gain leaves what it hears under the bound; the mean square an ear begins used to, and what its gain is over a pascal there
#: (sound.c's SD_USED, SD_QUIET, SD_OPENS).
LEVEL, USED = 0.01, 1.26e-5
GAIN = LEVEL / USED ** 0.25 * (1.0 + 4e-4 / USED) ** 0.15
#: What of the weather's wind and the trees such an ear is given, whatever it is used to (sound_field.c's SD_GROUND_GAIN).
HUSHED = 16.0 * LEVEL / GAIN
#: The wind a man has in a wind of so many m/s, and what of it is let through: by a root of it about this much (SD_BREEZE_M_S).
BREEZE_M_S = 3.0
#: An ear at a man's height that looks along z, its right hand x.
EAR = (0.0, 1.7, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0)
#: Nothing about a craft: its field, its trees' Pa and Hz, the wind, its Hz, its grains and a large one's knock.
NOTHING = (0.0,) * sound.ABOUT
#: So far off a hall's window half of what it rings with is heard, m (SD_WINDOW_M).
WINDOW_M = 0.7
#: What is heard is read from here on, s.
FROM_S = 0.5
#: Seven stands of trees recorded in a wind (archive.org's aporee_16970, 18873, 30123, 45007, 46235; pines, youtu.be/-_5njZSnbCQ and GXcTqPjpIAM), 2 to 8
#: kHz: how deep that swells from one 10 ms to the next within 4 s, a share of its mean; its fourth power over its square's, within a second.
STANDS_SWELL, STANDS_PEAK = (0.23, 0.61), (3.02, 3.44)
#: The two of pines' third octaves, dB of the loudest's, by how many times what their needles shed at: 470 and 662 Hz as the colour was fitted.
PINES = {0.6: (-6.5, -10.5), 0.85: (-2.1, -6.6), 1.2: (-0.6, -2.0), 1.7: (0.0, -0.1), 2.4: (-0.7, -1.8), 3.4: (-3.2, -7.0), 4.8: (-5.8, -13.2), 6.8: (-7.1, -12.0),
         9.6: (-9.0, -18.0)}
#: A fresh wind in the crowns, m/s; the 700's motor as it is let go, rad/s, how fast that slows and when it stands, s.
FRESH_M_S = 5.0
LET_GO_RAD_S, LET_GO_S, LET_GO_ENDS_S = 2334.0, 1.9, 8.4


def _field(*boxes, paved=(), trees=()):
    """One field of these on both a craft's."""
    return fields.around('heli700')._replace(fields=(sound.Field(boxes, None, paved, trees),))


def _heard(outdoors, place, seconds, *, ear=lambda _t: EAR, load=sound.Load(0.0, 0.0, 0.0), noises=(), about=NOTHING, floor=0.0, hub=None, cut_s=0.0, **air):
    """What an ear that goes as `ear(t)` hears of a craft that goes as `place(t)`, (its place, its speed): Pa, left and right a sample; from `cut_s` on over
    the other field, where one is told."""
    within = voiced.air()._replace(**{'floor': floor, 'rise': 0.0, 'fall': 0.0, 'level': LEVEL, 'bursts': 0.0, 'strays': 0.0, **air})
    engine = sound.engine([hub or bench.motor()[1]], within, voiced.BODY)
    assert engine is not None
    engine.within(outdoors=outdoors)
    out, told, each = [], 0, sound.BLOCK / sound.RATE
    for k in range(round(seconds / each)):
        if cut_s and k == round(cut_s / each):
            engine.cut()
            told, about = round(cut_s / bench.STATE_S) - 2, (1.0, *about[1:])
        while told * bench.STATE_S < k * each + bench.AHEAD_S:
            at, vel = place(told * bench.STATE_S)
            does = load(told * bench.STATE_S) if callable(load) else load
            engine.said(sound.alike(sound.about(sound.state(told * bench.STATE_S, at, vel, bench.STILL, (0.0,) * 3, [does], noises), about)))
            told += 1
        engine.block(k * each, (k + 1) * each, sound.alike(ear(k * each)), sound.alike(ear((k + 1) * each)))
        out.append(np.array(engine.out, float))
    x = np.concatenate(out).reshape(-1, 2)[round(FROM_S * sound.RATE):]
    return x / np.sqrt(1.0 - x * x) / GAIN


def _still(x, y, z):
    return lambda _t: ((x, y, z), (0.0,) * 3)


def _rode(m_s):
    """An ear that rides along z at `m_s`."""
    return lambda t: (0.0, 1.7, m_s * t, *EAR[3:8], m_s)


def _soughs(m_s):
    """What is about a craft where the wind in the crowns goes `m_s`: the field's trees, nothing else."""
    return 0.0, acoustics.needles_pa(m_s, laws.RHO, laws.C), acoustics.needles_hz(m_s), 0.0, 0.0, 60.0, 0.0, 0.0


def _rustle(x):
    """How deep the pressure `x` swells from 2 to 8 kHz and how it peaks there, as STANDS_SWELL and STANDS_PEAK were read."""
    f = np.fft.rfftfreq(len(x), 1.0 / sound.RATE)
    y = np.fft.irfft(np.where((f > 2000.0) & (f < 8000.0), np.fft.rfft(x), 0.0), len(x))
    second, each, long = round(sound.RATE), round(0.01 * sound.RATE), round(4.0 / 0.01)
    power = (y[:len(y) // each * each].reshape(-1, each) ** 2).mean(axis=1)
    spans = power[:len(power) // long * long].reshape(-1, long)
    seconds = y[:len(y) // second * second].reshape(-1, second)
    return float(np.median(spans.std(axis=1) / spans.mean(axis=1))), float(np.median((seconds ** 4).mean(axis=1) / (seconds ** 2).mean(axis=1) ** 2))


def _third(x, hz):
    """How loud the third octave about `hz` is, dB."""
    f, p = bench.spectrum(x)
    return acoustics.level(math.sqrt(p[(f >= hz * 2.0 ** (-1.0 / 6.0)) & (f < hz * 2.0 ** (1.0 / 6.0))].sum() * f[1]))


def test_a_wall_gives_a_sound_back(r):
    """Off a wall a craft is heard again, as late and as much softer as that way is longer; flown at the wall it goes from the ear a tone lower, and
    comes back off it a tone higher. A house between them leaves the bass by 6 dB less and takes the treble."""
    hiss, wall = ((1.0, 500.0),), (0.0, 30.0, 45.0, 60.0, 15.0)
    x = _heard(_field(wall), _still(0.0, 3.0, 20.0), 3.0, noises=hiss)[:, 0]
    whole = np.fft.irfft(np.abs(np.fft.rfft(x, 2 * len(x))) ** 2)[:len(x)]
    straight, back = math.hypot(20.0, 1.3), math.hypot(40.0, 1.3)
    late, softer = (back - straight) / laws.C * sound.RATE, acoustics.WALL * straight / back
    lag = 1000 + int(np.argmax(whole[1000:6000]))
    r.check('it comes back off a wall as late as its way is long', abs(lag - late) < 4.0, '%d samples, %.1f by the way' % (lag, late))
    r.check('... and as much softer', abs(whole[lag] / whole[0] * (1.0 + softer * softer) / softer - 1.0) < 0.12,
            '%.3f of it, %.3f by the way' % (whole[lag] / whole[0], softer / (1.0 + softer * softer)))
    of, hub = bench.motor()
    tone, fast = sound.Load(1000.0 * math.tau / (2.0 * of.pairs), 0.0, 0.0, tones=(0.3,)), 20.0
    y = _heard(_field(wall), lambda t: ((0.0, 1.7, 5.0 + fast * t), (0.0, 0.0, fast)), 1.1, load=tone, hub=hub)[:, 0]
    want = [1000.0 / (1.0 + fast / laws.C), 1000.0 / (1.0 - fast / laws.C)]
    lines = [bench.line_db(y, hz, 25.0)[1] for hz in want]
    r.check('flown at the wall it is heard lower, and off it higher', all(abs(a - b) < 3.0 for a, b in zip(lines, want)),
            '%.0f and %.0f Hz of 1000, %.0f and %.0f by its speed' % (*lines, *want))
    shut = _heard(_field((0.0, 6.0, 10.0, 8.0, 2.0)), _still(0.0, 1.7, 20.0), 3.0, noises=hiss)[:, 0]
    free = _heard(_field(), _still(0.0, 1.7, 20.0), 3.0, noises=hiss)[:, 0]
    off = [_third(shut, hz) - _third(free, hz) for hz in (100.0, 2000.0)]
    r.check('a house in the way leaves the bass and takes the treble', -8.5 < off[0] < -4.5 and -30.0 < off[1] < -18.0, '%+.1f dB at 100 Hz, %+.1f at 2 kHz' % tuple(off))
    edge = [_third(_heard(_field((side, 6.0, 10.0, 8.0, 2.0)), _still(0.0, 1.7, 20.0), 1.5, noises=hiss)[:, 0], 2000.0) for side in (8.1, 7.5, 7.0, 6.0)]
    r.check('... little by little as it comes behind its corner', all(1.0 < a - b < 9.0 for a, b in zip(edge, edge[1:])), ' '.join('%.1f' % v for v in edge) + ' dB')


def test_a_sound_stands_under_a_low_belly(r):
    """Between a low belly and what is paved a sound goes to and fro and stands: a tone where that round is a wave long, by the height; none six
    times as high, nor over grass. What comes off pavement has its treble, off grass little."""
    hiss, all_over = ((1.0, 1200.0),), ((0.0, 0.0, 0.0, 60.0, 60.0),)
    broad, down = fields.BELLY['heli700']
    for up, least, most in ((0.2, 2.5, 11.0), (1.2, -0.6, 0.6)):
        stands = 0.5 * laws.C / (up - down)
        x, y = (_heard(_field(paved=all_over)._replace(belly=(wide, down)), _still(0.0, up, 9.0), 4.0, noises=hiss)[:, 0] for wide in (broad, 1e-3))
        more = _third(x, 1.1 * stands) - _third(y, 1.1 * stands)        # a belly gives a long wave back a little late
        r.check('a belly %.1f m up: its tone at %.0f Hz' % (up, stands), least < more < most, '%+.1f dB' % more)
    x, y = (_heard(_field(paved=paved), _still(0.0, 3.0, 6.0), 4.0, noises=hiss, floor=sound.FLOOR)[:, 0] for paved in (all_over, ()))
    # the straight way and the floor's beat against each other: over whole beats their powers add
    f, p = bench.spectrum(x)
    _f, q = bench.spectrum(y)
    more = 10.0 * math.log10(p[(f > 3000.0) & (f < 6000.0)].sum() / q[(f > 3000.0) & (f < 6000.0)].sum())
    straight, off = math.hypot(6.0, 1.3), math.hypot(6.0, 4.7)
    want = 10.0 * math.log10(1.0 + (acoustics.PAVED * straight / off) ** 2)
    r.check('what is paved gives the treble back', 0.5 * want < more < want + 0.3, '%+.2f dB from 3 to 6 kHz, %+.2f were it all' % (more, want))


def test_the_wind_is_heard(r):
    """A wind at an ear is as loud as was measured there, by its speed's power, more in the head's lee; one's own way's by as much less as a basket
    takes."""
    def blown(x, z, ear=lambda _t: EAR):
        return _heard(_field(), _still(0.0, 50.0, 400.0), 24.0, about=(0.0, 0.0, 0.0, x, z, 0.0, 0.0, 0.0), ear=ear, bursts=acoustics.BURSTS)
    # a man has a wind by a root of it: to have so much there is to blow that much' square
    blows = acoustics.EAR_M_S ** 2 / BREEZE_M_S
    faces, aside, rides = (x / HUSHED for x in (blown(0.0, -blows), blown(blows, 0.0), blown(0.0, 0.0, _rode(9.4))))
    loud = bench.level_db(faces[:, 0])
    # the bass under SD_LEAST_HZ is let go, and what the second pole takes: of a wind that is as loud to 150 Hz, half
    r.check('a wind an ear faces is as loud as it was measured', -5.5 < loud + acoustics.CAP_DB - acoustics.EAR_DB < -1.0,
            '%.1f dB over 60 Hz under foam, %.1f measured bare' % (loud, acoustics.EAR_DB))
    lee = bench.level_db(aside[:, 1]) - bench.level_db(aside[:, 0])
    r.check('... 8 dB more in the head\'s lee', abs(lee - 7.6) < 2.0, '%+.1f dB' % lee)
    less = loud - bench.level_db(rides[:, 0])
    r.check("... its own way's by a basket's less", abs(less - acoustics.BASKET_DB) < 2.0, '%.1f dB' % less)


def test_the_trees_sough(r):
    """A conifer's needles shed as rods do: as loud as such a crown was measured, in the colour and as evenly as stands recorded - in patches that hung
    still and let go they crackled -, louder and higher the harder it blows."""
    def crown(m_s, seconds=16.0):
        x = _heard(_field(trees=((0.0, 1.7, 10.0, 1.0),)), _still(0.0, 50.0, 400.0), seconds, bursts=acoustics.BURSTS, about=_soughs(m_s))
        return x[round(2.0 * sound.RATE):, 0] / HUSHED        # what stands about comes over in a second and a half
    with ThreadPoolExecutor(2) as pool:
        x, less = pool.map(crown, (FRESH_M_S, 0.5 * FRESH_M_S))
    ahead = 1.05 + 0.95 * math.cos(1.2 * 0.5 * math.pi)       # what a head's shadow leaves of the treble that comes from before it
    want = acoustics.level(acoustics.needles_pa(FRESH_M_S, laws.RHO, laws.C)) - 20.0 + 20.0 * math.log10(0.1 + 0.9 * ahead)
    r.check('a cubic metre of a crown ten metres off soughs as measured', abs(bench.level_db(x) - want) < 2.5, '%.1f dB, %.1f by its power' % (bench.level_db(x), want))
    thirds = np.array([_third(x, k * acoustics.needles_hz(FRESH_M_S)) for k in PINES])
    off = [float((thirds - db - (thirds - db).mean()).std()) for db in zip(*PINES.values())]
    r.check("... in the colour of recorded pines", max(off) < 2.5, ' and '.join('%.1f' % v for v in off) + ' dB rms off either')
    deep, peaks = _rustle(x)
    r.check('... as evenly', STANDS_SWELL[0] < deep < STANDS_SWELL[1] and 2.9 < peaks < STANDS_PEAK[1], 'swells by %.2f, peaks %.2f' % (deep, peaks))
    middles = [float(np.exp((p * np.log(np.maximum(f, 1.0))).sum() / p.sum())) for f, p in map(bench.spectrum, (less, x))]
    r.check('... and twice the wind has it 12 dB louder and an octave higher', abs(bench.level_db(x) - bench.level_db(less) - 12.04) < 1.5
            and 0.7 < math.log2(middles[1] / middles[0]) < 1.1, '%+.1f dB, %.0f to %.0f Hz' % (bench.level_db(x) - bench.level_db(less), *middles))


def test_a_quiet_ground_stays_as_it_is(r):
    """What stands about is as loud whatever flies there: as an ear opened up for a craft that went, the wind rose by 13 dB. And a rotor let go falls away
    and nothing of it grows: what its blades displace, rounded and differenced twice, came up by 25 as it slowed."""
    usual = voiced.air()
    x = _heard(_field(trees=((0.0, 1.7, 5.0, 1.0),)), _still(0.0, 1.7, 4.0), 12.0, about=_soughs(FRESH_M_S), rise=usual.rise, fall=usual.fall,
               load=lambda t: sound.Load(205.0, 0.0, 0.0, tones=(2.0 * (t < 5.0),)))[:, 0]
    trees = [bench.level_db(x[round((a - FROM_S) * sound.RATE):round((b - FROM_S) * sound.RATE)], 3000.0) for a, b in ((2.0, 5.0), (6.5, 12.0))]
    r.check('a loud craft goes, and the trees stay as loud', abs(trees[1] - trees[0]) < 1.0, '%.1f dB with it, %.1f without' % tuple(trees))
    bare, wooded = (_field(trees=trees).fields[0] for trees in ((), ((0.0, 1.7, 5.0, 1.0),)))
    x = _heard(_field()._replace(fields=(bare, wooded)), _still(0.0, 50.0, 400.0), 7.0, about=_soughs(FRESH_M_S), cut_s=3.0)[:, 0]
    comes = [bench.level_db(x[round((a - FROM_S) * sound.RATE):round((b - FROM_S) * sound.RATE)], 1000.0) for a, b in ((3.1, 3.3), (5.0, 7.0))]
    r.check('... and after a cut come over slowly', 12.0 < comes[1] - comes[0] < 24.0, '%.0f dB under it a fifth of a second on' % (comes[1] - comes[0]))
    voice = voiced.voice('heli700')
    engine = voiced.engine(voice.hubs)
    assert engine is not None
    ear, out, told = sound.alike([-6.0, 1.7, -6.0, math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0, 0.0, 0.0]), [], 0
    for k in range(900):
        while told * bench.STATE_S < 0.01 * k + bench.AHEAD_S:
            t = told * bench.STATE_S
            turns = LET_GO_RAD_S * math.exp(-t / LET_GO_S) * (t < LET_GO_ENDS_S)
            engine.said(sound.alike(voice.row([t, 0.0, 0.0, 0.15, 0.0, *(0.0,) * 3, *bench.STILL, *(0.0,) * 3, *(0.0,) * 4, 0.0, turns, *(0.0,) * 7, *bench.ALONE])))
            told += 1
        engine.block(0.01 * k, 0.01 * (k + 1), ear, ear)
        out.append(np.array(engine.out, float))
    x = np.concatenate(out).reshape(-1, 2)[:, 0]
    half = round(0.5 * sound.RATE)
    loud = [bench.level_db(x[k:k + half], 4000.0) for k in range(half, len(x) - half + 1, half)]
    grows = max(b - min(loud[:k + 1]) for k, b in enumerate(loud))
    r.check('a rotor let go falls away, and nothing of it grows', grows < 1.5 and loud[0] - loud[-1] > 40.0,
            'its treble a half second: ' + ' '.join('%.0f' % v for v in loud) + ' dB, up by %.1f at the most' % grows)


def test_grains_knock_in_low_blades(r):
    """A rotor that stands low over bare ground has its wash's grains in its blades: as many knocks a second as are told, few of them loud; more the
    lower it is, hardly any on grass, none high up or in a slow wash."""
    many, large = 300.0, 1.0
    x = _heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, many, large))[:, 0]
    # a knock's crest at a metre is by its size's fourth power: those over a tenth are the largest 44 in a hundred
    top = np.abs(x) * 5.0
    apart = round(0.001 * sound.RATE)
    crests = [k for k in np.flatnonzero(top > 0.1) if top[k] == top[max(0, k - apart):k + apart].max()]
    a_second, want = len(crests) / (len(x) / sound.RATE), many * (1.0 - 0.1 ** 0.25)
    r.check('as many knock as are told', 0.6 * want < a_second < 1.2 * want, '%.0f a second over a tenth of a large one\'s, %.0f by their sizes' % (a_second, want))
    r.check('... few of them loud', np.percentile(top, 50.0) < 0.02 * top.max(), 'the crest %.2f Pa a metre off' % top.max())
    over = [acoustics.grains(5.0, up, 0.75, 1.0) for up in (0.05, 0.35, 1.5)]
    r.check('more the lower the disc, none in a slow wash', over[0] > 1.5 * over[1] > 30.0 and over[2] < 1.0 and acoustics.grains(2.0, 0.05, 0.75, 1.0) == 0.0,
            ' '.join('%.0f' % v for v in over))
    voice = voiced.voice('heli700')
    flown = score.Score(fields.outdoors('heli700', voiced.engine(voice.hubs)), voice)
    x, z = fields.airfield.PADS[0][:2]
    bare, grass = (flown.voiced(sound.alike(voice.told(_hung(at, 0.1))))[-2] for at in ((x, z), (x + 6.0, z - 9.0)))
    r.check('a pad has them, grass a few', bare > 50.0 and grass < 0.3 * bare, '%.0f and %.0f a second' % (bare, grass))


def _hung(at, up, speed=2330.0, pitch=0.6):
    """A state of the 700 hung still over `at`, `up` m (`told`'s row)."""
    return [0.0, 0.0, at[0], up, at[1], 0.0, 0.0, 0.0, *bench.STILL, 0.0, 0.0, 0.0, pitch, 0.0, 0.0, 0.2, 0.0, speed, 40.0, *[0.0] * 6, *[0.0] * 4]


def test_a_head_comes_round_after_its_eyes(r):
    """A view turned at once is heard turned as a head turns, a fifth of a second after its eyes: till then what was ahead is still there."""
    voice, sides = voiced.voice('heli700'), []
    engine = voiced.engine(voice.hubs)
    assert engine is not None
    played = score.Score(engine, voice)
    n = k = 0
    for block in range(300):
        now = block * score.BLOCK_S
        while n * bench.STATE_S < now + 0.25:
            played.state(0.0, sound.alike(voice.told([n * bench.STATE_S, *_hung((0.0, 12.0), 6.0)[1:]])))
            n += 1
        while k / 30.0 <= now:
            played.frame([k / 30.0, k / 30.0, 0.0, 0.0, 1.7, 0.0, *((1.0, 0.0, 0.0) if k < 60 else (0.0, 0.0, 1.0))])
            k += 1
        played.block(now + 0.03, True, 0.03)
        x = np.array(engine.out, float).reshape(-1, 2)
        sides.append((np.diff(x, axis=0) ** 2).sum(axis=0))      # the treble, that a head shades
    turned = [10.0 * math.log10(b / a) for a, b in (np.sum(sides[at:at + 6], axis=0) for at in (185, 205, 290))]
    share = turned[1] / turned[2]
    r.check('what was ahead is at its side when the head has come round', abs(turned[0]) < 1.0 and turned[2] > 4.0 and 0.05 < share < 0.75,
            '%+.1f dB before, %+.1f a twentieth of a second after, %+.1f a second after' % tuple(turned))


def test_a_blade_swings_as_a_fork(r):
    """A blade struck by uneven air twists to and fro at its own beat, a fork's, and gives way at its bends: on the rotor's axis its load is louder about
    the one and softer about the others than a stiff blade's. Stalled it flutters there of itself, and rings out when it bears again. A noise's bursts
    swing it, and leave it as loud."""
    voice = voiced.voice('heli700')
    head = voice.hubs[0]._replace(uneven=0.0, behind=(1.0, 0.0))
    turns, (still, _sways, _gives, _meets, twists, _yields) = 36.7, head.forks
    bend = math.hypot(6.267 * still, math.sqrt(6.5) * turns)
    load = sound.Load(turns * math.tau, 100.0, 3.0, gust=0.3, gusts=60.0)
    mine, stiff = (np.concatenate([bench.Rig([hub], 40.0, bench.ON_AXIS_DEG, seed=seed).recorded(lambda _t: bench.Told([load]), 8.0)[24000:] for seed in (1, 2, 3)])
                   for hub in (head, head._replace(forks=(0.0,) * 6)))
    rings = math.hypot(twists, turns)
    more = [bench.line_db(mine, hz, wide)[0] - bench.line_db(stiff, hz, wide)[0] for hz, wide in ((rings, 6.0), (bend, 8.0))]
    r.check('it rings at its twist, %.0f Hz, and gives way at its bend, %.0f' % (rings, bend), more[0] > 3.0 and more[1] < -1.5, '%+.1f and %+.1f dB' % tuple(more))
    held = load._replace(gust=0.02)
    x = bench.Rig([head], 40.0, bench.ON_AXIS_DEG).recorded(lambda t: bench.Told([held._replace(stall=float(1.0 < t < 2.0))]), 3.0)
    each = [bench.line_db(x[round(a * sound.RATE):round(b * sound.RATE)], rings, 25.0)[0] for a, b in ((0.5, 0.95), (1.4, 1.9), (2.13, 2.26), (2.4, 2.9))]
    r.check('stalled it flutters, and rings out when it bears again', each[1] > each[0] + 12.0 and each[2] < each[1] - 6.0 and each[3] < each[0] + 4.0,
            '%.0f dB before, %.0f stalled, %.0f a tenth of a second after, %.0f then' % tuple(each))
    even, burst = (_heard(_field(), _still(0.0, 50.0, 30.0), 12.0, noises=((1.0, 2000.0),), bursts=bursts)[:, 0] for bursts in (0.0, acoustics.BURSTS))
    n = round(0.02 * sound.RATE)
    swing = [float(np.std(np.log((x[:len(x) // n * n].reshape(-1, n) ** 2).mean(axis=1)))) for x in (even, burst)]
    r.check('a noise swells and dies in bursts, and is as loud', swing[1] > 2.0 * swing[0] and abs(bench.level_db(burst) - bench.level_db(even)) < 1.5,
            'its power\'s logarithm strays %.2f, an even one\'s %.2f; %+.1f dB' % (swing[1], swing[0], bench.level_db(burst) - bench.level_db(even)))


@functools.cache
def _hall():
    """The course's hall: its room, its middle and how deep it is, half."""
    x, _up, z, _wide, _none, deep = sound.Field(hall=fields.around('heli700').fields[1].hall).laid()[sound.BOXES * sound.OF_BOX:][:sound.OF_BOX]
    return fields.hall(), (x, z), deep


def test_a_hall_rings_as_it_is_flown_through(r):
    """In the course's hall a craft is as loud all about as its boards and its windows leave it; outside, as much as a window lets out; out in the open
    not at all."""
    room, (x, z), deep = _hall()
    outdoors, hiss, inside = fields.around('heli700'), ((1.0, 1000.0),), (1.0,) + NOTHING[1:]
    def heard(at, ear):
        engine = voiced.engine([bench.motor()[1]], voiced.air()._replace(floor=0.0, rise=0.0, fall=0.0, level=LEVEL, bursts=0.0, strays=0.0))
        assert engine is not None
        engine.within(room=room, outdoors=outdoors._replace(fields=tuple(f._replace(boxes=(), trees=()) for f in outdoors.fields)))
        out = []

        def row(t):
            still = sound.state(t, at, (0.0,) * 3, bench.STILL, (0.0,) * 3, [sound.Load(0.0, 0.0, 0.0)], hiss)
            return sound.alike(sound.about(still, inside))
        for n in range(20):
            engine.said(row(n * 0.02))
        for k in range(300):
            engine.said(row(0.4 + k * 0.01))
            engine.block(0.2 + k * 0.01, 0.21 + k * 0.01, ear, ear)
            out.append(np.array(engine.out, float))
        y = np.concatenate(out).reshape(-1, 2)[96000:, 0]
        return float(np.sqrt(np.mean((y / np.sqrt(1.0 - y * y) / GAIN) ** 2)))
    middle, near = (x, 2.5, z), (x - 3.0, 1.7, z - 3.0, *EAR[3:])
    alone = 1.0 / math.dist(middle, near[:3])
    got, want = heard(middle, near), math.hypot(alone, room.loud)
    r.check('in the hall it is as loud as its boards leave it', abs(20.0 * math.log10(got / want)) < 2.0, '%.2f Pa, %.2f by its boards' % (got, want))
    for off in (1.0, 5.0, 25.0):                              # a window is so much of the ball round what is before it
        far = (x, 1.7, z - deep - off, *EAR[3:])
        got, want = heard(middle, far), math.hypot(1.0 / math.dist(middle, far[:3]), room.loud / (1.0 + off / WINDOW_M))
        r.check('... %.0f m outside its window as much as that lets out' % off, abs(20.0 * math.log10(got / want)) < 1.5, '%.3f Pa, %.3f by its size' % (got, want))
    got = heard((x, 2.5, z - 60.0), far) * math.dist((x, 2.5, z - 60.0), far[:3])
    r.check('... and out in the open none', 0.88 < got < 1.03, '%.3f of what comes straight' % got)


TESTS = [test_a_wall_gives_a_sound_back, test_a_sound_stands_under_a_low_belly, test_the_wind_is_heard, test_the_trees_sough,
         test_a_quiet_ground_stays_as_it_is, test_grains_knock_in_low_blades,
         test_a_head_comes_round_after_its_eyes, test_a_blade_swings_as_a_fork, test_a_hall_rings_as_it_is_flown_through]
