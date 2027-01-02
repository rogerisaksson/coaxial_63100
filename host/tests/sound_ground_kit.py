"""What of a craft bears on the ground, slides on it and falls there: as told, and as heard."""
import math

import numpy as np

from sound_field_kit import _field, _heard, _still, bench
from coaxial.audio import fields, rolling, score, scrub, told as flown, voiced
from machine.aircraft import touched
from tools.cores import sound

#: A craft's slide told, m/s, how long it takes to stand first, s, how near its weight and its rubbing it is told, a share; a drop, m; how far under what it is in the air a sound is none, a share of it.
SLIDES_M_S, STANDS_S, NEAR, DROP_M, NONE = 3.0, 0.5, 0.1, 0.05, 1e-6
#: A film's samples a second.
FILM_HZ = 48000
#: How much a filmed slide's loudness spreads from a millisecond to the next, over its mean (youtube.com/shorts/igguL-NB6Q0), and how near ours is; a millisecond's samples.
FILMED, EVEN, MILLI = 0.50, 0.15, round(0.001 * FILM_HZ)
#: How much higher a slide at 3 m/s is than one that is all but still, the least and the most.
SINKS = (1.4, 2.4)
#: A 3D aeroplane filmed as it lands on asphalt (youtu.be/lJwqfUc8ZGE, 8.3 s): its octaves under the loudest, dB, by Hz, and how near ours come on the whole.
ROLLED_DB, ROLLED_NEAR_DB = {250: -3, 500: 0, 1000: 0, 2000: -6, 4000: -6, 8000: -3}, 4.0
#: A plane's two wheels told, at a landing's speed and at half of it, m/s, what they bear, N; how much their loudness sways at their own turns, a share, as three filmed ones' does, and how much more than at any other Hz.
ON_WHEELS, ROLLED_M_S, BEARS_N, SWAYS, STANDS_OUT = -3.0, (9.0, 4.5), 20.0, (0.07, 0.2), 1.5
#: How alike two bands of it are from a millisecond to the next where each stone strikes its whole body, and those of a slide, whose tops strike each their own; those bands, Hz; so many ms a slow swell.
TOGETHER, APART, BODY_HZ, SLOW = 0.08, 0.05, ((700.0, 1200.0), (5000.0, 9000.0)), 15
#: How fast a craft is put down softly and hard, m/s.
LAID, DROPPED = 0.2, 2.0
#: The drum's beat, rad/s.
BEAT_RAD_S = 100.0


def _stood():
    """The quad's sky with that on its skids, still."""
    from machine.aircraft import quad
    sky = quad.Sky()
    for _ in range(round(STANDS_S / 0.02)):
        sky.step((0.0,) * 4, 0.02)
    return sky, quad


def test_what_bears_on_the_ground_is_told(r):
    """The quad on its skids bears its weight and rubs nothing."""
    sky, quad = _stood()
    weight = quad.MASS_KG * quad.GRAVITY
    watt, _slides, newton, fell, _skin = sky.state()['touched']
    r.check('standing, it bears its weight and rubs nothing', abs(newton / weight - 1.0) < NEAR and watt == 0.0 and fell < NEAR, '%.1f N of %.1f, %.2f W' % (newton, weight, watt))
    holds = float(sky.data.contact.friction[0][0])
    sky.data.qvel[0] = SLIDES_M_S
    sky.bore.clear()                                                   # no flight's speed leaps so: read anew from here
    sky.step((0.0,) * 4, 0.02)
    watt, slides, newton, _fell, _skin = sky.state()['touched']
    r.check('slid, its friction takes its hold by its speed', abs(watt / (holds * newton * slides) - 1.0) < NEAR and 0.8 * SLIDES_M_S < slides <= SLIDES_M_S,
            '%.1f W at %.1f m/s under %.1f N' % (watt, slides, newton))
    sky.reset()
    sky.data.qpos[1] += DROP_M
    seen = []
    for _ in range(12):
        sky.step((0.0,) * 4, 0.02)
        seen.append(sky.state()['touched'])
    want = math.sqrt(2.0 * quad.GRAVITY * DROP_M)
    r.check('dropped, it falls on the ground as fast as that takes, and bears nothing on its way', seen[0] == touched.NOTHING and abs(max(row[3] for row in seen) / want - 1.0) < NEAR,
            '%.2f m/s, %.2f by its drop' % (max(row[3] for row in seen), want))


def test_what_slides_meets_the_tops(r):
    """The law's own: a sharp top each TOPS_M, each as hard as what it takes."""
    (many, loud), (often, same) = scrub.scrubbed(20.0, 5.0), scrub.scrubbed(40.0, 10.0)
    r.check('a sharp top each %.0f mm, as hard whatever its speed' % (1e3 * scrub.TOPS_M), abs(many * scrub.TOPS_M - 5.0) < 1e-9 and often == 2.0 * many and abs(same / loud - 1.0) < 1e-9,
            '%.0f and %.0f a second, %.2f Pa' % (many, often, loud))
    r.check('... and little of it on grass', scrub.scrubbed(20.0, 5.0, hard=0.0)[1] == scrub.TURF * loud and scrub.fallen(1.0, 0.0) == scrub.TURF * scrub.fallen(1.0))
    r.check('... and what bears more lies on more of them, each as much less', scrub.scrubbed(20.0, 5.0, 4.0 * scrub.BEARS) == (4.0 * many, 0.5 * loud), '%.0f N a top' % scrub.BEARS)
    held = [scrub.drums(3.0, 1.0, lift, 9.8 - lift, BEAT_RAD_S) for lift in (1.0, 4.0, 9.0)] + [scrub.drums(3.0, 1.0, 9.8, 0.0, BEAT_RAD_S)]
    r.check('a wing drums as its lift nears what it holds up, and not once that flies', held[0] == 0.0 < held[1] < held[2] and held[3] == 0.0, ['%.3f' % v for v in held])


def test_a_touch_is_heard(r):
    """What slides on the ground is heard, twice as hard a knock twice as loud; a fall is heard once."""
    many = 600.0
    quiet, slid, harder, fell = (_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0,) * 10 + told_)[:, 0] for told_ in (
        (0.0, 0.0, 0.0), (many, 0.05, 0.0, 0.0, 1.0, 1.0), (many, 0.1, 0.0, 0.0, 1.0, 1.0), (0.0, 0.0, 0.3)))
    loud = [float(np.sqrt((x ** 2).mean())) for x in (quiet, slid, harder, fell)]
    r.check('a slide is heard by how hard it is, nothing is not', loud[0] <= NONE * loud[1] and abs(loud[2] / loud[1] - 2.0) < NEAR, '%.2f times as loud for twice as hard' % (loud[2] / loud[1]))
    r.check('... and a fall', loud[3] > NONE and np.abs(fell).max() > 3.0 * loud[3], 'its crest %.1f times its mean' % (np.abs(fell).max() / loud[3]))



def _on_film(x):
    """`x` as a film has it, nothing over half its own samples a second."""
    few = round(len(x) * FILM_HZ / sound.RATE)
    return np.fft.irfft(np.fft.rfft(x)[:few // 2 + 1], few) * few / len(x)


def test_a_slide_is_as_even_as_one_filmed(r):
    """A 700 on its skids at 1 m/s hisses."""
    newton, slides, skin = 6.0 * 9.81, 1.0, 1.0
    many, loud = scrub.scrubbed(0.35 * newton * slides, slides, newton)
    heard = np.diff(_on_film(np.asarray(_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0,) * 10 + (many, loud, 0.0, 0.0, slides, skin))[:, 0], float)))
    each = np.sqrt((heard[:len(heard) // MILLI * MILLI].reshape(-1, MILLI) ** 2).mean(1))
    spread = float(each.std() / each.mean())
    r.check('a slide is as even as one filmed', abs(spread - FILMED) < EVEN, '%.2f of its mean, %.2f filmed' % (spread, FILMED))


def _gone_over(slides, skin=1.0, newton=6.0 * 9.81, hub=None):
    """What goes over the ground at `slides` m/s, its `skin` a 700's skids', an edge's or wheels', of a plane or of `hub`."""
    many, loud = scrub.scrubbed(0.35 * newton * slides, slides, newton)
    return np.asarray(_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, hub=hub or _plane(), about=(0.0,) * 10 + (many, loud, 0.0, 0.0, slides, skin))[:, 0], float)


def _plane(larger=1.0, wider=1.0, **how):
    """A plane's hub on its gear, that as drawn or `how` else."""
    from machine.aircraft.aerobat import airframe
    return bench.motor()[1]._replace(gear=rolling.geared(tuple((larger * radius, wider * wide, bears) for radius, wide, bears in airframe.GEAR), BEARS_N, **how))


def _parted(heard):
    """(The power, the Hz) of it."""
    return np.abs(np.fft.rfft(heard * np.hanning(len(heard)))) ** 2, np.fft.rfftfreq(len(heard), 1.0 / sound.RATE)


def _bright_db(heard):
    """How loud what is over 5 kHz of it is beside its body's own, 300 to 1100 Hz, dB."""
    power, hz = _parted(heard)
    return 10.0 * math.log10(float(power[(hz > 5000.0) & (hz < 12000.0)].sum() / power[(hz > 300.0) & (hz < 1100.0)].sum()))


def _middle_hz(slides, skin=1.0):
    """The pitch half of what slides at `slides` m/s sounds with is under, Hz."""
    power, hz = _parted(_gone_over(slides, skin))
    return float(hz[np.searchsorted(np.cumsum(power), 0.5 * power.sum())])


def _swells(heard, band):
    """How loud the `band` of it is each millisecond, over its mean."""
    lines, hz = np.fft.rfft(heard), np.fft.rfftfreq(len(heard), 1.0 / sound.RATE)
    each = round(0.001 * sound.RATE)
    loud = np.sqrt((np.fft.irfft(lines * ((hz >= band[0]) & (hz < band[1])), len(heard))[:len(heard) // each * each].reshape(-1, each) ** 2).mean(1))
    return loud / loud.mean() - 1.0


def _quick(swells):
    """Those with no slow one."""
    return swells - np.convolve(swells, np.ones(SLOW) / SLOW, 'same')


def test_a_slide_sinks_in_pitch_as_it_slows(r):
    """The tops of the ground come and go under a skid by its speed."""
    fast, slow = _middle_hz(3.0), _middle_hz(0.3)
    r.check('a slide sinks in pitch as it slows', SINKS[0] < fast / slow < SINKS[1], '%.0f Hz at 3 m/s, %.0f at 0.3' % (fast, slow))



def test_a_wheel_rolls_and_an_edge_scrapes(r):
    """The aerobat's wheels rumble and its tail's thin edges scrape, neither as a helicopter's skids drag."""
    from machine.aircraft.aerobat import airframe, sky as plane
    sky = plane.Sky()
    skins = {sky.model.geom(g).name: sky.bore.skins[g] for g in sky.bore.rubs}
    wheels = {name: -skins.pop(name) for name in sorted(skins) if name.startswith('skid')}
    r.check('its wheels are told a bit each, its tail as an edge', wheels == airframe.GEAR_BITS and set(skins.values()) == {touched.SCRAPES[1]}, (wheels, skins))
    skid, wheel, edge = (_middle_hz(3.0, skin) for skin in (touched.DRAGS[1], ON_WHEELS, touched.SCRAPES[1]))
    r.check('... a wheel rolls low, an edge scrapes high', wheel < skid < edge, '%.0f, %.0f and %.0f Hz' % (wheel, skid, edge))


def test_a_wheel_rolls_as_a_filmed_one(r):
    """The aerobat's wheels beside a like one's that lands on asphalt."""
    power, hz = _parted(_gone_over(ROLLED_M_S[0], ON_WHEELS, BEARS_N))
    loud = np.array([10.0 * math.log10(float(power[(hz >= c / math.sqrt(2.0)) & (hz < c * math.sqrt(2.0))].sum())) for c in ROLLED_DB])
    off = loud - np.array(list(ROLLED_DB.values()), float)
    off -= off.mean()
    r.check('a wheel rolls as bright as a filmed one', float(np.abs(off).mean()) < ROLLED_NEAR_DB, ', '.join('%d Hz %+.0f dB' % row for row in zip(ROLLED_DB, off)))


def test_a_wheel_goes_round(r):
    """What tells a roll from noise: it sways as the wheel turns, slower as that slows, and each stone is its whole body's."""
    told = []
    for speed in ROLLED_M_S:
        heard = _gone_over(speed, ON_WHEELS, BEARS_N)
        swells = _swells(heard, (500.0, 9000.0))
        sways, often = 2.0 * np.abs(np.fft.rfft(swells * np.hanning(len(swells)))) / (0.5 * len(swells)), np.fft.rfftfreq(len(swells), 0.001)
        turns, near = _plane().gear.wheels[0].turns * speed, 1.5
        own = np.abs(often - turns) < near
        other = (often > 8.0) & (often < 0.8 * turns)
        told.append((turns, float(sways[own].max()), float(sways[other].max())))
    r.check('a wheel sways by its own turns, whatever its speed', all(SWAYS[0] < own < SWAYS[1] and own > STANDS_OUT * other for _turns, own, other in told), ', '.join('%.0f a second: %.2f, else %.2f' % row for row in told))
    wheel, slide = (float(np.corrcoef(*(_quick(_swells(heard, band)) for band in BODY_HZ))[0, 1]) for heard in (_gone_over(ROLLED_M_S[0], skin, BEARS_N) for skin in (ON_WHEELS, touched.DRAGS[1])))
    r.check('... and each stone strikes its whole body', wheel > TOGETHER and slide < APART, '%.2f alike, a slide %.2f' % (wheel, slide))


def test_a_wheel_rolls_by_its_measures(r):
    """How large it is, how wide, what it is shod with and what it goes over; each wheel by itself."""
    def loud(skin=ON_WHEELS, speed=ROLLED_M_S[0], **how):
        return bench.level_db(_gone_over(speed, skin, BEARS_N, _plane(**how)))
    drawn = loud()
    less, more = [loud(**how) - drawn for how in ({'larger': 2.0}, {'wider': 2.0}, {'ground': rolling.SMOOTH})], [loud(**how) - drawn for how in ({'tyre': rolling.RUBBER}, {'ground': rolling.COARSE})]
    r.check('a larger wheel, a wider one and a smooth floor are softer', max(less) < -1.0, ['%+.1f dB' % db for db in less])
    r.check('... a harder tyre and a rougher road louder', min(more) > 0.5, ['%+.1f dB' % db for db in more])
    one, tail = loud(-1.0) - drawn, loud(-4.0) - drawn
    r.check('... one wheel alone is half of two, the tail\'s little', abs(one + 3.0) < 1.0 and tail < -8.0, '%+.1f and %+.1f dB' % (one, tail))
    fast, slow = (_bright_db(_gone_over(speed, ON_WHEELS, BEARS_N)) for speed in (ROLLED_M_S[0], 0.25 * ROLLED_M_S[0]))
    r.check('... and it dulls as it slows', slow < fast - 2.0, '%+.1f and %+.1f dB of treble' % (fast, slow))


def test_a_wheel_rolls_out_softly(r):
    """One that slows, by its speed's square."""
    def told(speed):
        bore, watt, rolls = touched.Bore({0: touched.ROLLS}, {0: -1.0}, BEARS_N), [], touched.STEPS
        for n in range(200 * rolls):
            bore.took(n * touched.STEP_S, BEARS_N, [(0, (speed, 0.0, 0.0))])
            watt += [bore.told(n * touched.STEP_S)[0]] * (n % rolls == rolls - 1)
        return sum(watt) / len(watt)
    times = told(8.0) / told(1.0)
    r.check('a wheel rolls out softly', abs(times / 8.0 ** 2 - 1.0) < NEAR, '%.0f times the W at 8 m/s as at 1' % times)


def _put_down(fell):
    """(How often an aerobat comes down on its wheels; how high it stands over its rest after, m; what it bears there, N), let go level over the floor, going down at `fell` m/s."""
    from machine.aircraft.aerobat import airframe, sky as plane
    sky, comes, was = plane.Sky(), 0, False
    sky.data.qpos[1] += airframe.LEG_SAG_M
    sky.data.qvel[1] = -fell
    for _ in range(round(2.0 / touched.STEP_S)):
        sky._mj.mj_step(sky.model, sky.data)
        on = bool((sky.data.contact.dist < 0.0).any())
        comes, was = comes + (on and not was), on
    return comes, float(sky.data.qpos[1]) - sky.rest, float(sky._floor_n[1])


def test_legs_give(r):
    """The aerobat on legs that are springs: how it stands on them, laid down and dropped."""
    from machine.aircraft.aerobat import airframe
    (once, rests, bears), (hops, *_rest) = (_put_down(fell) for fell in (LAID, DROPPED))
    weight = airframe.MASS_KG * airframe.GRAVITY
    r.check('a craft laid down stays on its legs and stands as high as it is drawn', once == 1 and abs(rests) < 0.001 and abs(bears / weight - 1.0) < NEAR, '%.1f mm over its rest, %.1f N of %.1f' % (1e3 * rests, bears, weight))
    r.check('... one dropped leaves the ground and comes down again', hops >= 2, '%d times' % hops)
    legs = touched.Legs(airframe.GRAVITY / airframe.LEG_SAG_M, airframe.LEG_DAMP + airframe.HEAVE_DAMP)
    rolls = [legs.bears(1.0, ROLLED_M_S[0]) for _ in range(round(2.0 / touched.STEP_S))]
    r.check('... and a runway\'s bumps sway it a little', 0.02 < np.std(rolls) < 0.5 and abs(np.mean(rolls) - 1.0) < 0.1, '%.2f of its weight' % np.std(rolls))


def test_a_hard_landing_is_heard(r):
    """A craft's legs let a hard one through to its hollow hull, a soft one hardly."""
    def told(falls):
        bore = touched.Bore({0: touched.ROLLS}, {0: -1.0}, BEARS_N)
        for n in range(touched.STEPS):
            bore.took(n * touched.STEP_S, 0.5 * BEARS_N, [(0, (10.0, -falls * (n == 0), 0.0))])
        return bore.told((touched.STEPS - 1) * touched.STEP_S)[3]
    soft, firm, hard = told(0.1), told(0.4), told(1.0)
    r.check('its leg takes the one and lets the other through', soft < 0.02 and 0.1 < firm < 0.2 and hard > 0.99, ['%.3f m/s' % one for one in (soft, firm, hard)])
    clack, thump = (_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, hub=_plane(), about=(0.0,) * 10 + (0.0, 0.0, 0.3, 0.0, 0.0, skin))[:, 0] for skin in (touched.DRAGS[1], ON_WHEELS))
    power, lower = (_parted(np.asarray(x, float)) for x in (clack, thump))
    middles = [float(hz[np.searchsorted(np.cumsum(p), 0.5 * p.sum())]) for p, hz in (power, lower)]
    r.check('... and it thumps in its hull where a skid clacks', 0.0 < middles[1] < 0.5 * middles[0], '%.0f Hz, a skid %.0f' % (middles[1], middles[0]))


def _blocks_of(place, hard):
    """How loud each block is of an aerobat that stands still, its motor off, of whose states one alone has `hard` at `place` of what is about it."""
    voice, loud, told = voiced.voice('aerobat'), [], 0
    engine = fields.outdoors('aerobat', voiced.engine(voice.hubs, seed=1, body=voice.body))
    played = score.Score(engine, voice)
    for block in range(round(1.2 / score.BLOCK_S)):
        now = block * score.BLOCK_S
        while told * bench.STATE_S < now + 0.25:
            row = [told * bench.STATE_S, 0.0, 0.0, 1.0, 5.0, *[0.0] * 3, *bench.STILL, *[0.0] * (flown.RAW - flown.AIR)]
            row[flown.ABOUT + 9] = ON_WHEELS
            row[flown.ABOUT + place] = hard if told == 40 else row[flown.ABOUT + place]
            played.state(0.0, sound.alike(voice.told(row)))
            told += 1
        played.frame([now, now, 0.0, 0.0, 1.7, 0.0, 1.0, 0.0, 0.0])
        played.block(now + 0.03, True, 0.03)
        loud.append(float(np.abs(np.array(engine.out, float)).max()))
    return loud


def test_what_befalls_it_is_heard_once(r):
    """A fall and a knock in the hull, one state's of a flight each, whole in one block: a share of it in every block between two states is a rattle."""
    for name, place, hard in (('fall', 8, 1.0), ('knock', 10, 0.2)):
        loud = _blocks_of(place, hard)
        comes = [at for at in range(1, len(loud)) if loud[at] > 0.2 * max(loud) and loud[at] > 1.2 * loud[at - 1]]
        r.check('a %s is heard once' % name, max(loud) > 0.0 and len(comes) == 1, 'it comes in the blocks %s, %.2f the loudest' % (comes, max(loud)))


def test_a_craft_at_rest_lets_the_ground_go(r):
    """What bore on the floor is told no more once the craft rests and nothing of it is stepped."""
    sky, _quad = _stood()
    sky.data.qvel[0] = SLIDES_M_S
    sky.bore.clear()
    sky.step((0.0,) * 4, 0.02)
    slid = sky.state()['touched']
    sky.rests()
    r.check('a craft at rest is told to touch nothing', slid[0] > 0.0 and sky.state()['touched'] == touched.NOTHING, '%.1f W before' % slid[0])

TESTS = (test_a_wheel_rolls_and_an_edge_scrapes, test_a_wheel_rolls_as_a_filmed_one, test_a_wheel_goes_round, test_a_wheel_rolls_by_its_measures, test_a_wheel_rolls_out_softly, test_legs_give, test_a_hard_landing_is_heard, test_what_befalls_it_is_heard_once, test_a_craft_at_rest_lets_the_ground_go, test_a_slide_is_as_even_as_one_filmed, test_a_slide_sinks_in_pitch_as_it_slows, test_what_bears_on_the_ground_is_told, test_what_slides_meets_the_tops, test_a_touch_is_heard)
