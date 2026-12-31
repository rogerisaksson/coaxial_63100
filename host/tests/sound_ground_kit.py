"""What of a craft bears on the ground, slides on it and falls there: as told, and as heard."""
import math

import numpy as np

from sound_field_kit import _field, _heard, _still
from coaxial.audio import scrub
from machine.aircraft import touched

#: A craft's slide told, m/s, how long it takes to stand first, s, how near its weight and its rubbing it is told, a share; a drop, m; how far under what it is in the
#: air a sound is none, a share of it.
SLIDES_M_S, STANDS_S, NEAR, DROP_M, NONE = 3.0, 0.5, 0.1, 0.05, 1e-6
#: How much a filmed slide's loudness spreads from a millisecond to the next, over its mean (youtube.com/shorts/igguL-NB6Q0), and how near ours is; a millisecond's samples.
FILMED, EVEN, MILLI = 0.50, 0.15, 48
#: The engine's samples a second; how much higher a slide at 3 m/s is than one that is all but still, the least and the most.
RATE_HZ, SINKS = 48000, (1.4, 2.4)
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
    """The quad on its skids bears its weight and rubs nothing; slid, its hold takes its friction by its speed; dropped, it falls as fast as that takes; in the air there is
    nothing."""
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
    """The law's own: a sharp top each TOPS_M, each as hard as what it takes; twice as fast on twice the W as hard a knock, twice as often; hardly any on grass."""
    (many, loud), (often, same) = scrub.scrubbed(20.0, 5.0), scrub.scrubbed(40.0, 10.0)
    r.check('a sharp top each %.0f mm, as hard whatever its speed' % (1e3 * scrub.TOPS_M), abs(many * scrub.TOPS_M - 5.0) < 1e-9 and often == 2.0 * many and abs(same / loud - 1.0) < 1e-9,
            '%.0f and %.0f a second, %.2f Pa' % (many, often, loud))
    r.check('... and little of it on grass', scrub.scrubbed(20.0, 5.0, hard=0.0)[1] == scrub.TURF * loud and scrub.fallen(1.0, 0.0) == scrub.TURF * scrub.fallen(1.0))
    r.check('... and what bears more lies on more of them, each as much less', scrub.scrubbed(20.0, 5.0, 4.0 * scrub.BEARS) == (4.0 * many, 0.5 * loud), '%.0f N a top' % scrub.BEARS)
    held = [scrub.drums(3.0, 1.0, lift, 9.8 - lift, BEAT_RAD_S) for lift in (1.0, 4.0, 9.0)] + [scrub.drums(3.0, 1.0, 9.8, 0.0, BEAT_RAD_S)]
    r.check('a wing drums as its lift nears what it holds up, and not once that flies', held[0] == 0.0 < held[1] < held[2] and held[3] == 0.0, ['%.3f' % v for v in held])


def test_a_touch_is_heard(r):
    """What slides on the ground is heard, twice as hard a knock twice as loud; a fall is heard once; with nothing on the ground there is nothing."""
    many = 600.0
    quiet, slid, harder, fell = (_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0,) * 10 + told_)[:, 0] for told_ in (
        (0.0, 0.0, 0.0), (many, 0.05, 0.0, 0.0, 1.0, 1.0), (many, 0.1, 0.0, 0.0, 1.0, 1.0), (0.0, 0.0, 0.3)))
    loud = [float(np.sqrt((x ** 2).mean())) for x in (quiet, slid, harder, fell)]
    r.check('a slide is heard by how hard it is, nothing is not', loud[0] <= NONE * loud[1] and abs(loud[2] / loud[1] - 2.0) < NEAR, '%.2f times as loud for twice as hard' % (loud[2] / loud[1]))
    r.check('... and a fall', loud[3] > NONE and np.abs(fell).max() > 3.0 * loud[3], 'its crest %.1f times its mean' % (np.abs(fell).max() / loud[3]))



def test_a_slide_is_as_even_as_one_filmed(r):
    """A 700 on its skids at 1 m/s hisses: from a millisecond to the next its loudness spreads as one's that lands sliding, filmed; a knock each 8 mm it was coarse."""
    newton, slides, skin = 6.0 * 9.81, 1.0, 1.0
    many, loud = scrub.scrubbed(0.35 * newton * slides, slides, newton)
    heard = np.diff(np.asarray(_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0,) * 10 + (many, loud, 0.0, 0.0, slides, skin))[:, 0], float))
    each = np.sqrt((heard[:len(heard) // MILLI * MILLI].reshape(-1, MILLI) ** 2).mean(1))
    spread = float(each.std() / each.mean())
    r.check('a slide is as even as one filmed', abs(spread - FILMED) < EVEN, '%.2f of its mean, %.2f filmed' % (spread, FILMED))


def _middle_hz(slides, skin=1.0):
    """The pitch half of what a 700's slide at `slides` m/s sounds with is under, Hz."""
    newton = 6.0 * 9.81
    many, loud = scrub.scrubbed(0.35 * newton * slides, slides, newton)
    heard = np.asarray(_heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0,) * 10 + (many, loud, 0.0, 0.0, slides, skin))[:, 0], float)
    power = np.abs(np.fft.rfft(heard * np.hanning(len(heard)))) ** 2
    return float(np.fft.rfftfreq(len(heard), 1.0 / RATE_HZ)[np.searchsorted(np.cumsum(power), 0.5 * power.sum())])


def test_a_slide_sinks_in_pitch_as_it_slows(r):
    """The tops of the ground come and go under a skid by its speed, so its pitch sinks as it comes to a stand: filmed from 2.2 kHz to 1.1, at one pitch it crunched."""
    fast, slow = _middle_hz(3.0), _middle_hz(0.3)
    r.check('a slide sinks in pitch as it slows', SINKS[0] < fast / slow < SINKS[1], '%.0f Hz at 3 m/s, %.0f at 0.3' % (fast, slow))



def test_a_wheel_rolls_and_an_edge_scrapes(r):
    """The aerobat's wheels rumble and its tail's thin edges scrape, neither as a helicopter's skids drag: each has its own pitch, and a wheel rubs with a hundredth."""
    from machine.aircraft.aerobat import sky as plane
    sky = plane.Sky()
    names = [sky.model.geom(g).name for g in sky.bore.rubs]
    skins = {name.rstrip('0123456789'): sky.bore.skins[g] for name, g in zip(names, sky.bore.rubs)}
    r.check('its wheels are told as wheels, its tail as an edge', skins == {'skid': touched.ROLLS[1], 'hstab': touched.SCRAPES[1], 'vfin': touched.SCRAPES[1]}, skins)
    skid, wheel, edge = (_middle_hz(3.0, skin) for _share, skin in (touched.DRAGS, touched.ROLLS, touched.SCRAPES))
    r.check('... a wheel rolls low, an edge scrapes high', wheel < 0.5 * skid < skid < edge, '%.0f, %.0f and %.0f Hz' % (wheel, skid, edge))


def test_a_craft_at_rest_lets_the_ground_go(r):
    """What bore on the floor is told no more once the craft rests and nothing of it is stepped: its clock stands then, and the last of a landing was told on for as long."""
    sky, _quad = _stood()
    sky.data.qvel[0] = SLIDES_M_S
    sky.bore.clear()
    sky.step((0.0,) * 4, 0.02)
    slid = sky.state()['touched']
    sky.rests()
    r.check('a craft at rest is told to touch nothing', slid[0] > 0.0 and sky.state()['touched'] == touched.NOTHING, '%.1f W before' % slid[0])

TESTS = (test_a_wheel_rolls_and_an_edge_scrapes, test_a_craft_at_rest_lets_the_ground_go, test_a_slide_is_as_even_as_one_filmed, test_a_slide_sinks_in_pitch_as_it_slows, test_what_bears_on_the_ground_is_told, test_what_slides_meets_the_tops, test_a_touch_is_heard)
