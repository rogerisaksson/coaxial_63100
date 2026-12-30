"""The crafts' noise held to its sources: its colour, its growth with the wind, a wing's flutter.

On `tools/sim/soundbench.py`'s rigs, as tests/test_sound.py, whose kit this is."""
import math

import numpy as np

from coaxial.audio import acoustics, voiced
from tools.cores import sound
from tools.sim import soundbench as bench

#: Third octaves by their source, dB of the loudest's, by how many times their hump: Pegg's of a rotor (NASA TM-80200, figure 9), a
#: measured quadcopter's between its tones (zenodo 17457069), Fink's of a wing's trailing edge and a strut's by the Strouhal number.
PEGG = {0.125: -12.0, 0.25: -7.8, 0.5: -4.2, 1.0: 0.0, 2.0: -4.0, 4.0: -4.6, 8.0: -9.0}
QUADCOPTER = {0.159: -15.1, 0.317: -6.8, 0.635: -0.9, 1.0: -0.6, 1.27: 0.0, 2.0: -3.8}
FINK = {k: 10.0 * math.log10(k ** 4 * (1.5 / (k ** 1.5 + 0.5)) ** 4) for k in (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)}
STRUT = {k: 10.0 * math.log10(k ** 3 * (2.12 / (1.06 + 1.06 * k * k)) ** 3) for k in (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)}


def test_blades_a_wing_and_rods_in_the_wind(r):
    """On its axis a propeller in still, even air has no blade tone, and across a wind one by the wind's square: its blades' load goes
    by their speed through the air squared. A clean wing's noise grows by the fifth power of the wind and a rod's by the
    sixth, loudest where the rod sheds; nothing is heard in none."""
    hub, by = bench.propelled()
    x = bench.Rig([hub], deg=bench.ON_AXIS_DEG).recorded(by(lambda _t: bench.ACROSS_RAD_S, bench.steps((0.0, *bench.WINDS[:3])), 0.0, 0.0), bench.STEP_S * 4)
    blade = [acoustics.level(bench.tone(bench.step_of(x, k), bench.ACROSS_RAD_S / math.pi)) for k in range(4)]
    r.check("across a wind a blade tone on its axis, by the wind's square", blade[0] < blade[1] - 20.0
            and all(abs(b - a - 12.04) < 1.0 for a, b in zip(blade[1:], blade[2:])), ' '.join('%.1f' % v for v in blade))
    x = bench.Rig([bench.motor()[1]]).recorded(bench.blown(bench.steps(bench.WINDS), bench.WING), bench.STEP_S * 4)
    wing = [bench.level_db(bench.step_of(x, k)) for k in range(4)]
    y = bench.Rig([bench.motor()[1]]).recorded(bench.blown(bench.steps(bench.WINDS), None, bench.BARS[:1]), bench.STEP_S * 4)
    rod = [bench.level_db(bench.step_of(y, k)) for k in range(4)]
    r.check("a wing's by the fifth power, a rod's by the sixth", abs(wing[2] - wing[1] - 15.05) < 1.5 and abs(rod[2] - rod[1] - 18.06) < 1.5,
            'twice the wind: %+.1f and %+.1f dB' % (wing[2] - wing[1], rod[2] - rod[1]))
    hz, thirds = bench.thirds(bench.step_of(y, 2))
    loudest, sheds = hz[int(np.argmax(thirds))], acoustics.shed_hz(bench.BARS[0][0], 20.0)
    r.check("... a rod's loudest third is its shedding's", abs(math.log2(loudest / sheds)) < 0.5, '%.0f Hz, sheds at %.0f' % (loudest, sheds))
    z = bench.Rig([bench.motor()[1]]).recorded(bench.blown(lambda _t: 0.0, bench.WING, bench.BARS), 0.4)
    r.check('no wind, no sound', float(np.abs(z).max()) < 1e-6, float(np.abs(z).max()))


def test_each_noise_has_its_sources_colour(r):
    """No noise is white: a rotor's, a wing's and a rod's third octaves are their sources', and each as loud as it is told. One pole a
    side had a wing 7 dB too bright eight times over its hump, and a rod 14."""
    bare = bench.motor()[1]
    for what, hump, hub, told, want in (
            ("a rotor's", 1200.0, bare._replace(blades=1, colour=acoustics.ROTOR_COLOUR), bench.Told([sound.Load(467.0, 0.0, 0.0, 1.0, 1200.0)]), PEGG),
            ("a propeller's", 6300.0, bare._replace(blades=1, colour=acoustics.PROPELLER_COLOUR), bench.Told([sound.Load(467.0, 0.0, 0.0, 1.0, 6300.0)]),
             QUADCOPTER),
            ("a wing's", 270.0, bare, bench.Told([sound.Load(0.0, 0.0, 0.0)], [(0.0, 0.0)] * 3 + [(1.0, 270.0)]), FINK),
            ("a rod's", 330.0, bare, bench.Told([sound.Load(0.0, 0.0, 0.0)], [(1.0, 330.0)]), STRUT)):
        x = bench.Rig([hub], bursts=0.0).recorded(lambda _t, told=told: told, 6.0)[24000:]
        f, p = bench.spectrum(x)
        off = [10.0 * math.log10(p[(f >= k * hump * 2.0 ** (-1.0 / 6.0)) & (f < k * hump * 2.0 ** (1.0 / 6.0))].sum()) - db for k, db in want.items()]
        off = [v - 0.5 * (min(off) + max(off)) for v in off]
        r.check('%s thirds are its source\'s' % what, max(off) < 2.9, ' '.join('%+.1f' % v for v in off) + ' dB')
        if hub is bare:
            r.check('... and it is as loud as it is told', abs(float(x.std()) * bench.MIC_M - 1.0) < 0.05, float(x.std()) * bench.MIC_M)


def test_the_wings_beat_is_heard(r):
    """The ornithopter as it flies: what swings its wings' mass slows its motors through a stroke's middle and turns its gears' load
    over, and its wings' skin snaps, so the whole flutters twice a beat; with none of that its motors whined evenly over wings 17 dB under them."""
    voice, x = voiced.voice('ornithopter'), bench.beaten()
    beat = bench.BEAT_RAD_S / (voice.hubs[0].orders[0] / (2 * bench.motor()[0].pairs)) / math.tau
    swings = [bench.swung(x, k * beat) for k in (1, 2, 3)]
    r.check('it flutters twice a beat', swings[1] > 0.2 and swings[1] > 1.5 * max(swings[0], swings[2]), ' '.join('%.2f' % v for v in swings))
    even = bench.beaten([hub._replace(slows=0.0, heaves=0.0, flips=0.0, forks=(0.0,) * 6) for hub in voice.hubs])
    r.check('... and not with its wings weightless', bench.swung(even, 2.0 * beat) < 0.05, bench.swung(even, 2.0 * beat))
    one = [voice.hubs[0]._replace(slows=0.0, heaves=0.0)]
    skin, bare = (bench.beaten([hub._replace(forks=forks) for hub in one]) for forks in (one[0].forks, (0.0,) * 6))
    snaps = skin - bare
    each, rest = round(sound.RATE / beat), float(np.sqrt(np.mean(bare ** 2)))
    loud = np.abs(snaps[:len(snaps) // each * each]).reshape(-1, each).max(axis=1)
    r.check("... and a wing's skin snaps as each stroke begins", 0.2 * np.median(loud) < loud.min() and np.median(loud) > 3.0 * rest
            and bench.swung(snaps, 2.0 * beat) > 0.3, '%d beats, a snap %.3f Pa, the least %.3f, on %.3f of all the rest' % (len(loud), np.median(loud), loud.min(), rest))
