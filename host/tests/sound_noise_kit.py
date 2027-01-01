"""The crafts' noise held to its sources: its colour, its growth with the wind, a wing's flutter."""
import math

import numpy as np

from coaxial.audio import acoustics, voiced
from tools.cores import sound
from tools.sim import soundbench as bench

#: Third octaves by their source, dB of the loudest's, by how many times their hump.
PEGG = {0.125: -12.0, 0.25: -7.8, 0.5: -4.2, 1.0: 0.0, 2.0: -4.0, 4.0: -4.6, 8.0: -9.0}
QUADCOPTER = {0.159: -15.1, 0.317: -6.8, 0.635: -0.9, 1.0: -0.6, 1.27: 0.0, 2.0: -3.8}
FINK = {k: 10.0 * math.log10(k ** 4 * (1.5 / (k ** 1.5 + 0.5)) ** 4) for k in (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)}
STRUT = {k: 10.0 * math.log10(k ** 3 * (2.12 / (1.06 + 1.06 * k * k)) ** 3) for k in (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)}
#: Filmed wings, 400 Hz to 4 kHz: how deep they swell, its strays, how alike two flaps are: a dragonfly (youtu.be/9QI8rML7kpg), a hummingbird (2n71TgeWXd0), a film's ornithopter (D5E8ka-hXp8).
FILMED = (('a dragonfly', 0.64, 0.27), ('a hummingbird', 0.51, 0.55), ("a film's ornithopter", 0.46, 0.38))


def test_blades_a_wing_and_rods_in_the_wind(r):
    """On its axis a propeller in still, even air has no blade tone."""
    hub, by = bench.propelled()
    x = bench.Rig([hub], deg=bench.ON_AXIS_DEG).recorded(by(lambda _t: bench.ACROSS_RAD_S, bench.steps((0.0, *bench.WINDS[:3])), 0.0, 0.0), bench.STEP_S * 4)
    blade = [acoustics.level(bench.tone(bench.step_of(x, k), bench.ACROSS_RAD_S / math.pi)) for k in range(4)]
    r.check("across a wind a blade tone on its axis, by the wind's square", blade[0] < blade[1] - 20.0
            and all(abs(b - a - 12.04) < 1.0 for a, b in zip(blade[1:], blade[2:])), ' '.join('%.1f' % v for v in blade))
    x = bench.Rig([bench.motor()[1]], bursts=0.0).recorded(bench.blown(bench.steps(bench.WINDS), bench.WING), bench.STEP_S * 4)      # in bursts a seed is 2 dB from the next
    wing = [bench.level_db(bench.step_of(x, k)) for k in range(4)]
    y = bench.Rig([bench.motor()[1]], bursts=0.0).recorded(bench.blown(bench.steps(bench.WINDS), None, bench.BARS[:1]), bench.STEP_S * 4)
    rod = [bench.level_db(bench.step_of(y, k)) for k in range(4)]
    r.check("a wing's by the fifth power, a rod's by the sixth", abs(wing[2] - wing[1] - 15.05) < 1.5 and abs(rod[2] - rod[1] - 18.06) < 1.5,
            'twice the wind: %+.1f and %+.1f dB' % (wing[2] - wing[1], rod[2] - rod[1]))
    hz, thirds = bench.thirds(bench.step_of(y, 2))
    loudest, sheds = hz[int(np.argmax(thirds))], acoustics.shed_hz(bench.BARS[0][0], 20.0)
    r.check("... a rod's loudest third is its shedding's", abs(math.log2(loudest / sheds)) < 0.5, '%.0f Hz, sheds at %.0f' % (loudest, sheds))
    z = bench.Rig([bench.motor()[1]]).recorded(bench.blown(lambda _t: 0.0, bench.WING, bench.BARS), 0.4)
    r.check('no wind, no sound', float(np.abs(z).max()) < 1e-6, float(np.abs(z).max()))


def test_each_noise_has_its_sources_colour(r):
    """No noise is white."""
    bare = bench.motor()[1]
    for what, hump, hub, told, want in (
            ("a rotor's", 1200.0, bare._replace(blades=1, colour=acoustics.ROTOR_COLOUR), bench.Told([sound.Load(467.0, 0.0, 0.0, 1.0, 1200.0)]), PEGG),
            ("a propeller's", 6300.0, bare._replace(blades=1, colour=acoustics.PROPELLER_COLOUR), bench.Told([sound.Load(467.0, 0.0, 0.0, 1.0, 6300.0)]),
             QUADCOPTER),
            ("a wing's", 270.0, bare, bench.Told([sound.Load(0.0, 0.0, 0.0)], [(0.0, 0.0)] * 3 + [(1.0, 270.0)]), FINK),
            ("a rod's", 330.0, bare, bench.Told([sound.Load(0.0, 0.0, 0.0)], [(1.0, 330.0)]), STRUT)):
        x = bench.Rig([hub], bursts=0.0).recorded(lambda _t, told=told: told, 6.0)[round(0.5 * sound.RATE):]
        f, p = bench.spectrum(x)
        off = [10.0 * math.log10(p[(f >= k * hump * 2.0 ** (-1.0 / 6.0)) & (f < k * hump * 2.0 ** (1.0 / 6.0))].sum()) - db for k, db in want.items()]
        off = [v - 0.5 * (min(off) + max(off)) for v in off]
        r.check('%s thirds are its source\'s' % what, max(off) < 2.9, ' '.join('%+.1f' % v for v in off) + ' dB')
        if hub is bare:
            r.check('... and it is as loud as it is told', abs(float(x.std()) * bench.MIC_M - 1.0) < 0.05, float(x.std()) * bench.MIC_M)


def test_a_wing_hisses_from_where_it_is(r):
    """Low over hard ground a noise comes twice, and what stands still is heard through a comb."""
    voice = voiced.voice('ornithopter')
    def ripple(hub):
        """How far the 200 Hz bands from 2 to 9 kHz lie off the line through them, dB rms."""
        engine = voiced.engine([hub], voiced.air()._replace(floor=1.0, dull=2e4, bursts=0.0, strays=0.0, rise=0.0, fall=0.0, level=0.01))
        assert engine is not None
        ear, out, told = sound.alike([0.0, 1.7, 0.0, 1.0, *(0.0,) * 5]), [], 0
        for k in range(400):
            while told * bench.STATE_S < 0.01 * k + bench.AHEAD_S:
                load = sound.Load(bench.BEAT_RAD_S / 6.0, 0.0, 0.0, 1.0, 3000.0)
                engine.said(sound.alike(sound.state(told * bench.STATE_S, (0.0, 0.4, 3.0), (0.0,) * 3, bench.STILL, (0.0,) * 3, [load], ())))
                told += 1
            engine.block(0.01 * k, 0.01 * (k + 1), ear, ear)
            out.append(np.array(engine.out, float))
        f, p = bench.spectrum(np.concatenate(out).reshape(-1, 2)[round(0.5 * sound.RATE):, 0])
        at = np.arange(2000.0, 9000.0, 200.0)
        db = np.array([10.0 * math.log10(p[(f >= hz) & (f < hz + 200.0)].sum()) for hz in at])
        return float((db - np.polyval(np.polyfit(at, db, 2), at)).std())
    beats = ripple(voice.hubs[0])
    stands = ripple(voice.hubs[0]._replace(beat=1e-3))
    r.check('a wing that stands is heard through a comb, one that beats is not', stands > 2.5 and beats < 0.5 * stands, '%.1f and %.1f dB' % (stands, beats))


def test_a_vector_holds_a_beat_even(r):
    """A wing's motor hums evenly while its vector turns it up, and is swung by the wings' mass once its own loop has it."""
    hub = voiced.voice('ornithopter').hubs[0]._replace(train=None)           # its motor's pull alone, none of its drive's own
    def sways(share):
        """How far the motor's tone goes off its mean at `share` of the rate its vector leads it to, a share."""
        rate, half = share * hub.led, round(0.5 * sound.RATE)
        mean = rate * hub.orders[0] / math.tau
        x = bench.Rig([hub], bursts=0.0).recorded(lambda _t: bench.Told([sound.Load(rate, 0.0, 0.0, tones=(1.0,))]), 3.0)[half:]
        f = np.fft.fftfreq(len(x), 1.0 / sound.RATE)
        wave = np.fft.ifft(np.where((f > 0.5 * mean) & (f < 1.6 * mean), np.fft.fft(x), 0.0))
        goes = np.diff(np.unwrap(np.angle(wave)))[half:-half]
        return float((goes.max() - goes.min()) / (2.0 * goes.mean()))
    held, free = sways(0.7), sways(1.0)
    r.check("a beat's motor hums evenly in its vector's hold", held < 0.01, '%.1f %% off its mean' % (100.0 * held))
    r.check("... and sways by its wings' mass once its loop has it", abs(free / hub.slows - 1.0) < 0.1, '%.1f %%, the mass has %.1f' % (100.0 * free, 100.0 * hub.slows))


def test_the_wings_beat_is_heard(r):
    """The ornithopter as it flies."""
    voice, x = voiced.voice('ornithopter'), bench.beaten()
    beat = bench.BEAT_RAD_S / (voice.hubs[0].orders[0] / (2 * bench.motor()[0].pairs)) / math.tau
    swings = [bench.swung(x, k * beat) for k in (1, 2, 3)]
    r.check('it flutters twice a beat', swings[1] > 0.2 and swings[1] > 1.5 * max(swings[0], swings[2]), ' '.join('%.2f' % v for v in swings))
    even = bench.beaten([hub._replace(slows=0.0, heaves=0.0, flips=0.0) for hub in voice.hubs], film=False)
    r.check('... and not with its wings weightless and stiff', bench.swung(even, 2.0 * beat) < 0.05, bench.swung(even, 2.0 * beat))
    base = bench.beaten(stroke=0.0, wind=False)
    under = bench.level_db(x, 50.0) - bench.level_db(base, 50.0)
    r.check('asked for no lift it beats on, softer', 6.0 < under < 20.0 and bench.swung(base, 2.0 * beat) > 0.2, '%.1f dB under a full stroke' % under)
    film = x - bench.beaten(film=False)
    hz = np.fft.fftfreq(len(film), 1.0 / sound.RATE)
    swells, each = np.abs(np.fft.ifft(np.where((hz > 400.0) & (hz < 4000.0), 2.0 * np.fft.fft(film), 0.0))), round(0.001 * sound.RATE)
    loud = swells[:len(swells) // each * each].reshape(-1, each).mean(axis=1)
    loud = loud / loud.mean() - 1.0
    again = np.correlate(loud, loud, 'full')[len(loud):]
    alike, deep = float(again[round(500.0 / beat) - 3:round(1000.0 / beat) + 3].max() / (loud * loud).sum()), float(loud.std())
    r.check('its film swells as deep, and as unlike from flap to flap, as filmed wings', 0.4 < deep < 0.8 and 0.1 < alike < 0.6, '%.2f and %.2f: %s' % (
        deep, alike, ', '.join('%s %.2f and %.2f' % row for row in FILMED)))
    f, p = bench.spectrum(film)
    wide = round(100.0 / f[1])                                 # a line stands out of its own neighbourhood: the noise falls by 20 dB over the band
    band = p[round(400.0 / f[1]):round(12000.0 / f[1])]
    band = band[:len(band) // wide * wide].reshape(-1, wide)
    lines = band > 40.0 * np.median(band, axis=1, keepdims=True)
    r.check('... and over its hum plays no notes', band[lines].sum() < 0.01 * band.sum(), '%.2f %% of 400 Hz to 12 kHz in lines' % (100.0 * band[lines].sum() / band.sum()))
    f, p = bench.spectrum(x)
    turns = f / beat
    hums = np.abs(turns - np.round(turns)) < 0.05
    low = (f > 50.0) & (f < 500.0)
    tones = p[low & hums].sum() / p[low].sum()
    each = np.fft.ifft(np.where((np.abs(hz) > 80.0) & (hz > 0.0) & (hz < 300.0), 2.0 * np.fft.fft(x), 0.0))
    half = round(0.5 * sound.RATE / beat)
    turned = (np.abs(each[:len(each) // half * half]) ** 2).reshape(-1, half).mean(axis=1)
    r.check('it hums as a hummingbird does, no two turns alike', 0.25 < tones < 0.7 and turned.std() > 0.4 * turned.mean(),
            '%.0f %% of 50 to 500 Hz in its beat\'s tones, a hummingbird 34; its turns stray by %.2f' % (100.0 * tones, turned.std() / turned.mean()))
