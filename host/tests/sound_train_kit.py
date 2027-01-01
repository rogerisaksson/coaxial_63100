"""A craft's drive held to its own wheels: its lines, its roll, its frame, what its gear carries."""
import math

import numpy as np

from coaxial.audio import acoustics, trains, voiced
from tools.cores import sound, sound_worn
from tools.sim import soundbench as bench

#: How fast the 700's head stands here, rad/s; how loud its teeth and what runs are told, Pa.
HEAD_RAD_S, LOUD = 200.0, 0.1
#: The 700's ring's teeth, and its planets, by which those swing.
RING, PLANETS = 57, 3


def _drive(tones, rad_s=HEAD_RAD_S, *, framed=False, seconds=2.4):
    """The pressure of the 700's drive alone at 1 m, its `tones` told; its frame's beats or none."""
    hub = voiced.voice('heli700').hubs[0]
    _plain, beats = hub.train.rings
    train = hub.train if framed else hub.train._replace(rings=(1.0, tuple((hz, damps, 0.0) for hz, damps, _loud in beats)))
    none = (0.0,) * sound.STRIPS
    alone = bench.motor()[1]._replace(orders=hub.orders, train=train, thrust=none, torque=none, volumes=none)
    rig = bench.Rig([alone], bursts=0.0)
    return rig.recorded(lambda _t: bench.Told([sound.Load(rad_s, 0.0, 0.0, tones=tones)]), seconds)[round(0.4 * sound.RATE):] * bench.MIC_M


def _within(x, low, high):
    """The rms of `x` between two Hz, Pa."""
    f, p = bench.spectrum(x)
    return math.sqrt(p[(f >= low) & (f < high)].sum() * f[1])


def test_a_drives_teeth_are_its_own(r):
    """The ring's teeth go by as often as its head turns, its planets either side of them."""
    x, turns = _drive((0.0, 0.0, 0.0, 0.0, LOUD, 0.0)), HEAD_RAD_S / math.tau
    bite, beside = (bench.tone(x, often * turns) for often in (RING, RING + PLANETS))
    r.check("the ring's teeth are the loudest near them", bite > 3.0 * bench.tone(x, (RING + 1.5) * turns), '%.3g Pa' % bite)
    r.check('... its planets a fifth of that and more beside them', 0.1 < beside / bite < 0.5, '%.2f' % (beside / bite))
    told = acoustics.level(float(x.std())) - acoustics.level(trains.WHOLE * LOUD)
    r.check('... and all of it as loud as it is told', abs(told) < 1.0, '%+.1f dB' % told)


def test_what_runs_rises_with_its_speed(r):
    """What rolls is laid round a turn: at half the speed it lies an octave lower."""
    middles = []
    for rad_s in (HEAD_RAD_S, 0.5 * HEAD_RAD_S):
        f, p = bench.spectrum(_drive((0.0, 0.0, 0.0, 0.0, 0.0, LOUD), rad_s))
        on = (f > 30.0) & (f < 20e3)
        middles.append(math.exp(float(np.sum(p[on] * np.log(f[on])) / p[on].sum())))
    r.check('at half the speed what runs lies an octave lower', abs(math.log2(middles[0] / middles[1]) - 1.0) < 0.1, '%.0f and %.0f Hz' % tuple(middles))


def test_a_motors_pull_is_not_pure(r):
    """Magnets and shafts are not even: a motor's tone has others a turn of the motor away."""
    x = _drive((LOUD, 0.0, 0.0, 0.0, 0.0, 0.0))
    first, motor = voiced.voice('heli700').hubs[0].orders[0] * HEAD_RAD_S / math.tau, voiced.voice('heli700').made[0].motor.turns * HEAD_RAD_S / math.tau
    bare, beside = bench.tone(x, first), 0.5 * (bench.tone(x, first + motor) + bench.tone(x, first - motor))
    r.check("a motor's tone has a tenth of it a turn beside it", 0.05 < beside / bare < 0.25, '%.2f' % (beside / bare))
    rough = math.sqrt(max(0.0, _within(x, first - 7.0 * motor, first + 7.0 * motor) ** 2 - _within(x, first - 2.0, first + 2.0) ** 2)) / _within(x, first - 2.0, first + 2.0)
    r.check('... and what strays about it', 0.15 < rough < 0.6, '%.2f' % rough)


def test_a_frame_rings_at_its_beats(r):
    """What a drive shakes is louder at its frame's beats, and nowhere put out."""
    told = (0.0, 0.0, 0.0, 0.0, 0.0, LOUD)
    bare, framed = _drive(told), _drive(told, framed=True)
    beats = [hz for hz, _damps, _loud in voiced.voice('heli700').hubs[0].train.rings[1] if 400.0 < hz < 5000.0]
    at = [acoustics.level(_within(framed, 0.95 * hz, 1.05 * hz)) - acoustics.level(_within(bare, 0.95 * hz, 1.05 * hz)) for hz in beats]
    between = [acoustics.level(_within(framed, 0.97 * hz, 1.03 * hz)) - acoustics.level(_within(bare, 0.97 * hz, 1.03 * hz)) for hz in (math.sqrt(a * b) for a, b in zip(beats, beats[1:]))]
    r.check("a frame's beats are heard", min(at) > 3.0, ' '.join('%+.1f' % v for v in at) + ' dB')
    r.check('... and nothing between them is lost', min(between) > -6.0, ' '.join('%+.1f' % v for v in between) + ' dB')


def test_a_gear_carries_what_its_motor_gives(r):
    """Speeding up a head takes more than the air does: a start's gear is heard before its blades."""
    for kind in ('heli700', 'helicopter', 'heliquad'):
        voice = voiced.voice(kind)
        motor = voice.made[0].motor
        r.check("the %s's gear carries what its motor's amps give" % kind, motor.gives(1000.0, 50.0) == motor.nm_a * 5e4 and motor.gives(1000.0, 0.0) == 0.0, '%.0f W' % motor.gives(1000.0, 50.0))
        r.check('... and its hubs are told it', voice.works(voice.seen(_rising(voice))[0])[0][4] == motor.gives(1000.0, 50.0))


def _rising(voice):
    """A state of a craft on its pad, its motors at 1000 rad/s on 50 A, its pitch none."""
    drives = [v for k in range(4) for v in ((1000.0, 50.0) if k < voice.drives else (0.0, 0.0))]
    return [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, *bench.STILL, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, *drives, *bench.ALONE]


def test_a_train_is_laid_whole(r):
    """Every craft's lines lie within the places there are, and its table has each sound and beat."""
    for kind in voiced.KINDS:
        train = voiced.voice(kind).hubs[0].train
        most = max(round(often * train.turns) for _into, often, _loud, _first in train.lines)
        r.check("the %s's drive is laid in %d turns" % (kind, train.turns), 4 * most <= sound_worn.WORN and len(train.rolls) == sound_worn.WEARS, '%d lines, %d cycles at the most' % (len(train.lines), most))


TESTS = [test_a_drives_teeth_are_its_own, test_what_runs_rises_with_its_speed, test_a_motors_pull_is_not_pure, test_a_frame_rings_at_its_beats,
         test_a_gear_carries_what_its_motor_gives, test_a_train_is_laid_whole]
