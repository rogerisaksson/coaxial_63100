"""A craft's drive held to its own wheels and to a filmed 700's start: lines, rush and bell."""
import functools
import math

import numpy as np

import sound_field_kit as field
from coaxial.audio import acoustics, fields, loads, robot, trains, voiced
from tools.cores import sound, sound_worn
from tools.sim import soundbench as bench

#: How fast the 700's head stands here, rad/s; how loud its teeth and what runs are told, Pa.
HEAD_RAD_S, LOUD = 200.0, 0.1
#: The 700's ring's teeth, and its planets, by which those swing.
RING, PLANETS = 57, 3
#: A 700 on its pad, x, up and z, m, and how far off its ear stands along z.
PAD_M, OFF_M = (-3.2, 0.15, 3.8), 5.4
#: The rush of one filmed there from 73 to 220 turns a second of its motor, dB a third octave by its Hz, the wind's own taken off; how far ours may lie.
RUSH_DB = {630: -0.5, 790: 0.5, 1000: 3.7, 1260: 1.7, 1590: 0.1, 2000: 2.3, 2520: 4.0, 3170: 5.5, 4000: 3.0, 5040: 0.0, 6350: -4.9, 8000: -5.0, 10080: -10.4}
NEAR_DB = 2.5
#: How high its motor's line of ten a turn stood over that, dB, by its turns a second, in the width of a window of 170 ms; how far ours may lie, that has no camera's noise and no wind's.
TENS, WIDE_HZ, LINES_BY = {120.0: 9.0, 170.0: 12.0, 240.0: 13.0}, 8.8, (-3.0, 9.0)
#: The line of its cogs, sixty a turn, at so many turns a second, before they came by its bell.
COGS, CRAWLS = 60, (37.0, 13.0)
#: A line is read at speeds so near each other: at one alone the floor's image may put it out.
ROUND = (0.90, 0.94, 0.98, 1.02, 1.06, 1.10)
#: As it idles it lay so far under its own full speed, dB; those speeds of ours, turns a second, with their amps.
IDLES_DB, IDLES, FLIES = 32.0, (14.0, 0.2), (413.0, 22.0)
#: How far under a drive at its work what lies on its frame chatters, dB: a little.
CHATTER_DB = (-28.0, -8.0)
#: A bought joint's motor with its planets, dB a metre off: 55 and at the most 60 at 65 cm (CubeMars, AK80-9).
MAKERS_DB = (51.3, 56.3)


def _drive(tones, rad_s=HEAD_RAD_S, *, framed=False, seconds=2.4):
    """The pressure of the 700's drive alone at 1 m, its `tones` told; its frame's beats or none."""
    hub = voiced.voice('heli700').hubs[0]
    frame = hub.train.frame
    train = hub.train if framed else hub.train._replace(frame=frame._replace(plain=1.0, beats=tuple((hz, damps, 0.0) for hz, damps, _loud in frame.beats), chats=0.0))
    none = (0.0,) * sound.STRIPS
    alone = bench.motor()[1]._replace(orders=hub.orders, train=train, thrust=none, torque=none, volumes=none)
    rig = bench.Rig([alone], bursts=0.0)
    return rig.recorded(lambda _t: bench.Told([sound.Load(rad_s, 0.0, 0.0, tones=tones)]), seconds)[round(0.4 * sound.RATE):] * bench.MIC_M


def test_a_drives_teeth_are_its_own(r):
    """The ring's teeth go by as often as its head turns, its planets either side of them."""
    x, turns = _drive((0.0, 0.0, 0.0, 0.0, LOUD, 0.0)), HEAD_RAD_S / math.tau
    bite, beside = (bench.tone(x, often * turns) for often in (RING, RING + PLANETS))
    r.check("the ring's teeth are the loudest near them", bite > 3.0 * bench.tone(x, (RING + 1.5) * turns), '%.3g Pa' % bite)
    r.check('... its planets a fifth of that and more beside them', 0.1 < beside / bite < 0.5, '%.2f' % (beside / bite))
    told = acoustics.level(float(x.std())) - acoustics.level(trains.SHARES[sound_worn.TEETH] * trains.WHOLE * LOUD)
    r.check('... and all of it as loud as it is told', abs(told) < 1.0, '%+.1f dB' % told)


@functools.cache
def _on_its_pad(turns, amps, seconds=2.6):
    """What an ear by a 700 hears of its drive alone on its pad, its motor at so many `turns` a second on `amps`, Pa."""
    voice, none = voiced.voice('heli700'), (0.0,) * sound.STRIPS
    made, hub = voice.made[0], voice.hubs[0]
    w, (x, up, z) = turns * math.tau, PAD_M
    load = sound.Load(w / made.motor.turns, 0.0, 0.0, tones=loads._tones(made, w / made.motor.turns, amps, made.motor.gives(w, amps)))
    alone = bench.motor()[1]._replace(orders=hub.orders, train=hub.train, thrust=none, torque=none, volumes=none)
    return field._heard(fields.around('heli700'), field._still(x, up, z), seconds, load=load, hub=alone, ear=lambda _t: (x, 1.7, z - OFF_M, *field.EAR[3:]))[:, 0]


def _rush(x, hz, wide):
    """What rushes of `x` about `hz`, Pa2 a Hz, whatever lines stand in it: `wide` either way, a share."""
    f, p = bench.spectrum(x)
    return float(np.median(p[(f > hz / wide) & (f < hz * wide)])) / math.log(2.0)


def _stands(turns, amps, often):
    """How high the line `often` a turn stands over what rushes round it, dB, about so many `turns` a second."""
    got = []
    for by in ROUND:
        x, hz = _on_its_pad(by * turns, amps, 1.1), by * turns * often
        got.append(bench.tone(x, hz) ** 2 / (WIDE_HZ * _rush(x, hz, 1.1)))
    return 10.0 * math.log10(sum(got) / len(got))


def test_what_rushes_keeps_its_colour(r):
    """A frame rings at its own beats however fast what shakes it turns: laid round a turn it would go up an octave."""
    middles = []
    for rad_s in (HEAD_RAD_S, 0.5 * HEAD_RAD_S):
        f, p = bench.spectrum(_drive((0.0, 0.0, 0.0, 0.0, 0.0, LOUD), rad_s, framed=True))
        on = (f > 30.0) & (f < 20e3)
        middles.append(math.exp(float(np.sum(p[on] * np.log(f[on])) / p[on].sum())))
    r.check('at half the speed what rushes has less treble and lies where it lay', 0.0 < math.log2(middles[0] / middles[1]) < 0.25, '%.0f and %.0f Hz' % tuple(middles))


def test_a_700s_rush_is_a_filmed_ones(r):
    """By third octaves, on its pad."""
    x = _on_its_pad(150.0, 18.0)
    ours = {hz: 10.0 * math.log10(_rush(x, hz, 2.0 ** (1.0 / 6.0))) for hz in RUSH_DB}
    middle = sum(ours.values()) / len(ours)
    off = {hz: ours[hz] - middle - told for hz, told in RUSH_DB.items()}
    r.check('no third octave of it %g dB off the film' % NEAR_DB, max(map(abs, off.values())) < NEAR_DB, ' '.join('%d:%+.1f' % v for v in off.items()))


def test_a_700s_motor_stands_out_as_a_filmed_ones(r):
    """Ten a turn of ten poles, and sixty of their cogs: over what rushes, no more and no less."""
    got = {turns: _stands(turns, 18.0, 10) for turns in TENS}
    mean = sum(got.values()) / len(got) - sum(TENS.values()) / len(TENS)       # one of them by itself may lie where the floor's image puts it out
    r.check('its poles are heard over the rush as they were', LINES_BY[0] < mean < LINES_BY[1], ' '.join('%.0f:%.0f' % v for v in got.items()) + ' dB, %+.1f on the whole' % mean)
    slow, told = CRAWLS
    crawls = _stands(slow, 4.0, COGS)
    r.check('... and its cogs at %g turns a second' % slow, LINES_BY[0] < crawls - told < LINES_BY[1], '%.0f dB' % crawls)


def test_a_bell_pings_as_its_cogs_come_by(r):
    """A note comes up as a 700's motor leaves the speed its drive locks at."""
    rings = trains.BELL[0] / COGS
    at, *beside = (bench.tone(_on_its_pad(turns, 8.0), COGS * turns) for turns in (rings, 0.6 * rings, 1.6 * rings))
    r.check('its cogs ring its bell at %.0f turns a second' % rings, at > 2.0 * max(beside), ' '.join('%.2g' % v for v in (at, *beside)) + ' Pa')


def test_a_start_begins_softly(r):
    """A 700 that idles is heard as far under itself at speed as a filmed one."""
    idles, flies = (acoustics.level(float(_on_its_pad(*how).std())) for how in (IDLES, FLIES))
    r.check('a 700 idles %g dB and more under its flight' % IDLES_DB, flies - idles > IDLES_DB, '%.0f and %.0f dB' % (idles, flies))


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


def test_one_model_has_every_machine(r):
    """Each craft's and each of the robot's drives is its own numbers (`trains.Drive`) in one builder; its lines lie within the places there are."""
    told = {kind: voiced.voice(kind).hubs for kind in voiced.KINDS}
    told['robot'] = robot.Voice().hubs
    for kind, hubs in told.items():
        kinds = list(dict.fromkeys(hub.train for hub in hubs if hub.train is not None))
        most = max(round(often * train.turns[into // 2]) for train in kinds for into, often, _loud, _first in train.lines)
        room = sound.ROBOT if kind == 'robot' else sound.CRAFT
        r.check("the %s's drives are laid whole" % kind, 4 * most <= sound_worn.WORN and len(kinds) <= room.trains, '%d of %d kinds, %d cycles at the most' % (len(kinds), room.trains, most))


def test_a_joints_motor_is_as_loud_as_its_maker_has_it(r):
    """One law from a 700's drive to a robot's joint: a motor of 1 N m with its planets at 3 510 rpm."""
    fast = 3510.0 / 60.0 * math.tau
    unit = trains.Drive(21, 36, 1.0, fast, 0.485, 1.0 * fast)
    told = trains.level(unit)
    r.check("a joint's motor is as loud as its maker measured", MAKERS_DB[0] - 2.0 < told < MAKERS_DB[1] + 2.0, '%.1f dB(A) a metre off, theirs %.1f to %.1f' % (told, *MAKERS_DB))


def test_what_is_lighter_rings_higher_and_what_is_printed_shorter(r):
    """A frame by its weight and by what it is of."""
    seven, light, printed = (trains.framed(kg, held, LOUD) for kg, held in ((trains.KG, 'plates'), (trains.KG / 8.0, 'plates'), (trains.KG, 'printed')))
    r.check('an eighth of the weight rings an octave higher', all(abs(b[0] / a[0] - 2.0) < 1e-9 for a, b in zip(seven.beats, light.beats)), '%.0f and %.0f Hz' % (seven.beats[1][0], light.beats[1][0]))
    r.check('printed composite rings half as long as plates', all(abs(b[1] / a[1] - 2.0) < 1e-9 for a, b in zip(seven.beats, printed.beats) if b[1] < 1.0))
    gave = [acoustics.level(math.sqrt(sum(trains._heard(40.0 * k) * trains.shaken(40.0 * k, frame) for k in range(1, 1200)))) for frame in (seven, printed)]
    r.check('... and is as loud with what rushes', abs(gave[0] - gave[1]) < 0.5, '%.1f dB less' % (gave[0] - gave[1]))


def _chattered(loud, seed=1):
    """(what a 700's rush `loud` is heard as, its frame's covers chattering, less the same with none; that rush), Pa."""
    hub, none = voiced.voice('heli700').hubs[0], (0.0,) * sound.STRIPS
    got = []
    for chats in (trains.CHATS, 0.0):
        train = hub.train._replace(frame=hub.train.frame._replace(chats=chats))
        alone = bench.motor()[1]._replace(orders=hub.orders, train=train, thrust=none, torque=none, volumes=none)
        rig = bench.Rig([alone], bursts=0.0, seed=seed)
        got.append(rig.recorded(lambda _t: bench.Told([sound.Load(HEAD_RAD_S, 0.0, 0.0, tones=(0.0, 0.0, 0.0, 0.0, 0.0, loud))]), 4.0)[round(0.4 * sound.RATE):])
    return got[0] - got[1], got[1]


def test_what_lies_on_a_frame_chatters_a_little(r):
    """Covers on a frame, gimbals, leads: none as it goes softly, a little as it goes at its work, now this beat and now that."""
    work = math.sqrt(2.0) * acoustics.pa(trains.RUNS_DB)
    (faint, soft), (chats, whole), (others, _whole) = _chattered(0.1 * work), _chattered(work), _chattered(work, seed=7)
    under = acoustics.level(float(chats.std())) - acoustics.level(float(whole.std()))
    r.check('a frame that hardly shakes has nothing chatter', float(faint.std()) < 1e-3 * float(soft.std()), '%.1e of it' % (faint.std() / soft.std()))
    r.check('... and at its work a little does', CHATTER_DB[0] < under < CHATTER_DB[1], '%.0f dB under the rest' % under)
    parts = np.array([part.std() for part in np.array_split(chats, 24)])
    r.check('... now more, now less, no two starts alike', float(parts.std() / parts.mean()) > 0.25 and abs(float(np.corrcoef(chats, others)[0, 1])) < 0.9,
            'strays %.2f, %.2f alike' % (parts.std() / parts.mean(), np.corrcoef(chats, others)[0, 1]))


TESTS = [test_a_drives_teeth_are_its_own, test_what_rushes_keeps_its_colour, test_a_700s_rush_is_a_filmed_ones, test_a_700s_motor_stands_out_as_a_filmed_ones,
         test_a_bell_pings_as_its_cogs_come_by, test_a_start_begins_softly, test_a_gear_carries_what_its_motor_gives, test_one_model_has_every_machine,
         test_a_joints_motor_is_as_loud_as_its_maker_has_it, test_what_is_lighter_rings_higher_and_what_is_printed_shorter, test_what_lies_on_a_frame_chatters_a_little]
