"""The robot heard: what it strikes, its joints, the room about it, held to what each is reckoned by."""
import math

import numpy as np

from coaxial.audio import acoustics, robot, score as played
from coaxial.audio.laws import C, RHO, air
from tools.cores import sound
from tools.sim import walkstand

#: An ear so far off its pelvis, m; the pulse a foot is pressed with: when it begins, how long it lasts, s, how much, N.
EAR, BEGINS_S, LASTS_S, PRESSED_N = (-2.3, 1.5, 2.7, 0.7071, 0.0, 0.7071), 0.5, 0.012, 400.0
#: How near a waveform is its own reckoning, a share of its peak; how near a level, dB; a decay's time, a share; what a head takes of the treble that
#: comes at its face, dB.
NEAR, NEAR_DB, NEAR_S, SHADED_DB = 0.03, 1.0, 0.1, 2.5
#: What is reckoned beside the engine goes in steps so short, s.
STEP_S = 1.0 / 384000.0


class Rustles(robot.Voice):

    """The robot's voice, its joints' motors and gears silent: its clothes alone."""

    def laws(self):
        whole, joints, rubs = super().laws()
        return whole, [0.0 if k % sound.LAW in (12, 16) else v for k, v in enumerate(joints)], rubs


def _octave(hz, middle):
    """Which of the `hz` lie in the octave about `middle`."""
    return (hz >= middle / math.sqrt(2.0)) & (hz < middle * math.sqrt(2.0))


def _heard(rows, *, ground=None, room=None, seconds=1.0, voiced=robot.Voice):
    """(each block's loudness, dB(A), the straight way's pressure at the head, Pa, the score) of a robot told `rows`, on a `ground`, in a `room`."""
    voice, k, loud, pressed = voiced(), 0, [], []
    engine = sound.engine(voice.hubs, sound.Air(C, RHO, floor=0.0), size=sound.ROBOT)
    assert engine is not None
    score = played.Score(engine.within(ground, room), voice)
    for n in range(round(seconds / played.BLOCK_S)):
        now = n * played.BLOCK_S
        while k < len(rows) and rows[k][robot.T] <= now + walkstand.TOLD_S:
            score.took([rows[k]], [])
            k += 1
        score.frame([now, now, 0.0, *EAR])
        loud.append(score.block(now + walkstand.CARD_S, True, walkstand.CARD_S) or 0.0)
        pressed.append(np.array(engine.pressed()[0], float))
    return np.array(loud), np.concatenate(pressed), score


def _told(seconds, bears=lambda t: 0.0, limb=0, hard=1.0, along=0.45, angle=lambda t: 0.0, joint='left_knee', torque=0.0):
    """The robot's rows as it stands so many `seconds`: one `limb` borne by `bears` (t), N, `hard` ground `along` its boards, m, one `joint` at
    `angle` (t), deg, on a `torque`, N m."""
    rows, passes = [], 0
    for n in range(1, round(seconds * walkstand.STATES) + 1):
        last = round(n * sound.PASS_HZ / walkstand.STATES)
        t = last / sound.PASS_HZ
        force = [v for p in range(passes + 1, last + 1) for v in ([0.0] * limb + [bears(p / sound.PASS_HZ)] + [0.0] * (len(robot.LIMBS) - limb - 1))]
        rows.append([t, 0.0, 0.0, 0.88, along, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, *(angle(t) if j == joint else 0.0 for j in robot.DRIVEN),
                     *(torque if j == joint else 0.0 for j in robot.DRIVEN), along, along, *([hard] * len(robot.LIMBS)), float(last - passes),
                     *force, *([0.0] * (robot.MOST * len(robot.LIMBS) - len(force)))])
        passes = last
    return rows


def _pulse(t):
    into = (t - BEGINS_S) / LASTS_S
    return PRESSED_N * 0.5 * (1.0 - math.cos(math.tau * into)) if 0.0 < into < 1.0 else 0.0


def _pulses(t):
    """`_pulse` ten times a second."""
    return _pulse(BEGINS_S + math.fmod(t, 0.1))


def _smoothed(count, borne=_pulse):
    """What is `borne` in `count` steps as the passes tell it: a cubic spline by its value at each."""
    at = np.arange(count) * STEP_S * sound.PASS_HZ
    whole = np.floor(at).astype(int)
    x, told = at - whole, np.array([borne(n / sound.PASS_HZ) for n in range(-1, int(at[-1]) + 4)])
    y = 1.0 - x
    parts = (y ** 3 / 6.0, (3.0 * x ** 3 - 6.0 * x ** 2 + 4.0) / 6.0, (3.0 * y ** 3 - 6.0 * y ** 2 + 4.0) / 6.0, x ** 3 / 6.0)
    return sum(part * told[whole + k] for k, part in enumerate(parts)).tolist()


def _rung(ground, limb, along):
    """What `_pulse` on a `limb` is heard as a metre off, Pa, reckoned apart in small steps: its sole a mass on a spring, each of the boards' beats
    another that given force swings."""
    hz, gives = ground.soles[limb]
    bay = along / robot.JOISTS_M - math.floor(along / robot.JOISTS_M)
    sole, beats = [0.0, 0.0], [[0.0, 0.0] for _ in range(4)]
    w, out = math.tau * hz, []
    ws = [math.tau * ground.board_hz * (k + 1) ** 2 for k in range(4)]
    for force in _smoothed(round((BEGINS_S + 0.2) / STEP_S)):
        given, heard = sole[0], 0.0
        sole[1] += STEP_S * (w * w * (force - sole[0]) - gives * w * sole[1])
        sole[0] += STEP_S * sole[1]
        for k, beat in enumerate(beats):
            acc = given - ground.board_rings * ws[k] * beat[1] - ws[k] * ws[k] * beat[0]
            beat[1] += STEP_S * acc
            beat[0] += STEP_S * beat[1]
            heard += acc * math.sin((k + 1) * math.pi * bay) / (k + 1)
        out.append(ground.loud * heard)
    return np.array(out[::round(1.0 / (STEP_S * sound.RATE))])


def test_a_foot_comes_down_on_boards(r):
    """A foot pressed, its sole's hiss apart: the pressure at the ear what its sole's spring and the boards' beats make of the force, by a reckoning of its
    own, over how far off it is; on a joist, on a mattress and as it only stands, nothing."""
    ground, along = robot.ground()._replace(tread=0.0), 0.25
    _loud, p, _score = _heard(_told(1.2, _pulse, along=along), ground=ground)
    far = math.dist((0.0, 0.88, along), EAR[:3])
    apart = _rung(ground, 0, along) / far
    at = int(np.argmax(np.abs(np.correlate(p, apart[round(BEGINS_S * sound.RATE):], 'valid'))))
    mine, theirs = p[at:at + 4800], apart[round(BEGINS_S * sound.RATE):round(BEGINS_S * sound.RATE) + 4800]
    off = float(np.abs(mine - theirs).max() / np.abs(theirs).max())
    r.check('a foot on the boards is heard as its sole and those swing', off < NEAR, '%.1f %% off, %.2f Pa at the most' % (100.0 * off, np.abs(mine).max()))
    late = at / sound.RATE - BEGINS_S
    r.check('... as late as it is far, and the page is ahead', abs(late - far / C + 0.75 * played.BLOCK_S) < 0.02, '%.1f ms, %.2f m' % (1e3 * late, far))
    still = {'on a joist': _told(1.2, _pulse, along=robot.JOISTS_M), 'on a mattress': _told(1.2, _pulse, along=along, hard=robot.THROUGH_FOAM),
             'standing': _told(1.2, lambda _t: 250.0, along=along)}
    left = {name: float(np.abs(_heard(rows, ground=ground)[1]).max()) for name, rows in still.items()}
    r.check('and nothing on a joist, on a mattress, or as it stands', all(v < 1e-3 * np.abs(p).max() for v in left.values()),
            ', '.join('%s %.1e Pa' % row for row in left.items()))


def test_a_sole_hisses_as_it_is_pressed(r):
    """A sole pressed ten times a second, its boards apart: the hiss at the ear as strong as how fast the force comes on through the sole makes it by a
    reckoning of its own; a foot that lets go of the boards at once is not heard to."""
    ground = robot.ground()._replace(loud=1e-12)
    _loud, p, _score = _heard(_told(4.2, _pulses), ground=ground, seconds=4.0)
    hz, gives = ground.soles[0]
    w, swings, given = math.tau * hz, [], [0.0, 0.0]
    for force in _smoothed(round(0.1 / STEP_S), _pulses):
        given[1] += STEP_S * (w * w * (force - given[0]) - gives * w * given[1])
        given[0] += STEP_S * given[1]
        swings.append(ground.tread * max(0.0, given[1]) ** 1.5)
    wants = math.sqrt(sum(v * v for v in swings) * STEP_S / 0.1)
    got = math.dist((0.0, 0.88, 0.45), EAR[:3]) * float(np.sqrt((p[round(sound.RATE):round(3.8 * sound.RATE)] ** 2).mean()))
    r.check('a sole hisses by how fast it is pressed', abs(got / wants - 1.0) < 0.15, '%.2f of %.2f mPa' % (1e3 * got, 1e3 * wants))
    stands, leaves = ((lambda t, way=way: 0.5 * PRESSED_N * (1.0 + way * math.tanh((t - BEGINS_S) / LASTS_S))) for way in (1.0, -1.0))
    on, off = (float((_heard(_told(1.2, bears), ground=ground)[1] ** 2).sum()) for bears in (stands, leaves))
    r.check('and next to none as it lets go', off < 0.1 * on, '%.3f of its landing' % (off / on))


def test_a_joint_is_its_motor_and_its_rollers(r):
    """A knee turned at a steady pace: its motor's first tone at twice its electrical turn and its rollers' once a turn of the motor each, as loud as
    `acoustics` has them out of a housing and through a pair of jeans, over how far off it is."""
    w, torque = 5.0, 20.0
    rows = _told(1.2, angle=lambda t: math.degrees(w * t), torque=torque)
    _loud, p, _score = _heard(rows)
    drive, box = robot.motor('left_knee'), robot.drives.box('left_knee')
    turns = w * drive.turns / math.tau
    x = p[-24000:] * np.hanning(24000)
    spectrum, hz = np.abs(np.fft.rfft(x)) / 6000.0, np.fft.rfftfreq(24000, 1.0 / sound.RATE)
    amps = torque / drive.kt
    whine = acoustics.force_wave_pa(drive.slots, drive.pairs, drive.can_m2, w * drive.turns, amps * drive.flux)
    wants = {'its motor': (2.0 * drive.pairs * turns, robot.HOUSED * whine),
             'its rollers': (box['ratio'] * turns, 10.0 ** (robot.ROLLS_DB / 20.0) * acoustics.gear_pa(torque * w)[0])}
    far, said = math.dist((0.0, 0.88, 0.45), EAR[:3]), []
    for name, (at, pa) in wants.items():
        near = np.abs(hz - at) < 12.0
        got = float(np.sqrt((spectrum[near] ** 2).sum() / 1.5))
        said.append((name, at, float(hz[near][np.argmax(spectrum[near])]), got * far / (pa * acoustics.let_out(at, robot.worn('left_knee')))))
    r.check('a joint is heard where its motor and its rollers go round', all(abs(at - peak) < 4.0 for _n, at, peak, _s in said),
            ', '.join('%s %.0f Hz at %.0f' % row[:3] for row in said))
    r.check('... and as loud', all(0.75 < share < 1.25 for *_row, share in said), ', '.join('%s %.2f of it' % (n, s) for n, _a, _p, s in said))


def _roomed(room):
    """An engine of the robot's in a `room`, as it is begun."""
    return sound.engine(robot.Voice().hubs, air(), size=sound.ROBOT).within(room=room)


def test_the_room_lasts_as_long_as_its_walls_let_it(r):
    """A room laid a second long and so loud: the robot's jeans, rubbed in it till they stand, die away by 60 dB in that time; a click has as much of
    it as is laid, to 4 kHz; and a sole's hiss is louder than in the open by as much as that is over what comes straight, and by what the head's own shadow
    takes of that alone."""
    room, stops = sound.Room(1.6, 1.0, 1e6, 96.0), 1.6
    inside = _heard(_told(3.0, angle=lambda t: math.degrees(5.0 * min(t, stops)), joint='left_hip'), room=room, seconds=2.8, voiced=Rustles)[0]
    after, steady = np.arange(len(inside)) * played.BLOCK_S, float(np.median(inside[110:150]))
    span = (inside > steady - 35.0) & (inside < steady - 5.0) & (after > stops)
    slope = np.polyfit(after[span], inside[span], 1)[0]
    r.check('a sound in a room dies away as that is laid', abs(-60.0 / slope - room.lasts_s) < NEAR_S * room.lasts_s, '%.2f s of %.2f' % (-60.0 / slope, room.lasts_s))
    click = np.array(_roomed(room).clicked(room.lasts_s), float).reshape(-1, 2)
    heard, hz = np.abs(np.fft.rfft(click, axis=0)) ** 2, np.fft.rfftfreq(len(click), 1.0 / sound.RATE)
    over = 10.0 * math.log10(float(heard[(hz > 100.0) & (hz < 4000.0)].mean()) / room.loud ** 2)
    r.check('it is as loud as that is laid', abs(over) < NEAR_DB, '%.1f dB over' % over)
    blow, hiss, far = _told(2.4, _pulse), robot.ground()._replace(loud=1e-12), math.dist((0.0, 0.88, 0.45), EAR[:3])
    sums = [10.0 * math.log10(float((10.0 ** (_heard(blow, ground=hiss, room=within, seconds=2.2)[0] / 10.0)).sum())) for within in (room, None)]
    more, wants = sums[0] - sums[1], 10.0 * math.log10(1.0 + (room.loud * far) ** 2)
    r.check('and is as much louder as its walls give back', -NEAR_DB < more - wants < SHADED_DB, '%.1f dB, %.1f asked' % (more, wants))
    lodge = robot.lodge()
    r.check("the lodge is a furnished timber room", 0.4 < lodge.lasts_s < 0.8 and 0.5 < lodge.loud < 1.0, '%s' % (lodge,))


def test_the_room_rings_as_a_room_and_no_box(r):
    """The lodge's answer to a click: 30 ms on its echoes lie as close as noise (Abel and Huang's density, one where the samples are a normal's), no tone
    of it stands out as a tin's do - a noise's tones stray 5.6 dB, sixteen lines' strayed 8.9 -, and two ears have its low tones alike, not its high."""
    lodge = robot.lodge()
    click = np.array(_roomed(lodge).clicked(lodge.lasts_s), float).reshape(-1, 2)
    about = click[round(0.02 * sound.RATE):round(0.04 * sound.RATE), 0]
    under = np.hanning(len(about)) / np.hanning(len(about)).sum()
    dense = float((under * (np.abs(about) > math.sqrt((under * about * about).sum()))).sum()) / math.erfc(math.sqrt(0.5))
    r.check('the room is as dense as noise 30 ms on', dense > 0.75, '%.2f of it' % dense)
    late = click[round(0.05 * sound.RATE):] * (10.0 ** (3.0 * np.arange(0.05, len(click) / sound.RATE, 1.0 / sound.RATE) / lodge.lasts_s))[:, None]
    hz = np.fft.rfftfreq(len(late), 1.0 / sound.RATE)
    tones = np.fft.rfft(late * np.hanning(len(late))[:, None], axis=0)
    strays = {f: float((20.0 * np.log10(np.abs(tones[_octave(hz, f), 0]))).std()) for f in (500, 1000, 2000)}
    r.check('and none of its tones rings', max(strays.values()) < 7.0, ', '.join('%d Hz %.1f dB' % row for row in strays.items()))
    whole = np.fft.rfft(click, axis=0)
    freqs = np.fft.rfftfreq(len(click), 1.0 / sound.RATE)
    alike = {f: float(abs((whole[_octave(freqs, f), 0] * whole[_octave(freqs, f), 1].conj()).sum())
                      / math.sqrt(np.prod((np.abs(whole[_octave(freqs, f)]) ** 2).sum(axis=0)))) for f in (125, 2000)}
    r.check('two ears have its low tones alike and not its high', alike[125] > 0.8 and alike[2000] < 0.4, ', '.join('%d Hz %.2f' % row for row in alike.items()))


def test_a_robot_that_stands_is_silent_and_a_page_that_labours_cracks_nothing(r):
    """The stand's walk: silent while it stands, a step's thump and a joint's whine as it walks; and with states lost on the way, as a page that
    labours loses them, as loud and no sharper."""
    rows = walkstand.states()
    whole, p, _score = _heard(rows, ground=robot.ground(), room=robot.lodge(), seconds=5.0)
    lossy, q, _lossy = _heard([row for n, row in enumerate(rows) if n % 5 != 3], ground=robot.ground(), room=robot.lodge(), seconds=5.0)
    r.check('a robot that stands still makes no sound', whole[10:90].max() < 1.0, '%.1f dB(A)' % whole[10:90].max())
    walks = whole[120:390]
    r.check('one that walks is heard, its steps over its joints', 30.0 < np.median(walks) < 60.0 and walks.max() - np.median(walks) > 3.0,
            '%.0f dB(A), its steps %.0f' % (np.median(walks), walks.max()))
    sharp, sharper = (float(np.abs(np.diff(x[60000:180000], 2)).max()) for x in (p, q))
    r.check('states lost on the way are bridged', abs(np.median(lossy[120:390]) - np.median(walks)) < 1.5 and sharper < 1.5 * sharp,
            '%.1f dB(A), %.2f times as sharp' % (np.median(lossy[120:390]), sharper / sharp))


def test_the_robots_state_is_told_whole(r):
    """A state of the robot's own process as its sound takes it: what its soles bear is its weight, each limb's a pass apart."""
    from machine.process import worker
    s = worker.session()
    for _pass in range(200):
        worker.stepped(s)
    first = robot.raw(worker.told(s), 3)
    for _pass in range(17):
        worker.stepped(s)
    raw = robot.raw(worker.told(s), 3)
    last, bears = robot.Voice.bears(raw)
    rows = np.array(bears).reshape(-1, len(robot.LIMBS))
    weighs = 9.81 * sum(robot.weighs().values())
    r.check("the robot's state is told its sound whole", len(raw) == len(first) == robot.RAW and len(rows) == 17 and raw[robot.SCENE] == 3.0
            and abs(last - s['g']['t']) < 1e-9, '%d doubles, %d passes' % (len(raw), len(rows)))
    r.check('its feet bear it', abs(rows[:, :robot.FEET].sum(axis=1).mean() / weighs - 1.0) < 0.05 and not rows[:, robot.FEET:].any(),
            '%.0f of %.0f N' % (rows[:, :robot.FEET].sum(axis=1).mean(), weighs))


TESTS = (test_a_foot_comes_down_on_boards, test_a_sole_hisses_as_it_is_pressed, test_a_joint_is_its_motor_and_its_rollers, test_the_room_lasts_as_long_as_its_walls_let_it,
         test_the_room_rings_as_a_room_and_no_box,
         test_a_robot_that_stands_is_silent_and_a_page_that_labours_cracks_nothing, test_the_robots_state_is_told_whole)
