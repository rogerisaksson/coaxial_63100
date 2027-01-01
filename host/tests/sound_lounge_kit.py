"""What plays in the lodge: as loud as a talk bears beside it, even, dull, one seed one way."""
import math
import time

import numpy as np

from coaxial.audio import acoustics, lounge, robot, score as played
from sound_radio_kit import _ear_db
from sound_robot_kit import _told
from tools.cores import sound
from tools.sim import walkstand

#: How long it is listened to, s, and from when: as it has come.
LISTENS_S, FROM_S = 84.0, 4.0
#: How near what it is laid to be it is, dB; how much louder or softer half a second of it is than its middle, dB; what of it lies over 4 kHz, dB under it.
NEAR_DB, SWINGS_DB, SHARP_DB = 1.5, 7.0, -30.0
#: One who talks at ease a metre off, dB(A) (ISO 9921), and how far over what plays a talk loses no word, dB.
TALKS_DB, CLEAR_DB = 54.0, 12.0
#: How much of a second may be spent making a second of it, on a loaded runner.
SPENT = 0.15


def _tune(seed=1):
    return lounge.Lounge(sound.library(sound.ROBOT), seed)


def _blocks(tune, seconds):
    """`seconds` of the `tune`, left and right, Pa."""
    return np.concatenate([np.frombuffer(tune.block(), np.float32).reshape(-1, 2).copy() for _ in range(round(seconds / lounge.BLOCK_S))]).astype(float)


def _db(x):
    """How loud `x` is to an ear, dB(A)."""
    return _ear_db(x) + acoustics.level(1.0)


def test_the_lodges_tune_lets_a_talk_be(r):
    """A minute and more of it: how loud, how even, how sharp."""
    began, tune = time.perf_counter(), _tune()
    x = _blocks(tune, LISTENS_S)[round(FROM_S * sound.RATE):]
    spent = (time.perf_counter() - began) / LISTENS_S
    loud = [_db(x[:, side]) for side in (0, 1)]
    r.check('it is as loud as it is laid, at either ear', all(abs(v - lounge.LOUD_DB) < NEAR_DB for v in loud), '%.1f and %.1f dB(A) of %.0f' % (*loud, lounge.LOUD_DB))
    r.check('... and a talk at ease loses no word to it', max(loud) < TALKS_DB - CLEAR_DB, '%.0f dB under one' % (TALKS_DB - max(loud)))
    half = round(0.5 * sound.RATE)
    parts = np.array([_db(x[k:k + half].mean(axis=1)) for k in range(0, len(x) - half, half)])
    r.check('nothing in it leaps', np.abs(parts - np.median(parts)).max() < SWINGS_DB, '%.0f to %.0f dB(A)' % (parts.min(), parts.max()))
    power, hz = np.abs(np.fft.rfft(x[:, 0])) ** 2, np.fft.rfftfreq(len(x), 1.0 / sound.RATE)
    sharp = 10.0 * math.log10(float(power[hz > 4000.0].sum() / power[hz > 200.0].sum()))
    r.check('... and nothing is sharp', sharp < SHARP_DB, '%.0f dB of it over 4 kHz' % sharp)
    r.check('a second of it costs next to nothing', spent < SPENT, '%.0f ms' % (1e3 * spent))


def test_the_lodges_tune_goes_one_way_a_seed(r):
    """Two of one seed, and one of another."""
    one, again, other = (_blocks(_tune(seed), 8.0) for seed in (3, 3, 4))
    r.check('one seed plays one way', np.array_equal(one, again))
    r.check('... and another another', not np.array_equal(one, other))


def _stood(plays, seconds=3.0):
    """How loud a robot that stands is heard, dB(A), a block after another, with what `plays` there."""
    (engine, voice), rows, loud, frames = robot.heard_by(), _told(seconds + 1.0, lambda _t: 160.0), [], 0
    voice.plays = plays
    score = played.Score(engine, voice)
    ear, right = robot.heard_from((walkstand.EYE, walkstand.RIGHT), walkstand.STANDS_M)
    for n in range(round(seconds / played.BLOCK_S)):
        now = n * played.BLOCK_S
        while rows and rows[0][robot.T] <= now + walkstand.TOLD_S:
            score.took([rows.pop(0)], [])
        while frames / walkstand.FRAMES <= now:
            score.frame([frames / walkstand.FRAMES, frames / walkstand.FRAMES, 0.0, *ear, *right])
            frames += 1
        loud.append(score.block(now + walkstand.CARD_S, True, walkstand.CARD_S) or 0.0)
    return np.array(loud)


def test_the_robots_page_plays_it(r):
    """What a page is given to hear the robot by, and that robot standing."""
    _engine, voice = robot.heard_by()
    r.check('the lodge has its tune', isinstance(voice.plays, lounge.Lounge))
    tune = _tune()
    _blocks(tune, FROM_S)
    silent, plays = _stood(None), _stood(tune)
    r.check('a robot that stands is heard by it alone', silent[50:].max() < 1.0 and abs(float(np.median(plays[50:])) - lounge.LOUD_DB) < SWINGS_DB,
            '%.0f and %.0f dB(A)' % (np.median(silent[50:]), np.median(plays[50:])))


TESTS = (test_the_lodges_tune_lets_a_talk_be, test_the_lodges_tune_goes_one_way_a_seed, test_the_robots_page_plays_it)
