"""What a flying page has played when: its sound on a made-up computer, calm, loaded, with no card.

`coaxial.audio.heard` from its rings to its card, as `serve` runs it. The computer is a `Desk`: its clock, a card that plays by it,
the page's own beat and playback (`terminal.ui.beat`, `terminal.views.playback`) over a flight ahead of it, frames that take as long
as they are told to and the sound's process woken late: nothing hangs on how loaded the host is that runs it. A kit of
tests/test_sound.py."""
import collections
import ctypes
import importlib
import math
import os
import sys
import tempfile
import time

import numpy as np

from coaxial.audio import heard, score, speaker, told as flown, voiced
from machine import sown
from machine.aircraft import touched
from terminal.pages.aerobat import NAME as KIND
from terminal.ui.beat import Beat
from terminal.views.playback import Playback
from tools.cores import sound

#: A calm page's frame's drawing, s, thirty of them a second; how far a flight runs ahead of what its page has shown (`machine.process.apart`), a state's time, s.
DRAWN_S, FRAME_S, LEAD_S, STATE_S = 0.02, 1.0 / 30.0, 0.15, 0.02
#: The craft's way: round the eye at its height, rad/s, m off, m up - so nothing but the page and the card can bend a tone.
ROUND, OFF_M, UP_M = 0.8, 8.0, 3.0
#: The motor's speed, rad/s, and the tone it is known by, Hz: 42 a turn; how long a stretch of that is read over, samples.
DRIVE, READ = 400.0, 2401
TONE_HZ = 42.0 * DRIVE / math.tau
#: The pictures a page keeps of those it asked for; the silence a card is given, frames; ALSA's library told of no card but its null one.
ASKED, SILENCE, NULL_CARD = 8, 12000, 'pcm.default { type null }\nctl.default { type null }\n'


def _raw(t, scene):
    """The craft at `t` in `scene`: round the eye, its motor at a speed (`coaxial.audio.told`'s row)."""
    a = ROUND * t + scene
    vel = (OFF_M * ROUND * math.cos(a), 0.0, -OFF_M * ROUND * math.sin(a))
    return [t, float(scene), OFF_M * math.sin(a), UP_M, OFF_M * math.cos(a), *vel, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, *vel,
            0.6, 0.0, 0.0, 0.0, 0.1, DRIVE, 20.0, *(0.0,) * 6, 0.0, 2.0, 1.0, 3.0, 0.0, *touched.NOTHING, 0.0]


class Desk:

    """A computer made up: `takes(k, wall)` s the k-th frame's work, begun at `wall`, `naps(k)` s the sound's process sleeps past its k-th turn, `flies(wall)`
    the (flight's time, scene) it could have reached by then, `on(wall)` whether its sound is asked for, `behind(k)` how many
    frames ago the picture the k-th shows was asked for."""

    def __init__(self, seconds, takes=lambda _k, _wall: DRAWN_S, naps=lambda _k: 0.0, flies=lambda wall: (wall, 0), on=lambda _wall: True, *,
                 behind=lambda _k: 1):
        self.seconds, self.takes, self.naps, self.flies, self.on, self.behind = seconds, takes, naps, flies, on, behind
        self.words, self.least = [0.0] * heard.WORDS, 1440
        self.states, self.frames = heard.Ring(score.STATES, flown.RAW), heard.Ring(heard.FRAMES, heard.FRAME)
        self.now, self.ends, self.turn, self.dry, self.blocks, self.rows = 0.0, 0.0, 0, 0, [], []
        self.playback, self.shown, self.told, self.scene = Playback.steady(lambda _a, _b, _k: {}), [], -STATE_S, 0
        self.beat, self.drawing, self.frame, self.asked = Beat(FRAME_S), 0.0, 0, collections.deque(maxlen=ASKED)
        voice = voiced.voice(KIND)
        engine = voiced.engine(voice.hubs, voiced.air()._replace(strays=0.0))              # through still air: a tone is the page's to hold
        assert engine is not None
        self.score = score.Score(engine, voice)

    def _drawn(self):
        """A frame: what the flight has said since the last, the state asked drawn for the next one; the picture done, of one asked
        `behind` it, told and written at this one's beat, or when its work is done."""
        slot, work = self.beat.slot(self.drawing), self.takes(self.frame, self.drawing)
        after, wrote = self.beat.after(slot), max(slot, self.drawing + work)
        (reached, scene), last = self.flies(self.drawing), self.asked[-1][0] if self.asked else 0.0
        if scene != self.scene:
            self.scene, self.told, last = scene, -STATE_S, 0.0
        while self.told + STATE_S <= min(reached, last) + LEAD_S:
            self.told += STATE_S
            self.playback.push([{'t': self.told}])
            self.words[heard.N_STATES] += 1.0
            self.states.write(int(self.words[heard.N_STATES]), _raw(self.told, scene))
        t = self.playback.at(after)['t']
        self.asked.append((t, scene))
        t, scene = self.asked[max(0, len(self.asked) - 1 - self.behind(self.frame))]
        self.words[heard.N_FRAMES] += 1.0
        self.frames.write(int(self.words[heard.N_FRAMES]), [slot, t, float(scene), 0.0, UP_M, 0.0, 1.0, 0.0, 0.0])
        self.shown.append((wrote, t, scene))
        self.frame += 1
        self.beat.took(work)
        self.beat.wrote(wrote)
        self.drawing = wrote + self.beat.wait(wrote)

    def kept(self, wait_s):
        """The sound's process a turn on: what waits in the card then, by the 10 ms its mixer takes at a time."""
        self.turn += 1
        self.now += wait_s + self.naps(self.turn)
        while self.drawing <= self.now:
            self._drawn()
        self.dry += bool(self.rows) and self.ends < self.now
        self.words[heard.ON], self.words[heard.END] = float(self.on(self.now)), float(self.now >= self.seconds)
        return sound.BLOCK * math.ceil(max(0.0, self.ends - self.now) / score.BLOCK_S)

    def late_s(self):
        """From the process's own clock to when what is put now is heard."""
        return max(self.now, self.ends) - time.perf_counter()

    def put(self, floats, frames):
        """A block taken: kept, with when it is heard out, how the score stands and where in the flight the craft is then."""
        at = max(self.now, self.ends)
        self.rows.append((at + frames / sound.RATE, self.score.stage == score.HEARD, self.score.t, self.score.scene, self.ends - self.now))
        self.blocks.append(np.array(floats, float)[:2 * frames])
        self.ends = at + frames / sound.RATE

    def played(self):
        """The scene played through: self."""
        heard._played(self, self.score, self.words, self.states, self.frames)
        return self

    def late(self, since=1.5):
        """How much later than its picture each block was heard from `since` on, s: off the frames as they were seen."""
        out = []
        for at, on, t, scene, _waits in self.rows:
            own = [(shown, seen) for seen, shown, of in self.shown if of == scene]
            if on and at > since and len(own) > 1 and own[0][0] <= t <= own[-1][0]:
                out.append(at - float(np.interp(t, *zip(*own))))
        return np.array(out)

    def in_step(self, since=1.5):
        """The share of the blocks heard from `since` on that go for one with their picture: of a moment of the flight between the
        picture seen LATE_S ago and the one to be seen past EARLY_S on - what lies between two pictures no one sees."""
        seen, out = np.array([row[0] for row in self.shown]), []
        for at, on, t, scene, _waits in self.rows:
            if on and at > since and at + score.EARLY_S < seen[-1]:
                k, n = int(np.searchsorted(seen, at - score.LATE_S, 'right')) - 1, int(np.searchsorted(seen, at + score.EARLY_S, 'right'))
                own = [shown for _seen, shown, of in self.shown[max(0, k):n + 1] if of == scene]
                out.append(bool(own) and min(own) - 1e-9 <= t <= max(own) + 1e-9)
        return float(np.mean(out))

    def loud(self):
        """Each block's loudest sample."""
        return np.array([np.abs(block).max() for block in self.blocks])

    def cracks(self):
        """The blocks' joints' sharpest bend over the sharpest between them."""
        x = np.concatenate(self.blocks).reshape(-1, 2)
        sharp = np.abs(np.diff(x, 2, axis=0)).max(1)
        joint = np.isin(np.arange(len(sharp)) % sound.BLOCK, (sound.BLOCK - 2, sound.BLOCK - 1))
        return float(sharp[joint].max() / sharp[~joint].max())

    def bent(self):
        """How far the motor's tone strayed from its own, a share, where the craft was heard all the while it was read."""
        x = np.concatenate(self.blocks)[::2] + 1e-12
        z = np.convolve(x * np.exp(-2j * math.pi * TONE_HZ * np.arange(len(x)) / sound.RATE), np.hanning(READ), 'valid')[::sound.BLOCK]
        on = np.array([row[1] for row in self.rows])
        whole = np.array([bool(on[max(0, k - 2):k + READ // sound.BLOCK + 3].all()) for k in range(len(z) - 1)])
        return np.angle(z[1:] / z[:-1])[whole] / (math.tau * score.BLOCK_S * TONE_HZ)


def _loaded(seed):
    """A `Desk`'s ways with more to do than it can: 5 to 30 frames a second, a picture in five a frame older than the rest, a turn of
    the sound's in twelve 20 to 110 ms late."""
    rng = np.random.default_rng(seed)
    takes = np.clip(rng.lognormal(math.log(0.09), 0.5, 400), DRAWN_S, 0.25)
    naps = np.where(rng.random(4000) < 1.0 / 12.0, sown.uniform(rng, 0.02, 0.11, 4000), sown.uniform(rng, 0.0, 0.003, 4000))
    late = 1 + (rng.random(400) < 0.2)
    return {'takes': lambda k, _wall: float(takes[k % 400]), 'naps': lambda k: float(naps[k % 4000]), 'behind': lambda k: int(late[k % 400])}


def test_a_flight_is_played_as_it_is_shown(r):
    """A calm page: heard without a gap a little after its picture, its tone its own. The flight begun anew, and N off and on: the
    one faded, the next from nothing before a sound after its picture is noticed, no joint sharper than the sound."""
    desk = Desk(4.0).played()
    late, bent = desk.late(), np.abs(desk.bent()).max()
    r.check('a calm page is heard in step, its tone its own', 0.02 < late.min() and late.max() < 0.06 and bent < 0.003 and desk.dry == 0
            and bool((desk.loud()[1:] > 1e-4).all()) and desk.cracks() < 1.5, '%.0f to %.0f ms, %.2f %%, %d dry' % (1e3 * late.min(), 1e3 * late.max(), 100.0 * bent, desk.dry))
    desk = Desk(4.0, flies=lambda wall: (wall, 0) if wall < 2.0 else (wall - 2.0, 1), on=lambda wall: not 3.0 < wall < 3.4).played()
    at, on = np.array([row[0] for row in desk.rows]), np.array([row[1] for row in desk.rows])
    seen, heard_at = min(when for when, _t, of in desk.shown if of == 1), min(row[0] for row in desk.rows if row[1] and row[3] == 1.0)
    r.check('a flight begun anew is heard in step with its picture', -score.EARLY_S < heard_at - seen < score.LATE_S, heard_at - seen)
    loud = desk.loud()
    r.check('N silences it, and gives it back', loud[(at > 3.1) & (at < 3.4)].max() == 0.0 and bool(on[at > 3.5].all()), loud[(at > 3.1) & (at < 3.4)].max())
    ends = [float(np.abs(desk.blocks[k][-2:]).max()) for k in range(1, len(on)) if on[k - 1] and not on[k]]
    r.check('each is faded, and none is a crack', len(ends) == 2 and max(ends) < 1e-3 and desk.cracks() < 1.5, (ends, desk.cracks()))
    r.check('... nor does its tone bend after it', np.abs(desk.bent()).max() < 0.004, float(np.abs(desk.bent()).max()))


def test_a_loaded_computer_is_heard_in_step(r):
    """Five to seven frames a second at half of real time, one picture in five shown twice, the sound's process woken up to a tenth of
    a second late: what is heard goes for one with its picture nine tenths of the time - the rest are the picture's own leaps -,
    its tone within a semitone's sixth, and the card runs dry no more once it is kept deep."""
    share, bent, dry, waits, gone = [], [], [], [], []
    for seed in range(4):
        desk = Desk(10.0, **_loaded(seed)).played()
        share.append(desk.in_step())
        bent.append(float(np.abs(desk.bent()).max()))
        waits.append(max(row[4] for row in desk.rows))
        on = [row[1] for row in desk.rows]
        gone.append(1.0 - float(np.mean(on[on.index(True):])))
        dry.append(desk.dry)
    r.check('in step with its picture', np.mean(share) > 0.9 and min(share) > 0.85, ' '.join('%.3f' % v for v in share))
    r.check('its tone its own', max(bent) < 0.01, ' '.join('%.4f' % v for v in bent))
    # one page's first two pictures are one, half a second: that long nothing is flown, nor heard
    r.check('... and hardly a gap', max(dry) <= 2 and sorted(gone)[-2] < 0.005 and max(gone) < 0.05 and max(waits) <= heard.MOST_S, (dry, gone, waits))


def _stuck(since, seconds):
    """A frame's work that takes `seconds` once, the first drawn past `since`: how many a page has shown by then its screen says."""
    stuck = []

    def takes(k, wall):
        if not stuck and wall >= since:
            stuck.append(k)
        return seconds if stuck == [k] else DRAWN_S
    return takes


def test_a_page_that_stands_still_falls_silent(r):
    """A frame that takes a second and a half, as behind another window; or the frames going on and the flight's time not: silent
    while it stands, once, and heard again as it goes on."""
    for what, desk in (('no frame', Desk(5.0, takes=_stuck(2.0, 1.5))),
                       ('its flight behind', Desk(5.0, flies=lambda wall: (min(wall, 2.0) - LEAD_S + max(0.0, wall - 3.5), 0)))):
        desk.played()
        at, on, loud = np.array([row[0] for row in desk.rows]), np.array([row[1] for row in desk.rows]), desk.loud()
        r.check('%s: silent while it stands, once' % what, loud[(at > 2.9) & (at < 3.4)].max() == 0.0 and int(np.sum(on[:-1] & ~on[1:])) == 1,
                (float(loud[(at > 2.9) & (at < 3.4)].max()), int(np.sum(on[:-1] & ~on[1:]))))
        r.check('... and heard again', bool(on[at > 4.0].all()) and desk.cracks() < 1.5, desk.cracks())


def test_a_torn_row_is_not_read(r):
    """A row half written, one not there yet and one written over since are none; a reader far behind has the newest."""
    ring = heard.Ring(8, 3)
    for k in range(1, 4):
        ring.write(k, [float(k)] * 3)
    r.check('whole rows are read', ring.since(0, 3) == [[float(k)] * 3 for k in (1, 2, 3)], ring.since(0, 3))
    ring.cells[4 * ring.width] = -1.0
    ring.cells[4 * ring.width + 1] = 4.0
    r.check('a row half written is none', ring.read(4) is None and ring.read(5) is None)
    for k in range(4, 21):
        ring.write(k, [float(k)] * 3)
    r.check('the newest of a ring gone round', [row[0] for row in ring.since(3, 20)] == [float(k) for k in range(15, 21)] and ring.read(3) is None,
            ring.since(3, 20))


def test_this_systems_card_takes_silence(r):
    """This host's own output, a card or none: a quarter second of silence kept waiting as deep as it asks, how late it is heard told,
    closed twice over. Linux' library is told of its null device alone, so its calls run where no card is."""
    with tempfile.TemporaryDirectory() as folder:
        told = os.path.join(folder, 'asound.conf')
        with open(told, 'w', encoding='ascii') as f:
            f.write(NULL_CARD)
        os.environ['ALSA_CONFIG_PATH'] = told
        try:
            card = importlib.import_module(speaker.SYSTEMS[sys.platform]).Card(speaker.RATE, speaker.ROOM_S)
        except (OSError, KeyError) as exc:
            r.skip("this system's card", 'none here: %s' % exc)
            return
        finally:
            os.environ.pop('ALSA_CONFIG_PATH')
        depth, silence, taken, late = heard.Depth(card.least, heard.MOST_S * speaker.RATE), (ctypes.c_float * (2 * sound.BLOCK))(), 0, []
        until = time.monotonic() + 10.0
        while taken < SILENCE and time.monotonic() < until:
            for _ in range(depth.wants(card.kept(heard.TURN_S))):
                card.put(silence, sound.BLOCK)
                late.append(card.late_s())
                taken += sound.BLOCK
        card.close()
        card.close()
    r.check("this system's card takes silence", taken >= SILENCE and 0.0 <= min(late) and max(late) < 1.0,
            '%s: %d frames, heard %.3f to %.3f s later' % (card.name, taken, min(late or [-1.0]), max(late or [-1.0])))


def test_a_host_with_no_card_flies_silent(r):
    """No sound wanted: no process. No card: the process ends of itself, and the page tells it as if there were one."""
    was = os.environ.get(speaker.SOUND)
    os.environ[speaker.SOUND] = '0'
    try:
        r.check('none wanted, none begun', isinstance(heard.begun(flown, KIND), heard.Deaf) and speaker.opened() is None)
        page = heard.Heard(flown, KIND)
        try:
            state = {'t': 0.0, 'epoch': 0}
            until = time.monotonic() + 60.0
            while page.stands() != heard.NONE and time.monotonic() < until:
                page.shows(state, ((0.0, 1.7, 0.0), (1.0, 0.0, 0.0)), time.perf_counter())
                page.switched(True)
                time.sleep(0.02)
            r.check('no card: its process ends, the page goes on', page.stands() == heard.NONE and page.loud() is None, page.stands())
        finally:
            page.close()
    finally:
        os.environ.pop(speaker.SOUND)
        if was is not None:
            os.environ[speaker.SOUND] = was
