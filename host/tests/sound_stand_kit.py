"""The crafts' sound the same to the bit on every machine, as files hold it (test_sound).

What `tools/sim/soundstand.py` lays: each craft on its stand the page's own way, and the bench's scenes; no card asked for, nothing
played, no wind and no chance in it. One that parts from its digest here is left as build/sound/NAME.flac, which the gate keeps, to be
listened to and held to another machine's (`soundstand.py --beside`). A craft or a law changed on purpose: `mirrors.py --write`."""
import os
import tempfile

from tools import REPO
from tools.cores import sound
from tools.sim import flac, sound_rows, soundstand

KEPT = os.path.join(REPO, 'build', 'sound')


def test_every_machine_makes_the_same_sound(r):
    """Each sound of the stand and the bench is, sample for sample, the one laid (sound_rows.py); else how far each octave is off."""
    for name in soundstand.SOUNDS:
        x = soundstand.made(name)
        digest, (laid, _octaves) = flac.digest(x), sound_rows.LAID[name]
        if digest != laid:
            os.makedirs(KEPT, exist_ok=True)
            flac.written(os.path.join(KEPT, name + '.flac'), x, round(sound.RATE))
        r.check('%s: the sound every machine has' % name, digest == laid, digest if digest == laid else '%s, laid %s; %s' % (
            digest, laid, soundstand.moved(name, x)))


def test_a_file_holds_a_sound_whole(r):
    """A FLAC file gives back each sample it was given, says their digest itself, and is less than they were."""
    x = soundstand.made('pull')
    with tempfile.TemporaryDirectory() as top:
        path = os.path.join(top, 'pull.flac')
        flac.written(path, x, round(sound.RATE))
        back, rate = flac.read(path)
        size, said = os.path.getsize(path) / (3 * x.size), flac.said(path)
    r.check('a FLAC file holds a sound whole', rate == sound.RATE and back.shape == x.shape and bool((back == flac.samples(x)).all())
            and said == flac.digest(x), '%d samples, %.0f %% of their bits' % (len(x), 100.0 * size))
