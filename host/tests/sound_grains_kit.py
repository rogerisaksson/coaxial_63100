"""The grains a low rotor's wash throws into its blades, as they are heard and where."""
import numpy as np

from sound_field_kit import _field, _heard, _hung, _still
from coaxial.audio import fields, grit, score, voiced
from tools.cores import sound

#: Where among what is about a craft its blades' grains are told (SD_B_GRAINS).
GRAINS = 6


def test_grains_knock_in_low_blades(r):
    """A rotor that stands low over bare ground has its wash's grains in its blades: as many knocks a second as are told, few of them loud; more the
    lower it is, hardly any on grass, none high up or in a slow wash."""
    many, large = 300.0, 1.0
    x = _heard(_field(), _still(0.0, 1.7, 5.0), 8.5, about=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, many, large))[:, 0]
    # a knock's crest at a metre is by its size's fourth power: those over a tenth are the largest 44 in a hundred
    top = np.abs(x) * 5.0
    apart = round(0.001 * sound.RATE)
    crests = [k for k in np.flatnonzero(top > 0.1) if top[k] == top[max(0, k - apart):k + apart].max()]
    a_second, want = len(crests) / (len(x) / sound.RATE), many * (1.0 - 0.1 ** 0.25)
    r.check('as many knock as are told', 0.6 * want < a_second < 1.2 * want, '%.0f a second over a tenth of a large one\'s, %.0f by their sizes' % (a_second, want))
    r.check('... few of them loud', np.percentile(top, 50.0) < 0.02 * top.max(), 'the crest %.2f Pa a metre off' % top.max())
    over = [grit.grains(5.0, up, 0.75, 1.0) for up in (0.05, 0.35, 1.5)]
    r.check('more the lower the disc, none in a slow wash', over[0] > 1.5 * over[1] > 30.0 and over[2] < 1.0 and grit.grains(2.0, 0.05, 0.75, 1.0) == 0.0,
            ' '.join('%.0f' % v for v in over))
    voice = voiced.voice('heli700')
    flown = score.Score(fields.outdoors('heli700', voiced.engine(voice.hubs)), voice)
    x, z = fields.airfield.PADS[0][:2]
    grains = sound.STATE - sound.ABOUT + GRAINS
    bare, grass = (flown.voiced(sound.alike(voice.told(_hung(at, 0.1))))[grains] for at in ((x, z), (x + 6.0, z - 9.0)))
    r.check('a pad has them, grass a few', bare > 50.0 and grass < 0.3 * bare, '%.0f and %.0f a second' % (bare, grass))
