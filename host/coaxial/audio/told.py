"""A flight's state as the numbers its sound is made of, light for a page to lay (`voiced`).

    row = told.raw(state, scene)        # RAW doubles of a state (`terminal.views.quad.flying`), of scene number `scene`
"""
import math
import random

from machine.aircraft import touched, weather

#: The places: time, scene, place, speed, turn (nine), way through the air, controls, the air's unrest, m/s rms, each drive's rad/s and A, whether it flies its course, the wind at a man's height.
T, SCENE, AT, VEL, TURN, AIR, CONTROLS, ROUGH, DRIVES, ABOUT = 0, 1, 2, 5, 8, 17, 20, 24, 25, 33
#: ... and how many; in the last place of four drives, of a craft that has fewer: whether a part of it is lost.
RAW, LOST = 44, ABOUT - 1
#: How loud a knock in a craft's hull is, Pa a metre off a N s, and at the most, twice skin that splits (sound_grit.c's SD_SPLITS). Assumed, and laid by ear.
KNOCKS_PA, MOST_PA = 250.0, 90.0
#: How many flights there are to draw one's own noise of.
SEEDS = 1 << 31
#: How high a man's ear is, and the trees' crowns, m.
EAR_UP_M, CROWNS_UP_M = 1.7, 5.0


def _turning(rotor):
    """(how fast a `rotor`'s blades turn, as their motor's, rad/s, its drive's A)."""
    return (0.0 if rotor.get('gone') == 'blades' else (rotor.get('own') or (rotor['w'],))[0]), rotor['amps']


def raw(state, scene):
    """A flight's `state` as RAW doubles, of scene number `scene`."""
    frame, sky = state['frame'], state['flight'].get('air') or {}
    wind, near, high = (weather.wind_at(sky['wind'], up, sky['steady']) if sky else (0.0, 0.0, 0.0) for up in (frame['h'], EAR_UP_M, CROWNS_UP_M))
    rough = weather.EDDY_DISC * sky['come'][3] if sky else 0.0
    drives = [float(v) for r in state['rotors'] for v in _turning(r)]
    return [state['t'], float(scene), *map(float, frame['at']), *map(float, frame['vel']), *map(float, frame['turn'].ravel()),
            *(float(v) - u for v, u in zip(frame['vel'], wind)), *map(float, frame.get('controls', (0.0,) * 4)[:4]), rough,
            *drives, *([0.0] * (LOST - DRIVES - len(drives))), *[float(bool(frame.get('lost')))] * (len(drives) <= LOST - DRIVES), float(bool(state.get('lined'))), near[0], near[2], math.hypot(high[0], high[2]),
            max(float((state['flight'].get('wreck') or {}).get('whips') or 0.0), float(frame.get('torn', 0.0))), *map(float, frame.get('touched', touched.NOTHING)),
            min(MOST_PA, KNOCKS_PA * float(frame.get('knocked', 0.0)))]


def heard_by(kind):
    """(the engine the craft `kind` is heard by, None where this host makes none; its voice)."""
    from coaxial.audio import fields, voiced
    voice = voiced.voice(kind)
    return fields.outdoors(kind, voiced.engine(voice.hubs, seed=random.SystemRandom().randrange(1, SEEDS), body=voice.body)), voice
