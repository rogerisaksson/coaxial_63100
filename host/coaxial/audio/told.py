"""A flight's state as the numbers its sound is made of, light for a page to lay (`voiced`).

    row = told.raw(state, scene)        # RAW doubles of a state (`terminal.views.quad.flying`), of scene number `scene`
"""
import math
import random

from machine.aircraft import touched, weather

#: The places: the state's time, the scene it is of, the craft's place, speed, turn (nine), way through the air in the world,
#: controls, the air's unrest, m/s rms, then each drive's rad/s and A - four drives' at the most -; whether it flies its course, the wind at a man's
#: height, x and z, and in the trees' crowns, m/s; how many of its heads have struck and whip about, each by its speed over the first's; what its rubbing on the ground takes, W, how fast that
#: slides, m/s, how hard it bears there, N, how fast a part of it fell on that, m/s, how high what slides sounds over a skid (`machine.aircraft.touched`).
T, SCENE, AT, VEL, TURN, AIR, CONTROLS, ROUGH, DRIVES, ABOUT = 0, 1, 2, 5, 8, 17, 20, 24, 25, 33
#: ... and how many.
RAW = 43
#: How many flights there are to draw one's own noise of.
SEEDS = 1 << 31
#: How high a man's ear is, and the trees' crowns, m.
EAR_UP_M, CROWNS_UP_M = 1.7, 5.0


def raw(state, scene):
    """A flight's `state` as RAW doubles, of scene number `scene`."""
    frame, sky = state['frame'], state['flight'].get('air') or {}
    wind, near, high = (weather.wind_at(sky['wind'], up, sky['steady']) if sky else (0.0, 0.0, 0.0) for up in (frame['h'], EAR_UP_M, CROWNS_UP_M))
    rough = weather.EDDY_DISC * sky['come'][3] if sky else 0.0
    drives = [float(v) for r in state['rotors'] for v in (r['w'], r['amps'])]
    return [state['t'], float(scene), *map(float, frame['at']), *map(float, frame['vel']), *map(float, frame['turn'].ravel()),
            *(float(v) - u for v, u in zip(frame['vel'], wind)), *map(float, frame.get('controls', (0.0,) * 4)[:4]), rough,
            *drives, *([0.0] * (ABOUT - DRIVES - len(drives))), float(bool(state.get('lined'))), near[0], near[2], math.hypot(high[0], high[2]),
            float((state['flight'].get('wreck') or {}).get('whips') or 0.0), *map(float, frame.get('touched', touched.NOTHING))]


def heard_by(kind):
    """(the engine the craft `kind` is heard by, None where this host makes none; its voice): `heard`'s process asks. No two flights sound quite alike:
    their noise, and how loose all is that is loose, are this one's own."""
    from coaxial.audio import fields, voiced
    voice = voiced.voice(kind)
    return fields.outdoors(kind, voiced.engine(voice.hubs, seed=random.SystemRandom().randrange(1, SEEDS), body=voice.body)), voice
