"""A flight's state as the numbers its sound is made of, light for a page to lay (`voiced`).

    row = told.raw(state, scene)        # RAW doubles of a state (`terminal.views.quad.flying`), of scene number `scene`
"""
from machine.aircraft import weather

#: The places: the state's time, the scene it is of, the craft's place, speed, turn (nine), way through the air in the world,
#: controls, the air's unrest, m/s rms, then each drive's rad/s and A.
T, SCENE, AT, VEL, TURN, AIR, CONTROLS, ROUGH, DRIVES = 0, 1, 2, 5, 8, 17, 20, 24, 25
#: ... and how many, four drives' at the most.
RAW = 33


def raw(state, scene):
    """A flight's `state` as RAW doubles, of scene number `scene`."""
    frame, sky = state['frame'], state['flight'].get('air') or {}
    wind = weather.wind_at(sky['wind'], frame['h'], sky['steady']) if sky else (0.0, 0.0, 0.0)
    rough = weather.EDDY_DISC * sky['come'][3] if sky else 0.0
    drives = [float(v) for r in state['rotors'] for v in (r['w'], r['amps'])]
    return [state['t'], float(scene), *map(float, frame['at']), *map(float, frame['vel']), *map(float, frame['turn'].ravel()),
            *(float(v) - u for v, u in zip(frame['vel'], wind)), *map(float, frame.get('controls', (0.0,) * 4)[:4]), rough,
            *drives, *([0.0] * (RAW - DRIVES - len(drives)))]


def heard_by(kind):
    """(the engine the craft `kind` is heard by, None where this host makes none; its voice): `heard`'s process asks."""
    from coaxial.audio import voiced
    voice = voiced.voice(kind)
    return voiced.engine(voice.hubs), voice
