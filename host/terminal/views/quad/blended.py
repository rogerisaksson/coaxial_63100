"""A flight's state between two the flight has said, as a page plays them back; the camera cut.

`blend` is the playback's (`terminal.views.playback`) for a craft, `snap_cut` the page's where the figures end and the
course begins.
"""
import math
from typing import Any

from tools.cores.stand import ANGLE_WRAP


def snap_cut(camera, now, chased, near_m, base_yaw, chase_pitch, side_pitch):
    """Snap chase/spectator camera cleanly across a stunt<->course scene cut."""
    yaw_c = (math.degrees(math.atan2(now['heading'][1], now['heading'][0])) + 180.0) % 360.0
    camera.update(reach=near_m, yaw=yaw_c if chased else base_yaw,
                  pitch=chase_pitch if chased else side_pitch, lens=1.0, t=None)
    camera.pop('gaze', None)


def _blend_heading(ha, hb, k):
    """Shortest-arc blend between two 2D heading vectors `(hx, hz)`."""
    a0 = math.atan2(float(ha[1]), float(ha[0]))
    a1 = math.atan2(float(hb[1]), float(hb[0]))
    ang = a0 + math.remainder(a1 - a0, math.tau) * k
    return (math.cos(ang), math.sin(ang))


def _blend_aim(aa, ab, k):
    """Smooth gimbal `(pan, tilt, roll)` blend with wrapped shortest-arc pan."""
    pan = float(aa[0]) + math.remainder(float(ab[0]) - float(aa[0]), math.tau) * k
    tilt = float(aa[1]) + (float(ab[1]) - float(aa[1])) * k
    if len(aa) > 2 and len(ab) > 2:
        return (pan, tilt, float(aa[2]) + (float(ab[2]) - float(aa[2])) * k)
    return (pan, tilt)


def _both(a, b, key):
    """Whether both of two states tell `key`."""
    return a.get(key) is not None and b.get(key) is not None


def bladed(rotor):
    """(how far round a `rotor`'s blades are, rad, and how fast they turn, rad/s, as their motor's): their own where that is told apart ('own'), else their motor's."""
    w, angle = rotor.get('own') or (rotor['w'], rotor['angle'])
    return angle, w


def _blend_rotor(a, b, k, span):
    """A rotor `k` of the way from `a` to `b`, `span` s on: its speed and its current between them, its angle on at its
    speed, and its blades' own where they are told apart."""
    w_a, w_b = a['w'], b['w']
    upd = {'w': w_a + (w_b - w_a) * k, 'angle': (a['angle'] + 0.5 * (w_a + w_b) * span) % ANGLE_WRAP}
    if _both(a, b, 'own'):
        (from_, at), (to, _there) = a['own'], b['own']
        upd['own'] = from_ + (to - from_) * k, (at + 0.5 * (from_ + to) * span) % ANGLE_WRAP
    if _both(a, b, 'amps'):
        upd['amps'] = a['amps'] + (b['amps'] - a['amps']) * k
    return dict(b, **upd)


#: What of a craft's give is a place between two states': its hubs' turns and ways, its blades' leans.
_GIVES = ('turn', 'move', 'blades')


def _blend_flex(was, now, k):
    """What a craft gives `now`, `k` of the way there from what it `was`."""
    pairs = [(part, was.get(part), now.get(part)) for part in _GIVES]
    return dict(now, **{part: there + (here - there) * k for part, there, here in pairs if there is not None and here is not None})


def blend(a, b, k):
    """The frame, heading, gimbal aim, controls, and rotors `k` of the way from state `a` to `b`:
    places, speeds and the turn - made a rotation again - between them, a rotor's angle on at its
    speed; across a reset or mode cut, `b`."""
    if a['epoch'] != b['epoch'] or a.get('lined') != b.get('lined'):
        return {}
    fa, fb = a['frame'], b['frame']
    frame = dict(fb)
    for key in ('h', 'v', 'a', 'at', 'vel', 'spin', 'acc'):
        frame[key] = fa[key] + (fb[key] - fa[key]) * k
    frame['turn'] = rotation(fa['turn'] + (fb['turn'] - fa['turn']) * k)
    for key in ('controls', 'pitch'):
        if _both(fa, fb, key) and len(fa[key]) == len(fb[key]):
            frame[key] = tuple(float(x) + (float(y) - float(x)) * k for x, y in zip(fa[key], fb[key]))
    if _both(fa, fb, 'aim'):
        frame['aim'] = _blend_aim(fa['aim'], fb['aim'], k)
    if _both(fa, fb, 'flex'):
        frame['flex'] = _blend_flex(fa['flex'], fb['flex'], k)
    span = (b['t'] - a['t']) * k
    out: dict[str, Any] = {'frame': frame, 'rotors': [_blend_rotor(ra, rb, k, span) for ra, rb in zip(a['rotors'], b['rotors'])]}
    if _both(a, b, 'heading'):
        out['heading'] = _blend_heading(a['heading'], b['heading'], k)
    if _both(a, b, 'aim'):
        out['aim'] = _blend_aim(a['aim'], b['aim'], k)
    return out


def rotation(m):
    """The rotation nearest the 3x3 `m`."""
    import numpy as np
    u, _s, vt = np.linalg.svd(m)
    return u @ vt
