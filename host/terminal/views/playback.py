"""A page's playback: the states a world run apart said, drawn on a clock of their own.

At an even pace, blended between two: the robot's own (`blended`), a craft's (`terminal.views.quad.flying`).

    playback = Playback()
    playback.push(said)                       # the states its process said since the last frame
    now = playback.at(beat.drawn_at())      # the state to draw, blended, or None before the first
"""
import math

from terminal.ui import frame_trace

#: The page plays the robot back LAG_S of its time behind the newest state said, its clock's pace the
#: robot's process's ratio to real time and CATCH_UP of the lag's error a second, eased over PACE_S; a buffer
#: of KEEP_S; a frame plays MOST_S of the wall at the most, STEADY_S held (`steady`), and STEADY_MIN_PACE
#: bounds smooth slow-motion when a held world's compute headroom dips below real time.
LAG_S, CATCH_UP, PACE_S, KEEP_S, MOST_S, STEADY_S, STEADY_MIN_PACE = 0.06, 1.5, 0.35, 1.0, 0.2, 0.1, 0.25
#: The least pace taken from the world's own ratio to real time: a world slower still falls behind its drawing.
RATIO_LEAST = 0.2


class Playback:

    """States said, played back on a clock of their own at an even pace, the frame's state
    `blend`ed between the two it falls between: `push(states)`, `at(wall)`. `catch_up` of the
    lag's error a second; a frame `most_s` of the wall at the most; its pace its world's ratio to
    real time where it `follows` it."""

    def __init__(self, blend=None, catch_up=CATCH_UP, most_s=MOST_S, follows=True, lag_s=LAG_S):
        self.states, self.shown, self.wall, self.pace = [], None, None, 1.0
        self.blend, self.catch_up, self.most_s, self.follows = blend or blended, catch_up, most_s, follows
        self.lag_s = lag_s

    @classmethod
    def steady(cls, blend=None):
        """For a world held to what its page has shown (`machine.process.apart`): in real time or slower,
        never ahead - no catch-up, a frame STEADY_S at the most, the wall's pace, not its world's
        ratio (held back, that ratio would slow the page that holds it)."""
        return cls(blend, catch_up=0.0, most_s=STEADY_S, follows=False)

    def push(self, states):
        for s in states:
            if self.states and s['t'] < self.states[-1]['t']:
                self.states, self.shown, self.wall = [], None, None
            self.states.append(s)
        if self.states:
            newest = self.states[-1]['t']
            self.states = [s for s in self.states if s['t'] >= newest - KEEP_S]

    def at(self, wall):
        """The state to draw at `wall` seconds, or None before the first."""
        if not self.states:
            return None
        if self.lag_s <= 0.0 or len(self.states) < 2:
            self.wall = wall
            self.shown = self.states[-1]['t']
            return self.states[-1]
        newest = self.states[-1]['t']
        if self.shown is None or self.shown > newest or self.shown < self.states[0]['t']:
            self.shown, self.wall = max(self.states[0]['t'], newest - self.lag_s), wall
        dt = max(0.0, min(self.most_s, wall - self.wall))
        self.wall = wall
        if self.follows:
            ratio = min(1.0, max(RATIO_LEAST, float(self.states[-1].get('ratio', 1.0))))
            # the lag's error where this frame's own advance leaves the clock: taken where the frame before left it,
            # the clock stood its lag less a frame behind the newest - 26 ms for LAG_S at 30 frames a second, 10 at
            # 20 - and short of it wherever a state came late
            want = ratio + self.catch_up * ((newest - self.lag_s) - (self.shown + ratio * dt))
        else:
            head = min(1.0, float(self.states[-1].get('headroom', 1.0)))
            behind = min(0.0, (newest - self.lag_s) - self.shown)
            want = max(STEADY_MIN_PACE, max(STEADY_MIN_PACE, head) + CATCH_UP * behind) if head < 1.0 else 1.0
        self.pace += (want - self.pace) * min(1.0, dt / PACE_S)
        self.shown = min(newest, self.shown + max(0.0, self.pace) * dt)
        after = next((i for i, s in enumerate(self.states) if s['t'] >= self.shown),
                     len(self.states) - 1)
        b = self.states[after]
        a = self.states[max(0, after - 1)]
        span = b['t'] - a['t']
        k = 0.0 if span <= 1e-9 else max(0.0, min(1.0, (self.shown - a['t']) / span))
        told = self.states[-1]
        frame_trace.told('clock', wall, self.shown, newest, self.pace, told.get('epoch', 0), told.get('ratio', 1.0),
                         told.get('headroom', 1.0), len(self.states))
        return dict(b, t=self.shown, **self.blend(a, b, k))


def _newer_alone(b):
    """The newer state by itself: the two stand too far apart for a picture between them."""
    out = {'angles': b['angles'], 'where': b['where'], 'turn': b['turn'],
           'velocity': b.get('velocity', (0.0, 0.0)), 'speed': b['speed']}
    if 'heading' in b:
        out['heading'] = b['heading']
    return out


def blended(a, b, k):
    """The joints, the pelvis's place, shortest-arc turn, heading, velocity and speed k of the way from a to b."""
    if math.dist(a['where'], b['where']) > 0.5:
        return _newer_alone(b)
    qa, qb = a['turn'], b['turn']
    sign = -1.0 if sum(x * y for x, y in zip(qa, qb)) < 0.0 else 1.0
    turn = [x + (sign * y - x) * k for x, y in zip(qa, qb)]
    norm = math.sqrt(sum(c * c for c in turn)) or 1.0
    vel_a, vel_b = a.get('velocity', (0.0, 0.0)), b.get('velocity', (0.0, 0.0))
    out = {'angles': {j: v + (b['angles'].get(j, v) - v) * k for j, v in a['angles'].items()},
           'where': tuple(x + (y - x) * k for x, y in zip(a['where'], b['where'])),
           'turn': tuple(c / norm for c in turn),
           'velocity': tuple(x + (y - x) * k for x, y in zip(vel_a, vel_b)),
           'speed': a['speed'] + (b['speed'] - a['speed']) * k}
    ha, hb = a.get('heading'), b.get('heading')
    if ha is not None and hb is not None:
        out['heading'] = float(ha) + math.remainder(float(hb) - float(ha), math.tau) * k
    return out

