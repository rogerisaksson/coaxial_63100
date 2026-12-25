"""A joint program's beats as the pose they ask: at any moment, or a score played pass by pass.

    deg = beats.pose(beats, start, elapsed)      # every joint's, deg, `elapsed` s into them from the pose `start`
    score = beats.scored(beats, start)           # the same beats laid end to end, for `posed`
    deg = beats.posed(score, elapsed)            # `pose`'s bits, a pass a beat's goals (`machine.process.joints`)

A beat is (name, seconds, {joint: deg}): its joints go to their goals over its seconds, the others stay.
"""
import functools

from machine.process.paced import INDEX


@functools.cache
def arrays():
    """NumPy, imported at the first pass that needs it and not walked again each."""
    import numpy as np
    return np


def pose(beats, start, elapsed):
    """A program's pose (deg, every joint) `elapsed` s into its `beats`, from the pose `start` it began at."""
    import numpy as np
    out = np.array(start, float)
    for _beat, seconds, goals in beats:
        a = min(max(elapsed / seconds, 0.0), 1.0)
        for j, v in goals.items():
            out[INDEX[j]] += a * (v - out[INDEX[j]])
        elapsed -= seconds
        if elapsed <= 0.0:
            break
    return out


def scored(beats, start):
    """`beats` from the pose `start` (deg, every joint) as the score `posed` plays: each beat's seconds, its joints'
    indices and degrees end to end (`at` each beat's first), the pose the beats passed leave and how many have."""
    import numpy as np
    seconds = [float(s) for _beat, s, _goals in beats]
    return {'seconds': seconds, 'secs': np.array(seconds), 'k': 0, 'base': np.array(start, float),
            'at': np.cumsum([0] + [len(goals) for _beat, _s, goals in beats]),
            'joint': np.array([INDEX[j] for _beat, _s, goals in beats for j in goals], np.intp),
            'deg': np.array([v for _beat, _s, goals in beats for v in goals.values()], float)}


def posed(score, elapsed):
    """`pose` `elapsed` s into a program by its score (`scored`), `elapsed` never less than at the call before - the
    same bits, a pass a beat's goals: the beats passed kept as the pose they leave (each at a = 1, as `pose` blends a
    beat its `elapsed` is past), `elapsed` brought to the first not passed by `pose`'s own subtractions in its order
    (numpy's subtract.reduce, sequential). Replayed from its first beat each pass a program's pose took 0.14-1.2 ms over
    the bed's lie (173 beats) and 2.6-18 ms over turning in bed (2550), the robot's world 0.05 of the wall."""
    np = arrays()
    k, seconds = score['k'], score['seconds']
    if k:
        elapsed = float(np.subtract.reduce(score['secs'][:k], initial=elapsed))
    out, at, joint, deg = score['base'].copy(), score['at'], score['joint'], score['deg']
    while k < len(seconds):
        a = min(max(elapsed / seconds[k], 0.0), 1.0)
        j = joint[at[k]:at[k + 1]]
        out[j] += a * (deg[at[k]:at[k + 1]] - out[j])
        elapsed -= seconds[k]
        if elapsed <= 0.0:
            break
        k += 1
        score['k'], score['base'] = k, out.copy()
    return out
