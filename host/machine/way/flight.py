"""A flight's pace: on the treads told or seen the robot is driven no faster than a run a step.

    g['flight'] = flight.laid(lane, profile)     # where a floor is laid (`worker.told_floor`, `relief.laid`): None no flight
    tw = flight.paced(g, tw)                     # each pass, beside the cocoon's cap (`governed.govern_twist`)

On a flight the soles are laid a tread a step (`landings.on_floor`); the body was driven at what was asked. Asked 1.17
m/s the told flight's landings fell 0.06, 0.16 and 0.25 m short of its capture point a step, the body 0.54 to 0.88 m/s
and 1.38 onto the landing: it stood there walked whole, and stopped on the flight it fell 0 of 3. Asked 0.6 m/s the
climb stands 3 of 3 and a stop on the flight 7 of 9; 0.7 stands 1 stop of 3. A pace asked under the flight's is left
as asked: raised to it here the asking was let go on its way and the robot stood where it was (findings/stairs.md).
"""

#: The steps a second a flight is climbed at: on 0.30 m treads 0.60 m/s, the pace that stood.
STEPS_HZ = 2.0
#: How far before a flight's first riser up its pace begins, and how far past its last it ends, m: the walk's brake
#: from its own pace, a sole past the top.
FROM_M, TO_M = 0.6, 0.3


def laid(lane, profile):
    """(the lane's start x and z, its way's x and z, the first riser up's place along it, the last's, the treads' run, m)
    of a floor's `profile` ([(along, rise)], `worker.told_floor`'s) laid on `lane` (x, z, way x, way z); None where it
    holds no two risers up - a level floor, a kerb, a flight down. The run is the middle one of its treads': a first
    riser the eyes told where its tread was first seen stood 4 cm near, and the least run with it."""
    ups = [a for (a, low), (b, high) in zip(profile, profile[1:]) if a == b and high > low]
    if len(ups) < 2:
        return None
    runs = sorted(b - a for a, b in zip(ups, ups[1:]))
    return (float(lane[0]), float(lane[1]), float(lane[2]), float(lane[3]), float(ups[0]), float(ups[-1]), float(runs[len(runs) // 2]))


def paced(g, tw):
    """Twist `tw` with its pace ahead no faster than the flight's own - a run a step, STEPS_HZ steps a second - while the
    robot stands from FROM_M before the flight's first riser to TO_M past its last (`g['flight']`, `laid`); else, and
    asked no faster, `tw` itself."""
    at = g.get('flight')
    if at is None or tw[0] <= at[6] * STEPS_HZ:
        return tw
    ax, az, wx, wz, first, last, run = at
    s = (float(g['est']['pos'][0]) - ax) * wx + (float(g['est']['pos'][2]) - az) * wz
    if not first - FROM_M < s < last + TO_M:
        return tw
    return (run * STEPS_HZ, tw[1], tw[2])
