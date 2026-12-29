"""A flight's pace, and whether it is walked or climbed a step at a time from rest.

    g['flight'] = flight.laid(lane, profile)     # where a floor is laid (`worker.told_floor`, `relief.laid`): None no flight
    tw = flight.paced(g, tw)                     # each pass, beside the cocoon's cap (`governed.govern_twist`)
    tw = flight.asked(g, tw)                     # a twist as it is heard: none for the gait while steps are placed
    flight.climbed(g, gym, hear)                 # each pass: the law told to climb on, the twist heard once its steps are over

On a flight the soles are laid a tread a step (`landings.on_floor`); the body was driven at what was asked. Asked 1.17
m/s the told flight's landings fell 0.06, 0.16 and 0.25 m short of its capture point a step, the body 0.54 to 0.88 m/s
and 1.38 onto the landing: it stood there walked whole, and stopped on the flight it fell 0 of 3. Asked 0.6 m/s the
climb stands 3 of 3 and a stop on the flight 7 of 9; 0.7 stands 1 stop of 3. A pace asked under the flight's is left
as asked: raised to it here the asking was let go on its way and the robot stood where it was (findings/stairs.md).

From rest a rhythm has no step to begin with: from a stand on the treads the walk came up 3 of 9, and from before a stair its eyes saw 3 of
6. There the law places its steps (`machine.law.placing`), one value for where each stands, and the gait hears the twist once they are over. A
flight told and asked from the floor before it is walked, as it was: 13 of 13.
"""

from machine.law import modal

#: The steps a second a flight is climbed at: on 0.30 m treads 0.60 m/s, the pace that stood.
STEPS_HZ = 2.0
#: How far before a flight's first riser up its pace begins, and how far past its last it ends, m: the walk's brake
#: from its own pace, a sole past the top.
FROM_M, TO_M = 0.6, 0.3
#: No twist; a twist goes straight ahead with no more aside, m/s, nor turn, rad/s; how many of the law's passes it has to begin a step it is asked.
NONE, ASIDE_M_S, TURN_RAD_S, BEGINS = (0.0, 0.0, 0.0), 0.05, 0.1, 3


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


def _along(g, at):
    """How far along the flight `at` (`laid`) the robot's pelvis is, m."""
    return (float(g['est']['pos'][0]) - at[0]) * at[2] + (float(g['est']['pos'][2]) - at[1]) * at[3]


def _ahead(g, tw):
    """Whether twist `tw` goes straight ahead with a riser up of the robot's flight left before it."""
    at = g.get('flight')
    return at is not None and tw[0] > 0.0 and abs(tw[1]) <= ASIDE_M_S and abs(tw[2]) <= TURN_RAD_S and _along(g, at) < at[5]


def _stands(g):
    """Whether the robot stands on both soles, its rhythm still, where steps are placed: on a flight's treads, or before one its eyes laid."""
    still = not g.get('_twist_active') and float(g['a'][modal.STRIDES]) <= 0.0 and float(g['a'][modal.STANCE].min()) > 0.0
    return still and (g.get('floor_seen') is not None or _along(g, g['flight']) > g['flight'][4])


def asked(g, tw):
    """What the gait hears of a twist `tw` told: `tw`, or none while steps are placed or from here are to be; `g['climb']` keeps it and the pass it
    was told in."""
    if float(g['a'][modal.PLACING]) > 0.0 or (_ahead(g, tw) and _stands(g)):
        g['climb'] = (tw, g['n'])
        return NONE
    g['climb'] = None
    return tw


def climbed(g, gym, hear):
    """A pass: the law told whether to climb on (`modal.CLIMBS`); the twist kept told the gait by `hear` once no step is placed - over, or not begun
    BEGINS law passes after it was told."""
    kept = g.get('climb')
    on = kept is not None and _ahead(g, kept[0])
    g['fr'][modal.CLIMBS] = float(on)
    if kept is None or float(g['a'][modal.PLACING]) > 0.0 or (on and g['n'] - kept[1] <= BEGINS * g['every']):
        return
    g['climb'], g['fr'][modal.CLIMBS] = None, 0.0
    if kept[0] != NONE:
        hear(g, gym, kept[0])
