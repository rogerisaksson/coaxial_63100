"""What is said to the robot midway onto a thing or off one, kept till it can (`machine.way.kept`)."""

#: Where; what the robot is told before, till it rests; what it is told then, and s after, in the midst of that; s it is
#: given to end so. Told it on the spot, it fell or stayed as it was in each.
SAID = (('chair_behind', None, 'sit_chair', 1.0, 'walk', 16.0, 'stands'),
        ('flat', None, 'lie_floor', 1.5, 'stand', 24.0, 'stands'),
        ('bed_behind', 'lie_bed', None, 0.0, 'stand', 24.0, 'stands'),
        ('flat', 'lie_bed', 'rise_bed', 8.0, 'lie_floor', 40.0, 'lies'))


def _told(scene, before, first, after, then, given):
    """(s till the robot ended as told, None where it did not; how it stood; its pelvis's height, m; how far across its bed it
    lay, 0 along it, None where it lay in none) of a row of SAID, in the lodge: its things asked for all the while, not as its
    world is made alone."""
    from machine.world import physics
    prev, physics.ROOM = physics.ROOM, 1.0
    try:
        return _ended(scene, before, first, after, then, given)
    finally:
        physics.ROOM = prev


def _ended(scene, before, first, after, then, given):
    """`_told`'s, the lodge laid."""
    import math

    from machine.process import sprung, worker
    s = worker.session()
    g = s['g']

    def ran(seconds, until=lambda: False):
        end = g['t'] + seconds
        while g['t'] < end and s['fallen_at'] is None and not until():
            worker.stepped(s)

    def ended():
        doing, high = sprung.doing(g), float(g['world'].data.qpos[1])
        return g.get('played') is None and g.get('_errand') is None and (
            doing == 'floor_rest' and high < 0.3 if then == 'lie_floor' else doing in ('rest', 'stand', 'walk') and high > 0.86)

    worker.apply(s, {'scenario': scene})
    ran(0.6)
    across, m, d = None, g['world'].model, g['world'].data
    if before:
        worker.apply(s, {'say': before})
        ran(45.0, lambda: sprung.doing(g) == 'bed_rest' and g.get('played') is None)
        ran(0.5)
        bed = min(('prop_bed', 'bed'), key=lambda n: math.hypot(*(d.xpos[m.body(n).id] - d.qpos[:3])[[0, 2]]))
        long_, trunk = (d.xmat[m.body(n).id].reshape(3, 3)[:, k] for n, k in ((bed, 2), ('torso', 1)))
        across = 1.0 - abs(float(long_ @ trunk))
    if first:
        worker.apply(s, {'say': first})
        ran(after)
    at = sprung.doing(g)
    worker.apply(s, {'say': then})
    t0 = g['t']
    ran(1.0)
    ran(given, ended)
    ok = s['fallen_at'] is None and s['epoch'] == 0 and s['refused'] is None and ended()
    return g['t'] - t0 if ok else None, at, float(d.qpos[1]), across


def test_what_is_said_midway_is_done_once_the_robot_can(report):
    """Told a walk as it sits down, a stand as it kneels down to lie and as it lies in bed, and the floor as it gets out of
    bed, the robot ends each move first and then does as told, its back turned to free floor before it lies down on it. With
    the bed's long side at its heels it goes round to the end and lies along it: sat down there it lay across, and slid off as
    it rose."""
    for scene, before, first, after, then, given, ends in SAID:
        took, at, high, across = _told(scene, before, first, after, then, given)
        report.check('told %s in the %s, the robot %s as told, no fall' % (then, at, ends),
                     took is not None and (across is None or across < 0.1),
                     '%s s, its pelvis at %.2f m, %s across its bed' % (took and round(took, 1), high,
                                                                        across if across is None else round(across, 2)))


def test_each_doing_has_its_rest(report):
    """The robot's doings on their way onto a rest are that rest's, its rise's and its gaits' none's."""
    from machine.law import se2
    want = {'lower': 'seated', 'seated_crossfade': 'seated', 'seated': 'seated', 'sit_edge_crossfade': 'bed_rest',
            'bed_rest_ischial_sacral': 'bed_rest', 'kneel': 'floor_rest', 'tip': 'floor_rest', 'floor_rest': 'floor_rest',
            'get_up': None, 'lean': None, 'thrust': None, 'stand': None, 'rest': None, 'walk': None, 'sit_up': None}
    got = {doing: se2.rest_of(doing) for doing in want}
    report.check('each doing has its rest, a rise and a gait none', got == want,
                 {k: v for k, v in got.items() if v != want[k]})
