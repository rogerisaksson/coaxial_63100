"""What is said to the robot midway onto a thing or off one, kept till it can (`machine.way.kept`)."""

#: Where; what the robot is told before, till it rests; what it is told then, and s after, in the midst of that; s it is
#: given to end so. Told it on the spot, it fell or stayed as it was in each.
SAID = (('chair_behind', None, 'sit_chair', 1.0, 'walk', 16.0, 'stands'),
        ('flat', None, 'lie_floor', 1.5, 'stand', 24.0, 'stands'),
        ('bed_behind', 'lie_bed', None, 0.0, 'stand', 24.0, 'stands'),
        ('bed_behind', 'lie_bed', 'rise_bed', 8.0, 'lie_floor', 40.0, 'lies'))


def _told(scene, before, first, after, then, given):
    """(s till the robot ended as told, None where it did not; how it stood; its pelvis's height, m) of a row of SAID, in the
    lodge: its things asked for all the while, not as its world is made alone."""
    from machine.world import physics
    prev, physics.ROOM = physics.ROOM, 1.0
    try:
        return _ended(scene, before, first, after, then, given)
    finally:
        physics.ROOM = prev


def _ended(scene, before, first, after, then, given):
    """`_told`'s, the lodge laid."""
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
    if before:
        worker.apply(s, {'say': before})
        ran(20.0, lambda: sprung.doing(g) == 'bed_rest' and g.get('played') is None)
        ran(0.5)
    if first:
        worker.apply(s, {'say': first})
        ran(after)
    at = sprung.doing(g)
    worker.apply(s, {'say': then})
    t0 = g['t']
    ran(1.0)
    ran(given, ended)
    ok = s['fallen_at'] is None and s['epoch'] == 0 and s['refused'] is None and ended()
    return g['t'] - t0 if ok else None, at, float(g['world'].data.qpos[1])


def test_what_is_said_midway_is_done_once_the_robot_can(report):
    """Told a walk as it sits down, a stand as it kneels down to lie and as it lies in bed, and the floor as it gets out of
    bed, the robot ends each move first and then does as told, its back turned to free floor before it lies down on it."""
    for scene, before, first, after, then, given, ends in SAID:
        took, at, high = _told(scene, before, first, after, then, given)
        report.check('told %s in the %s, the robot %s as told, no fall' % (then, at, ends), took is not None,
                     '%s s, its pelvis at %.2f m' % (took and round(took, 1), high))


def test_each_doing_has_its_rest(report):
    """The robot's doings on their way onto a rest are that rest's, its rise's and its gaits' none's."""
    from machine.law import se2
    want = {'lower': 'seated', 'seated_crossfade': 'seated', 'seated': 'seated', 'sit_edge_crossfade': 'bed_rest',
            'bed_rest_ischial_sacral': 'bed_rest', 'kneel': 'floor_rest', 'tip': 'floor_rest', 'floor_rest': 'floor_rest',
            'get_up': None, 'lean': None, 'thrust': None, 'stand': None, 'rest': None, 'walk': None, 'sit_up': None}
    got = {doing: se2.rest_of(doing) for doing in want}
    report.check('each doing has its rest, a rise and a gait none', got == want,
                 {k: v for k, v in got.items() if v != want[k]})
