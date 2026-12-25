"""The robot turning on the spot: its head goes first, its soles land wide enough to keep it there."""

#: rad/s it is told to turn on the spot; how far its head is ahead of its pelvis then, deg, least and most (a person's 25 to
#: 45); within how long, s.
TURNED, AHEAD_DEG, AHEAD_S = 0.7, (15.0, 45.0), 1.0
#: s a long turn lasts, begun as long after the robot is laid: from there it ran aside, 0.55 m/s, and fell at its stop. The
#: most its sway goes aside at its end, m/s, and the most it is off the spot, m (0.09 in the mean of 80, 0.25 before).
LONG_S, BEGUN_S, ASIDE_M_S, OFF_M = 5.0, 0.9932, 0.25, 0.3
#: How hard it is pushed to its left for 0.2 s as it is told to turn, N, and how far off the spot it is after, m (0.17 at most
#: of 24, 0.66 in the mean before).
SWAYED_N, SWAYED_M = 25.0, 0.35


def _session():
    from machine.process import worker
    from machine.world import physics
    room, physics.ROOM = physics.ROOM, 0.0
    try:
        s = worker.session()
    finally:
        physics.ROOM = room
    worker.apply(s, {'scenario': 'flat'})
    return s


def _ran(s, seconds, seen=lambda: None):
    """What `seen` tells each pass of `seconds` of `s`, till it falls."""
    from machine.process import worker
    end, got = s['g']['t'] + seconds, []
    while s['g']['t'] < end and s['fallen_at'] is None:
        worker.stepped(s)
        got.append(seen())
    return got


def test_the_robots_head_looks_into_a_turn_on_the_spot_first(report):
    """Told to turn on the spot, either way, the robot's head is well ahead of its pelvis within AHEAD_S and as it turns on;
    told to stop, it comes back over it, the robot stood."""
    import math

    from machine.process import sprung, worker
    s = _session()
    g = s['g']
    m, d = g['world'].model, g['world'].data
    head, pelvis = (m.body(n).id for n in ('head', 'pelvis'))

    def ahead(way):
        (hx, hz), (px, pz) = (d.xmat[b].reshape(3, 3)[[0, 2], 2] for b in (head, pelvis))
        return way * math.degrees(math.atan2(hx * pz - hz * px, hx * px + hz * pz))

    _ran(s, 1.0)
    for way, said in ((1.0, 'left'), (-1.0, 'right')):
        worker.apply(s, {'twist': (0.0, 0.0, way * TURNED)})
        _ran(s, AHEAD_S)
        got = _ran(s, 2.0, lambda way=way: ahead(way)) or [0.0]
        turning = sum(got) / len(got)
        worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
        _ran(s, 3.0)
        report.check('told to turn %s on the spot its head goes first, and comes back as it stops' % said,
                     AHEAD_DEG[0] <= turning <= AHEAD_DEG[1] and abs(ahead(way)) < 5.0 and s['fallen_at'] is None
                     and sprung.doing(g) in ('stand', 'rest'),
                     '%.0f deg ahead, then %.0f, %s, fallen %s' % (turning, ahead(way), sprung.doing(g), s['fallen_at']))


def test_a_sole_lands_as_far_out_as_the_other_was_held(report):
    """A sole lands its width's own way off the capture point, or, the other sole standing far out the other side, EVENS of that:
    held off by this one's place, that one pushes the robot to this side, and this one pushes as much back."""
    import numpy as np

    from machine.law import landings
    om, turns, wide = 3.7, 6.0, 0.3
    near, far = (landings.meets(np.array([0.0, 0.0]), np.array([0.0, 0.0]), np.array([[0.0, 0.1], [0.0, -out]]), 0.0, om, turns, wide)[0, 1]
                 for out in (0.08, 0.40))
    own = wide / (np.exp(om * np.pi / turns) + 1.0)
    report.check('a sole lands as far out as the other was held', abs(near - own) < 1e-9 and abs(far - landings.EVENS * 0.40) < 1e-9,
                 '%.3f m, own %.3f; %.3f of the other 0.40' % (near, own, far))


def test_a_turn_on_the_spot_begun_in_a_sway_stays_there(report):
    """Pushed aside SWAYED_N as it is told to turn on the spot, either way, the robot turns there: it went 0.8 to 1.3 m aside."""
    import math

    from machine.process import worker
    for way, said in ((1.0, 'left'), (-1.0, 'right')):
        s = _session()
        g = s['g']
        d = g['world'].data
        _ran(s, 1.0)
        worker.apply(s, {'push': (SWAYED_N, 0.0, 0.0), 'seconds': 0.2})
        _ran(s, 0.2)
        worker.apply(s, {'twist': (0.0, 0.0, way * TURNED)})
        _ran(s, LONG_S)
        off = math.hypot(d.qpos[0], d.qpos[2])
        report.check('turned to its %s from a sway the robot stays there' % said, off < SWAYED_M and s['fallen_at'] is None,
                     '%.2f m off, fallen %s' % (off, s['fallen_at']))


def test_the_robots_turn_on_the_spot_stays_there(report):
    """Turned LONG_S either way from the start that ran aside, the robot's sway stays under ASIDE_M_S, and stopped it stands
    within OFF_M of where it began."""
    import math

    from machine.process import worker
    for way, said in ((1.0, 'left'), (-1.0, 'right')):
        s = _session()
        g = s['g']
        d = g['world'].data
        while g['t'] < BEGUN_S:
            worker.stepped(s)

        def aside():
            yaw = 2.0 * math.atan2(d.qpos[5], d.qpos[3])
            return abs(d.qvel[0] * math.cos(yaw) - d.qvel[2] * math.sin(yaw))

        worker.apply(s, {'twist': (0.0, 0.0, way * TURNED)})
        _ran(s, LONG_S - 1.0)
        most = max(_ran(s, 1.0, aside) or [9.0])
        worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
        _ran(s, 3.0)
        off = math.hypot(d.qpos[0], d.qpos[2])
        report.check('turned %.0f s to its %s on the spot the robot stays there' % (LONG_S, said),
                     most < ASIDE_M_S and off < OFF_M and s['fallen_at'] is None,
                     '%.2f m/s aside, %.2f m off, fallen %s' % (most, off, s['fallen_at']))
