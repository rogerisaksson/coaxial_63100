"""The robot's soft tread in its lodge: where its law is told it, and how a sole then comes down."""
import math

import numpy as np

#: The walk its landings are read over: its speed, m/s, from and to, s; the most a sole may fall at as it lands softly, m/s, and the most of what the robot's
#: own walk lays on it in the first moment, a share; that moment, s; how near its own walk's speed it goes, m/s.
WALKED_M_S, WALKED, FALLS_M_S, SHARE, MOMENT_S, NEAR_M_S = 0.45, (2.5, 7.0), 0.35, 0.5, 0.03, 0.12
#: From this much of what a new sole comes to bear to this much, shares: how long its load takes to go over, softly, at the least, s, and times what its walk takes; so soon
#: after its landing it bears the most, s.
LOADS, OVER_S, SLOWER, BEARS_S = (0.16, 0.64), 0.02, 2.0, 0.25


def _told(tread, seconds=2.0, *, at=(0.0, 0.0), asked=(0.5, 0.0, 0.0), flight=None):
    """What of `tread` the law is told each pass for so many `seconds` of the robot at `at`, asked so fast."""
    from machine.law import modal
    from machine.way import indoors
    g = {'est': {'pos': np.array([at[0], 1.0, at[1]])}, 'fr': np.zeros(modal.FRAME), 'asked': asked, 'flight': flight, 'tread': 0.0}
    indoors.told(g, tread)
    out = []
    for _ in range(round(1e3 * seconds)):
        indoors.trodden(g, 1e-3)
        out.append(float(g['fr'][modal.TREAD]))
    return out


def test_a_soft_tread_is_for_the_lodge(report):
    """None till it is told; told, whole within the lodge, less and less from a pace before its door, none past it, none at a run nor before a flight of steps;
    never at once."""
    from machine.way import indoors
    from machine.world import room
    report.check('the robot treads on its heels till it is told', max(_told(0.0)) == 0.0, '')
    home = _told(1.0)
    report.check('told, softly within the lodge, and not at once', home[-1] == 1.0 and max(np.diff(home)) <= 1.001e-3 / indoors.SOFTENS_S and home[0] < 0.01,
                 '%.4f a pass' % max(np.diff(home)))
    door = [_told(1.0, at=(0.7, room.TO - off))[-1] for off in (indoors.EASE_M, 0.5 * indoors.EASE_M, 0.0, -0.5)]
    report.check('... less from a pace before the door on, none past it', np.allclose(door, (1.0, 0.5, 0.0, 0.0), atol=1e-6), door)
    ends = [_told(1.0, **how)[-1] for how in ({'asked': (1.6, 0.0, 0.0)}, {'flight': (0.0,) * 5}, {'at': (room.WIDE + 0.2, 0.0)})]
    report.check('... none at a run, before a flight of steps or past a wall', max(ends) == 0.0, ends)


def test_a_soft_sole_comes_down_on_its_toes(report):
    """The law's own: not told, the rock and the descent are the walk's to the bit; told, the sole ahead has its toes down, the one behind its heel up as ever, and
    it nears the floor slower where it met it on its way."""
    from machine.law import rocker, stride
    rock = 0.8 * stride.LIMBS[0]
    was, none, soft = (rocker.rocks(rock, 0.0, 0.0, *told)[0] for told in ((), (0.0,), (1.0,)))
    behind, ahead = (int(np.argmax(was)), int(np.argmin(was)))
    report.check('not told, its soles rock as they do', bool((was == none).all()), was)
    report.check('told, its toes are down ahead and its heel up behind as ever', was[ahead] < 0.0 < soft[ahead] < math.radians(6.0) and soft[behind] == was[behind],
                 'ahead %.1f deg, was %.1f' % tuple(np.degrees((soft[ahead], was[ahead]))))

    def falls(tread):
        """How fast a sole goes down where its lowest point is a centimetre over the floor, m/s, and that is on its way."""
        u = np.linspace(0.6, 1.0, 400)
        rows = [stride.clears(np.array([x, x]), np.ones(2), np.full(2, 2.2), np.full(2, 0.05), np.zeros(2), np.zeros(2), np.zeros(2), late=np.zeros(2), land=np.zeros(2), tread=tread)
                for x in u]
        k = next(i for i, row in enumerate(rows) if row[0, 0] < 0.01)
        return -rows[k][1, 0]
    report.check('... and it is slower a centimetre over the floor', falls(1.0) < 0.75 * falls(0.0), '%.2f m/s, was %.2f' % (falls(1.0), falls(0.0)))


def test_a_calf_eases_and_the_hip_sinks(report):
    """The law's own: told, the heel behind is asked no higher than its leg needs, and slower; the load goes over evenly till the other sole swings; the hip is lowest
    midway between two swings."""
    from machine.law import rocker, softly
    dt, tip = 1e-3, np.array([0.6, 0.0])
    legs = (np.array([[-0.1, 0.1, 0.0], [0.15, -0.1, 0.0]]), np.zeros(2), np.zeros(2)), np.zeros(2), np.zeros(2), np.full(2, 0.77), np.zeros(2), np.array([1.0, 0.0]), tip
    stands = {'stance': np.ones(2), 'stepping': 1.0, 'was': np.zeros(2), 'dt': dt, 'ground': np.zeros(2), 'dip': 0.0}
    walks, soft = (rocker.heels(*legs, **stands, calf=told)[0][0] for told in (0.0, 1.0))
    report.check('the heel behind is asked no higher than its leg needs', soft < 0.5 * walks and walks == tip[0], '%.0f deg, %.0f as it walks' % (math.degrees(soft), math.degrees(walks)))

    def over(tread, turns=7.0, phi_w=1.25):
        """How far the load is over each pass from a landing to the other's swing."""
        have, out, phi = np.array([0.0, 1.0]), [], phi_w - math.pi
        while phi < -phi_w:
            have = softly.taken(have, np.ones(2), np.array([phi + math.pi, phi]), phi_w, turns, calf=tread, dt=dt)
            out.append(float(have[0]))
            phi += turns * dt
        return np.array(out)
    report.check('told nothing its load is over at once', bool((over(0.0) == 1.0).all()), over(0.0)[0])
    goes = over(1.0)
    report.check('... softly, evenly till the other swings', goes[0] < 0.05 and abs(goes[len(goes) // 2] - 0.5) < 0.05 and goes[-1] > 0.95, '%.2f, %.2f, %.2f' % (goes[0], goes[len(goes) // 2], goes[-1]))
    sunk = softly.sinks(np.linspace(-math.pi, math.pi, 721), 7.0, 0.01)
    report.check('the hip is lowest midway between two swings, and never up', abs(sunk[0].max() - 0.01) < 1e-9 and sunk[0].min() >= 0.0 and sunk[0][360] < 1e-9, sunk[0].max())


def test_the_calf_eases_straight_ahead_alone(report):
    """The calf's share told: whole as the robot is asked straight ahead, none as it steps aside, turns or treads on the spot, and never more than its tread."""
    from machine.law import modal
    from machine.way import indoors
    whole = [indoors.straight(asked) for asked in ((0.45, 0.0, 0.0), (-0.5, 0.0, 0.0))]
    none = [indoors.straight(asked) for asked in ((0.0, 0.0, 0.0), (0.15, 0.0, 0.0), (0.45, 0.2, 0.0), (0.45, 0.0, 0.5), (0.0, 0.3, 0.0))]
    report.check('it eases straight ahead, and not aside, round or on the spot', min(whole) == 1.0 and max(none) == 0.0, (whole, none))
    g = {'est': {'pos': np.zeros(3)}, 'fr': np.zeros(modal.FRAME), 'asked': (0.45, 0.0, 0.0), 'flight': None, 'tread': 1.0}
    rows = []
    for k in range(4000):
        g['asked'] = ((0.45, 0.0, 0.0), (0.0, 0.2, 0.0))[int(k >= 2000)]
        indoors.trodden(g, 1e-3)
        rows.append((float(g['fr'][modal.TREAD]), float(g['fr'][modal.CALF])))
    treads, eased = np.array(rows).T
    report.check('... come to and let go of over its time, its toes first all the while',
                 eased[1999] == 1.0 and eased[-1] == 0.0 and treads[-1] == 1.0 and bool((eased <= treads).all()) and np.abs(np.diff(eased)).max() <= 1.001e-3 / indoors.SOFTENS_S,
                 '%.4f a pass' % np.abs(np.diff(eased)).max())


def _landings(tread):
    """[(how fast the sole fell, m/s, whether its toes met the floor first, the most it bore in its first moment, N, how long its load took to go over, s)] and the robot's speed, m/s, walked on a floor
    without end told to `tread` so."""
    from machine.process import introspect
    from machine.senses import edge
    from machine.way import indoors
    from tools.sim import scenarios
    skin, tap, rows, bears, was = list(edge.SKIN), introspect.Tap(), [], [], indoors.share
    feet = [(skin.index(side + 'foot'), skin.index(side + 'toes')) for side in ('left_', 'right_')]

    def laid(s):
        bears.append((s['g']['t'], *(float(s['felt'].bears[k]) for pair in feet for k in pair)))
        snap = tap.passed(s)
        if snap is not None:
            soles = snap['kinematics']['soles']
            rows.append((snap['t'], *(soles[side]['vel_way_m_s'][2] for side in ('left', 'right')), snap['kinematics']['going_m_s']))
    scenarios.SCENARIOS['trod'] = ('flat', [(0.1, {'tread': tread}), (0.5, {'twist': (WALKED_M_S, 0.0, 0.0)})], WALKED[1], 'stands', None)
    indoors.share = lambda _x, _z: 1.0
    try:
        got = scenarios.ran('trod', laid=laid)
    finally:
        indoors.share = was
        del scenarios.SCENARIOS['trod']
    a, b = np.array(rows, float), np.array(bears, float)
    dt = np.median(np.diff(b[:, 0]))
    moment, bearing, out = round(MOMENT_S / dt), round(BEARS_S / dt), []
    for i in (0, 1):
        heel, toes = b[:, 1 + 2 * i], b[:, 2 + 2 * i]
        both = heel + toes
        for n in range(60, len(both) - 200):
            if both[n] > 5.0 and both[n - 60:n].max() <= 5.0 and b[n, 0] > WALKED[0]:
                j = max(0, int(np.searchsorted(a[:, 0], b[n, 0])) - 2)
                up = both[n:n + bearing]
                goes = [np.argmax(up > share * up.max()) for share in LOADS]
                out.append((-a[j, 1 + i], toes[n:n + 8].sum() > heel[n:n + 8].sum(), both[n:n + moment].max(), dt * (goes[1] - goes[0])))
    return out, float(a[a[:, 0] > WALKED[0], 3].mean()), got['fell_at']


def test_the_robot_treads_softly(report):
    """The robot walked on a floor without end, as it does and told to tread softly: every sole on its toes first, half as fast on its way down at the most, the
    floor's first push under half, its weight over from sole to sole little by little; as fast on its way."""
    (hard, own, _fell), (soft, goes, fell) = _landings(0.0), _landings(1.0)
    fall, push = (np.mean([row[k] for row in soft]) / np.mean([row[k] for row in hard]) for k in (0, 2))
    report.check('its toes meet the floor first, every step of them', len(soft) >= 5 and all(row[1] for row in soft) and not any(row[1] for row in hard),
                 '%d of %d, %d of %d as it walks' % (sum(row[1] for row in soft), len(soft), sum(row[1] for row in hard), len(hard)))
    report.check('... no faster than %.2f m/s, and with less than %.0f %% of its walk\'s push in the first %.0f ms' % (FALLS_M_S, 100.0 * SHARE, 1e3 * MOMENT_S),
                 max(row[0] for row in soft) < FALLS_M_S and push < SHARE, 'falls %.2f of its walk\'s, pushes %.2f' % (fall, push))
    takes, walks = (float(np.median([row[3] for row in rows])) for rows in (soft, hard))
    report.check('... its weight goes over little by little', takes > max(OVER_S, SLOWER * walks), '%.0f ms, %.0f as it walks' % (1e3 * takes, 1e3 * walks))
    report.check('... and goes as it is asked, on its feet', fell is None and abs(goes - WALKED_M_S) < NEAR_M_S, '%.2f m/s, %.2f as it walks, of %.2f' % (goes, own, WALKED_M_S))


TESTS = (test_a_soft_tread_is_for_the_lodge, test_a_soft_sole_comes_down_on_its_toes, test_a_calf_eases_and_the_hip_sinks, test_the_calf_eases_straight_ahead_alone,
         test_the_robot_treads_softly)
