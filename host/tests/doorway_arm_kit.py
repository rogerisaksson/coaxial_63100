"""The robot's arm at a doorway: struck, yielding, caught round its post and freed (test_errands)."""
import math

from machine.way.tour import WALK

#: Past the doorway: its posts and the robot's own width behind it, m.
PAST_M = 0.45
#: The walk's bounds, s: to the doorway and past it, freed on the way; a freeing in the open; an exit freed midway.
WALKED_S, FREED_S, EXIT_S = 30.0, 12.0, 60.0
#: The headings the robot walks at a jamb from, its arm of that side along it, rad: from FIRST, APART from each other, till the
#: frame has touched the arm twice and once struck it in its swing, MOST of them at the most. The room's shield keeps the arm off:
#: of 17 on the right it is touched at 16 and struck in its swing at 3, and the robot is past 16.
FIRST, APART, MOST = {'right': 0.121, 'left': 0.267}, 0.005, 8
#: How far back a struck arm's shoulder yields, rad - its walk swings it 0.19 -, and the most its drives hold it with, N m.
YIELDS, HELD_NM = 0.30, 12.0
#: How many times a touch its law feels one whole at, and yields to it whole (`machine.senses.touch`).
FELT = 2.0


def _run(s, seconds, until=None, seen=None):
    """`s` stepped `seconds` s, or until `until(g)` is true or the robot falls; `seen(g)` asked each pass."""
    from machine.process import worker
    for _ in range(int(round(seconds / worker.DT))):
        worker.stepped(s)
        if seen is not None:
            seen(s['g'])
        if s['fallen_at'] is not None or (until is not None and until(s['g'])):
            return


def _phases(seen):
    """What keeps an errand's phases as they come in `seen`, each pass's asked."""
    def heard(g):
        phase = (g.get('_errand') or {}).get('phase')
        if not seen or seen[-1] != phase:
            seen.append(phase)
    return heard


def test_a_pinched_arm_told_from_one_that_slides_by(report):
    """`caught.pinched`: an arm whose hand is pushed out and upper arm in at once is caught, its side told; pushed one way
    whole, on its upper arm alone, or pinched for less than a contact's chatter, it is not."""
    import numpy as np
    from machine.process import worker
    from machine.senses import edge, touch
    from machine.way import caught
    from machine.world import physics
    physics.ROOM = 0.0
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.4)
    g, dt = s['g'], s['g']['every'] * worker.DT
    yaw, ids, kept = edge.yaw(g['sense']), g['_skin_ids'], g['sense'][edge.TOUCH].copy()
    left = np.array([math.cos(yaw), 0.0, -math.sin(yaw)])

    def told(side, upper, hand, seconds):
        """The arm told caught, its upper arm and its hand pushed so many N to the left for so long."""
        felt = kept.reshape(-1, 3).copy()
        for k, push in ((touch.ARMS[side][0], upper), (touch.ARMS[side][2], hand)):
            felt[k] = g['body'].d.xmat[ids[k]].reshape(3, 3).T @ (push * left)
        g['sense'][edge.TOUCH], g['_pinch'] = felt.ravel(), (0.0, 0.0)
        for k, at in enumerate(caught._FELT):
            g['_arm_f'][at] = max(abs(upper), abs(hand)) * float(side == k)
        got = None
        for _ in range(int(round(seconds / dt))):
            got = caught.pinched(g, dt)
        g['sense'][edge.TOUCH] = kept
        return got

    long, short, push = 5.0 * caught.PINCH_S, dt, 8.0 * edge.TOUCHED_N
    got = {'right pinched': told(1, push, -push, long), 'left pinched': told(0, -push, push, long),
           'right pushed whole': told(1, push, push, long), 'upper arm alone': told(1, push, 0.0, long),
           'pulled apart': told(1, -push, push, long), 'a chatter': told(1, push, -push, short)}
    report.check('an arm pinched round a post is told caught, its side with it; one that slides by it is not',
                 got == {'right pinched': 1, 'left pinched': 0, 'right pushed whole': None, 'upper arm alone': None,
                         'pulled apart': None, 'a chatter': None}, got)


def test_a_caught_arm_backs_out_steps_aside_and_the_robot_goes_on(report):
    """Told its right arm is caught as W is held in the open: the robot stops, backs off on the line it was caught on, no
    further off it than ASIDE_M, stands ASIDE_M to the left of it and walks on, W pressed again meanwhile kept; told so on
    its way out of the lodge's door, its exit is taken up again and ends outside."""
    from machine.body import figure
    from machine.process import sprung, worker
    from machine.way import caught, furniture
    from machine.world import physics, room
    physics.ROOM = 0.0
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.4)
    worker.apply(s, {'heading': 0.0, 'twist': WALK})
    _run(s, 3.0)
    g, seen, far, least, off = s['g'], [], [0.0], [math.inf], [0.0]
    x0 = float(furniture.where(g)[0])
    caught.begun(g, s['gym'], 1, worker.heard)
    heard = _phases(seen)

    def watched(g_):
        heard(g_)
        at, phase = furniture.where(g_), (g_.get('_errand') or {}).get('phase')
        z, off[0] = float(at[2]), max(off[0], abs(float(at[0]) - x0) * (phase in ('caught', 'unhook')))
        far[0], least[0] = max(far[0], z * (phase == 'caught')), min(least[0], z if phase == 'aside' else math.inf)

    _run(s, 1.0, seen=watched)
    worker.apply(s, {'twist': WALK})
    _run(s, FREED_S, until=lambda g_: g_.get('_errand') is None, seen=watched)
    aside, stood = float(furniture.where(g)[0]) - x0, float(furniture.where(g)[2])
    _run(s, 3.0)
    on = float(furniture.where(g)[2]) - stood
    report.check('a caught arm: the robot stops, backs off on its line, steps aside of it and walks on as its key is held',
                 seen == ['caught', 'unhook', 'aside', 'freed', None] and far[0] - least[0] >= 2.0 * figure.FIST_R
                 and off[0] <= caught.ASIDE_M and aside >= 0.5 * caught.ASIDE_M and on > 0.5 and s['fallen_at'] is None,
                 'phases %s, %.2f m back, %.2f m off its line at most, %.2f m aside, then %.2f m on in 3 s, fallen %s'
                 % (seen, far[0] - least[0], off[0], aside, on, s['fallen_at']))
    physics.ROOM = 1.0
    s, seen = worker.session(), []
    worker.apply(s, {'say': 'exit_door'})
    g = s['g']
    _run(s, EXIT_S, until=lambda g_: (g_.get('_errand') or {}).get('phase') == 'door' and sprung.doing(g_) == 'walk')
    caught.begun(g, s['gym'], 1, worker.heard)
    _run(s, EXIT_S, until=lambda g_: g_.get('_errand') is None, seen=_phases(seen))
    z = float(furniture.where(g)[2])
    physics.ROOM = 0.0
    report.check('caught on its way out of the door, the robot takes its errand up again and ends outside',
                 seen == ['caught', 'unhook', 'aside', 'freed', 'door', None] and z > room.TO and s['fallen_at'] is None,
                 'phases %s, z %.2f, fallen %s' % (seen, z, s['fallen_at']))


def test_a_shut_door_is_met_square_on_and_down_its_middle(report):
    """Out by a shut door: the leaf ahead turns the robot's trunk no way, where posts 0.8 of the chest apart do; and 4 to
    16 cm off the opening's middle, either way, the robot aims onto the middle line its stopping distance ahead as far as
    the sill, and straight out past it."""
    import numpy as np
    from machine.law import se2, stride
    from machine.way import corridor, route, steer, wayfinder

    def turned(*boxes):
        centre, half = (np.array([b[k] for b in boxes], float) for k in (0, 1))
        return wayfinder.ahead({'centre': centre, 'half': half, 'R': np.repeat(np.eye(3)[None], len(boxes), 0)},
                               (0.0, 0.0), 0.0, 1.0, 0.0, 0.0)
    on, across = wayfinder.AHEAD_S, wayfinder.NOMINAL
    side, fits = 0.4 * across + 0.1, wayfinder.sliced(0.8 * across, across, wayfinder.DEPTH)
    shut = turned(((0.0, 1.0, on), (0.44, 1.0, 0.02)))
    narrow = turned(((-side, 1.0, on), (0.1, 1.0, 0.1)), ((side, 1.0, on), (0.1, 1.0, 0.1)))
    report.check('a shut leaf ahead turns the trunk %.0f deg, posts 0.8 of the chest apart %.0f'
                 % (math.degrees(shut), math.degrees(narrow)), shut == 0.0 and math.isclose(narrow, fits), math.degrees(fits))
    z, out, worst = 3.5, 1.2, 0.0
    e = {'x_dock': 0.0, 'z_dock': z, 'nx': 0.0, 'nz': -1.0, 'tx': -1.0, 'tz': 0.0, 'hdd': 0.0, 'd_stage': out, 'd_most': out,
         'lat_tol': 0.17, 'through': True, 'way': [(0.0, z + out)], 'curve': (), 'held': (), 'slot': -1}
    for left in (1.2, 0.8, 0.4, 0.1, 0.0, -0.2):
        for off in (-0.16, -0.08, -0.04, 0.04, 0.08, 0.16):
            ctx = {}
            corridor.step_walk({'est': {'vel': (0.0, 0.0, 0.0)}}, e, ctx, 'door', off, z - left, 0.0, s_par=left, s_perp=-off,
                               err_yaw=0.0, stride_m=stride.STRIDE_M, route=route, steer_m=steer, turn_way_fn=None)
            onto = math.atan2(-off, max(se2.STOP_M, left + stride.STRIDE_M)) if left > 0.0 else 0.0
            worst = max(worst, abs(ctx['err_w'] - onto))
    report.check('4 to 16 cm off the middle, from 1.2 m before the sill, the aim is on the middle line, past it straight out',
                 worst < 1e-9, '%.1e rad off' % worst)


def _struck(side, hd):
    """The robot walked through the room's doorway from the heading `hd`, its `side` arm along that jamb: {'n': the most the arm was
    pressed, N, 'sh': how far back its shoulder yielded, rad, 'nm': the most its drives held it with, N m, the touch felt whole, 'past':
    whether the robot came through within WALKED_S, up, its arm caught round the post once at most}."""
    import numpy as np
    from machine.body import figure
    from machine.process import worker
    from machine.senses import edge, touch
    from machine.stack import rounds
    from machine.world import physics, room
    sh_idx, arm_skin = rounds.DRIVEN.index(side + '_shoulder'), touch.ARMS[side == 'right']
    sh_m, el_m = figure.JOINTS.index(side + '_shoulder'), figure.JOINTS.index(side + '_elbow')
    physics.ROOM = 1.0
    s, phases = worker.session(), []
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.4)
    worker.apply(s, {'heading': hd, 'twist': WALK})
    most, heard = {'sh': 0.0, 'nm': 0.0, 'n': 0.0}, _phases(phases)

    def felt(g):
        heard(g)
        most['sh'] = min(most['sh'], float(g['s']['q'][sh_idx]))
        t_arr = g['sense'][edge.TOUCH].reshape(-1, 3)
        arm_f = max(float(np.linalg.norm(t_arr[k])) for k in arm_skin)
        most['n'] = max(most['n'], arm_f)
        if arm_f > FELT * edge.TOUCHED_N:
            most['nm'] = max(most['nm'], abs(float(g['world'].motor[sh_m])), abs(float(g['world'].motor[el_m])))

    _run(s, WALKED_S, until=lambda g: float(g['est']['pos'][2]) > room.TO + PAST_M, seen=felt)
    past = float(s['g']['est']['pos'][2]) > room.TO + PAST_M and phases.count('caught') <= 1 and s['fallen_at'] is None
    physics.ROOM = 0.0
    return {**{k: round(v, 2) for k, v in most.items()}, 'past': past, 's': round(float(s['g']['t']), 1)}


def _walked(side, first):
    """[`_struck`'s row]: the walks along `side`'s jamb from the heading `first` on, APART, till the frame has touched the arm twice
    and once struck it in its swing, MOST at the most."""
    from machine.senses import edge
    rows = []
    while len(rows) < MOST and (sum(r['n'] > edge.TOUCHED_N for r in rows) < 2 or min(r['sh'] for r in rows) >= -YIELDS):
        rows.append(_struck(side, first + APART * len(rows)))
    return rows


def test_doorway_arm_yields_and_the_robot_walks_on(report):
    """Walking through the room's doorway (`DOOR_X = (0.3, 1.2)` at `z = 3.5 m`) from the robot's initial lay
    near either jamb so its hand or forearm meets the door frame (`_walked`): the robot is past the doorway within WALKED_S each
    time, up - an arm caught round the post freed on the way, once at most -, its arm held by no more than HELD_NM, and where
    the frame strikes the arm in its swing it yields backward, well past the 0.19 rad its walk swings it."""
    from machine.body import compile as body, drives, figure
    from machine.senses import edge
    from machine.world import room
    st, k_ar = body.subtrees(), drives.series('left_ankle_roll')
    d_hd = (0.5 * st['weight'] * (figure.HIP_HALF - figure.SOLE_HALF) / k_ar) * st['h0'] / room.TO if k_ar > 0.0 else 0.0
    for side, first in FIRST.items():
        rows = _walked(side, first - (side == 'left') * d_hd)
        touched = [r for r in rows if r['n'] > edge.TOUCHED_N]
        least = min(r['sh'] for r in rows)
        report.check('doorway %s jamb: arm touched, yielded (%.2f rad) and the robot past it each time' % (side, least),
                     len(touched) > 1 and least < -YIELDS and all(r['nm'] <= HELD_NM and r['past'] for r in rows), rows)
    got = _pulled(25.0, 0.8)
    report.check('snagged arm yields softly (<= -0.25 rad, hold <= 8 N m) and recovers cleanly',
                 got['least'] <= -0.25 and got['hold_nm'] <= 8.0 and abs(got['end'] - got['rest']) <= 0.10
                 and got['fallen'] is None, got)


def _pulled(newtons, seconds):
    """{} of the robot's right hand pulled back `newtons` for `seconds` as it stands, and let go 2.5 s: its shoulder at rest,
    at its furthest back and at the end, rad; the most its arm held with past 0.4 s, N m; what its arm ends on; its fall."""
    from machine.body import figure
    from machine.process import worker
    from machine.stack import rounds
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.5)
    g = s['g']
    m, d, sh = g['world'].model, g['world'].data, rounds.DRIVEN.index('right_shoulder')
    hand, motors = m.body('right_hand').id, [figure.JOINTS.index('right_' + j) for j in ('shoulder', 'elbow')]
    rest = least = float(g['s']['q'][sh])
    hold = 0.0
    for k in range(int(round(seconds / worker.DT))):
        d.xfrc_applied[hand, :3] = (0.0, 0.0, -newtons)
        worker.stepped(s)
        least = min(least, float(g['s']['q'][sh]))
        if k >= int(round(0.4 / worker.DT)):
            hold = max(hold, *(abs(float(g['world'].motor[j])) for j in motors))
    d.xfrc_applied[hand, :3] = 0.0
    _run(s, 2.5)
    pairs = [{m.body(int(m.geom_bodyid[i])).name for i in (c.geom1, c.geom2)} for c in d.contact[:d.ncon]]
    on = sorted({name for pair in pairs if pair & {'right_forearm', 'right_hand', 'right_fingers'} for name in pair})
    return {'rest': round(rest, 2), 'least': round(least, 2), 'end': round(float(g['s']['q'][sh]), 2),
            'hold_nm': round(hold, 2), 'on': on, 'fallen': s['fallen_at']}


def test_an_arm_thrown_back_comes_home_round_the_hips(report):
    """A hand pulled back and let go, two ways: its arm swings out as it comes forward (`support.HELD_RAD`) and ends at its
    rest, on nothing. Straight home its forearm hooked behind the hips and pressed there for good, on a straight back too."""
    from machine.world import physics
    physics.ROOM = 0.0
    for newtons, seconds in ((32.0, 0.5), (25.0, 1.1)):
        got = _pulled(newtons, seconds)
        report.check('a hand pulled back %.0f N for %.1f s comes home round the hips' % (newtons, seconds),
                     got['least'] <= -1.0 and not got['on'] and abs(got['end'] - got['rest']) <= 0.12
                     and got['fallen'] is None, got)


def test_the_arms_come_in_beside_what_the_robot_passes(report):
    """`beside.sides`: the nearest thing aside of the robot's middle along each arm's lane, a bench under its hands and a
    wall across its way no side's, the two swapped as it turns round. `beside.drawn`: walking ahead each arm in as its
    own side is near, its elbow and shoulder forward; back out and the posture as it was once the robot stops, or that
    arm bears. In as much while its steps are placed, the gait told no twist: hung out there, a hand lay on the stair's timber."""
    import numpy as np
    from machine.stack import rounds
    from machine.way import beside
    things = [(kind, at, half, np.eye(3)) for kind, at, half in (
        ('post', (0.45, 1.0, 0.0), (0.1, 1.0, 0.05)), ('post', (-0.6, 1.0, 0.3), (0.1, 1.0, 0.05)),
        ('bench', (0.0, 0.2, 0.2), (0.5, 0.2, 0.5)), ('wall', (0.0, 1.0, 0.5), (0.1, 1.0, 0.02)))]
    centre, half, turn = (np.array([t[k] for t in things], float) for k in (1, 2, 3))
    ahead, back = (beside.sides(centre, half, turn, np.zeros(2), np.array([0.0, way]), 0.0, 0.41, 0.6) for way in (1.0, -1.0))
    report.check('the nearest thing aside along each arm\'s lane, none under the hands and none across the way',
                 np.allclose(ahead, (0.35, 0.5)) and np.allclose(back, (0.6, 0.35)), '%s, turned round %s' % (ahead, back))
    n = len(rounds.DRIVEN)
    g = {'things': things, 'est': {'pos': (0.0, 0.9, 0.0)}, 'heading': 0.0, 'twist': (0.69, 0.0, 0.0), 'sides': beside.sides,
         '_free_arm': np.ones(n)}
    beside.laid(g)

    def asked(passes):
        """The posture asked after `passes` of 4 ms more, off a stand's."""
        out = [beside.drawn(g, {'feet': [{'sole': np.zeros(3)}] * 2}, np.zeros(n), (0.0, 0.0), 0.004) for _ in range(passes)]
        return {j: float(np.degrees(out[-1][i])) for i, j in enumerate(rounds.DRIVEN) if out[-1][i] != 0.0}

    walks = asked(1000)
    g['_free_arm'][rounds.DRIVEN.index('left_shoulder')] = 0.0
    bears, g['twist'] = asked(1000), (0.0, 0.0, 0.0)
    stood = asked(2000)
    g['_free_arm'][:], g['climb'] = 1.0, ((0.5, 0.0, 0.0), 0)
    climbs, g['climb'] = asked(1000), None
    over = asked(2000)
    off = tuple(aside - beside.ASIDE_M for aside in (0.35, 0.5))     # the posts off its arms' skin
    left, right = (math.degrees(beside.IN_RAD) * (1.0 - m / beside.INFLUENCE_M) for m in off)
    report.check('an arm in as its side is near, %.2f m off its skin and %.2f; none that bears; both out once stood' % off,
                 abs(walks['left_shoulder_roll'] + left) < 0.1 and abs(walks['right_shoulder_roll'] + right) < 0.1
                 and min(walks[side + j] for side in ('left_', 'right_') for j in ('shoulder', 'elbow')) > 2.0
                 and set(bears) == {'right_shoulder_roll', 'right_shoulder', 'right_elbow'} and not stood, '%s, %s, %s' % (walks, bears, stood))
    report.check('both in as much while steps are placed, and out once they are over',
                 climbs.keys() == walks.keys() and all(abs(climbs[j] - walks[j]) < 0.1 for j in walks) and not over, '%s, %s' % (climbs, over))


def test_the_line_through_a_door_is_kept(report):
    """Said `exit_door` across the 36 lodge spots and headings (`tools.sim.doorway.exits`), the robot exits
    every one without falling, crosses the sill within 3 cm of its planned line in at least 9 of 10 exits,
    and touches no arm on a post."""
    from tools.sim import doorway
    rows = doorway.exits()
    ok = [r for r in rows if r['ok']]
    kept = sum(r['sill_m'] < doorway.LINE_M for r in ok)
    posts = sum(r['post_n'] > 0.0 for r in rows)
    report.check('36 lodge exits: all out, >= 9 of 10 cross the sill under 3 cm off the planned line, 0 arm post touches',
                 len(rows) == 36 and len(ok) == 36 and kept * 10 >= 9 * len(rows) and posts == 0,
                 'out=%d/%d under_3cm=%d/%d posts=%d max_cm=%.2f'
                 % (len(ok), len(rows), kept, len(rows), posts,
                    100.0 * max((r['sill_m'] or 0.0) for r in rows)))
