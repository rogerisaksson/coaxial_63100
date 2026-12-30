"""The plates down the robot's back and its shoulder blades: solids that weigh, even, round, clear."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The poses the back is held clear in: each joint about it to both its ends, and two bows as they are made.
POSES = ({}, {'spine': 60.0, 'left_hip': -70.0, 'right_hip': -70.0}, {'spine': 85.0}, {'spine': -30.0}, {'spine_roll': 35.0},
         {'waist': -50.0}, {'spine': 30.0, 'spine_roll': 10.0, 'waist': 15.0}, {'neck': 60.0, 'head': 80.0}, {'neck': -45.0},
         {'left_shoulder': 180.0, 'right_shoulder': 180.0}, {'left_shoulder_roll': 90.0, 'right_shoulder_roll': 90.0},
         {'left_shoulder': -60.0, 'right_shoulder': -60.0})
#: What of the robot comes nowhere near its back, by a word in a part's name.
AWAY = ('foot', 'toes', 'shank', 'knee', 'ankle', 'hand', 'forearm')
#: The spine's bows the plates are told in, deg; how much one may stand further from the next than another does, a share; the least they
#: lap, m; and how far one may turn from the next, deg: strung from the pelvis's edge straight to the trunk they turned 37 and 31 over the
#: first two, an angle where a back is round.
BOWS, UNEVEN, LAPS_M, TURNS_DEG = (-30.0, 0.0, 30.0, 60.0, 85.0), 0.02, 0.010, 25.0
#: How far a plate's weight in the model may lie from what its solid weighs with the strap behind it, a share; the strap, kg/m2.
WEIGHS, STRAP_KG_M2 = 0.10, 0.18
#: How far the page may draw a plate from where the model weighs it, m, and a turn's any number: it draws single floats of the same sum.
ALIKE = 1e-6


def _body():
    from coaxial.graphics import gynoid
    return gynoid.body(False, None, None, True, own_head=True, built=True)


def _placed(body, angles):
    """{part: (turn, spot)} of the `body` standing with its joints at `angles`."""
    import numpy as np
    from machine.body import figure
    frames = body.frames_at({**figure.stand(), **angles}, ((0.0, 1.0, 0.0), np.eye(3)))
    return {part[0]: frame for part, frame in zip(body.parts, frames)}


def test_a_plate_is_a_solid_and_weighs_in_the_model(report):
    """Each plate and blade is closed bodies as they are printed - each edge of a triangle run once each way, faces out - and the robot's
    model carries what they weigh, where they are drawn (`guards.lying`)."""
    import numpy as np
    from coaxial.graphics import back_plates
    from machine.body import figure, guards, lapped
    from tools.render import knee_topo
    parts, open_, plastic = back_plates.parts(), [], 0.0
    for name, *_rest, (corners, triangles, _uv, _inks) in parts:
        edges = np.concatenate([triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]]) @ (len(corners), 1)
        back = np.concatenate([triangles[:, [1, 0]], triangles[:, [2, 1]], triangles[:, [0, 2]]]) @ (len(corners), 1)
        a, b, c = (corners[triangles[:, k]] for k in range(3))
        volume = float(np.einsum('ij,ij->', a, np.cross(b, c))) / 6.0
        open_ += [] if len(np.unique(edges)) == len(edges) and np.isin(back, edges).all() and volume > 0.0 else [name]
        plastic += volume
    report.check('every plate and blade is closed bodies, faces out', len(parts) == 16 and not open_, (len(parts), open_))
    boxes = [(seg, *box) for seg, down in guards.lying().items() for box in down]
    face = sum(4.0 * half[0] * half[1] for _s, _kg, _c, _a, half, _still in boxes) * guards._area(lapped.LAPPED['power'])
    weighs, model = plastic * knee_topo.DENSITY + face * STRAP_KG_M2, sum(kg for _s, kg, *_ in boxes)
    report.check('the model carries what they weigh', len(boxes) == len(parts) and abs(model / weighs - 1.0) < WEIGHS,
                 '%d in the model, %.0f g for %.0f' % (len(boxes), 1e3 * model, 1e3 * weighs))
    # Upright, each box's middle and axes in the world against the drawn plate's own.
    placed, off = _placed(_body(), dict.fromkeys(figure.JOINTS, 0.0)), []
    left = {seg: iter(down) for seg, down in guards.lying().items()}
    for row in lapped.ROWS:
        (turn, spot), (_kg, centre, axes, half, _still) = placed[row.seg], next(left[row.seg])
        own, head = placed[row.name]
        across, up, behind = (turn @ axis for axis in axes)
        off.append(float(max(np.abs(np.stack([across, up, -behind], 1) - own).max(),
                             np.abs(turn @ centre + spot + half[1] * up - half[2] * behind - head).max())))
    report.check('and carries each where it is drawn', max(off) < ALIKE, '%.1e m off at the most' % max(off))


def test_the_plates_lie_even_and_round_as_the_robot_bows(report):
    """Bowed from end to end the waist's plates stand as far one from the next, lap, turn little by little, and lie each on the one under
    it: no gap, no angle, none through its neighbour."""
    import numpy as np
    from machine.body import lapped
    rows, body, said = lapped.PLATED['back'], _body(), []
    for bow in BOWS:
        placed = _placed(body, {'spine': bow})
        frames = [placed[row.name] for row in rows]
        tops, ups, aheads = (np.array(each) for each in ([spot for _t, spot in frames], *([turn[:, k] for turn, _s in frames] for k in (1, 2))))
        way = np.diff(tops, axis=0)
        apart = np.linalg.norm(way, axis=1)
        turns = np.degrees(np.arccos(np.clip(np.einsum('ij,ij->i', ups[1:], ups[:-1]), -1.0, 1.0)))
        # How far out of the lower one's face the upper one's foot stands, and how far under the upper one the lower one's top.
        foot = np.einsum('ij,ij->i', tops[:-1] - (tops[1:] - rows[0].tall * ups[1:]), aheads[:-1])
        under = np.einsum('ij,ij->i', tops[:-1] - tops[1:], aheads[1:])
        said.append((bow, float(np.ptp(apart) / apart.mean()), rows[0].tall - float(apart.max()), float(turns.max()),
                     float(min(foot.min(), under.min()))))
    report.check('they stand even, a bow through', max(row[1] for row in said) < UNEVEN, [(row[0], round(row[1], 4)) for row in said])
    report.check('they lap in every bow', min(row[2] for row in said) > LAPS_M, [(row[0], '%.0f mm' % (1e3 * row[2])) for row in said])
    report.check('no plate stands at an angle to the next', max(row[3] for row in said) < TURNS_DEG, [(row[0], '%.0f deg' % row[3]) for row in said])
    report.check('each lies clear of the one under it, by a plate\'s thickness', min(row[4] for row in said) > lapped.LAPPED['thick_m'],
                 [(row[0], '%.1f mm' % (1e3 * row[4])) for row in said])


def test_nothing_crosses_the_back(report):
    """The spine, the neck and the arms to their ends: no triangle of a plate or a blade through another's, the mechanism's, the neck's or
    the head's, as they are drawn."""
    import numpy as np
    from machine.body import figure, lapped
    from tools.render import clips
    body, met = _body(), {}
    names = [part[0] for part in body.parts]
    own = [i for i, name in enumerate(names) if name.startswith(lapped.NAME)]
    near = [i for i, part in enumerate(body.parts) if len(part[5][1]) and not any(word in part[0] for word in AWAY)]
    for angles in POSES:
        at = body.pose({**figure.stand(), **angles}, root=((0.0, 1.0, 0.0), np.eye(3)))[0]
        told = {i: at[slice(*body.spans[i])][np.asarray(body.parts[i][5][1])] for i in near}
        # The mechanism against them all at once, then each of them against those after it.
        rows = [(None, np.concatenate([told[i] for i in own]), [j for j in near if j not in own])]
        rows += [(names[i], told[i], [j for j in own if j > i]) for i in own]
        for name, tris, others in rows:
            for j in others:
                pairs = clips.cut(clips.boxed(tris), clips.boxed(told[j]))
                if pairs:
                    met[name, names[j], tuple(angles.items())] = pairs
    report.check('nothing crosses the plates or the blades in %d poses' % len(POSES), len(own) == 16 and not met, met)


def test_the_neck_flexes_and_the_blades_follow_the_arms(report):
    """The neck's armour is held by the trunk at its foot and by the head at its top, and gives between (`head_coax.BENDS`); a shoulder
    blade turns by its share of its arm's lift, its middle where it was."""
    import numpy as np
    from coaxial.graphics import head_coax
    from machine.body import figure, lapped
    body, stand, root = _body(), figure.stand(), ((0.0, 1.0, 0.0), np.eye(3))
    names = [part[0] for part in body.parts]
    span, up = slice(*body.spans[names.index('mecha_neck')]), body.parts[names.index('mecha_neck')][5][0][:, 1]
    (_n, _t, _whole, foot), (_m, _h, _from, top) = head_coax.BENDS
    still, nodded = (body.pose({**stand, **angles}, root=root)[0][span] for angles in ({}, {'neck': 60.0, 'head': 40.0}))
    head, crown = (_placed(body, angles)['head'] for angles in ({}, {'neck': 60.0, 'head': 40.0}))
    borne = (still - head[1]) @ head[0] @ crown[0].T + crown[1]
    low, high = (float(np.linalg.norm(off, axis=1).max()) for off in ((nodded - still)[up < foot], (nodded - borne)[up > top]))
    report.check("nodded 60 deg, turned 40, the neck's foot stays with the trunk and its top goes with the head",
                 low < 1e-6 and high < 1e-6, 'its foot %.1e m off, its top %.1e' % (low, high))
    (waits, share), (aside, high_, behind), off = lapped.BLADES['follows'], lapped.BLADES['at'], []
    for lift in (0.0, 60.0, 120.0, 180.0):
        placed = _placed(body, {'left_shoulder': lift, 'right_shoulder': lift})
        trunk = placed['torso']
        for side, x in lapped.SIDES.items():
            turn, spot = placed['%s%s_blade' % (lapped.NAME, side)]
            arm = math.degrees(math.acos(max(-1.0, min(1.0, float(placed[side + '_upper_arm'][0][:, 1] @ trunk[0][:, 1])))))
            own = trunk[0].T @ turn
            told = x * math.degrees(math.atan2(own[1, 0], own[0, 0])) + lapped.BLADES['leans_deg']
            middle = trunk[0].T @ (spot - turn @ (0.0, lapped.BLADES['over_m'], 0.0) - trunk[1])
            off.append((abs(told - share * max(0.0, arm - waits)), float(np.abs(middle - (x * aside, high_, behind)).max())))
    report.check('a blade turns a third of its arm\'s lift past what it waits for, about its own middle',
                 max(row[0] for row in off) < 1e-6 and max(row[1] for row in off) < 1e-9, off)


#: The suite, in this order.
ROSTER = [test_a_plate_is_a_solid_and_weighs_in_the_model, test_the_plates_lie_even_and_round_as_the_robot_bows,
          test_nothing_crosses_the_back, test_the_neck_flexes_and_the_blades_follow_the_arms]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
