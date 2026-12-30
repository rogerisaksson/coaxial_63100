"""The robot's hoses and leads as it moves: none through a part, pinched, rubbed, taut or a stump."""
import json
import sys

from machine import sown
from tools.dev.focus import chosen
from views_built_kit import _told
from views_kit import Report

#: The moves the hoses are carried through as a page carries them, and which of its frames are looked at.
MOVES, EACH = ('stand', 'stride', 'stand', 'sit', 'stand', 'bow', 'stand'), 6
#: The joints a hose crosses, and what stands about each by a word in a part's name; the turns of each it is swept through there and back,
#: how fast a turn follows the last, 1/s, and the arms held out meanwhile, deg, so no limb lies on another: drawn in past its hang an arm lies
#: on the chest itself.
HOSED = {'knee': ('left_thigh', 'left_knee', 'left_shank', 'left_ankle'), 'elbow': ('left_upper_arm', 'left_elbow', 'left_forearm', 'left_shoulder'),
         'hip': ('left_hip', 'left_thigh', 'pelvis', 'seat'), 'hip_yaw': ('left_hip', 'left_thigh', 'pelvis', 'seat'),
         'shoulder_roll': ('left_shoulder', 'left_upper_arm', 'left_pectoral', 'torso', 'chest', 'left_blade', 'nape')}
TURNS, HZ, OUT_DEG = 15, 30.0, 25.0
#: The hip has no stop in the model, and its own drives stop an elbow short of the model's: from and to, deg.
STOPS = {'hip': (-100.0, 40.0), 'elbow': (-5.0, 134.0)}
#: Those whose hose bows one way the whole travel, and how far it may lie from there on the way back, seen along the joint's axis, m. The hip's
#: two outlets still face each other midway: its hose goes from one side to the other there, over the guard's face.
ONE_LIE, ALIKE_M = ('knee', 'elbow', 'hip_yaw', 'shoulder_roll'), 0.003
#: How deep a part may stand in a hose's wall, m - the page's hose is told by links up to 70 mm long - and how much of its width the
#: gap it lies in may be short of, a share.
DEEP_M, PINCHED = 0.0015, 0.15
#: The least slack a hose has where its fittings stand furthest apart, m, and how far over its own least radius it bends at the tightest.
SLACK_M, BENT = 0.004, 1.05
#: The sketches whose hoses are held off the solids beside them, drawn at a few turns of their joints, deg: pairs of triangles that cross, and
#: hoses shorter than one is cut. What turns with a joint is held against what does not at every turn, the rest at the first alone.
DRAWN = '''
import numpy as np
from tools.render import clips, tees, chest_plate as cp, shoulder_mount as sm, shoulder_rolled as sr, neck_hosed as nh, neck_mount as nm
from tools.render import trunk_clamped as tc, hip_clamped as hc, elbow_mount as em, knee_hose as kh, knee_clamped as kc, knee_loads as kl, knee_mount as km
SOFT = {tuple(tees.HOSE), tuple(tees.HOSE_DEEP)}
HOLDS = {tuple(tees.PIPE_INK), tuple(tees.CLIP_INK)}
def shoulder():
    turning = set(sm.turning())
    for roll in ROLLS:
        chest = cp.whole() + sr.pectoral_still() + [t for v in sr.crank_parts(roll).values() for t in v]
        for turn in (0.0, -60.0, 90.0, 180.0):
            yield 'shoulder %.0f %.0f' % (roll, turn), dict(sm.posed(turn, roll), chest=sr.to_sketch(chest)), turning if turn else None
def limbs():
    yield 'neck', dict(nm.posed(low=tc.seat()), **nh.posed()), None
    yield 'trunk', {link + ' ' + k: v for link in ('pelvis', 'hips') for k, v in tc.links()[link].items()}, None
    yield 'hip', {link + ' ' + k: v for link, part in hc.links().items() for k, v in part.items()}, None
    _p, _c, still, turned = kc.bodies(flex=0.0, ahead=kl.stated())
    for flex in (0.0, 75.0, 150.0):
        yield 'knee %.0f' % flex, {**still, **{k: km.turn(v, flex) for k, v in turned.items()}, **kh.knee(flex)}, None
        yield 'elbow %.0f' % flex, dict(zip(('elbow', 'cables'), em.bodies(flex=min(flex, em.stop()))[:2])), None
met, short = {}, {}
for name, parts, moved in (shoulder if ROLLS else limbs)():
    soft = {k: np.array([t for t, c in v if tuple(c) in SOFT]) for k, v in parts.items()}
    hard = {k: np.array([t for t, c in v if tuple(c) not in SOFT | HOLDS]) for k, v in parts.items()}
    for k, v in soft.items():
        if not len(v):
            continue
        for line in tees.lines(parts[k]):
            long = float(np.linalg.norm(np.diff(line, axis=0), axis=1).sum())
            if long < tees.SHORTEST_M - 2.0 * tees.PITCH:
                short[k] = round(1e3 * long)
        for other, solid in hard.items():
            if len(solid) and (moved is None or (k in moved) != (other in moved)):
                pairs = clips.cut(clips.boxed(v), clips.boxed(solid))
                if pairs:
                    met['%s: %s x %s' % (name, k, other)] = pairs
print(json.dumps({'met': met, 'short': short}))
'''


def _body():
    from coaxial.graphics import gynoid
    return gynoid.body(False, None, None, True, own_head=True, built=True)


def test_the_page_stands_the_robot_where_its_model_does(report):
    """Every segment and every joint's stage of the drawn robot stands and turns as the model's own (`figure.frames`), its joints anywhere
    in their travel: a shoulder turned about its arm's origin, not its own axis, stood 7 cm off and its hoses in its fork."""
    import numpy as np
    from machine.body import drives, figure
    body, rng, off = _body(), np.random.default_rng(1), {}
    names = [part[0] for part in body.parts]
    for _ in range(12):
        angles = {joint: float(sown.uniform(rng, *(drives.travel(joint) or STOPS['hip']))) for joint in figure.JOINTS}
        frames = body.frames_at(angles, ((0.0, 1.0, 0.0), np.eye(3)))
        for name, (at, turn) in figure.frames(angles, (0.0, 1.0, 0.0), figure.IDENT).items():
            told, spot = frames[names.index(name)]
            off[name] = max(off.get(name, 0.0), float(np.abs(told - np.asarray(turn)).max()), float(np.abs(spot - np.asarray(at)).max()))
    report.check('the page and the model stand every segment and stage alike', len(off) >= 28 and max(off.values()) < 1e-9,
                 '%d, %.1e at the most in %s' % (len(off), max(off.values()), max(off, key=lambda name: off[name])))


class Carried:

    """The page's own hoses of `body` behind its frames, and what of the `room` round them each met: `deep` {(hose, part, move): how deep it stood
    in its wall, m}, `gaps` {(hose, the two parts, move): the gap it lay in, a share of the hose}, `through` {(hose, part, move)}."""

    def __init__(self, body, room, named=''):
        from machine.world import hoses
        self.room, self.names = room, [part[0] for part in body.parts]
        self.spans = [span for span in hoses.spans() if span['name'].startswith(named)]
        self.world, self.deep, self.gaps, self.through = None, {}, {}, set()

    def on(self, frames, seconds, still=False):
        """The hoses `seconds` on to the body's `frames`, let hang there where `still`: their centre lines."""
        from machine.body import peripherals
        from machine.world import hoses
        poses = {seg: frames[self.names.index(seg)] for span in self.spans for seg in (span['from'][0], span['to'][0])}
        if self.world is None:
            self.world = hoses.World(self.spans, poses, step=float(peripherals.world()['step_s']))
        self.world.follow(poses, seconds)
        if still:
            self.world.settle()
        return self.world.curves(4)

    def told(self, what, frames, lines):
        """What the hoses along `lines` meet with the body at `frames`, kept as met in `what`."""
        from machine.body import mechatronics
        self.room.put(frames)
        for span, line in zip(self.spans, lines):
            radius = float(mechatronics.materials()['hoses'][span['kind']][0])
            told = self.room.round(line, radius)
            key, two = (span['name'], told.by, what), (span['name'], told.between, what)
            self.deep[key] = max(self.deep.get(key, 0.0), told.deep)
            self.gaps[two] = min(self.gaps.get(two, 9.0), told.gap / (2.0 * radius))
            self.through |= {(span['name'], part, what) for part in told.through}

    def held(self, report, how):
        """The three asked of them all."""
        report.check('no hose goes through a part of the robot, %s' % how, not self.through, sorted(self.through)[:6])
        worst = sorted(((round(1e3 * v, 1), key) for key, v in self.deep.items()), reverse=True)[:4]
        report.check('none is rubbed: no part stands in its wall', max(self.deep.values()) < DEEP_M, '%s mm' % worst)
        report.check('none is pinched between two parts', min(self.gaps.values()) > 1.0 - PINCHED,
                     sorted((round(v, 2), key) for key, v in self.gaps.items())[:3])


def test_no_hose_is_pinched_or_goes_through_as_the_robot_moves(report):
    """The hoses over the joints as the page carries them, walking, sitting and bowing: rays from each one's middle out to the robot's own faces
    (`hose_kit`) meet none inside its wall, none on its way, no two on either side nearer than it is wide."""
    import hose_kit
    from test_views_cloth import _moves
    body, last = _body(), 0.0
    carried = Carried(body, hose_kit.Room(body))
    for n, (angles, root, t, _travel) in enumerate(_moves(MOVES)):
        frames = body.frames_at(angles, root)
        lines, last = carried.on(frames, t - last), t
        if n % EACH == 0:
            carried.told('the moves', frames, lines)
    carried.held(report, 'walking, sitting and bowing')


def test_no_hose_is_pinched_or_goes_through_at_any_turn_of_its_joint(report):
    """Each joint a hose crosses turned from its one end to the other and back: the hose meets nothing on the way, and lies on the way back as it
    lay on the way there - with two lies it snaps from one to the other, through what stands between."""
    import numpy as np
    import hose_kit
    from machine.body import drives, figure
    body, stand, apart = _body(), {**figure.stand(), 'left_shoulder_roll': OUT_DEG}, {}
    about = {name: axis for segment in figure.SEGMENTS for name, axis, _sign in segment[2]}
    met = Carried(body, None, 'left_')
    for joint, near in HOSED.items():
        carried, there = Carried(body, hose_kit.Room(body, near), 'left_' + joint), {}
        carried.spans = [span for span in carried.spans if span['name'] == 'left_' + joint]
        low, high = STOPS.get(joint) or drives.travel(joint)
        turns = np.linspace(max(low, 0.0) if joint == 'shoulder_roll' else low, high, TURNS)
        for turned in (*turns, *turns[::-1]):
            frames = body.frames_at({**stand, 'left_' + joint: float(turned)}, ((0.0, 1.0, 0.0), np.eye(3)))
            lines = carried.on(frames, 1.0 / HZ, still=True)
            carried.told('%s %.0f' % (joint, turned), frames, lines)
            hinge = frames[carried.names.index(carried.spans[0]['to'][0])][0][:, 'xyz'.index(about['left_' + joint])]
            off = lines[0] - there.setdefault(turned, lines[0])
            apart[joint] = max(apart.get(joint, 0.0), float(np.linalg.norm(off - np.outer(off @ hinge, hinge), axis=1).max()))
        met.deep.update(carried.deep)
        met.gaps.update(carried.gaps)
        met.through |= carried.through
    met.held(report, 'from end to end of every joint')
    report.check('and each lies on the way back as on the way there: it has one lie, and snaps nowhere',
                 max(apart[joint] for joint in ONE_LIE) < ALIKE_M, {joint: '%.1f mm' % (1e3 * far) for joint, far in apart.items()})


def test_every_moving_hose_has_slack_and_room_to_bend(report):
    """A hose over a joint (`hosed.spans`) is longer than its fittings ever stand apart and bends no tighter than its own least radius, with some
    to spare, all its joint's travel through; none is a stump."""
    told = _told('from tools.render import hosed, hung, tees; from machine.body import mechatronics; '
                 'print(json.dumps({"hoses": {name: (hung.long(s), hung.long(s) - hung.reach(s), '
                 'hung.least(s) / mechatronics.materials()["hoses"][s["kind"]][4]) for name, (s, _l) in hosed.spans().items()}, '
                 '"shortest": tees.SHORTEST_M}))')
    hoses = told.get('hoses') or {}
    report.check('each has slack at the ends of its travel', len(hoses) == len(HOSED) and min(row[1] for row in hoses.values()) >= SLACK_M,
                 told.get('failed') or {name: '%.1f mm' % (1e3 * row[1]) for name, row in hoses.items()})
    report.check('and bends easier than it may', bool(hoses) and min(row[2] for row in hoses.values()) >= BENT,
                 {name: 'x%.2f' % row[2] for name, row in hoses.items()})
    report.check('and is no stump', bool(hoses) and min(row[0] for row in hoses.values()) >= told['shortest'],
                 {name: '%.0f mm' % (1e3 * row[0]) for name, row in hoses.items()})


def _drawn_clear(report, rolls, what):
    told = _told('ROLLS = %r\n%s' % (rolls, DRAWN))
    report.check('no hose the sketches draw goes into a solid: %s' % what, told.get('met') == {}, told.get('failed') or json.dumps(told.get('met'))[:600])
    report.check('and none is a stump', told.get('short') == {}, told.get('short'))


def test_no_drawn_hose_of_the_shoulder_goes_into_what_it_passes(report):
    """The shoulder's hoses as its sketch lays them, its roll and its pitch to their ends: no triangle of one through a solid beside it but its
    own pipes and clips, and none shorter than a hose is cut (`tees.SHORTEST_M`)."""
    _drawn_clear(report, (-30.0, 30.0, 95.0), 'the shoulder')


def test_no_drawn_hose_of_the_rest_goes_into_what_it_passes(report):
    """The same of the neck's, the trunk's, the hip's, the knee's and the elbow's."""
    _drawn_clear(report, (), 'the neck, the trunk, the hip, the knee, the elbow')


#: The suite, in this order.
ROSTER = [test_the_page_stands_the_robot_where_its_model_does, test_no_hose_is_pinched_or_goes_through_as_the_robot_moves,
          test_no_hose_is_pinched_or_goes_through_at_any_turn_of_its_joint, test_every_moving_hose_has_slack_and_room_to_bend,
          test_no_drawn_hose_of_the_shoulder_goes_into_what_it_passes, test_no_drawn_hose_of_the_rest_goes_into_what_it_passes]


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
