"""A garment hung in a MuJoCo world of its own: threads held to their length, cells sprung across.

    garment = cloth_world.Garment(cut, shells, placed)      # a `cloth_cut.Cut`, `cloth_shells.shells`, its cut's frames
    garment.stepped(start, end, seconds, count)             # its robot moved from `start` to `end` in `count` steps
    garment.corners()                                       # (n, 3), about the robot's pelvis

One way only: the robot's mechanism moves the cloth, the cloth nothing of the robot's - its own world, stepped where the
robot is drawn, so not a bit of the robot's loop is another for its clothes. The mechanism's shells are laid where the
robot has them (mocap bodies), each corner is a sphere RADIUS_M that meets the NEAREST shells it hangs by, and each thread is
an equality on its length. A slant of each cell is a soft spring: a weave gives across its cells, but hardly under its own weight.
Held by its threads alone a cell lies down as a lattice does, and such cloth has no cut and no fold: half of a tee stood 17 %
drawn out one way and 22 % pressed together the other, and lay about the robot as a stocking.

A shell laid by the robot has a place in MuJoCo and no speed, so a contact brakes the cloth a limb pushes against a wall it takes
for still: a shin swung back at 1.5 m/s sank 40 mm into its trouser leg and came out through it. So each corner is borne a step with
the segment it hangs about, and the world tells what the cloth does about a limb at rest; what the limb gains of speed on the
way the cloth is left behind by, as any body is.

What it was chosen of, a tee and jeans at 40 mm on one core of a 2017 desktop: elastic triangles (`elastic2d`) ran 0.5
times real time, edges held and a triangle's own contact 1.0; a sphere a corner, threads held and slants sprung run 5 at 50 mm. The
solver takes PASSES a step from nothing each step, so a hard thread is not a true one: with a time constant of a step a collar's
threads stood 14 % long, at SHORT of a step 1 %. The step is long, and only the `discrete` integrator holds a constraint that
short of it.
"""
import math
from typing import Any

from coaxial.graphics.cloth_cut import numpy
from coaxial.graphics.cloth_shells import LINKS, PLATES, surface
from machine import libm_bound
from machine.body import peripherals
from tools.cores import raster_cloth

#: The world's step, s, its solver's passes, and the threads' time constant, a share of the step, with their impedance: as it holds,
#: a spring of 2200 N/m. A step is half a frame of a page at 60 a second: at a whole one the threads stood 40 % long.
STEP_S, PASSES, SHORT, THREAD_D = 1.0 / 120.0, 20, 0.12, (0.80, 0.84)
#: A slant's spring, N/m, where a metre of a tee weighs 2 N a metre wide, and its damping, s. As stiff as a thread, cells of 50 mm could
#: not turn round a knee: a leg sat down came through its trousers. Held as the threads are, softer, it cost a third of a step. At half this
#: the tee fell as silk does; at twice, its threads stood 20 % long.
SLANT_N_M, SLANT_S = {'tee': 3.0, 'jeans': 3.0}, 0.005
#: A contact's time constant, a share of the step, and its impedance: 3000 N/m. At a whole step it was 67, and a thread drew a
#: corner in through a knee.
MET = 0.15
HELD = (0.90, 0.95)
#: A corner's sphere, a share of the way to the corners beside it and m at the least and the most: the cloth lies that far off the
#: shells all round, so at 14 mm a tee's chest had 20 mm of its 110 left to hang in and a trouser's calf none. How near a shell
#: stands to a corner that can meet it, m, and how many of the nearest it is given.
RADIUS_OF, RADIUS_M, NEAR_M, NEAREST = {'tee': 0.28, 'jeans': 0.24}, (0.002, 0.004), 0.16, 3
#: The cloth's mass, kg/m2: a tee's heavy jersey, denim. How far off what the jeans cover the tee is kept, m: the denim between.
MASS, UNDER_M = {'tee': 0.22, 'jeans': 0.35}, 0.006
#: How far off a shin - a shank's last shell, under its calf - its trouser is kept, m: told at corners 50 mm apart, cloth drawn tight
#: cuts 5 mm into a shin's round between them, and the rods that drive an ankle stand up to 7 mm out of the shell.
SHIN, SHIN_M = 2, 0.006
#: A corner weighs no less than this share of its garment's mean: the slants' and the bends' springs are told as a step begins, and the
#: lightest corners, at an armhole, leapt 20 mm in and out of a raised arm from frame to frame at 0.6 of it.
LEAST = 1.0
#: The bend's spring between the corners either side of one, N/m, a garment's each, and its damping, s; the air's drag, 1/s, against the
#: segment a corner hangs about: the air in a trouser leg goes with the leg. The springs are told as a step begins: at 4 N/m a tee blew up.
#: Braked as hard as the jeans a tee followed the trunk as if it stuck to it.
BEND_N_M, BEND_S, DRAG = {'tee': 1.0, 'jeans': 0.4}, 0.01, {'tee': 3.0, 'jeans': 8.0}
#: The segments and links each garment meets, and those the jeans lie between a tee and: the two lowest plates go down in the waistband.
MEETS = {'tee': ('torso', 'pelvis', 'neck', 'left_upper_arm', 'right_upper_arm', 'left_forearm', 'right_forearm',
                 'left_thigh', 'right_thigh', *LINKS),
         'jeans': ('pelvis', 'left_thigh', 'right_thigh', 'left_shank', 'right_shank', *LINKS)}
COVERED = ('pelvis', 'left_thigh', 'right_thigh', *PLATES[:2])
#: The limbs a garment's rows go round, by a segment's name's end. A row meets its own limb and its neighbours yield: at a knee
#: bent past 120 deg a calf lies against its thigh, and cloth held as hard by both was wrung out from between them; held by
#: its own alone, a thigh's rows slipped off it at the hip, so the hips hold them too. Either way the leg came out of its
#: trousers. The knee's drum, a shank's first shell, turns with either limb and holds a thigh's rows as hard: it stood out of them.
LIMBS = ('_shank', '_thigh', '_upper_arm')
#: The shells that hang beside the trunk, a segment's and from which of its shells on: an elbow hangs 2 mm off a hip, no room for
#: cloth, so a corner that is not their own meets them as a point, m round, and gives way - the impedance of that contact - and is
#: not held between the two: taken as the rest, a tee's side stood 21 % long at the elbow and shook, and an arm raised drew its
#: armhole 18 % long against the chest. The shoulder's drum, an arm's first shell, bears the tee.
BESIDE, THIN_M, YIELDS = {'left_upper_arm': 1, 'right_upper_arm': 1, 'left_forearm': 0, 'right_forearm': 0}, 0.003, (0.3, 0.6)
#: A thread runs on through a corner into the one that leaves it straightest, its turn's cosine past this.
STRAIGHT = -0.8
#: A sleeve and a trouser leg keep to their limb: how fast, rad/s, a corner slides back along it to where it hangs at rest - 0.16
#: of its weight 100 mm off. On a robot on its back nothing else brings a trouser leg down again from a bent knee. Along the
#: limb alone: drawn back every way, the cloth was ironed smooth.
SHAPE = 4.0
#: A garment with this share of its threads torn, or fewer of its rows than this round their limbs, is hung anew.
TORN, ROUND = 0.02, 0.75
#: What the ccd between a sphere and a shell may take, passes and m; the world's memory.
CCD, MEMORY = (12, 1e-4), '24M'

_FLOATS = '%.6g'


def _said(values):
    """`values` as an XML attribute's numbers."""
    return ' '.join(_FLOATS % value for value in values)


def _masses(cut):
    """A corner's mass each, kg: a third of the cloth of every triangle at it, no less than LEAST of the garment's mean. The
    bend's springs are taken as they stand at a step's start: at a corner of 0.05 g - a collar's cell - they threw it 100 mm
    in one."""
    np = numpy()
    a, b, c = (cut.corners[cut.triangles[:, k]] for k in range(3))
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    mass = MASS[cut.name] / 3.0 * np.bincount(cut.triangles.ravel(), np.repeat(area, 3), len(cut.corners))
    return np.maximum(mass, LEAST * mass.mean())


def _spheres(cut):
    """A corner's sphere each, m: by the way to the corners beside it."""
    np = numpy()
    ends, count = cut.threads.ravel(), len(cut.corners)
    mean = np.bincount(ends, np.repeat(cut.lengths, 2), count) / np.maximum(1, np.bincount(ends, minlength=count))
    return np.clip(RADIUS_OF[cut.name] * mean, *RADIUS_M)


def _bends(cut):
    """{(corner, corner): the corner between}: the ends of each two threads that run on through a corner."""
    np = numpy()
    beside: list[list[int]] = [[] for _corner in cut.corners]
    for a, b in cut.threads.tolist():
        beside[a].append(b)
        beside[b].append(a)
    out: dict[tuple[int, int], int] = {}
    for corner, ends in enumerate(beside):
        way = cut.corners[ends] - cut.corners[corner]
        way /= np.linalg.norm(way, axis=1)[:, None]
        turned = way @ way.T
        out.update({(min(ends[i], ends[j]), max(ends[i], ends[j])): corner for i, j in np.argwhere(turned < STRAIGHT) if i < j})
    return out


def _off(points, shell, frame):
    """How far each of `points` stands off a `shell`'s surface, laid at `frame`."""
    from scipy.spatial import KDTree
    turn, spot = frame
    return KDTree(surface(shell) @ turn.T + spot).query(points)[0]


def _nearest(off, each, limb):
    """The numbers of those of the shells `each` that a corner `off` them so far meets: the NEAREST segments' within NEAR_M, and every link's
    there besides - in a bow the back slides on from plate to plate, and a tee that met the three it hung by sank through the next; counted
    among the three, the plates left it 33 mm in the trunk. One of a row round a `limb` meets that limb whatever stands nearer: with no
    contact there it went through."""
    by = [k for k in off.argsort() if off[k] < NEAR_M]
    links = [k for k in by if each[k][0] in LINKS]
    near = [k for k in by if k not in links][:NEAREST] + links
    return near + [k for k, (seg, _shell) in enumerate(each) if seg == limb and k not in near]


def _met(cut, shells, placed):
    """[(corner, segment, shell, whether it yields)]: what each corner not held meets as the garment is cut (`_nearest`). Of a corner round
    a limb (`Cut.hoops`, LIMBS) all but that limb's yield, and so do those BESIDE the trunk."""
    np = numpy()
    each = [(seg, k) for seg in MEETS[cut.name] for k in range(len(shells[seg]))]
    off = np.stack([_off(cut.corners, shells[seg][k], placed[seg]) for seg, k in each], 1)
    own = {int(corner): seg for corners, seg in cut.hoops if seg.endswith(LIMBS) for corner in corners}
    held = set(cut.pins.tolist())
    return [(corner, *each[k], _yields(each[k], own.get(corner))) for corner, row in enumerate(off) if corner not in held
            for k in _nearest(row, each, own.get(corner))]


def _yields(shell, own):
    """Whether the `shell` (segment, number) gives way to a corner that goes round the limb `own`, None for none."""
    seg, number = shell
    if own is None:
        return number >= BESIDE.get(seg, number + 1)
    return seg != own and not (own.endswith('_thigh') and (seg == 'pelvis' or (seg, number) == (own.replace('_thigh', '_shank'), 0)))


def _bodies(cut, shells, placed):
    """(the world's bodies, the name of the one each corner of the garment rides): the segments it meets, laid by the robot, and
    a corner's each, a sphere on three slides, but for those a segment holds."""
    np = numpy()
    held, weight, wide = set(cut.pins.tolist()), _masses(cut), _spheres(cut)
    # Each segment where the cut has it: a thread's length is told as the world is made, one end of a collar's the torso's.
    turned = raster_cloth.quaternions(np.array([placed[seg][0] for seg in MEETS[cut.name]], float))
    out = ['<body name="%s" mocap="true" pos="%s" quat="%s">%s</body>' % (
        seg, _said(placed[seg][1]), _said(turn),
        ''.join('<geom name="%s_%d" type="mesh" mesh="%s_%d"/>' % (seg, k, seg, k) for k in range(len(shells[seg]))))
        for seg, turn in zip(MEETS[cut.name], turned)]
    slide = ''.join('<joint type="slide" axis="%s" damping="{0}"/>' % axis for axis in ('1 0 0', '0 1 0', '0 0 1'))
    for corner in sorted(set(range(len(cut.corners))) - held):
        out.append('<body name="c%d" pos="%s"><inertial pos="0 0 0" mass="%g" diaginertia="1e-8 1e-8 1e-8"/>%s'
                   '<geom name="c%d" type="sphere" size="%g"/><geom name="t%d" type="sphere" size="%g"/></body>'
                   % (corner, _said(cut.corners[corner]), weight[corner], slide.format(_FLOATS % (DRAG[cut.name] * weight[corner])),
                      corner, wide[corner], corner, THIN_M))
    return ''.join(out), [cut.on if corner in held else 'c%d' % corner for corner in range(len(cut.corners))]


def _flexes(cut, placed, names):
    """The garment's threads, its slants, and its bends' springs: each a flex of the bodies `names`, a corner held in its segment's
    frame."""
    held, (turn, spot) = set(cut.pins.tolist()), placed[cut.on]
    at = (cut.corners - spot) @ turn
    local = _said(value for corner, spot in enumerate(at) for value in (spot if corner in held else (0.0, 0.0, 0.0)))
    slant, bend, out = SLANT_N_M[cut.name], BEND_N_M[cut.name], []
    for name, pairs, spring in (('threads', cut.threads.tolist(), None), ('slants', cut.slants.tolist(), (slant, slant * SLANT_S)),
                                ('bends', sorted(_bends(cut)), (bend, bend * BEND_S))):
        free = [corner for pair in pairs if not held.issuperset(pair) for corner in pair]
        out.append('<flex name="%s" dim="1" radius="0.001" body="%s" vertex="%s" element="%s">%s'
                   '<contact contype="0" conaffinity="0" selfcollide="none" internal="false"/></flex>'
                   % (name, ' '.join(names), local, ' '.join(map(str, free)),
                      '<edge stiffness="%g" damping="%g"/>' % spring if spring else ''))
    return ''.join(out)


def kept(garment, seg, shell):
    """How far off the shell number `shell` of the segment `seg` a garment by its name is kept besides, m: off what the jeans cover, a shin."""
    return UNDER_M if garment == 'tee' and seg in COVERED else SHIN_M if seg.endswith('_shank') and shell == SHIN else 0.0


def _pairs(cut, shells, placed):
    """The contacts looked for, a corner's with a shell each (`_met`), and how each holds."""
    out = []
    for corner, seg, k, yields in _met(cut, shells, placed):
        ball, off = 't' if yields and seg in BESIDE else 'c', kept(cut.name, seg, k)
        out.append('<pair geom1="%s_%d" geom2="%s%d" condim="1" solref="%g 1" solimp="%g %g 0.001" margin="%g"/>'
                   % (seg, k, ball, corner, STEP_S * (1.0 if yields else MET), *(YIELDS if yields else HELD), off))
    return ''.join(out)


def _model(cut, shells, placed):
    """The garment's world, MJCF."""
    bodies, names = _bodies(cut, shells, placed)
    return (
        '<mujoco><compiler angle="radian"/><size memory="%s"/><option gravity="0 %g 0" timestep="%g" integrator="discrete" '
        'solver="PGS" tolerance="0" iterations="%d" ccd_iterations="%d" ccd_tolerance="%g"><flag island="disable"/></option>'
        '<default><geom contype="0" conaffinity="0" condim="1"/></default><asset>%s</asset><worldbody>%s</worldbody>'
        '<deformable>%s</deformable><equality><flex flex="threads" solref="%g 1" solimp="%g %g 0.001"/></equality>'
        '<contact>%s</contact></mujoco>'
        % (MEMORY, -float(peripherals.mujoco()['gravity']), STEP_S, PASSES, *CCD,
           ''.join('<mesh name="%s_%d" vertex="%s"/>' % (seg, k, _said(shell.ravel()))
                   for seg in MEETS[cut.name] for k, shell in enumerate(shells[seg])),
           bodies, _flexes(cut, placed, names), SHORT * STEP_S, *THREAD_D, _pairs(cut, shells, placed)))


class Garment:

    """A cut garment in its world, stepped as its robot moves; places are about the robot's pelvis."""

    def __init__(self, cut, shells, placed):
        np, mujoco = numpy(), libm_bound.mujoco()
        self.cut, self.segments, self.pins = cut, MEETS[cut.name], cut.pins.astype(np.int32)
        self._mj, self.model = mujoco, mujoco.MjModel.from_xml_string(_model(cut, shells, placed))
        self.data = mujoco.MjData(self.model)
        # The corners that hang free, where the world's own places are told from, and those held, in their segment's frame.
        self.free = np.setdiff1d(np.arange(len(cut.corners)), cut.pins).astype(np.int32)
        self.home, self._all, (turn, spot) = cut.corners[self.free], np.arange(len(cut.corners), dtype=np.int32), placed[cut.on]
        self.held = (cut.corners[cut.pins] - spot) @ turn
        self._cut_to()
        # The world's own edges, the threads ahead of the rest: a thread past twice its length is torn.
        self._most = 2.0 * self.model.flexedge_length0[:self.model.flex_edgenum[0]]
        rows, of = [row for row, _seg in cut.hoops], [self.segments.index(seg) for _row, seg in cut.hoops]
        self._rows = tuple(np.asarray(each, np.int32) for each in (np.cumsum([0] + [len(row) for row in rows]), np.concatenate(rows), of))
        # The segment each free corner hangs about, its row's or the one the garment is held by, and those of them that are a limb's.
        about = np.full(len(cut.corners), self.segments.index(cut.on), np.int32)
        about[self._rows[1]] = np.repeat(of, [len(row) for row in rows])
        self._about = about[self.free]
        kept = np.flatnonzero(np.array([seg.endswith(LIMBS) for seg in self.segments])[self._about])
        self._kept = kept.astype(np.int32), self._about[kept], SHAPE ** 2 * self.model.dof_M0[::3][kept]
        self._height: Any = None                                          # where on its limb each hangs at rest
        self._went: Any = None                                            # how fast its segment went where each corner hangs, none told
        self.laid(*self.frames(placed))
        mujoco.mj_forward(self.model, self.data)

    def _cut_to(self):
        """The world told how long each thread and each slant is on the flat panel, and a bend's spring how far apart its ends lie there:
        the world was made with the panels laid about the robot."""
        long = {(min(ends), max(ends)): float(length) for ends, length in zip(self.cut.threads.tolist(), self.cut.lengths)}
        straight = {ends: sum(long[min(end, corner), max(end, corner)] for end in ends)
                    for ends, corner in _bends(self.cut).items()}
        slant = {(min(ends), max(ends)): float(length) for ends, length in zip(self.cut.slants.tolist(), self.cut.slanted)}
        for flex, of in ((0, long), (1, slant), (2, straight)):
            first, count = int(self.model.flex_edgeadr[flex]), int(self.model.flex_edgenum[flex])
            for edge in range(first, first + count):
                a, b = (int(corner) for corner in self.model.flex_edge[edge])
                self.model.flexedge_length0[edge] = of[min(a, b), max(a, b)]

    def frames(self, placed, middle=0.0):
        """`frames` of its segments of `placed`, about `middle`."""
        return frames(self.segments, placed, middle)

    def laid(self, places, turns):
        """The mechanism's shells laid at `places` and `turns`."""
        self.data.mocap_pos[:], self.data.mocap_quat[:] = places, turns

    def shaped(self, corners, placed):
        """The garment told how it hangs at rest, `corners` on a robot whose segments stand at `placed`: how far down its limb
        each corner keeps to."""
        np, (kept, limb, _pull) = numpy(), self._kept
        turns, spots = (np.asarray([placed[seg][k] for seg in self.segments], float) for k in (0, 1))
        self._height = ((corners[self.free[kept]] - spots[limb]) * turns[limb, :, 1]).sum(axis=1)

    def stepped(self, start, end, seconds, count):
        """The robot's segments moved from the frames `start` to `end` (`frames`) in `seconds` and `count` steps of the world, each corner
        borne with its own; what that gains of speed since the move before the cloth is left behind by."""
        way, frame = self.data.qpos.reshape(-1, 3), (self.data.mocap_pos, self.data.mocap_quat)
        if count:
            there = way.copy()
            raster_cloth.borne(self._about, self.home, start, end, there)
            goes = (there - way) / seconds
            self.pushed(0.0 if self._went is None else self._went - goes)
            self._went = goes
        if self._height is not None:
            raster_cloth.drawn_back((*self._kept, self._height), end, self._hanging(), self.data.qfrc_applied.reshape(-1, 3))
        for k in range(max(1, count)):
            was = tuple(each.copy() for each in frame)
            raster_cloth.framed(start, end, (k + 1.0) / max(1, count), *frame)
            raster_cloth.borne(self._about, self.home, was, frame, way)
            if count:
                self._mj.mj_step(self.model, self.data)

    def pushed(self, speed):
        """The cloth's speed about the segment each corner hangs about changed by `speed`, m/s: what that itself lost."""
        self.data.qvel.reshape(-1, 3)[:] += speed

    def settled(self):
        """How fast the robot goes is not known: whatever its next move is, it does not throw the cloth."""
        self._went = None

    def _hanging(self):
        """(n, 3): the corners that hang free, about the robot's pelvis."""
        return self.home + self.data.qpos.reshape(-1, 3)

    def corners(self):
        """(n, 3): the garment's corners about the robot's pelvis."""
        out, on = self.cut.corners.copy(), self.segments.index(self.cut.on)
        out[self.free] = self._hanging()
        raster_cloth.held(self.pins, self.held, self.data.mocap_pos[on], self.data.mocap_quat[on], out)
        return out

    def put(self, corners, frame):
        """The garment put at rest as its `corners` hang on the robot upright, its segments now at `frame` (`frames`)."""
        self._mj.mj_resetData(self.model, self.data)
        (places, turns), pelvis, at = frame, self.segments.index('pelvis'), corners.copy()
        raster_cloth.held(self._all, corners, places[pelvis], turns[pelvis], at)
        self.data.qpos.reshape(-1, 3)[:] = at[self.free] - self.home
        self.laid(*frame)
        self.settled()

    def round_all(self):
        """How many of the garment's rows go round their segment's bone, a share of them."""
        frame = self.data.mocap_pos, self.data.mocap_quat
        return raster_cloth.rounds(self._rows, frame, self.corners()) / len(self.cut.hoops)

    def whole(self):
        """Whether the garment is not torn - TORN of its threads past twice their length, or one no number - and still round its
        limbs."""
        torn = raster_cloth.torn(self.data.flexedge_length, self._most)
        return torn < TORN * len(self._most) and self.round_all() >= ROUND


def frames(segments, placed, middle=0.0):
    """(places (n, 3), quaternions (n, 4)) of `segments`, of `placed` {segment: (turn, spot)}, about `middle`."""
    np = numpy()
    turns, spots = (np.asarray([placed[seg][k] for seg in segments], float) for k in (0, 1))
    return spots - middle, raster_cloth.quaternions(turns)


def steps(seconds):
    """How many of the world's steps `seconds` are, one at the least."""
    return max(1, int(math.ceil(seconds / STEP_S - 1e-9)))
