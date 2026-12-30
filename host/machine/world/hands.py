"""The robot's hands that grip, where its build has them: one on each forearm, closed by a torque.

    world.hands = hands.laid(world)             # on a build without, a pair of none: every call does nothing
    world.hands.grip('left', 4.0)               # closed with N m, its thumb against the fingers; 0 has its servos turn it open, the thumb at rest
    world.hands.offered('left')                 # held out: the fingers open, the thumb where it stands against them
    world.hands.given('left', 'mug')            # someone holds a mug into the open hand till it has closed on it
    world.hands.moved('left')                   # how far that has moved in the hand since it was let go, m; None till then

The build says so (`[hand]`), the hand is `machine.body.hand`'s. Each is a tree of its own past the robot's and its room's, welded
to the forearm at the wrist's rest. Not in the robot's tree: its law reads the world's joints by their order from the pelvis out
(`wbc.sense`), and holds a hand as the lump its build weighs. Not on the hand's segment: that hangs in the wrist's half a degree
between two stops, and knocks there under a real hand's weight.

A hand's pads meet what it may be given (THINGS) and nothing else; to the floor, a seat and the robot's own body its fist stands for
it (`figure.BODY`), and the fist never meets what is given. What is given waits aside, borne where it is. The giver bears it as a
table does, and lets go as the hand has closed. The hand wants a step of `hand.STEP_S`: a build with hands steps its world so
(`peripherals.mujoco`).

Where a hand and a thing are is read of the world's state alone (`qpos`: both are free), never of the poses MuJoCo works out of it
(`xpos`): those its step's first half writes on a thread beside the pass (`steps.ahead`), and one late on a loaded bench told a
thing just given 20 m off, where it had waited: the giver's arm threw it with 16 kN.
"""
import math

from machine.body import figure, hand, hand_form as form, mechatronics
from machine.world import steps

#: The build's hands (`[hand]`): whether it has any, and the torque each closes with, N m.
_HAND = mechatronics.robot().get('hand', {})
WORN, GRIP_NM = bool(_HAND), float(_HAND.get('grip_nm', 0.0))
SIDES = ('left', 'right') if WORN else ()
#: The robot's parts whose lump the hands are: in a world with hands these weigh their shells alone (`build.segments`).
LUMPED = ('hand', 'fingers')
#: What a hand may be given, {name: (its diameter, m, its weight, kg, half its length, m)}: a bar, a full mug, a full bottle of 1.5 l.
THINGS = {'bar': (0.022, 2.0, 0.050), 'mug': (0.080, 0.65, 0.007), 'bottle': (0.088, 1.55, 0.116)}
#: What stands aside waits here, x, m, each so far past the last; how a hand's pads and what it holds meet, a bit of their own; what
#: is given meets by (type, affinity): the pads, the floor, the room and the robot.
ASIDE_M, APART_M, MEETS, MET = 20.0, 0.5, 8, (8 | 3, 8 | 1)
#: The giver's arm, N/m and N s/m; when it lets go of what it gives, from and to, s after the hand began to close.
GIVES, GIVES_D, LETS_GO_S = 800.0, 40.0, (2.2, 2.4)
#: The weld's time constant, s, and impedance.
WELDED = 'solref="0.002 1" solimp="0.98 0.999 0.0005"'


def hung(friction=hand.SKIN):
    """The hands and what they may be given as MuJoCo's XML: (their bodies, their tendons, the pairs that never touch, their welds)."""
    meets = tuple(' contype="%d" conaffinity="%d" condim="4"' % (MEETS, MEETS) + rubs for rubs in (hand.rubs(friction), hand.smooth()))
    bodies, tendons, apart, welds = [], [], [], []
    for side in SIDES:
        s = side + '_'
        rotors, chains = zip(*(hand.driven(drive, side=s) for drive in hand.drives(GRIP_NM)))
        bodies.append('<body name="%spalm"><freejoint name="%spalm"/>%s%s%s%s</body>' % (
            s, s, hand.palm(s, meets), hand.thumb(s, meets), ''.join(hand.finger(digit, side=s, meets=meets) for digit in form.FINGERS), ''.join(rotors)))
        tendons += chains
        apart += hand.own(s) + [(s + part, name) for part in ('hand', 'fingers', 'forearm') for name in THINGS]
        welds.append('<weld body1="%sforearm" body2="%spalm" relpose="0 %g 0 1 0 0 0" %s/>' % (s, s, -figure.FOREARM, WELDED))
    for k, (name, (across, kg, half)) in enumerate(THINGS.items()):
        bodies += ['<body name="%s" pos="%g 1 0" gravcomp="1"><freejoint name="%s"/><geom name="%s" type="capsule" size="%g %g" euler="0 90 0" mass="%g"'
                   ' contype="%d" conaffinity="%d" condim="4"%s/></body>' % (
                       name, ASIDE_M + k * APART_M, name, name, 0.5 * across, half, kg, *MET, hand.rubs(friction))] * WORN
    return bodies, tendons, apart, ['<equality>%s</equality>' % ''.join(welds)] * WORN


class Hands:

    """The hands of a `world` (`machine.world.physics.World`), and what each was given."""

    def __init__(self, world):
        self.world, m = world, world.model
        self.at = {side: int(m.joint(side + '_palm').qposadr[0]) for side in SIDES}
        self.arms = {side: m.body(side + '_forearm').id for side in SIDES}
        self.rotors = {side: [int(m.joint('%s_h_%s' % (side, drive.name)).dofadr[0]) for drive in hand.drives()] for side in SIDES}
        self.swings = {side: int(m.joint(side + '_q0_thumb').qposadr[0]) for side in SIDES}
        self.things = {name: (m.body(name).id, int(m.joint(name).qposadr[0]), int(m.joint(name).dofadr[0])) for name in THINGS if WORN}
        self.held: dict = {}

    def home(self):
        """Each hand open at its wrist where the robot has just been posed, its thumb at rest, what they were given put aside again (a reset)."""
        if not WORN:
            return
        self.world.mj.mj_kinematics(self.world.model, self.world.data)
        for side in SIDES:
            self._on_wrist(side)
            self.world.data.qpos[self.swings[side]] = math.radians(form.SWINGS_DEG)
            self.grip(side, 0.0)
        for k, name in enumerate(THINGS):
            self._aside(name, ASIDE_M + k * APART_M)
        self.held = {}

    def _on_wrist(self, side):
        """The hand of `side` where its forearm's end is."""
        d, q, arm = self.world.data, self.at[side], self.arms[side]
        d.qpos[q:q + 3] = d.xpos[arm] - figure.FOREARM * d.xmat[arm][1::3]
        d.qpos[q + 3:q + 7] = d.xquat[arm]

    def _aside(self, name, x):
        """The thing `name` waiting at `x`, its weight borne."""
        body, q, _dof = self.things[name]
        self.world.data.qpos[q:q + 7] = x, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0
        self.world.model.body_gravcomp[body] = 1.0

    def _frame(self, side):
        """Where the hand of `side` is, m, and its turn, a 3x3 of rows."""
        x, y, z, *turn = self.world.data.qpos[self.at[side]:self.at[side] + 7].tolist()
        return (x, y, z), figure.quat(*turn)

    def _seat(self, side, seat):
        """The place `seat`, m in the hand of `side`'s frame, in the world."""
        at, turn = self._frame(side)
        return [p + math.sumprod(row, seat) for p, row in zip(at, turn)]

    def _place(self, name):
        """Where the thing `name` is, m."""
        q = self.things[name][1]
        return self.world.data.qpos[q:q + 3].tolist()

    def grip(self, side, nm=GRIP_NM):
        """The hand of `side` closed with `nm`, N m, its fingers' all; 0 has its servos turn it open as hard as it grips, its thumb back to its rest."""
        self.world.data.qfrc_applied[self.rotors[side]] = [drive.nm if nm else -drive.nm for drive in hand.drives(nm or GRIP_NM)]

    def offered(self, side):
        """The hand of `side` held out for what it is to be given: its fingers and its thumb open, the thumb swung to where it stands against them."""
        self.world.data.qfrc_applied[self.rotors[side]] = [drive.nm if drive.name == 'root' else -drive.nm for drive in hand.drives(GRIP_NM)]

    def given(self, side, name, nm=GRIP_NM):
        """The thing `name` (THINGS) held into the hand of `side`, `offered` before, which closes on it with `nm`: the state written, so a step's
        half begun is joined first (`steps.behind`)."""
        steps.behind(self.world)
        d, m, across, (body, q, dof), at = self.world.data, self.world.model, THINGS[name][0], self.things[name], self.at[side]
        seat = hand.seat(across)
        d.qpos[q:q + 3], d.qpos[q + 3:q + 7], d.qvel[dof:dof + 6] = self._seat(side, seat), d.qpos[at + 3:at + 7], 0.0
        m.body_gravcomp[body] = 0.0
        hand.padded(m, name, across, nm, side + '_')
        self.held[side] = {'name': name, 'since': d.time, 'seat': seat, 'at': None}
        self.grip(side, nm)

    def _seated(self, side):
        """Where in the hand of `side` what it was given lies, m."""
        at, turn = self._frame(side)
        off = [p - o for p, o in zip(self._place(self.held[side]['name']), at)]
        return tuple(math.sumprod(axis, off) for axis in zip(*turn))

    def moved(self, side):
        """How far what the hand of `side` was given has moved in it since the giver let go, m; None till then."""
        was = self.held.get(side, {}).get('at')
        return None if was is None else math.dist(self._seated(side), was)

    def borne(self):
        """A pass: the giver's arms on what is being given (`_giving`)."""
        for side, row in self.held.items():
            if row['at'] is None:
                self._giving(side, row)

    def _giving(self, side, row):
        """The giver's arm on what the hand of `side` is being given (`row`), less of it as it lets go."""
        d, (since, till), name = self.world.data, LETS_GO_S, row['name']
        kg, dof = THINGS[name][1], self.things[name][2]
        still = min(1.0, max(0.0, (till - (d.time - row['since'])) / (till - since)))
        speed, falls = d.qvel[dof:dof + 3].tolist(), self.world.model.opt.gravity.tolist()
        d.qfrc_applied[dof:dof + 3] = [still * (GIVES * (to - at) - GIVES_D * v - kg * g)
                                       for to, at, v, g in zip(self._seat(side, row['seat']), self._place(name), speed, falls)]
        row['at'] = self._seated(side) if still == 0.0 else None


def laid(world):
    """The hands of `world`, none where its build has none."""
    return Hands(world)
