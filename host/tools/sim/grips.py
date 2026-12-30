#!/usr/bin/env python3
"""How a hand holds a bar: pulled every way, and carried through the robot's own walk.

    python tools/sim/grips.py                                # the four hands (`finger.HANDS`) on five bars
    python tools/sim/grips.py --friction 0.5 --torque 4      # on something smoother, more gently
    python tools/sim/grips.py --no-clutch                    # the drive stiff on its chain

The bars: a mug's ear, a door's lever, a rail, a mug and a bottle (BARS). Each is laid where a hand has it (`hand.seat`), at
places apart by what a hand misses (MISSED_M), on what bears it as a door or a table does (ARM_N_M), and let go once the hand
has closed. A hold is read twice. Pulled, its force growing, in nine ways out of the hand and along the bar (WAYS): what it
bore before it had moved MOVED_M - the pads give some of that -, and the least of the ways is the hold's strength. Carried, 2 kg of it, a full mug or bottle, by what the robot's left hand feels in the robot's own world as it walks
(`shaken`: up to 7 g at a foot's landing): how far it slipped, the most its chain bore over the grip's own torque, and the most
the thumb's root bore. One place is one sample: the places' median and worst are told. The contacts stick and slide as the
robot's world's do (`machine.world.stiction`).
"""
import argparse
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from machine import blas  # noqa: E402
from machine.body import hand as made, hand_form as form  # noqa: E402
from tools.sim import finger  # noqa: E402

#: What is held: a mug's ear, a door's lever, a rail, a full mug and a full bottle of 1.5 l, {name: (across, m, kg)}.
BARS = {'ear': (0.012, 2.0), 'lever': (0.022, 2.0), 'rail': (0.032, 2.0), 'mug': (0.080, 0.65), 'bottle': (0.088, 1.55)}
#: How far the hand misses the place it aimed at, (up the palm, off it) m.
MISSED_M = ((-0.0127, 0.0), (-0.0067, 0.004), (-0.0007, -0.002), (0.0053, 0.006), (0.0113, 0.002))
#: A hand closes: its torque laid on over the first, all of it in the second, what bears the bar let go over the third, s.
RISES_S, CLOSED_S, FREED_S = 0.25, 2.6, (2.2, 2.4)
#: What bears the bar till then, N/m and N s/m; what the air and the hand's skin take of it after, N s/m and N m s/rad.
ARM_N_M, ARM_D, DRAG, SPIN_DRAG = 800.0, 40.0, 6.0, 0.004
#: A pull grows so fast, N/s, to so much at the most, N; a hold has moved at this, m, and is lost at that.
PULL_N_S, MOST_N, MOVED_M, LOST_M = 900.0, 600.0, 0.010, 0.05
#: The ways pulled: seven from the wrist's way over straight out of the palm to the fingers', two along the bar. Into the palm a
#: bar is only set down.
WAYS = tuple((0.0, math.cos(k * math.pi / 6), math.sin(k * math.pi / 6)) for k in range(7)) + ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0))
#: The robot's walk a hold is carried through: its speed, m/s, how long it stands first and then goes, s; the weight laid on, s.
WALK_M_S, STOOD_S, WALKED_S, LAID_S = 0.69, 0.3, 8.0, 0.15
#: The workers side by side, at the most.
WORKERS = min(4, max(1, (os.cpu_count() or 2) // 2))
#: What the robot's hand feels, told each worker once (`_told`): its times, s, and its weight in the hand's frame, m/s2.
_FELT: list = []


class Grip:

    """A `hand` closed on what is `held`: MuJoCo's model and data, its contacts' slips."""

    def __init__(self, hand, held, torque=made.GRIP_NM, friction=made.SKIN, clutch=True):
        import numpy as np

        from machine import libm_bound
        from machine.world import stiction
        self.np, self.mj, self.stiction, self.clutch = np, libm_bound.mujoco(), stiction, clutch
        self.m = finger.model(hand, held, torque, friction, clutch)
        self.d, self.slips = self.mj.MjData(self.m), stiction.laid(self.m)
        self.asked = np.array([drive.nm for drive in finger.drives(hand, torque)])
        joint = self.m.joint('held')
        self.v, self.q, self.force = int(joint.dofadr[0]), int(joint.qposadr[0]), np.zeros(6)

    def held_at(self):
        """Where the bar's middle is, m."""
        return self.d.qpos[self.q:self.q + 3].copy()

    def step_on(self, force=(0.0, 0.0, 0.0), drag=DRAG):
        """A step on, `force` on the bar, N, and `drag` against its way."""
        d, v = self.d, self.v
        d.qfrc_applied[v:v + 3] = self.np.asarray(force) - drag * d.qvel[v:v + 3]
        d.qfrc_applied[v + 3:v + 6] = -SPIN_DRAG * d.qvel[v + 3:v + 6]
        self.stiction.stepped(self.mj, self.m, d, self.slips)

    def grasped(self):
        """The hand closed on the bar, borne till it is and then let go; itself."""
        x0, (since, till) = self.held_at(), FREED_S
        for i in range(round(CLOSED_S / finger.STEP_S)):
            t = i * finger.STEP_S
            propped = min(1.0, max(0.0, (till - t) / (till - since)))
            self.d.ctrl[:] = self.asked * min(1.0, t / RISES_S)
            self.step_on(-propped * ARM_N_M * (self.held_at() - x0), DRAG + propped * ARM_D)
        return self

    def opened(self):
        """How far the fingers' joints still stand folded, rad, at the most, once their servos have turned back as long as they took to close."""
        joints = [int(self.m.joint('q%d_%s' % (n, digit)).qposadr[0]) for digit in form.FINGERS for n in made.shares(digit)]
        self.d.ctrl[:] = -self.asked
        for _ in range(round(CLOSED_S / finger.STEP_S)):
            self.step_on()
        return float(abs(self.d.qpos[joints]).max())

    def held_copy(self):
        """The same hold, its state its own."""
        other = object.__new__(Grip)
        other.__dict__.update(self.__dict__)
        other.d, other.slips = self.mj.MjData(self.m), self.stiction.laid(self.m)
        self.mj.mj_copyData(other.d, self.m, self.d)
        other.slips[0].n = self.slips[0].n
        for mine, theirs in zip(other.slips, self.slips):
            if isinstance(mine, self.np.ndarray):
                mine[...] = theirs
        return other

    def touches(self):
        """(what bears the bar - the palm, the first, the middle or the last phalanges, the thumb -, N square on it, how high over
        the palm's print, m) a contact."""
        rows, own = [], self.m.geom('held').id
        for c in range(self.d.ncon):
            pair = [int(g) for g in self.d.contact.geom[c]]
            if own not in pair:
                continue
            self.mj.mj_contactForce(self.m, self.d, c, self.force)
            rows.append((self.m.geom(sum(pair) - own).name.split('_')[0], float(self.force[0]), float(self.d.contact.pos[c][2]) - form.PALM_HALF_M))
        return rows

    def pressed_by(self):
        """{what bears the bar (`touches`): N square on it}."""
        out = {}
        for part, force, _high in self.touches():
            out[part] = out.get(part, 0.0) + force
        return out

    def leant_on(self):
        """The moment at the thumb's root, N m, of what bears on it: (what of it presses the thumb onto its stop, what is square to its hinge); noughts on a hand without."""
        np, turned = self.np, self.np.zeros(3)
        own, way = self.m.geom('held').id, np.array(made.hinged()[1])
        for c in range(self.d.ncon):
            pair = [int(g) for g in self.d.contact.geom[c]]
            if own in pair and self.m.geom(sum(pair) - own).name.split('_')[-1] == 'thumb':
                self.mj.mj_contactForce(self.m, self.d, c, self.force)
                push = blas.mm(self.d.contact.frame[c].reshape(3, 3).T, self.force[:3]) * (1.0 if pair[0] == own else -1.0)
                turned += np.cross(self.d.contact.pos[c] - form.HINGE_AT, push)
        shut = -blas.dot(turned, way)
        return shut, math.hypot(*(turned + shut * way).tolist())

    def pulled(self, way):
        """The force along `way`, N, the hold bore as the bar had moved MOVED_M; MOST_N where it never did."""
        hold, x0, n = self.held_copy(), self.held_at(), 0.0
        while n < MOST_N and math.dist(hold.held_at(), x0) < MOVED_M:
            n += PULL_N_S * finger.STEP_S
            hold.step_on([n * u for u in way])
        return n

    def strength(self):
        """The hold's strength, N: the least of the WAYS' pulls; 0 where nothing bears the bar."""
        return min(self.pulled(way) for way in WAYS) if self.pressed_by() else 0.0

    def on_the_chain(self, before):
        """(the most a finger's chain bears now over what its drive is asked, its tendons' speeds): what its clutch passes on, or the motor's less what its
        rotor takes to turn faster than a step `before`."""
        m, d = self.m, self.d
        now = d.ten_velocity.copy()
        pull = (d.efc_force[d.efc_type == self.mj.mjtConstraint.mjCNSTR_FRICTION_TENDON] if self.clutch
                else d.ctrl - m.tendon_damping * now - m.tendon_armature * (now - before) / finger.STEP_S)
        return float((abs(pull) / self.asked)[:made.FINGERS].max()), now

    def shaken_by(self, times, weight):
        """(how far the bar slipped, m - LOST_M where it was lost -, the most the chain bore over the grip's own torque, at the thumb's root the most onto its
        stop, off it and square to its hinge, N m) carried through `weight`, m/s2 in the hand's frame at `times`: what it weighs as the hand is shaken."""
        np, hold = self.np, self.held_copy()
        if not hold.pressed_by():
            return LOST_M, 0.0, 0.0, 0.0, 0.0
        for i in range(round(LAID_S / finger.STEP_S)):
            hold.m.opt.gravity[:] = weight[0] * min(1.0, i * finger.STEP_S / LAID_S)
            hold.step_on(drag=0.0)
        x0, slipped, most, leant, speed = hold.held_at(), 0.0, 0.0, (0.0, 0.0, 0.0), hold.d.ten_velocity.copy()
        ticks = np.arange(0.0, times[-1], finger.STEP_S)
        for g in np.stack([np.interp(ticks, times, weight[:, k]) for k in range(3)], axis=1):
            hold.m.opt.gravity[:] = g
            hold.step_on(drag=0.0)
            slipped = max(slipped, math.dist(hold.held_at(), x0))
            pull, speed = hold.on_the_chain(speed)
            shut, square = hold.leant_on()
            most, leant = max(most, pull), tuple(map(max, leant, (shut, -shut, square)))
            if slipped >= LOST_M:
                break
        hold.m.opt.gravity[:] = 0.0
        return min(slipped, LOST_M), most, *leant


def laid(name, missed=(0.0, 0.0), thumbed=True):
    """The bar `name` (BARS) before the palm, `missed` m up it and off it from where the hand aimed, clear of the thumb where it has one: `finger.Held`."""
    across, kg = BARS[name]
    return finger.Held(across, kg, made.seat(across, missed, thumbed)[1:])


def shaken(seconds=WALKED_S):
    """(times, s; the weight of what the robot's left hand holds, m/s2 in the hand's frame) as the robot walks in its own world
    at WALK_M_S: gravity less the hand's own acceleration, a thousand times a second."""
    import numpy as np

    from machine.process import worker
    s = worker.session()
    try:
        for _ in range(round(STOOD_S / worker.DT)):
            worker.stepped(s)
        worker.apply(s, {'twist': (WALK_M_S, 0.0, 0.0)})
        world, since, rows = s['g']['world'], s['g']['t'], []
        hand = world.model.body('left_hand').id
        while s['g']['t'] < since + seconds:
            worker.stepped(s)
            rows.append((float(world.data.time), world.data.xpos[hand].copy(), world.data.xmat[hand].reshape(3, 3).copy()))
        down = world.model.opt.gravity.copy()
    finally:
        worker.close_session(s)
    times = np.array([t for t, _at, _turn in rows])
    fresh = np.concatenate([[True], np.diff(times) > 0.0])
    times, at, turn = times[fresh], np.array([row[1] for row in rows])[fresh], np.array([row[2] for row in rows])[fresh]
    faster = np.gradient(np.gradient(at, times, axis=0), times, axis=0)
    return times - times[0], (turn * (down - faster)[:, :, None]).sum(axis=1)          # each turned back into the hand's frame


def _told(times, weight):
    """What the robot's hand feels, a worker's own."""
    _FELT[:] = [times, weight]


def _read(job):
    """(the job, its hold's strength, N, its slip in the walk, m, its chain's most, its thumb's three, N m): a hand, a bar, a miss, a
    torque, a friction and whether the clutch is there."""
    hand, bar, missed, torque, friction, clutch = job
    grip = Grip(hand, laid(bar, missed, hand == 'thumbed'), torque, friction, clutch).grasped()
    return (job, grip.strength(), *grip.shaken_by(*_FELT))


def told(torque=made.GRIP_NM, friction=made.SKIN, clutch=True, hands=finger.HANDS):
    """{(hand, bar): [(strength, N, slip, m, the chain's most, the thumb's three, N m)] a miss} over `hands`, BARS and MISSED_M."""
    from tools.dev import background
    jobs = [(hand, bar, missed, torque, friction, clutch) for hand in hands for bar in BARS for missed in MISSED_M]
    out: dict = {}
    with background.pooled(WORKERS, begin=_told, told=shaken()) as pool:
        for job, *got in pool.map(_read, jobs):
            out.setdefault(job[:2], []).append(got)
    return out


def main(argv=None):
    from statistics import median
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--torque', type=float, default=made.GRIP_NM, help="the grip's torque, all fingers', N m (%(default)g)")
    p.add_argument('--friction', type=float, default=made.SKIN, help="the skin's on the bar (%(default)g)")
    p.add_argument('--no-clutch', action='store_true', help='the drive stiff on its chain')
    p.add_argument('--hand', choices=finger.HANDS, help='one of the four alone')
    args = p.parse_args(argv)
    got = told(args.torque, args.friction, not args.no_clutch, (args.hand,) if args.hand else finger.HANDS)
    print('%g N m, friction %g, %d places a bar%s' % (args.torque, args.friction, len(MISSED_M), ', no clutch' * args.no_clutch))
    print('%-7s %-6s %28s   %s' % ('hand', 'bar', 'strength N, median and worst', 'the walk: kept, slip mm median and worst, the chain over the grip, the thumb onto its stop, off it, square N m'))
    for (hand, bar), rows in got.items():
        strengths, slips = [row[0] for row in rows], [row[1] for row in rows]
        kept = [slip for slip in slips if slip < LOST_M]
        print('%-7s %-6s %17.0f %10.0f   %d of %d %8s %8s     x%.1f %5.1f %5.2f %5.1f' % (
            hand, bar, median(strengths), min(strengths), len(kept), len(rows), *('%.1f' % (1e3 * f(kept)) if kept else '-' for f in (median, max)),
            *(max(row[k] for row in rows) for k in (2, 3, 4, 5))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
