"""The robot's garments as worn walked whole on a garment of the kit's own: frames, a gap, a still."""
import numpy as np

from coaxial.graphics import cloth_world, cloth_worn
from coaxial.graphics.cloth_worn import Worn
from coaxial.graphics.hoses import GAP_S
from walked_kit import Replayed, walked

#: A frame's time on the one before, s: a few of the garments' world's steps; the poses a still is hung at.
BEAT_S, POSES = 3.0 * cloth_world.STEP_S, ({'knee': 10.0}, {'knee': 40.0})
HUNG, STEPPED, NOTHING = 'hung anew', 'stepped on', 'nothing done'


class _Garment:

    """A garment that notes what is done with it: put where it hangs, stepped, torn once."""

    def __init__(self, kit):
        self.kit, self.torn = kit, False

    def frames(self, placed, _spot):
        return placed

    def put(self, _corners, _end):
        self.kit.done = HUNG
        self.torn = False

    def stepped(self, _start, _end, _seconds, count):
        self.kit.steps += count
        if self.kit.done != HUNG:
            self.kit.done = STEPPED

    def pushed(self, _push):
        return None

    def settled(self):
        return None

    def whole(self):
        return not self.torn


class _Body:

    """A body of one segment, its pelvis, where the pose asked puts it; its garment hangs at rest by one corner, off nothing."""

    def __init__(self):
        self.sewn = type('Sewn', (), {'hung': [np.zeros((1, 3))], 'clear': []})()

    def frames_at(self, _angles, _root):
        return [(np.eye(3), np.zeros(3))]


class Clothes(Replayed):

    """`cloth_worn.Worn` on a garment of the kit's own: what each frame and each still does with it."""

    WORDS = {
        'a frame a beat on': lambda c: c.framed(BEAT_S),
        'a frame at the same time': lambda c: c.framed(0.0),
        'a frame past the gap': lambda c: c.framed(GAP_S + BEAT_S),
        'a frame of a time gone by': lambda c: c.framed(-BEAT_S),
        'a still at one pose': lambda c: c.still(0),
        'a still at another': lambda c: c.still(1),
        'its garment torn': lambda c: setattr(c.garment, 'torn', True),
    }
    STANDS = (
        ("the garments' world ahead of the frame's time", lambda s: not s['ahead']),
        ('a garment torn, and stepped on as it is', lambda s: not (s['torn'] and s['_did'] == STEPPED)),
    )
    AFTER = {
        'a frame past the gap': (('a frame past the gap, and its garments not hung anew',
                                  lambda _was, now, _no: now['_did'] == HUNG),),
        'a frame of a time gone by': (('time gone back, and its garments not hung anew',
                                       lambda _was, now, _no: now['_did'] == HUNG),),
        'a frame a beat on': (('a frame after a still or a tear, and its garments not hung anew',
                               lambda was, now, _no: not (was['still'] is not None or was['torn'] or not was['moving'])
                               or now['_did'] == HUNG),
                              ('a frame a beat on the one before, its garments whole, and hung anew',
                               lambda was, now, _no: was['still'] is not None or was['torn'] or not was['moving']
                               or now['_did'] == STEPPED)),
        'a frame at the same time': (('a frame at the time of the one before, and its garments touched',
                                      lambda was, now, _no: not was['moving'] or now['_did'] == NOTHING),),
        'a still at one pose': (('a still, and its garments not hung at its pose',
                                 lambda was, now, _no: now['still'] == 0 and (now['_did'] == HUNG) == (was['still'] != 0)),),
        'a still at another': (('a still, and its garments not hung at its pose',
                                lambda was, now, _no: now['still'] == 1 and (now['_did'] == HUNG) == (was['still'] != 1)),),
    }

    def fresh(self):
        self.done, self.steps, self.at = NOTHING, 0, 0.0
        self.garment, self.worn = _Garment(self), Worn.__new__(Worn)
        held = self.worn
        held.body, held.garments, held.index = _Body(), [self.garment], {'pelvis': 0}
        held.last, held.was, held.place, held.speed, held.clock = (None, None), None, 0.0, 0.0, 0.0

    def tell(self, word):
        self.done = NOTHING
        return super().tell(word)

    def framed(self, on):
        """A frame of the robot `on` s after the one before, where it stood."""
        self.at += on
        self.worn.moved({}, None, self.worn.body.frames_at({}, None), self.at, (0.0, 0.0))

    def still(self, which):
        self.worn.hung(POSES[which], None)

    def state(self):
        held, (kind, at) = self.worn, self.worn.last
        moving = kind == cloth_worn.MOVED
        still = None if kind != cloth_worn.HUNG else next(k for k, pose in enumerate(POSES) if at[0] == tuple(sorted(
            (joint, float(deg)) for joint, deg in pose.items())))
        return {'moving': moving, 'still': still, 'torn': self.garment.torn,
                'ahead': moving and held.clock > float(at) + 1e-9, '_did': self.done}


def test_the_robots_garments_in_every_order(report):
    """Frames a beat on, at the same time, past the gap and of a time gone by, stills at two poses and a garment torn,
    in every order: the garments are hung anew where a frame does not follow the one before - a still, a gap, time
    gone back, a tear - and stepped on where it does; a still is hung once at its pose."""
    walk = walked(Clothes())
    report.check("the robot's garments told anything in any order hang anew or step on as the frame before says",
                 walk.right, walk.said())


TESTS = (test_the_robots_garments_in_every_order,)
