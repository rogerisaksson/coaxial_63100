"""The page's scanner walked whole on a worker's own state: frames, turns, a scene laid anew."""
import copy
import functools
import math

from terminal.views.scanner import VisionScanner
from walked_kit import Replayed, walked

#: How far the walk's robot walks on, m, and a frame's time, s.
ON_M, FRAME_S = 2.0, 0.1


@functools.cache
def lodge():
    """The robot's state as its worker tells it after 400 passes in the lodge, the stand-in's things its own."""
    from machine.process import worker
    from machine.world import physics
    was = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        s = worker.session()
        for _ in range(400):
            worker.stepped(s)
        return worker.told(s)
    finally:
        physics.ROOM, physics.SIGHT = was


def told(things):
    """What a scanner identified, as a page reads it: each thing's kind, slot, distance and whether it is shown."""
    return [(d['kind'], d['index'], round(d['dist'], 3), d.get('shown', True), d['label']) for d in things]


class Scanned(Replayed):

    """`VisionScanner.identified` asked frame after frame as a page asks it, each frame a state of the worker's own made
    anew: the robot turned about and back, walked on and home, its eyes off and on, its scene laid anew, its clock
    gone back. Each frame is asked twice more - the same state again, and with what the scanner kept of its scans let
    go: a memo may change no answer."""

    WORDS = {
        'a frame on': lambda z: z.framed(),
        'it turns about': lambda z: z.framed(about=True),
        'it turns back': lambda z: z.framed(about=False),
        'it walks on': lambda z: z.framed(on=True),
        'it walks home': lambda z: z.framed(on=False),
        'its eyes go off': lambda z: z.framed(eyes=False),
        'its eyes come on': lambda z: z.framed(eyes=True),
        'its scene laid anew': lambda z: z.framed(anew=True),
        'its clock goes back': lambda z: z.framed(back=True),
    }
    STANDS = (
        ('a state asked again, or with the scans kept let go, told another way', lambda s: s['alike']),
        ('a scene laid anew or a clock gone back, and not told as a scanner new to it tells it', lambda s: s['as new']),
    )
    AFTER = {
        'a frame on': (('a still scene told another way a frame on', lambda was, now, _no: now['_told'] == was['_told']),),
        **{word: (('a thing the robot knew forgotten, its scene as it was',
                   lambda was, now, no: no is not None or (now['known'] >= was['known'] and now['places'] >= was['places'])),)
           for word in ('it turns about', 'it turns back', 'it walks on', 'it walks home')},
    }

    def fresh(self):
        base = lodge()
        self.sc, self.t, self.epoch, self.alike, self.as_new, self.out = VisionScanner(), float(base['t']), base.get('epoch'), True, True, []
        self.pose = {'about': False, 'on': False, 'eyes': True}
        self.framed()

    def framed(self, anew=False, back=False, **pose):
        """The next frame's state asked, the robot's pose changed as `pose` tells - refused where it stands so
        already -, its scene laid `anew` or its clock gone `back`."""
        if any(self.pose[name] == value for name, value in pose.items()):
            return 'the robot stands so already'
        self.pose.update(pose)
        base = lodge()
        self.t = float(base['t']) - 1.0 if back else self.t + FRAME_S
        self.epoch = (self.epoch or 0) + int(anew)
        where = base['where']
        now = dict(copy.deepcopy(base), t=self.t, epoch=self.epoch, eyes=self.pose['eyes'],
                   heading=float(base.get('heading') or 0.0) + math.pi * self.pose['about'],
                   where=(float(where[0]), float(where[1]), float(where[2]) + ON_M * self.pose['on']))
        sc = self.sc
        self.out = told(sc.identified(now))
        again = told(sc.identified(now))
        sc._ident_ref, sc._scans, sc._snaps, sc._snap_refs = None, {}, [], {}
        self.alike = self.alike and self.out == again == told(sc.identified(now))
        if anew or back:
            self.as_new = self.as_new and self.out == told(VisionScanner().identified(now))
        return None

    def state(self):
        sc = self.sc
        return {**self.pose, 'known': len(sc._known), 'places': len(sc._places), 'remembered': len(sc._remembered),
                'alike': self.alike, 'as new': self.as_new, '_told': self.out}


def test_the_pages_scanner_in_every_order(report):
    """The page's scanner asked a worker's own state frame after frame - the robot still, turned about and back,
    walked on and home, its eyes off and on, its scene laid anew, its clock gone back - in every order: a state asked
    again, or with the scans it kept let go, is told the same; a still scene is told the same a frame on; nothing the
    robot knew is forgotten while its scene is as it was; and a scene laid anew is told as a scanner new to it tells
    it."""
    walk = walked(Scanned())
    report.check("the page's scanner told anything in any order keeps what it knew and changes no answer by its memos",
                 walk.right, walk.said())


TESTS = (test_the_pages_scanner_in_every_order,)
