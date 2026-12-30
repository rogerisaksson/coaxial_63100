"""The robot's gaze walked whole: an errand's scan and dock, looks, keys, the errand ended or dropped."""
import math

import numpy as np

from machine.eyes import gaze, sight_eyes
from machine.process import worker_heard
from walked_kit import Replayed, walked

#: A pass, s; the places an errand scans, its dock, and the twist of a W key held.
DT, PLACES, DOCK, KEY = 1.0 / 120.0, ((1.0, 0.5, 2.0), (-1.0, 0.5, 2.0)), (0.0, 0.5, 1.0), (0.5, 0.0, 0.0)
#: How long a look may take to come, s: a saccade and a look's period, many times over.
LOOK_BY_S = 5.0


class Gazed(Replayed):

    """`gaze`'s memory (its dict, st[]) on a robot standing in a room, as its worker moves it: an errand's words - a scan of its
    way, its dock fixed, its end -, a key that takes the errand over, what the errand was to do refused, and looks."""

    WORDS = {
        'an errand scans its way': lambda z: z.told('look'),
        'its errand walks to its dock': lambda z: z.told('walk'),
        'its errand ends': lambda z: z.told(None),
        'a key takes over': lambda z: z.keyed(KEY),
        'its key let go': lambda z: z.keyed((0.0, 0.0, 0.0)),
        'its errand refused': lambda z: z.refused(),
        'it stands somewhere new': lambda z: z.stood(),
        'a look': lambda z: z.looked(),
    }
    STANDS = (
        ("no errand, and its eyes held on an errand's dock or scan",
         lambda s: s['errand'] is not None or not (s['fix'] or s['points'] or s['after'] is not None)),
    )
    AFTER = {'a look': (
        ('walking by key with no errand, and no floor anchor under its eyes',
         lambda _was, now, _no: now['errand'] is not None or not now['keyed'] or now['anchor']),
        ('its idle eyes exploring, and a look told none of what it showed',
         lambda was, now, _no: not (was['errand'] is None and not was['keyed'] and was['exploring'] and was['explore']
                                    and not was['walking']) or now['seen'] > was['seen'] or not now['exploring']),
    )}

    def fresh(self):
        self.g = {'t': 0.0, 'twist': (0.0, 0.0, 0.0), '_errand': None, 's': {
            'head': {'pos': np.array([0.0, 1.5, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])},
            'feet': [{'sole': (0.1, 0.0, 0.0)}, {'sole': (-0.1, 0.0, 0.0)}]}}
        self.last = -math.inf
        gaze.laid(self.g)

    def told(self, phase):
        """An errand's own word: its scan begun where none is on, its walk after its scan, its end."""
        on = (self.g['_errand'] or {}).get('phase')
        if (phase, on) not in (('look', None), ('walk', 'look'), (None, 'look'), (None, 'walk')):
            return 'no errand says that here'
        self.g['_errand'] = None if phase is None else {'phase': phase, 'kind': 'sit'}
        if phase == 'look':
            gaze.scan(self.g, PLACES)
        elif phase == 'walk':
            gaze.fix(self.g, DOCK)
        else:
            gaze.rest(self.g)
        return None

    def keyed(self, twist):
        if twist == self.g['twist']:
            return 'the key is as it was'
        worker_heard._reset_heard_state(self.g, {'twist': twist}, False)
        self.g['twist'] = twist
        return None

    def refused(self):
        if self.g['_errand'] is None:
            return 'no errand is on'
        worker_heard.dropped(self.g)
        return None

    def stood(self):
        if any(self.g['twist']) or self.far():
            return 'the robot walks, or stands somewhere new already'
        self.g['s']['head']['pos'][2] += 1.0
        return None

    def far(self):
        head, st = self.g['s']['head']['pos'], self.g['_gaze']
        return math.dist((float(head[0]), float(head[2])), st['here']) > gaze.NEAR_M

    def looked(self):
        """The robot's passes till its eyes stand on what they look at and a look is due, and that look taken."""
        g, until = self.g, self.g['t'] + LOOK_BY_S
        while g['t'] < until:
            gz = gaze.moved(g)
            g['t'] += DT
            if g['t'] - self.last >= sight_eyes.LOOK_S and gaze.settled(g):
                self.last = g['t']
                gaze.asked(g, gz)
                return None
        raise RuntimeError('no look in %.0f s' % LOOK_BY_S)

    def state(self):
        st = self.g['_gaze']
        over = st['points'] == ()
        return {'errand': (self.g['_errand'] or {}).get('phase'), 'keyed': any(self.g['twist']), 'points': len(st['points'] or ()),
                'fix': st['fix'] is not None, 'after': min(st['held'], 2) if over else None,
                'walking': st['anchor'] is not None, 'anchor': bool(st['anchor']), 'exploring': st['explore'] is not None,
                'explore': gaze._sought(st) is not None, 'seen': len(st['seen']), 'far': self.far(),
                'held': 0 if over else st['held'], 'ground': st['ground'] is not None}


def test_the_robots_gaze_in_every_order(report):
    """An errand's scan of its way, its dock fixed and its end, a key that takes the errand over and one let go, what
    the errand was to do refused, the robot stood somewhere new, and looks, in every order: with no errand the
    robot's eyes are held on no dock and no scan; walking by key they have a floor anchor a look on; and idle and
    exploring, each look tells what it showed."""
    walk = walked(Gazed())
    report.check("the robot's gaze told anything in any order is held by a live errand alone", walk.right, walk.said())


TESTS = (test_the_robots_gaze_in_every_order,)
