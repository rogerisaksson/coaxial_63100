"""The robot's printed clamps: each ring that holds a drive, its ears, and what its drive asks of it.

    for clamp in clamps.of('multi-clamp'):       # `gripped.Clamp`, in its print's drawing's frame
    rows = clamps.reckoned('multi-clamp')        # what each has to be drawn with, and how it presses (`gripped.reckoned`)

A drive's torque and thrust are its joint's most at the margin; where its housing stands in the ring is where the two overlap, no more.
"""
import numpy as np

from tools.render import gripped, knee_loads as kl

#: What of a joint's six loads (`met_loads.units`) its ring holds by friction: along and about x.
ALONG = {0: (0.0, 1.0), 3: (1.0, 0.0)}


def _over(a, b):
    """The span two spans along an axis share, m to mm."""
    return 1e3 * max(a[0], b[0]), 1e3 * min(a[1], b[1])


def _thrust():
    """The knee's thrust along its axis at the margin, N."""
    from machine.body import mechatronics, structural
    return structural.MARGIN * mechatronics.load_table().get('knee', {'force': (0.0, 0.0, 0.0)})['force'][0]


def _stator():
    """The knee's stator's band: the drive's motor's housing in it."""
    from tools.render import knee_clamped as kc, knee_eared as ke
    lay, (m0, m1, _can) = kc.laid(), kc.stack()[0]
    return [gripped.Clamp('stator band', ke.stator_ears(lay), kl.loads('knee')['swing'], _thrust(), _over((m0, m1), (lay['stator'][0][0], lay['stator'][-1][0])), ALONG)]


def _link():
    """The multi-clamp's: the knee's output ring in the one, the pitch drive's motor in the other."""
    from tools.render import knee_clamped as kc, knee_eared as ke, knee_linked, knee_shaped as kp, sized
    lay, ((push, pin), _roll) = kc.laid(), kp.rodded(kc.laid())[0]
    arm = pin - 1e3 * np.array((0.0, *lay['pitch'][1]))
    ring, band = knee_linked.ears(ke.link_sizes(lay, kc.seats()[1]))
    (m0, m1, _can), (_g0, g1, _ring) = lay['pitch'][0]['motor'], kc.stack()[1]
    return [gripped.Clamp('knee output ring', ring, kl.loads('knee')['swing'], _thrust(), _over((lay['output'][0][0], g1), (lay['output'][0][0], lay['bed'][1])), ALONG),
            gripped.Clamp('ankle pitch band', band, sized.torque('ankle'), 0.0, _over((m0, m1), (lay['cage'][1], lay['bed'][1])),
                          {6: (float(np.cross(arm, push)[0]), float(push[0]))})]


def _collar():
    """The calf's collar's: the roll drive's motor in it."""
    from tools.render import knee_clamped as kc, knee_eared as ke, sized
    lay = kc.laid()
    (m0, m1, _can), ears = lay['roll'][0]['motor'], ke.collar_ears(lay)
    return [gripped.Clamp('ankle roll collar', ears, sized.torque('ankle_roll'), 0.0, _over((m0, m1), (lay['collar'][0][0], lay['collar'][-1][0])))]


def _levered(name, at, torque, pushes, along):
    """A lever's one clamp (`levered.Lever` `at`): that drive's output ring in it."""
    way, rubs = np.array(at.ears.frame[0]), {}
    for k, (force, pin) in enumerate(pushes):
        rubs[k] = -float(np.cross(np.asarray(pin) - np.array(at.ears.frame[3]), force) @ way), -float(np.asarray(force) @ way)
    return [gripped.Clamp(name, at.ears, torque, 0.0, along, rubs)]


def _ankle(kind):
    """An ankle drive's lever's."""
    from tools.render import ankle_levered as al, knee_shaped as kp, sized
    at, (push, pin, most) = al.levered(kind), kp.rod_push(kind)
    return _levered('%s lever' % kind.replace('_', ' '), at, sized.torque(kind), [(most * push, pin)], (at.stations[0][0] + al.EARS_PAST_MM, at.stations[-1][0]))


def _trunk():
    """The trunk's drives' lever's."""
    from tools.render import sized, trunk_levered as tv, trunk_shaped
    at = tv.levered()
    return _levered('trunk lever', at, sized.torque('ankle'), trunk_shaped.pushes(), (at.stations[0][0], at.stations[1][0]))


def _caged():
    """The chest's two: its clamp's ring round the left drive's motor, its collar round the right one's."""
    from tools.render import knee_clamped as kc, sized, trunk_caged as tg
    lay, clamp = kc.laid(), tg.ears()
    left, right = (lay[way][0]['motor'][:2] for way in ('pitch', 'roll'))
    return [gripped.Clamp('trunk clamp ring', clamp, sized.torque('ankle'), 0.0, _over(left, (lay['cage'][1] + 1e-3 * tg.FREE_MM, 1e-3 * clamp.along[1]))),
            gripped.Clamp('trunk collar', tg.collar_ears(), sized.torque('ankle_roll'), 0.0, _over(right, (lay['collar'][0][0], lay['collar'][-1][0])))]


#: The prints that hold a drive in a ring of theirs, and what tells their clamps.
PRINTS = {'trunk clamp': lambda: _caged()[:1], 'trunk collar': lambda: _caged()[1:], 'stator clamp': _stator, 'multi-clamp': _link, 'collar': _collar, 'pitch lever': lambda: _ankle('ankle'), 'roll lever': lambda: _ankle('ankle_roll'),
          'trunk lever': _trunk}


def of(name):
    """[`gripped.Clamp`] of the print `name`, none where it holds no drive."""
    return PRINTS[name]() if name in PRINTS else []


def reckoned(name):
    """`gripped.reckoned` of the print `name`, on its own case, or the first `fe_prints` lays of it."""
    from tools.render import bodied, fe_prints, leg_shaped, trunk_shaped
    if name.startswith('trunk ') and name[6:] in trunk_shaped.SHAPED:
        c, spots = trunk_shaped.bare(name[6:])
    else:
        c, spots = leg_shaped.bare(name) if name in leg_shaped.SHAPED else fe_prints.bare(name)
    return gripped.reckoned(c, bodied.faces(name), of(name), spots)
