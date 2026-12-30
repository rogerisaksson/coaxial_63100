"""The robot's fists sought onto a seat over its shins: lifted, set down, held where they bear.

    phases = acts_hands.sought(params, released, at, modes, body)     # `acts.ACTS['seek-auxiliary-manifold']`
    targets = acts_hands.over_seat(trunk, modes)                      # the arm modes a fist's height over the seat
"""
import math

from machine.body import bends, drives, figure
from machine.errors import MachineError
from machine.law import impedance
from machine.law.stride import LIMBS
from machine.moves import anatomy, seated
from machine.stack import wrench
from machine.texts import kernel, ortho
from machine.texts.acts_nodes import ARMS, Phase, sprung

#: The robot's hands' frames a seat's manifold bears on (`sought`), its carpal heels; or one side's column alone, its
#: olecranon to its carpal heel (the kernel's one-sided prop, `specialize-egress-turkish-getup-spiral`), by its side.
CARPAL = (':carpal-heel-l', ':carpal-heel-r')
COLUMNS = {(':olecranon-l', ':carpal-heel-l'): 0, (':olecranon-r', ':carpal-heel-r'): 1}
#: Each side's palmar wait (`ortho.WAITS`).
SIDED = ('palmar-l', 'palmar-r')
#: The kernel's seek of the robot's arms down onto what its hands find (`specialize-with-tactile-arm-sweep`),
#: m/s.
SEEK_M_S = -kernel.node('specialize-with-tactile-arm-sweep', 'appendage-admittance')['seek-velocity-mps'][2]
#: What the robot's shoulder and elbow drives give at most, N m (`drives.peak`).
PEAKS = (drives.peak('left_shoulder'), drives.peak('left_elbow'))
#: The fists' springs' blend to what a pressing contact's point is held at, ms, the hands down on the seat already.
PRESS_MS = 20


def over_seat(trunk, modes):
    """The arm modes setting the robot's fists a fist's height over the seat (`sought`)."""
    deg = dict(figure.stand(0.0), spine=math.degrees(trunk))
    ahead = figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_upper_arm'][0][2] - 0.10
    shoulder, elbow = seated.fisted(seated.ON + 2.0 * figure.FIST_R, ahead, trunk)
    return {'mode_arm_reach': shoulder / modes['mode_arm_reach'][0],
            'mode_arm_fold': (elbow - math.radians(deg['left_elbow'])) / modes['mode_arm_fold'][0]}


def parted(side, shoulder, elbow, modes):
    """The arm modes setting the robot's `side` arm at `shoulder` and `elbow` flexion (rad) and its other fist at its
    lap's height over its thigh (`anatomy.on_thighs`): the swing parts the shoulders (`bends.swing`: a shoulder each
    way, each elbow ELBOW_BY of its shoulder's way), the fold the side's elbow's, the other's shoulder halved for to
    the lap's height - its elbow follows the swing - so it never passes through the seat's band as it moves (hung
    straight there and swung to its place, the latch took it on the seat and it bore)."""
    lap = seated.fist(*anatomy.on_thighs()[:2])[0]
    lo, hi = -0.5 * math.pi, 0.5 * math.pi
    for _ in range(seated.HALVINGS):
        free = 0.5 * (lo + hi)
        up = seated.fist(free, elbow - bends.ELBOW_BY * (shoulder - free))[0]
        lo, hi = (free, hi) if up < lap else (lo, free)
    swing = float(LIMBS[side]) * 0.5 * (shoulder - free)
    return {'mode_arm_reach': 0.5 * (shoulder + free) / modes['mode_arm_reach'][0],
            'mode_arm_swing': swing / modes['mode_arm_swing'][0],
            'mode_arm_fold': (elbow - seated.STAND_ELBOW - bends.ELBOW_BY * float(LIMBS[side]) * swing)
            / modes['mode_arm_fold'][0]}


def _column(p, side, at, modes, body):
    """A seek of one side's column, a recline's prop: its fist lifted a fist's height over the seat where its arm braces the robot
    behind its hips (`seated.braced`), sought onto it at the kernel's seek, told the weight law's share as it comes
    down, held where it bears once it does (`ortho.PALM_L`, `PALM_R`); the other hand at its lap's height
    (`parted`). The weight law's push refused by name past the arm drives' peak (PEAKS) as the two fists'."""
    share, trunk = p['weight-law'].args['max-share'], at.get('trunk', 0.0)
    _peaked(2.0 * share, seated.placed(seated.ON, trunk)[3], body)
    deg = dict(figure.stand(0.0), spine=math.degrees(trunk))
    deg['left_shoulder'] = math.degrees(seated.braced(trunk))
    ahead = figure.fist(deg)[2]
    on, over = seated.ON, 2.0 * figure.FIST_R
    lift_to, down_to = seated.fisted(on + over, ahead, trunk), seated.fisted(on, ahead, trunk)
    reach = math.dist(figure.fist(dict(deg, left_shoulder=0.0))[1:], (on + over, ahead))
    lift, down = 1e3 * reach / SEEK_M_S, 1e3 * over / SEEK_M_S
    pan = tuple(share if k == ortho.PALMAR else w * (1.0 - share) for k, w in enumerate(at['weighs']))
    at['palmed'] = share
    rest = {m: sprung(m, 1.0, 1.0, modes) for m in ARMS + ('mode_arm_swing',)}
    held = {m: sprung(m, wrench.W_STILL / wrench.W_POSTURE, 1.0, modes) for m in ARMS + ('mode_arm_swing',)}
    return [Phase('recline', 'carpal-reach', lift, lift, parted(side, *lift_to, modes), rest, None, None),
            Phase('recline', 'carpal-seek', down, down, parted(side, *down_to, modes), rest, None, None, weighs=pan),
            Phase('recline', p['patch-id'], PRESS_MS, PRESS_MS, {}, held, None, (SIDED[side], 0.0), weighs=pan)]


def _faults(share, levers, body):
    """Why the robot's fists cannot bear `share` of it on their levers, m: the push past an arm drive's peak."""
    torques = tuple(0.5 * share * body['weight'] * lever for lever in levers)
    return [('the robot\'s fists bearing %.2f of its ask its shoulder %.1f, its elbow %.1f N m past their peak %.1f, %.1f'
             % ((share,) + torques + PEAKS)) for _ in range(any(t > k for t, k in zip(torques, PEAKS)))]


def _peaked(share, levers, body):
    """Refused by name where the robot's fists cannot bear `share` of it (`_faults`)."""
    faults = _faults(share, levers, body)
    if faults:
        raise MachineError('refused: %s' % '; '.join(faults))


def _borne(share, at, levers, body):
    """Refused by name where the robot's fists cannot bear `share` of it on the seat: its legs reaching no floor from it, or
    the push past an arm drive's peak on its lever, m."""
    faults = (['the robot\'s legs reach no floor from its hips on a seat %.2f m up' % at['seat']] * (not seated.reaches(at['seat']))
              + _faults(share, levers, body))
    if faults:
        raise MachineError('refused: %s' % '; '.join(faults))


def sought(p, then, at, modes, body):
    """A seek onto an auxiliary manifold: the kernel's carpal seat boost (its `splice-auxiliary-manifold` on
    the robot's carpal heels) on a seat over its shins (`seated.POPLITEAL`), reached by its arm sweep's seek
    (`drive-appendage-admittance`): its fists lifted a fist's height over it under its shoulders, sought onto it
    (`seated.ON`, pressed by `seated.kept`) and a fist's radius on down at the kernel's seek (SEEK_M_S), on the arms'
    own soft springs till the seat bears them - its soles a centimetre nearer, the robot sat a centimetre higher and
    the fists ended over the seat reckoned, 2 of 36 errands for good -, and back to it as they bear: left asked into the
    seat they pushed the robot's hips 2.7 deg off its legs; told the weight law's share
    as they come down - what bore the robot the rest as it was split -, held where they bear once each does
    (`ortho.PALMED`). On the lodge's 0.47 m chair both bore, 9.7 cm onto it, 1 mm off the robot's model: swung
    back from its descent's counterweight one met the seat's front face 3 cm under its top, and told nothing
    as they came down the wait for them never ended. A seat under the robot's shins, or leaving its fists no
    room where it sits (`furniture.seen`; landed 0.151 m aside, a fist met none and the wait never ended):
    none. Refused by name where the robot cannot: its legs reaching no floor from it (`seated.reaches`), or
    their push past its arm drives' peak (PEAKS)."""
    side = COLUMNS.get(tuple(p['anatomical-frames']))
    if (tuple(p['anatomical-frames']) != CARPAL and side is None) or p['weight-law'].name != 'wrench-proportional':
        raise MachineError('refused: a manifold on %s, %s; the robot\'s hands bear on %s or one side\'s column by a '
                           'wrench-proportional share' % (' '.join(p['anatomical-frames']), p['weight-law'].name, ' '.join(CARPAL)))
    if side is not None:
        return _column(p, side, at, modes, body) if at['seat'] is not None and at.get('weighs') is not None else []
    return _carpal(p, at, modes, body)


def _carpal(p, at, modes, body):
    """The seek of both fists onto a seat over the robot's shins (`sought`)."""
    if at['seat'] is None or not seated.over_knees(at['seat']):
        return []
    share, trunk = p['weight-law'].args['max-share'], at.get('trunk', 0.0)
    pressed = impedance.PROP_ON * body['weight'] / modes['mode_axial_compression'][1]
    levers = seated.placed(seated.ON - pressed, trunk)[3]
    if (at['across'] is not None and 0.5 * at['across'] - abs(at['aside']) - seated.aside() < 0.0
            and seated.reaches(at['seat'])):
        return []
    _borne(share, at, levers, body)
    deg = dict(figure.stand(0.0), spine=math.degrees(trunk))
    ahead = figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_upper_arm'][0][2] - 0.10
    on, over = seated.ON, 2.0 * figure.FIST_R
    reach = max(math.dist(figure.fist(dict(deg, left_shoulder=math.degrees(s)))[1:], (on + over, ahead))
                for s in (at.get('swung', 0.0), -at.get('swung', 0.0)))
    lift, onto, past = (1e3 * way / SEEK_M_S for way in (reach, over, over + figure.FIST_R))

    def arms(up):
        shoulder, elbow = seated.fisted(up, ahead, trunk)
        return {'mode_arm_swing': 0.0, 'mode_arm_reach': shoulder / modes['mode_arm_reach'][0],
                'mode_arm_fold': (elbow - math.radians(deg['left_elbow'])) / modes['mode_arm_fold'][0]}
    pan = tuple(share if k == ortho.PALMAR else w * (1.0 - share) for k, w in enumerate(at['weighs']))
    at['palmed'] = share
    rest = {m: sprung(m, 1.0, 1.0, modes) for m in ARMS}
    held = {m: sprung(m, wrench.W_STILL / wrench.W_POSTURE, 1.0, modes) for m in ARMS}
    return [Phase('contact', 'carpal-reach', lift, lift, arms(on + over), rest, None, None),
            Phase('contact', 'carpal-seek', onto, past, arms(on - figure.FIST_R), rest, None, None, weighs=pan),
            Phase('contact', p['patch-id'], PRESS_MS, PRESS_MS, arms(on), held, None, ('palmar',), weighs=pan)]
