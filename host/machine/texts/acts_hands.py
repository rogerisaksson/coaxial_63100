"""The robot's fists sought onto a seat over its shins: lifted, set down, held where they bear.

    phases = acts_hands.sought(params, released, at, modes, body)     # `acts.ACTS['seek-auxiliary-manifold']`
    targets = acts_hands.over_seat(trunk, modes)                      # the arm modes a fist's height over the seat
"""
import math

from machine.body import drives, figure
from machine.errors import MachineError
from machine.law import impedance
from machine.moves import seated
from machine.stack import wrench
from machine.texts import kernel, ortho
from machine.texts.acts_nodes import ARMS, Phase, sprung

#: The robot's hands' frames a seat's manifold bears on (`sought`), its carpal heels.
CARPAL = (':carpal-heel-l', ':carpal-heel-r')
#: The kernel's seek of the robot's arms down onto what its hands find (`specialize-with-tactile-arm-sweep`),
#: m/s.
SEEK_M_S = -kernel.node('specialize-with-tactile-arm-sweep', 'appendage-admittance')['seek-velocity-mps'][2]
#: What the robot's shoulder and elbow drives give at most, N m (`drives.peak`).
PEAKS = (drives.peak('left_shoulder'), drives.peak('left_elbow'))
#: The fists' springs' blend to what a pressing contact's point is held at, ms, the hands down on the seat already.
PRESS_MS = 20


def over_seat(trunk, modes):
    """The arm modes setting the robot's fists a fist's height over the seat (`sought`)."""
    deg = dict(figure.stand(), spine=math.degrees(trunk))
    ahead = figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_upper_arm'][0][2] - 0.10
    shoulder, elbow = seated.fisted(seated.ON + 2.0 * figure.FIST_R, ahead, trunk)
    return {'mode_arm_reach': shoulder / modes['mode_arm_reach'][0],
            'mode_arm_fold': (elbow - math.radians(deg['left_elbow'])) / modes['mode_arm_fold'][0]}


def _borne(share, at, levers, body):
    """Refused by name where the robot's fists cannot bear `share` of it on the seat: its legs reaching no floor from it, or
    the push past an arm drive's peak on its lever, m."""
    torques = tuple(0.5 * share * body['weight'] * lever for lever in levers)
    faults = [why for why, bad in (
        ('the robot\'s legs reach no floor from its hips on a seat %.2f m up' % at['seat'], not seated.reaches(at['seat'])),
        ('the robot\'s fists bearing %.2f of its ask its shoulder %.1f, its elbow %.1f N m past their peak %.1f, %.1f'
         % ((share,) + torques + PEAKS), any(t > k for t, k in zip(torques, PEAKS)))) if bad]
    if faults:
        raise MachineError('refused: %s' % '; '.join(faults))


def sought(p, then, at, modes, body):
    """A seek onto an auxiliary manifold: the kernel's carpal seat boost (its `splice-auxiliary-manifold` on
    the robot's carpal heels) on a seat over its shins (`seated.POPLITEAL`), reached by its arm sweep's seek
    (`drive-appendage-admittance`): its fists lifted a fist's height over it under its shoulders, sought onto it
    (`seated.ON`, pressed by `seated.kept`) at the kernel's seek (SEEK_M_S), told the weight law's share
    as they come down - what bore the robot the rest as it was split -, held where they bear once each does
    (`ortho.PALMED`). On the lodge's 0.47 m chair both bore, 9.7 cm onto it, 1 mm off the robot's model: swung
    back from its descent's counterweight one met the seat's front face 3 cm under its top, and told nothing
    as they came down the wait for them never ended. A seat under the robot's shins, or leaving its fists no
    room where it sits (`furniture.seen`; landed 0.151 m aside, a fist met none and the wait never ended):
    none. Refused by name where the robot cannot: its legs reaching no floor from it (`seated.reaches`), or
    their push past its arm drives' peak (PEAKS)."""
    if tuple(p['anatomical-frames']) != CARPAL or p['weight-law'].name != 'wrench-proportional':
        raise MachineError('refused: a manifold on %s, %s; the robot\'s hands bear on %s by a wrench-proportional share'
                           % (' '.join(p['anatomical-frames']), p['weight-law'].name, ' '.join(CARPAL)))
    if at['seat'] is None or at['seat'] <= seated.POPLITEAL:
        return []
    share, trunk = p['weight-law'].args['max-share'], at.get('trunk', 0.0)
    pressed = impedance.PROP_ON * body['weight'] / modes['mode_axial_compression'][1]
    _s, _e, aside, levers = seated.placed(seated.ON - pressed, trunk)
    if at['across'] is not None and 0.5 * at['across'] - abs(at['aside']) - aside < 0.0 and seated.reaches(at['seat']):
        return []
    _borne(share, at, levers, body)
    deg = dict(figure.stand(), spine=math.degrees(trunk))
    ahead = figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_upper_arm'][0][2] - 0.10
    on, over = seated.ON, 2.0 * figure.FIST_R
    reach = max(math.dist(figure.fist(dict(deg, left_shoulder=math.degrees(s)))[1:], (on + over, ahead))
                for s in (at.get('swung', 0.0), -at.get('swung', 0.0)))
    lift, down = 1e3 * reach / SEEK_M_S, 1e3 * over / SEEK_M_S

    def arms(up):
        shoulder, elbow = seated.fisted(up, ahead, trunk)
        return {'mode_arm_swing': 0.0, 'mode_arm_reach': shoulder / modes['mode_arm_reach'][0],
                'mode_arm_fold': (elbow - math.radians(deg['left_elbow'])) / modes['mode_arm_fold'][0]}
    pan = tuple(share if k == ortho.PALMAR else w * (1.0 - share) for k, w in enumerate(at['weighs']))
    at['palmed'] = share
    rest = {m: sprung(m, 1.0, 1.0, modes) for m in ARMS}
    held = {m: sprung(m, wrench.W_STILL / wrench.W_POSTURE, 1.0, modes) for m in ARMS}
    return [Phase('contact', 'carpal-reach', lift, lift, arms(on + over), rest, None, None),
            Phase('contact', 'carpal-seek', down, down, arms(on), rest, None, None, weighs=pan),
            Phase('contact', p['patch-id'], PRESS_MS, PRESS_MS, {}, held, None, ('palmar',), weighs=pan)]
