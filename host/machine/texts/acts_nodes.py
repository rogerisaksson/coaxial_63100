"""The suite's nodes as the robot's modes, its envelopes' and buses' words, and the phase an act makes.

    acts_nodes.NODES[':tibiofemoral']                     # the modes a node's stiffness or gate moves
    acts_nodes.sprung('mode_arm_reach', 1.0, 1.0, modes)  # (stiffness, damping) at that share of the robot's rest's
    acts_nodes.weighs(((':ischial-bilateral', 1.0),))     # each manifold's weight of a pan

What `machine.texts.acts` and its hands' seek (`acts_hands`) share.
"""
import collections
import math

from machine.texts import ortho

#: The robot's modes by the suite's nodes: what a node's stiffness or gate moves; its head has none.
NODES = {':calcaneus': ('mode_foot_rock',), ':talocrural': ('mode_foot_rock',),
         ':tibiofemoral': ('mode_axial_compression', 'mode_limb_lift'),
         ':coxofemoral': ('mode_sagittal_shift', 'mode_lateral_shift', 'mode_stance_width', 'mode_pelvis_list',
                          'mode_pelvis_turn', 'mode_sagittal_drive'),
         ':l4-l5-lumbar': ('mode_pitch_attitude',), ':c7-t12-thoracic': ('mode_pitch_attitude',),
         ':glenohumeral': ('mode_arm_swing',), ':c1-c2-atlas': (), ':craniofacial': ()}
#: The robot's legs' nodes: a furniture's post-contact gain moves these.
LEGS = (':calcaneus', ':talocrural', ':tibiofemoral', ':coxofemoral')
#: The robot's centre of mass in its sagittal unit off where it stands, its ankles under its hips
#: (`figure.stand`, `seated.com`): over its heels' back edge, over its soles. Sat on a seat at the robot's
#: heels its hips are 0.27 m behind its ankles, its knees over its toes (its ankle 0.3 rad): at its heels'
#: edge its trunk is 40 deg forward, over its ankles 69 (its manifest's masses: legs 11.9 kg, pelvis 4.7,
#: trunk 14.6 kg 0.40 m up); the suite's eccentric hand-over, 0.68 rad, puts it at its heels' edge. An
#: envelope by its mode: its stage, where the robot's centre of mass goes.
ENVELOPES = {':eccentric-feathered-zero': 'descent', ':eccentric-damping': 'descent', ':eccentric-arc-glide': 'descent',
             ':momentum-preload': 'preload', ':concentric-drive': 'drive'}
#: A cross-fade onto these buses is the robot's soles taking it again: its ZMP engaged, no furniture's gain.
PLANTAR = (':plantar-bilateral',)
#: A phase of the robot's text: its stage, what it does, ms, blend ms, {mode: target}, {mode: (stiffness,
#: damping)}, ZMP or None, the event it waits for or None, whether it latches the robot where it is, its
#: blend's shape (`ortho.SHAPES`), what bears the robot panned (`ortho.MANIFOLDS`), its slide over it m/s, the
#: speed it may meet what it waits for at, m/s.
Phase = collections.namedtuple('Phase', 'stage what ms blend targets springs zmp waits latch shape weighs slide met',
                               defaults=(False, 'linear', None, None, None))
#: A support bus's contact manifold (`ortho.MANIFOLDS`).
BUSES = {':plantar-bilateral': 0, ':ischial-bilateral': 1, ':trochanter-lateral': 2, ':scapular-dorsal': 3,
         ':occipital': 3, ':palmar-carpal-bilateral': 4, ':palmar-carpal-l': 4, ':palmar-carpal-r': 4,
         ':olecranon-l': 4, ':olecranon-r': 4}
#: A limb prop on one side (the kernel's frames, `splice-auxiliary-manifold`'s one-sided columns): the side's arm
#: (0 the robot's left), its fist kept on what bears it (`seated.kept`) as its forearm comes down onto it.
SIDES = {':palmar-carpal-l': 0, ':olecranon-l': 0, ':palmar-carpal-r': 1, ':olecranon-r': 1}
#: The modes that set the robot's arms.
ARMS = ('mode_arm_reach', 'mode_arm_fold')


def weighs(pan):
    """Each manifold's weight of a pan ((bus weight) ..), None unsaid."""
    return None if pan is None else tuple(sum(w for bus, w in pan if BUSES[bus] == k) for k in range(len(ortho.MANIFOLDS)))


def propped(pan):
    """The side of a pan's one-sided limb prop that bears (`SIDES`), None where none does."""
    return next((SIDES[bus] for bus, w in (pan or ()) if bus in SIDES and w > 0.0), None)


def sprung(mode, gain, zeta, modes):
    """(stiffness, damping) of `mode` at `gain` of the robot's rest stiffness, its damping ratio `zeta` times
    its rest's: damping as the root of the stiffness."""
    _unit, k, d, _mass = modes[mode]
    return k * gain, d * zeta * math.sqrt(gain)
