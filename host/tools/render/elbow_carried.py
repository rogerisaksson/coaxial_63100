"""The elbow carried: its drive on the forearm's oblique hinge, the upper arm's seat on a wedge.

The figure carries the forearm CARRY_DEG about the arm's fore-and-aft axis at the elbow before its hinge
(`figure.frames`): the hinge lies oblique on the upper arm, as an elbow's does, and bent a right angle the carrying
angle is gone. The sketch (`elbow_mount`) draws the mount square, both tubes in one line. Here that sketch is laid as
the built robot wears it: its stack, its stator and its rotor on the hinge's axis, the forearm's tube straight in the
rotor's socket down to the wrist; the upper arm's seat left in the upper arm's line, lifted LIFT_M on a wedge off the
stator's plate - a tube coaxial with each socket it sits in, at every bend of the elbow.
"""
from machine.body.figure import CARRY_DEG, FOREARM
from tools.render import elbow_mount as em, knee_loads as kl, mounting as m, sockets

#: How far the upper arm's seat is lifted off the stator's plate, m: the wedge under it 7 mm thick at its thin end,
#: where the plate's outer rim turned up 4 mm past the seat's old face.
LIFT_M = 0.011


def frame():
    """(turn, shift): `elbow_mount`'s frame to the left elbow's - its gearbox's end the stack's own
    (`elbow_mount.axis`), its middle on the arm's line, its z the robot's."""
    import numpy as np
    way, mid = em.axis()
    return np.diag([way, 1.0, -1.0]), np.array([mid, 0.0, 0.0])


def line():
    """(x, z) of the arm's tubes' line in the elbow's frame, m: through the stack's middle."""
    turn, shift = frame()
    return float(shift[0] * turn[0, 0]), 0.0


def decks():
    """(where the upper arm's tube stands, where the forearm's hangs), m along each tube off the hinge: its seat's
    flange's far side - the upper one on its wedge."""
    over = em.laid()[12]
    return (over + em.ARM_SADDLE_M + em.ARM_SEAT_M + LIFT_M + em.ARM_FLANGE_M,
            -(over + em.ROTOR_AIR + em.ROTOR_M + em.ARM_SEAT_M) - em.ARM_FLANGE_M)


def _seat(face):
    """The upper arm's seat on the stator at `face` m over the hinge, as `elbow_mount.bodies` lays it at its own."""
    arm_in = em.stack()[2]
    dress, limb = em.limb_seat(face, 1.0, arm_in, -sockets.bored(arm_in, em.BORE_R), 'torx', False, kl.loads('elbow'),
                               flange_m=em.ARM_FLANGE_M, spigot_share=em.ARM_SPIGOT_SHARE)
    return dress + limb


def forearm():
    """The forearm's tube in the forearm's frame: straight in the rotor's socket from its deck down to the wrist,
    and its sleeve there. known(form: the wrist's end and the sleeve, m)"""
    r = em.stack()[3]
    return (m.prism(m.circle(r, em.TUBE_N, line()), -FOREARM + 0.004, decks()[1], em.CARBON)
            + m.prism(m.circle(r + 0.0022, em.TUBE_N, line()), -FOREARM + 0.002, -FOREARM + 0.014, em.CARBON))


def links():
    """{'drive', 'stator', 'rotor', 'forearm': [(triangle, colour)]} of the left elbow: the drive's stack and the
    stator turned onto the hinge in the upper arm's frame at the elbow, the upper arm's seat and its lead straight
    over them on the wedge; the rotor with the forearm's lead, and the forearm's tube, in the forearm's frame."""
    import numpy as np
    from coaxial.graphics.shapes import turn_about
    from tools.render import primitives, tees
    turn, shift = frame()
    carry = np.asarray(turn_about('z', CARRY_DEG), float).T      # a row on the hinge to the upper arm's

    def placed(tris):
        return [(((t + shift) @ turn)[::int(np.linalg.det(turn))], c) for t, c in tris]
    whole, cables, still, turning = em.bodies(flex=0.0)
    leads = [tc for tc in cables if tc[1] not in (tees.HOSE, tees.HOSE_DEEP)]         # its hose hung: `hosed`
    face = em.laid()[12] + em.ARM_SADDLE_M + em.ARM_SEAT_M
    seat = _seat(face)
    if len(seat) > len(still) or not all(np.array_equal(a[0], b[0]) for a, b in zip(still[-len(seat):], seat)):
        raise ValueError("the elbow's still side no longer ends on the upper arm's seat")
    stack = [(t @ carry, c) for t, c in placed(still[:-len(seat)])]
    oval = em.oval(em.flanged(em.stack()[2], kl.loads('elbow'))[2])
    low, high = ((np.c_[oval[:, 0], np.full(len(oval), y), oval[:, 1]] + shift) @ turn for y in (face, face + LIFT_M))
    wedge = [(t, em.FRAME) for t in primitives.lofted([low @ carry, high])]
    electric, half = (em.SERVO, em.GEAR, em.BOARD), len(leads) // 2
    return {'drive': [tc for tc in stack if tc[1] in electric],
            'stator': [tc for tc in stack if tc[1] not in electric] + wedge + placed(_seat(face + LIFT_M) + leads[:half]),
            'rotor': placed(whole[len(still):len(whole) - len(turning)] + turning + leads[half:]),
            'forearm': forearm()}
