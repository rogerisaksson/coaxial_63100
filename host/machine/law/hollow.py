"""The hollow of the robot's back: whole as it stands still, gone as it moves, sits, lies or is borne.

    hollow.laid(g)               # its stance's frame and joints, and how far off them a straight back's are (`sprung.laid`)
    hollow.kept(g, out, told)    # a pass: its frame and its posture's joints, as hollow as its text has it
    rad = hollow.knee(fr)        # its knees' rest as a straight back's, what its texts are laid for (the manifest's)

A seat, a bed and a floor are laid out for a straight back (`figure.stand(0.0)`): sat down with its stance's hollow, the
robot's fists never met the seat and it fell. The walk is a straight back's too: a trunk leant 8 degrees back took its double
support from 39 ms to 23, 4 degrees left a tuner's table no pass to be laid in, and 2 felled three hops in a row. The told
height, pitch and rhythm move smoothly, so the hollow does.

The frame goes with the posture, whole (FRAMED). With the pitch gone alone, the knees' bend - laid off the frame's knee, the
stance's 2 degrees, and added to a posture's knee gone to the walk's 6 - folded them 4 degrees too deep: a crouch asked 0.60
stood at 0.68, a walk asked 0.25 strode at 0.34, and the walk's leap and the stop before a chair fell.
"""
import math

from machine.body import figure
from machine.law import latent, modal
from machine.texts import ortho

#: The hollow is whole up to the first and gone past the second: of its height's unit its legs are told folded - a walk's
#: 0.1, a hop's crouch 0.6, a seat's 1.6 -, of the lean its trunk is told, rad, of its weight a seat or a bed bears, and of
#: its rhythm's gain - a walk's 1.
FOLDED, LEANT_RAD, BORNE, PACED = (0.15, 0.5), (0.5, 1.0), (0.0, 0.1), (0.0, 0.5)
_AXIAL, _PITCH = latent.REF.start + modal.AXIAL, latent.REF.start + modal.PITCH
#: Where a frame holds what a stance lays (`statics.frame`): its pelvis's and its trunk's pitch, its knees' rest, its legs'
#: reach, its arms' hang.
FRAMED = [*range(modal.PITCH0.start, modal.PITCH0.stop), modal.KNEE, modal.REACH0, *range(modal.ARM0.start, modal.ARM0.stop)]


def straightened(fr):
    """How far off the stance's frame `fr` a straight back's is, at FRAMED: its pitch none; its knees' rest and its arms' hang
    the joints' own, rad; its legs' reach as much shorter as its knees are bent more, m."""
    whole, straight = figure.stand(), figure.stand(0.0)
    stood, flat = math.radians(whole['left_knee']), math.radians(straight['left_knee'])
    left = math.radians(straight['left_shoulder'] - whole['left_shoulder'])
    right = math.radians(straight['right_shoulder'] - whole['right_shoulder'])
    pelvis, trunk = (0.0 - float(pitch) for pitch in fr[modal.PITCH0])
    return pelvis, trunk, flat - stood, figure.pelvis_at(flat) - figure.pelvis_at(stood), left, right


def knee(fr):
    """The knees' rest of the stance's frame `fr` as a straight back's, rad: what the robot's texts fold its seats and
    its beds from (the manifest's `knee`)."""
    return float(fr[modal.KNEE]) + math.radians(figure.stand(0.0)['left_knee'] - figure.stand()['left_knee'])


def laid(g):
    """What the stance's hollow is of the robot's own: its frame at FRAMED and how far off that a straight back's is
    (`straightened`), and each joint it bends, (its place in the posture, how it stands, how far that is off a straight
    back's), rad; none of a build that has none."""
    whole, straight = figure.stand(), figure.stand(0.0)
    bent = [(int(k), float(g['posture'][k]), math.radians(whole[name] - straight[name]))
            for k, name in enumerate(figure.JOINTS[j] for j in g['joints']) if whole[name] != straight[name]]
    stood, by = g['fr'][FRAMED], 0.0 * g['fr'][FRAMED]
    by[:] = straightened(g['fr'])
    g['hollow'] = (stood, by, tuple(bent)) if bent else None


def _past(x, span):
    """How far `x` is through `span`, 0 to 1, smoothly."""
    u = min(1.0, max(0.0, (x - span[0]) / (span[1] - span[0])))
    return u * u * (3.0 - 2.0 * u)


def gone(axial, pitch, borne, paced=0.0):
    """How much of the hollow is gone, 0 to 1, told `axial` of its height's unit down and `pitch` rad on, `borne` of its
    weight on a seat or a bed, its rhythm's gain `paced`: the most that one of them takes."""
    return max(_past(axial, FOLDED), _past(abs(pitch), LEANT_RAD), _past(borne, BORNE), _past(paced, PACED))


def kept(g, out, told):
    """The robot's frame (FRAMED) and its posture's joints laid as hollow as its latent `out` has its height and its pitch,
    and `told` what bears it."""
    if g['hollow'] is None:
        return
    stood, by, bent = g['hollow']
    off = gone(float(out[_AXIAL]), modal.PITCH_RAD * float(out[_PITCH]), sum(told[ortho.FURNITURE].tolist()),
               float(g['st'][latent.NOW][latent.GAIN]))
    g['fr'][FRAMED] = stood + off * by
    posture = g['posture']
    for k, was, turn in bent:
        posture[k] = was - off * turn
