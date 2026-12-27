"""The hollow of the robot's back: whole as it stands still, gone as it moves, sits, lies or is borne.

    hollow.laid(g)               # its stance's pitch and joints, off a straight back's (`sprung.laid`)
    hollow.kept(g, out, told)    # a pass: its frame's pitch and its posture's joints, as hollow as its text has it

A seat, a bed and a floor are laid out for a straight back (`figure.stand(0.0)`): sat down with its stance's hollow, the
robot's fists never met the seat and it fell. The walk is a straight back's too: a trunk leant 8 degrees back took its double
support from 39 ms to 23, 4 degrees left a tuner's table no pass to be laid in, and 2 felled three hops in a row. The told
height, pitch and rhythm move smoothly, so the hollow does.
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
_PELVIS, _TRUNK = modal.PITCH0.start, modal.PITCH0.start + 1


def laid(g):
    """What the stance's hollow is of the robot's own: its pelvis's and its trunk's pitch, rad, and each joint it bends,
    (its place in the posture, how it stands, how far that is off a straight back's), rad; none of a build that has none."""
    whole, straight = figure.stand(), figure.stand(0.0)
    bent = [(int(k), float(g['posture'][k]), math.radians(whole[name] - straight[name]))
            for k, name in enumerate(figure.JOINTS[j] for j in g['joints']) if whole[name] != straight[name]]
    g['hollow'] = (float(g['fr'][_PELVIS]), float(g['fr'][_TRUNK]), tuple(bent)) if bent else None


def _past(x, span):
    """How far `x` is through `span`, 0 to 1, smoothly."""
    u = min(1.0, max(0.0, (x - span[0]) / (span[1] - span[0])))
    return u * u * (3.0 - 2.0 * u)


def gone(axial, pitch, borne, paced=0.0):
    """How much of the hollow is gone, 0 to 1, told `axial` of its height's unit down and `pitch` rad on, `borne` of its
    weight on a seat or a bed, its rhythm's gain `paced`: the most that one of them takes."""
    return max(_past(axial, FOLDED), _past(abs(pitch), LEANT_RAD), _past(borne, BORNE), _past(paced, PACED))


def kept(g, out, told):
    """The robot's frame's pitch (`modal.PITCH0`) and its posture's joints laid as hollow as its latent `out` has its
    height and its pitch, and `told` what bears it."""
    if g['hollow'] is None:
        return
    pelvis, trunk, bent = g['hollow']
    off = gone(float(out[_AXIAL]), modal.PITCH_RAD * float(out[_PITCH]), sum(told[ortho.FURNITURE].tolist()),
               float(g['st'][latent.NOW][latent.GAIN]))
    fr, posture = g['fr'], g['posture']
    fr[_PELVIS], fr[_TRUNK] = (1.0 - off) * pelvis, (1.0 - off) * trunk
    for k, stood, by in bent:
        posture[k] = stood - off * by
