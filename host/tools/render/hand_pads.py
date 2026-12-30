"""The hand's soft parts as CAD solids, mm: pads with a handlebar grip's blocks, bands over the joints.

    first(digit), second(), tip(digit)       # {name: Part}: a phalanx's pad and its band, in the digit's own axes
    palm(), metacarpal()                     # the palm's pad, in the hand's axes, and the thumb's metacarpal's, in its lane's
    STOOD                                    # {a soft part's name: which way is up on its bed}

Soft urethane, printed with little infill so that a pad sinks in under what is held (`machine.body.hand`). A pad is slid on its rails from the side, and the
next finger's keeps it there; its blocks lie on the bed as it is printed. A band pulls its joint straight again: a strip whose thick ends lie in grooves.
"""
import math

from machine.body import hand_form as form
from tools.render import hand_finger as hf, hand_palm, hand_shapes as hs
from tools.render.cad_shapes import MM, block, mm

#: A block's pitch, its groove's breadth and depth, mm; a pad's long edges' round and its upright ones'.
BLOCK, GROOVE, DEEP, EDGE, CORNER = 3.5, 0.9, 1.3, 2.6, 4.0
#: Half a digit's pad's breadth, mm.
HALF = mm(form.PAD_HALF_M)
#: The tip's: how far back over the sides it goes, the rounds of its end, its room round the print, mm.
TIP_LOW, TIP_ROUND, TIP_ROOM = -3.0, 5.0, 0.05
#: The tip's grooves: the first off the last joint, how far apart, how far off the pad's end the last may be, mm; how finely a band is laid round a roof, deg.
TIP_GROOVES, BENDS = (9.2, 3.0, 1.5), 8
#: The metacarpal's pad's rails, off the thumb's middle joint, mm.
METACARPAL_RAILS = (17.6, 24.2)
#: What is up as each is printed: a pad lies on its face; a band stands on its edge.
STOOD = {'pad 1': hf.FACE_DOWN, 'pad 2': hf.FACE_DOWN, 'tip pad': hf.ON_END, 'middle band': hf.UP, 'last band': hf.UP, 'palm pad': hf.FACE_DOWN, 'metacarpal pad': hf.FACE_DOWN}


def _blocked(body, x, y, top):
    """`body` with grooves across and along it, its blocks as even as its measures let them."""
    for low, high, laid in ((*y, lambda a, b: block((x[0] - hf.PAST, x[1] + hf.PAST), (a, b), (top - DEEP, top + hf.PAST))),
                            (*x, lambda a, b: block((a, b), (y[0] - hf.PAST, y[1] + hf.PAST), (top - DEEP, top + hf.PAST)))):
        count = max(2, round((high - low) / BLOCK))
        for k in range(1, count):
            at = low + (high - low) * k / count
            body = body.cut(laid(at - 0.5 * GROOVE, at + 0.5 * GROOVE))
    return body


def _pad(middle, y, foot, top, rails):
    """A digit's pad from y[0] to y[1] on the face `foot`, its own face `top`, its middle across at `middle`."""
    x = (middle - HALF, middle + HALF)
    body = block(x, y, (foot, top)).edges('|Y and >Z').fillet(EDGE)
    return hs.less(_blocked(body, x, y, top), *(hs.slot(hf.WHOLE, (at, foot)) for at in rails))


def _tip(digit):
    """A fingertip's: a cap round its end."""
    middle, (begins, ends, face) = mm(form.PADDED_M), mm(form.pads(digit)[-1])
    body = block((middle - HALF, middle + HALF), (ends, begins), (TIP_LOW, face)).edges('|X and <Y and >Z').fillet(TIP_ROUND).edges('|Y and >Z').fillet(EDGE)
    wide = (hf.LEFT - TIP_ROOM, hf.RIGHT + TIP_ROOM)
    body = hs.less(body, hf.tip_outline(digit, wide, TIP_ROOM), block(wide, (hf.ENDS[digit], 0.0), (-hf.FAR, 0.0)), hf.folded('last', -1.0),
                   *(hs.slot(hf.WHOLE, (at, hf.tip_face(at, digit))) for at in hf.TIP_RAILS[digit]))
    first, apart, short = TIP_GROOVES
    for k in range(1 + int((-ends - short - first) / apart)):
        at = -first - k * apart
        body = body.cut(block(hf.WHOLE, (at - 0.5 * GROOVE, at + 0.5 * GROOVE), (face - DEEP, hf.FAR)))
    return body


def _band(joint, digit='middle'):
    """A band over a joint's back: two round ends in their grooves, a strip from the one's mouth over the roof to the other's."""
    (y0, z0), (y1, z1) = (hf.band_at(joint, k, digit) for k in (0, 1))
    thick, half, x = hf.BAND_THICK[joint], 0.5 * hf.BAND_THICK[joint], (hf.BAND[0] + hf.AIR, hf.BAND[1] - hf.AIR)
    out0, out1 = (z - hf.GROOVED - hf.BESIDE for z in (z0, z1))                 # known(a groove lies GROOVED under its back)
    y, r = hf.JOINTS[joint][0], hf.roof(joint)[1] + 2.0 * hf.BESIDE
    laid = [(y + r * math.cos(a), -r * math.sin(a) / math.cos(math.radians(BENDS))) for a in (math.radians(deg) for deg in range(90, 90 + 4 * BENDS, BENDS))]     # known(a circle's tangents)
    under = [(y0 + half, z0), (y0 - half, z0), (y0 - half, out0), *laid, (y1 + half, out1), (y1 + half, z1), (y1 - half, z1)]
    over = [(y1 - half, out1 - thick), *((at, z - thick) for at, z in reversed(laid)), (y0 + half, out0 - thick)]
    return hs.more(hs.stood(x, under + over), *(hs.bar(x, hf.BAND_END, at) for at in ((y0, z0), (y1, z1))))


def _soft(solid):
    return hs.Part(solid, hs.SOFT)


def _on_bone(digit, n, joint, rails):
    """The pad on a digit's `n`th bone off the hub, whose far joint is `joint`: off the last joint, cut where the next one folds in."""
    begins, ends, face = mm(form.pads(digit)[n])
    y, deep = hf.HUBS[digit][0] - sum(mm(form.lengths(digit)[:n])), hf.DEEP[joint]
    return hs.less(_pad(mm(form.PADDED_M), (y + ends, y + begins), deep, face, rails), hf.folded(joint, 1.0))


def first(digit):
    """{name: Part} of the soft parts of a digit's first phalanx, the band over the joint ahead of it with them."""
    joint = form.joints(digit)[1]
    return {'pad 1': _soft(_on_bone(digit, 0, joint, [hf.HUBS[digit][0] + at for at in hf.RAILS[digit]])), '%s band' % joint: _soft(_band(joint, hf.banded(digit)))}


def second():
    """{name: Part} of a finger's second's."""
    return {'pad 2': _soft(hs.less(_on_bone('index', 1, 'last', hf.SECOND_RAILS), hf.folded('middle', -1.0))), 'last band': _soft(_band('last'))}


def tip(digit):
    """{name: Part} of a digit's tip's."""
    return {'tip pad': _soft(_tip(digit))}


def palm():
    """The palm's pad, on the rails across all four lanes."""
    half, (y0, y1), foot = hand_palm.HALF - hf.PAST, hand_palm.PADDED, mm(form.FACE_OUT_M)
    top, x = foot + mm(form.PAD_M), (-half, half)
    body = block(x, (y0, y1), (foot, top)).edges('|Z').fillet(CORNER)
    return _soft(hs.less(_blocked(body, x, (y0, y1), top), *(hs.slot(hf.WHOLE, (at, foot)) for at in hand_palm.RAILS)))


def metacarpal():
    """The thumb's metacarpal's, on its box's face."""
    begins, ends, face = mm(form.METACARPAL_PAD_M)
    return _soft(_pad(mm(form.THUMB_LANE_M + form.PADDED_M), (begins, ends), face - mm(form.THUMB_PAD_M), face, METACARPAL_RAILS))


def pull(joint, turn, modulus):
    """What a band pulls its joint straight with, N m, folded by `turn`, rad: its urethane of `modulus`, Pa, drawn out as far as its back has come round."""
    (y0, _z0), (y1, _z1) = (hf.band_at(joint, k) for k in (0, 1))
    thick, wide, free = hf.BAND_THICK[joint] / MM, (hf.BAND[1] - hf.BAND[0] - 2.0 * hf.AIR) / MM, (y0 - y1) / MM
    arm = hf.roof(joint)[1] / MM + 0.5 * thick
    return modulus * wide * thick * arm * turn / free * arm
