"""The hand's soft parts as CAD solids, mm: pads with a handlebar grip's blocks, bands over the joints.

    finger()                         # {name: Part}: a finger's three pads and two bands, in its lane's own axes
    palm(), thumb()                  # the palm's pad and the thumb's, across the whole hand
    STOOD                            # {a soft part's name: which way is up on its bed}

Soft urethane, printed with little infill so that a pad sinks in under what is held (`machine.body.hand`). A pad is slid on its rails from the side, and the
next finger's keeps it there; its blocks lie on the bed as it is printed. A band pulls its joint straight again: a strip whose thick ends lie in grooves.
"""
import math

from machine.body import hand_form as form
from tools.render import hand_finger as hf, hand_palm, hand_shapes as hs
from tools.render.cad_shapes import MM, block, mm

#: A block's pitch, its groove's breadth and depth, mm; a pad's long edges' round and its upright ones'.
BLOCK, GROOVE, DEEP, EDGE, CORNER = 3.5, 0.9, 1.3, 2.6, 4.0
#: The fingers' pads: half their breadth; each its near and its far end and its face, (off the knuckle, off it, out of the axles' plane), mm.
HALF, FIRST, SECOND, LAST = mm(form.PAD_HALF_M), *(mm(row) for row in form.PADS_M)
#: The tip's: how far back over the sides it goes, the rounds of its end, its room round the print, mm.
TIP_LOW, TIP_ROUND, TIP_ROOM = -3.0, 5.0, 0.05
#: The tip's grooves: the first off the last joint, how far apart, how many; how finely a band is laid round a roof, deg.
TIP_GROOVES, BENDS = (9.2, 3.0, 4), 8
#: What is up as each is printed: a pad lies on its face, the thumb's as aslant as its fin; a band stands on its edge.
STOOD = {'pad 1': hf.FACE_DOWN, 'pad 2': hf.FACE_DOWN, 'tip pad': hf.ON_END, 'middle band': hf.UP, 'last band': hf.UP, 'palm pad': hf.FACE_DOWN,
         'thumb pad': (0.0, math.cos(math.radians(form.THUMB_LEAN_DEG)), math.sin(math.radians(form.THUMB_LEAN_DEG)))}


def _blocked(body, x, y, top):
    """`body` with grooves across and along it, its blocks as even as its measures let them."""
    for low, high, laid in ((*y, lambda a, b: block((x[0] - hf.PAST, x[1] + hf.PAST), (a, b), (top - DEEP, top + hf.PAST))),
                            (*x, lambda a, b: block((a, b), (y[0] - hf.PAST, y[1] + hf.PAST), (top - DEEP, top + hf.PAST)))):
        count = max(2, round((high - low) / BLOCK))
        for k in range(1, count):
            at = low + (high - low) * k / count
            body = body.cut(laid(at - 0.5 * GROOVE, at + 0.5 * GROOVE))
    return body


def _pad(y, foot, top, rails):
    """A finger's pad from y[0] to y[1] on the face `foot`, its own face `top`."""
    middle = mm(form.PADDED_M)
    x = (middle - HALF, middle + HALF)
    body = block(x, y, (foot, top)).edges('|Y and >Z').fillet(EDGE)
    return hs.less(_blocked(body, x, y, top), *(hs.slot(hf.WHOLE, (at, foot)) for at in rails))


def _tip():
    """The fingertip's: a cap round its end."""
    middle, e = mm(form.PADDED_M), hf.JOINTS['last'][0]
    body = block((middle - HALF, middle + HALF), (LAST[1], LAST[0]), (TIP_LOW, LAST[2])).edges('|X and <Y and >Z').fillet(TIP_ROUND).edges('|Y and >Z').fillet(EDGE)
    body = hs.less(body, hf.tip_outline((hf.LEFT - TIP_ROOM, hf.RIGHT + TIP_ROOM), TIP_ROOM), block((hf.LEFT - TIP_ROOM, hf.RIGHT + TIP_ROOM), (hf.END, e), (-hf.FAR, 0.0)), hf.folded('last', -1.0),
                   *(hs.slot(hf.WHOLE, (at, hf.tip_face(at))) for at in hf.RAILS[3]))
    start, apart, count = TIP_GROOVES
    for k in range(count):
        at = e - start - k * apart
        body = body.cut(block(hf.WHOLE, (at - 0.5 * GROOVE, at + 0.5 * GROOVE), (LAST[2] - DEEP, hf.FAR)))
    return body


def _band(joint):
    """A band over a joint's back: two round ends in their grooves, a strip from the one's mouth over the roof to the other's."""
    (y0, z0), (y1, z1) = (hf.band_at(joint, k) for k in (0, 1))
    thick, half, x = hf.BAND_THICK[joint], 0.5 * hf.BAND_THICK[joint], (hf.BAND[0] + hf.AIR, hf.BAND[1] - hf.AIR)
    out0, out1 = (z - hf.GROOVED - hf.BESIDE for z in (z0, z1))                 # known(a groove lies GROOVED under its back)
    y, r = hf.JOINTS[joint][0], hf.roof(joint)[1] + 2.0 * hf.BESIDE
    laid = [(y + r * math.cos(a), -r * math.sin(a) / math.cos(math.radians(BENDS))) for a in (math.radians(deg) for deg in range(90, 90 + 4 * BENDS, BENDS))]     # known(a circle's tangents)
    under = [(y0 + half, z0), (y0 - half, z0), (y0 - half, out0), *laid, (y1 + half, out1), (y1 + half, z1), (y1 - half, z1)]
    over = [(y1 - half, out1 - thick), *((at, z - thick) for at, z in reversed(laid)), (y0 + half, out0 - thick)]
    return hs.more(hs.stood(x, under + over), *(hs.bar(x, hf.BAND_END, at) for at in ((y0, z0), (y1, z1))))


def finger():
    """{name: Part} of a finger's soft parts."""
    first = hs.less(_pad((FIRST[1], FIRST[0]), hf.DEEP[0], FIRST[2], hf.RAILS[1]), hf.folded('middle', 1.0))
    second = hs.less(_pad((SECOND[1], SECOND[0]), hf.DEEP[1], SECOND[2], hf.RAILS[2]), hf.folded('middle', -1.0), hf.folded('last', 1.0))
    return {'pad 1': hs.Part(first, hs.SOFT), 'pad 2': hs.Part(second, hs.SOFT), 'tip pad': hs.Part(_tip(), hs.SOFT), **{'%s band' % joint: hs.Part(_band(joint), hs.SOFT) for joint in hf.JOINTS}}


def palm():
    """The palm's pad, on the rails across all four lanes."""
    half, (y0, y1), foot = hand_palm.HALF - hf.PAST, hand_palm.PADDED, mm(form.FACE_OUT_M)
    top, x = foot + mm(form.PAD_M), (-half, half)
    body = block(x, (y0, y1), (foot, top)).edges('|Z').fillet(CORNER)
    return hs.Part(hs.less(_blocked(body, x, (y0, y1), top), *(hs.slot(hf.WHOLE, (at, foot)) for at in hand_palm.RAILS)), hs.SOFT)


def thumb():
    """The thumb's pad, on the fin's side that looks to the fingers."""
    half, (z0, z1), thick = 0.5 * mm(form.THUMB_WIDE_M) - 0.5 * GROOVE, hand_palm.THUMB_PADDED, mm(form.THUMB_PAD_M)
    body = _blocked(block((-half, half), (z0, z1), (0.0, thick)).edges('|Z').fillet(CORNER), (-half, half), (z0, z1), thick)
    body = hs.less(body, *(hs.slot(hf.WHOLE, (at, 0.0)) for at in hand_palm.THUMB_RAILS))
    return hs.Part(hand_palm.leant(body), hs.SOFT)


def pull(joint, turn, modulus):
    """What a band pulls its joint straight with, N m, folded by `turn`, rad: its urethane of `modulus`, Pa, drawn out as far as its back has come round."""
    (y0, _z0), (y1, _z1) = (hf.band_at(joint, k) for k in (0, 1))
    thick, wide, free = hf.BAND_THICK[joint] / MM, (hf.BAND[1] - hf.BAND[0] - 2.0 * hf.AIR) / MM, (y0 - y1) / MM
    arm = hf.roof(joint)[1] / MM + 0.5 * thick
    return modulus * wide * thick * arm * turn / free * arm
