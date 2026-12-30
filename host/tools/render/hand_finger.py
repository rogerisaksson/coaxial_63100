"""A digit's phalanges as CAD solids, mm: prints that need no support round a chain of stock wheels.

    first(digit), second(), tip(digit)   # {a part's name: its Part}: the phalanx on the hub, a finger's second, the tip, in the digit's own axes
    phalanx(name)                        # which of the three a part goes with
    bent(solid, digit, n, turns)         # a solid of the nth as the digit's joints stand folded, deg
    STOOD                                # {a print's name: which way is up on its bed}

A digit's own axes: across from its drive's border, to the wrist off its last joint, out of the palm (`machine.body.hand_form`): so the five have one second
phalanx and one kind of tip, and only their first differ. The thumb has no second: its first ends in the last joint.

A finger's first phalanx is a tray - a wall, a floor to what is held and a roof - and a lid, its ears at the middle joint outside the next one's. A phalanx
that ends in the last joint is two cheeks with a floor and a roof between, its ears inside the tip's: laid on the face that looks at the wheels, no part of a
cheek hangs over its bed. The tip is one print, stood on its end: a fork, its tines the outer ears; the last wheel lies bonded in it by its boss and its far
half, its teeth the key. A joint's pin goes through all four ears and the wheel between them. The ears beside a wheel are prouder than its teeth, so are the
rims beside the hub: a glove drawn over them spans the slot and meets no tooth. The backs run on over the joints, one under the other, and stop each other
straight; the first one's shoulder meets the palm's cover so. The front is cut where a phalanx folds into the next.
"""
import math

from machine.body import hand_form as form
from tools.render import hand_drive, hand_shapes as hs, spur
from tools.render.cad_shapes import block, mm

#: A digit's outside across its lane; the room its wheels turn in, between the walls; where a finger's first phalanx is split into its lid and its tray, mm.
LEFT, RIGHT, ROOM, SPLIT = 3.4, 16.4, (8.7, 13.3), 8.8
#: How deep a boss reaches into the left wall, and where its pin's end in it begins, mm.
BOSSED = 4.9
#: Half a phalanx's depth by the joint ahead of it, the tip's at its joint and at its end, mm.
DEEP, TIP_DEEP = {'middle': 8.6, 'last': 7.8}, (7.0, 6.4)
#: The ears at a joint, those of the phalanx behind it and those of the one ahead: each across the lane from and to, its radius, mm. The inner two stand
#: beside the wheel; the tip's tines leave the last idler's pin its walls.
_MIDDLE, _LAST = mm(form.EARS_M['middle']), mm(form.EARS_M['last'])
EARS = {'middle': (((LEFT, 6.8, 6.5), (14.9, RIGHT, 6.8)), ((6.9, ROOM[0], _MIDDLE), (ROOM[1], 14.8, _MIDDLE))),
        'last': (((6.9, ROOM[0], _LAST), (ROOM[1], 14.8, _LAST)), ((LEFT, 6.8, 4.4), (14.9, RIGHT, 4.4)))}
#: The cap a phalanx carries back over its joint's wheel, under the roof before it: from and to off the axle, across the lane; the roof's thickness; the air
#: between them, mm.
CAP, CAP_WIDE, ROOF, AIR = {'middle': (7.2, 8.2), 'last': (5.1, 6.1)}, {'middle': ROOM, 'last': (8.85, 13.15)}, {'middle': 1.2, 'last': 1.4}, 0.3
#: From and to round a joint, deg off the way to the wrist: the roof's, the cap's; where the next phalanx's own back begins.
ROOFED, CAPPED, BACK_FROM = (12.0, 118.0), {'middle': (42.0, 135.0), 'last': (55.0, 135.0)}, 121.0
#: The room round a wheel's tips; round an ear beside another; a pin's play in what turns on it; what a cut stands past what it cuts, mm.
TIPS, BESIDE, PLAY, PAST = 0.35, 0.05, 0.05, 1.0
#: What a joint's two halves leave each other past the middle of the fold, mm; how far a tool reaches.
FOLD_AIR, FAR = 0.4, 40.0
#: The rims beside the hub: their radius, the left one's from and to across the lane and the right one's, how much of an outer edge is cut off, mm.
RIMMED, RIMS, RIM_CUT = mm(form.RIDGE_M), ((5.0, ROOM[0]), (ROOM[1], 14.8)), 1.5
#: The shoulder that meets the palm's cover as the digit stands straight: from and to off the hub, where along the bone it has run out, mm.
SHOULDER, RUNS_OUT = (7.0, 13.6), 18.0
#: How far off the hub the floor begins between the rims, mm: short of that a tongue of the palm's stands before the teeth.
FLOOR_FROM = 8.9
#: The screws that hold a phalanx together, M2, off its hub - the second's off the last joint - and out of the axles' plane, mm; their bore, their head's bed, a
#: nut's: across, deep.
SCREWS = {'index': ((-18.8, 6.4), (-24.5, -6.4)), 'middle': ((-18.8, 6.4), (-29.2, -6.4)), 'ring': ((-19.7, 6.4), (-26.0, -6.4)), 'little': ((-20.2, 6.4), (-17.0, -6.4)),
          'thumb': ((-16.0, 5.4), (-22.0, 5.4), (-16.0, -5.4), (-22.0, -5.4)), 'second': ((16.0, 5.2), (10.0, 5.2), (16.0, -5.2), (10.0, -5.2))}
SCREW, SCREW_BORE, HEAD, HEAD_BED, NUT, NUT_BED = 2.0, 2.4, (3.8, 2.0), (4.3, 2.2), (4.0, 1.6), (4.1, 1.7)
#: Where the pads' rails lie, off the hub; the second's and the tips' off the last joint, mm.
RAILS = {'index': (-15.5, -22.0), 'middle': (-15.5, -28.0), 'ring': (-15.5, -24.0), 'little': (-16.8,), 'thumb': (-15.5, -21.6)}
SECOND_RAILS, TIP_RAILS = (11.3,), {'index': (-9.0,), 'middle': (-11.0,), 'ring': (-11.0,), 'little': (-7.4,), 'thumb': (-11.0, -18.5)}
#: How far a joint's ears run on into their phalanx, mm; the hub's boss's bed from, and its room.
ROOTED, HUB_BED, HUB_ROOM = 2.0, 4.7, 0.3
#: The bands over the joints' backs: from and to across - a printer bridges their groove in the tip -, their ends' round; their grooves' round and mouth; how
#: deep under a back one lies, mm.
BAND, BAND_END, GROOVE, GROOVE_MOUTH, GROOVED = (6.6, 13.4), 2.2, 2.4, 1.5, 1.6
#: How thick each band is, mm: what pulls its joint straight as `machine.body.hand.OPENS` says.
BAND_THICK = {'middle': 1.35, 'last': 0.62}
#: Where a band's two ends lie, off its joint: behind it, ahead of it, mm.
BANDS = {'middle': (10.5, -15.0), 'last': (6.7, -8.5)}
#: The rims cut aslant, mm; where the first phalanx's back begins to rise to its roof, off the hub.
RIM, BACK_RISES = 0.6, -6.0
#: What is up as a print stands on its bed.
UP, DOWN, ON_END, FACE_DOWN = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)
STOOD = {'tray 1': DOWN, 'lid 1': UP, 'tip': ON_END, **{'%s %d%s' % (kind, n, side): up for n in (1, 2) for kind, side, up in (('cheek', ' left', DOWN), ('cheek', ' right', UP), ('floor', '', UP), ('roof', '', UP))}}

#: The joints ahead of the hub, and the hub of each digit, off the last joint, mm; how far each folds, deg.
JOINTS = {'middle': (mm(-form.bones('index')[1][2][-1]), 0.0), 'last': (0.0, 0.0)}
HUBS = {digit: (sum(mm(form.lengths(digit)[:-1])), 0.0) for digit in form.DIGITS}
ENDS = {digit: -mm(form.TIPS_M[digit]) for digit in form.DIGITS}
#: Everything there is across a lane, for a tool.
WHOLE = (-FAR, FAR)
#: The tip's end's round's middle off its flat, a share of its radius: a round one's walls lean 45 deg there.
FLAT = math.cos(0.25 * math.pi)


def _tips(teeth, room=TIPS):
    """The diameter a wheel of `teeth` turns in, mm."""
    return 2.0 * (mm(form.tips(teeth)) + room)


def folded(joint, way):
    """What a phalanx leaves the other to fold into: all past the middle of the fold, on its `way` (1 the wrist's side of the joint)."""
    y, slope = JOINTS[joint][0], math.tan(math.radians(0.5 * form.TURNS[joint]))
    return hs.stood(WHOLE, [(y, 0.0), (y + way * (slope * FAR + FOLD_AIR), FAR), (y - way * FAR, FAR), (y - way * FAR, 0.0)])


def _beyond(y, way):
    """All there is past `y` on `way`."""
    return block(WHOLE, tuple(sorted((y, y + way * 3.0 * FAR))), WHOLE)


def roof(joint):
    """How far off a joint's axle the roof over it goes, from and to."""
    foot = CAP[joint][1] + AIR
    return foot, foot + ROOF[joint]


def _ear(row, joint, far, way):
    """An ear on its axle, joined to its phalanx `far` on `way`; nothing of its arm in the other's fold."""
    x0, x1, r = row
    y, z = JOINTS[joint]
    return hs.more(hs.less(hs.link((x0, x1), (y, z), r, (y + way * far, z), r), folded(joint, way)), hs.bar((x0, x1), 2.0 * r, (y, z)))


def _beside(rows, joint):
    """The room round the other phalanx's ears."""
    return [hs.bar((-FAR if x0 <= LEFT else x0 - 2.0 * BESIDE, FAR if x1 >= RIGHT else x1 + 2.0 * BESIDE), 2.0 * (r + AIR), JOINTS[joint]) for x0, x1, r in rows]


def _wheeled(joint):
    """What ears are cut for their joint's wheel: the room its tips turn in, its boss's bed, its pin's bore."""
    teeth, at = form.WHEELS[joint], JOINTS[joint]
    return [hs.bar(ROOM, _tips(teeth), at), hs.bar((BOSSED, ROOM[0]), _boss(teeth), at), hs.bar(WHOLE, mm(form.PIN_M), at)]


def _behind(body, joint):
    """A phalanx's `body` at the joint ahead of it: ended there, its ears on, its roof over what comes back under it."""
    own, others = EARS[joint]
    (foot, top), at = roof(joint), JOINTS[joint]
    body = hs.less(body, _beyond(at[0], -1.0), hs.bar((own[0][0] - 2.0 * BESIDE, own[1][1] + 2.0 * BESIDE), 2.0 * foot, at), folded(joint, 1.0))
    body = hs.more(body, *(_ear(row, joint, foot + ROOTED, 1.0) for row in own), hs.arched((own[0][0], own[1][1]), at, (foot, top), ROOFED))
    filled = [hs.arched((x0, x1), at, (r - BESIDE, foot + BESIDE), ROOFED) for x0, x1, r in own if x0 > LEFT and x1 < RIGHT]
    return hs.less(hs.more(body, *filled), *_beside(others, joint), *_wheeled(joint))


def _ahead(body, joint):
    """A phalanx's `body` at the joint behind it: begun there, its ears on, its cap back over the wheel."""
    others, own = EARS[joint]
    at = JOINTS[joint]
    body = hs.less(body, _beyond(at[0], 1.0), folded(joint, -1.0), *_beside(others, joint))
    body = hs.more(body, *(_ear(row, joint, roof(joint)[0] + ROOTED, -1.0) for row in own))
    under = [hs.arched((x0, x1), at, (r, FAR), (0.0, BACK_FROM)) for x0, x1, r in own]
    return hs.more(hs.less(body, hs.arched(WHOLE, at, (CAP[joint][1], FAR), (0.0, BACK_FROM)), *under), hs.arched(CAP_WIDE[joint], at, CAP[joint], CAPPED[joint]))


def _screwed(places):
    """What a phalanx is cut for the screws at `places`: a bore, a head's bed on the left, a nut's on the right."""
    out = []
    for at in places:
        out += [hs.bar(WHOLE, SCREW_BORE, at), hs.bar((LEFT - PAST, LEFT + HEAD_BED[1]), HEAD_BED[0], at), hs.hexed((RIGHT - NUT_BED[1], RIGHT + PAST), NUT_BED[0], at)]
    return out


def places(digit):
    """Where the screws of a digit's first phalanx are, or a finger's second's, off the last joint."""
    y = HUBS[digit][0] if digit in HUBS else 0.0
    return [(y + at, z) for at, z in SCREWS[digit]]


def _pin(teeth):
    """The pin an idler of `teeth` turns on, its diameter, mm."""
    return mm(form.SMALL_PIN_M if teeth == form.SMALL else form.PIN_M)


def _pinned(digit, n):
    """What walls are cut for the idlers of a digit's `n`th phalanx: the room their tips turn in, their bosses' beds, their pins' bores."""
    out = []
    for name, teeth, y, _n in _idlers(digit, n):
        out += [hs.bar(ROOM, _tips(teeth), (y, 0.0)), hs.bar(WHOLE, _pin(teeth), (y, 0.0))]
        out += [hs.bar((BOSSED, SPLIT), mm(form.BOUGHT['wheels'][str(teeth)][1]) + 0.5, (y, 0.0))] * _bossed(digit, name)      # known(shape: a boss's room)
    return out


def _grooved(joint, which, digit='middle'):
    """The groove a band's end is held in, in a back: a round bed and its mouth; a tray and its lid close about it."""
    y, z = band_at(joint, which, digit)
    return hs.more(hs.bar(BAND, GROOVE, (y, z)), block(BAND, (y - 0.5 * GROOVE_MOUTH, y + 0.5 * GROOVE_MOUTH), (z - FAR, z)))


def band_at(joint, which, digit='middle'):
    """Where a band's end lies, behind its joint (0) or ahead (1): its middle, off the last joint and out of the axles' plane. One kind serves every finger, the
    thumb has its own."""
    y = JOINTS[joint][0] + BANDS[joint][which]
    deep = {('middle', 0): _risen(y), ('middle', 1): DEEP['last'], ('last', 0): DEEP['last'], ('last', 1): tip_face(y, digit)}[joint, which]
    return y, GROOVED - deep


def _risen(y):
    """How far behind the axles' plane a finger's first phalanx's back is at `y` near the middle joint, on the longest of them: it rises to the roof over it."""
    foot, top, far, begins = DEEP['middle'], roof('middle')[1], JOINTS['middle'][0], HUBS['middle'][0] + BACK_RISES
    return foot + (top - foot) * (y - begins) / (far - begins)


def _rimmed(at):
    """The two rims beside the hub, their outer edges cut."""
    left, right = (hs.bar(x, 2.0 * RIMMED, at) for x in RIMS)
    return [left.faces('<X').edges().chamfer(RIM_CUT), right.faces('>X').edges().chamfer(RIM_CUT - 2.0 * BESIDE)]


def _shouldered(y, deep):
    """The shoulder on a first phalanx's back: its end meets the palm's cover."""
    def on(r):
        return y + r * math.cos(math.radians(BACK_FROM)), -r * math.sin(math.radians(BACK_FROM))
    return hs.stood((LEFT, RIGHT), [on(SHOULDER[0]), on(SHOULDER[1]), (y - RUNS_OUT, -deep), (y - RUNS_OUT, 0.0)])


def _first(digit):
    """A digit's first phalanx before it is split."""
    (_hub, ahead, _axles), (y, _z) = form.bones(digit)[0], HUBS[digit]
    (far, _), deep, top, thumb = JOINTS[ahead], DEEP[ahead], roof(ahead)[1], digit == 'thumb'
    begins = far + (HUBS['middle'][0] - JOINTS['middle'][0]) + BACK_RISES                          # every finger's back rises alike to its middle joint
    rise = [(min(begins, y), 0.0), (min(begins, y), -_risen(min(begins, y))), (far, -top), (far, 0.0)]
    body = hs.more(hs.link((LEFT, RIGHT), HUBS[digit], deep, JOINTS[ahead], deep), _shouldered(y, deep), *(hs.stood((LEFT, RIGHT), row) for row in [rise] * (top > deep)))
    body = _behind(body.faces('<X or >X').edges().chamfer(RIM), ahead)
    hub, rod = mm(form.BOUGHT['wheels'][str(form.HUB)][1]), mm(form.KNUCKLE_ROD_M) + 2.0 * PLAY
    body = hs.less(hs.more(body, *_rimmed(HUBS[digit])), hs.bar(ROOM, _tips(form.HUB, 2.0 * AIR), HUBS[digit]), hs.bar((HUB_BED, SPLIT), hub + HUB_ROOM, HUBS[digit]), hs.bar(WHOLE, rod, HUBS[digit]),
                   *(hs.bar((-FAR, SPLIT), hand_drive.SEAT + 2.0 * PLAY, HUBS[digit]) for _ in range(thumb)), block(ROOM, (y - FLOOR_FROM, y + FAR), (0.0, FAR)),
                   *_pinned(digit, 1), *_screwed(places(digit)), _grooved(ahead, 0))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (y + at, deep)) for at in RAILS[digit]))


def _idlers(digit, n):
    """The rows of `chain` that are the idlers of a digit's `n`th phalanx."""
    return [row for row in chain(digit) if row[3] == n and row[0].startswith('idler')]


def _bossed(digit, name):
    """Whether a wheel keeps its boss: the idler beside a finger's middle joint has it turned off, out of the way of the ear there."""
    return digit == 'thumb' or name != 'idler 1%d' % (len(form.IDLERS[digit][0]) - 1)


def _boss(teeth):
    """The bed a wheel's boss turns in, its diameter, mm."""
    return mm(form.BOUGHT['wheels'][str(teeth)][1]) + HUB_ROOM


def _second():
    """A finger's second phalanx before it is parted."""
    deep = DEEP['last']
    body = hs.link((LEFT, RIGHT), JOINTS['middle'], deep, JOINTS['last'], deep).faces('<X or >X').edges().chamfer(RIM)
    body = hs.less(_ahead(body, 'middle'), *_wheeled('middle'))
    body = hs.less(_behind(body, 'last'), *_pinned('index', 2), *_screwed(places('second')), _grooved('middle', 1), _grooved('last', 0))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (at, deep)) for at in SECOND_RAILS))


def _round_end(digit):
    """Where the round of a tip's end has its middle, off the last joint, mm."""
    return ENDS[digit] + FLAT * TIP_DEEP[1]


def tip_face(y, digit='middle'):
    """How far out of the axles' plane a tip's face and its back are at `y`: they draw in toward its end."""
    (deep, small) = TIP_DEEP
    lean = math.asin((deep - small) / -_round_end(digit))
    return (deep + y * math.sin(lean)) / math.cos(lean)


def tip_outline(digit, x, grown=0.0):
    """A tip's outside, cut flat at its end."""
    deep, small = TIP_DEEP
    return hs.less(hs.link(x, JOINTS['last'], deep + grown, (_round_end(digit), 0.0), small + grown), _beyond(ENDS[digit] - grown, -1.0))


def _tip(digit):
    """A tip: a fork over the last joint, the wheel's boss bonded in its left tine, its far half between them."""
    at, teeth = JOINTS['last'], form.LAST
    body = _ahead(tip_outline(digit, (LEFT, RIGHT)).faces('<X or >X').edges().chamfer(RIM), 'last')
    body = hs.less(body, hs.bar(ROOM, _tips(teeth, 2.0 * BESIDE), at), hs.bar((BOSSED, ROOM[0]), mm(form.BOUGHT['wheels'][str(teeth)][1]) + 2.0 * PLAY, at), hs.bar(WHOLE, mm(form.PIN_M) + PLAY, at),
                   _grooved('last', 1, banded(digit)))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (y, tip_face(y, digit) - BESIDE)) for y in TIP_RAILS[digit]))


def banded(digit):
    """Whose bands a digit wears."""
    return 'thumb' if digit == 'thumb' else 'middle'


def _within(body, x):
    """What of a phalanx lies from x[0] to x[1] across its lane."""
    return body.intersect(block(x, (-3.0 * FAR, 3.0 * FAR), WHOLE))


def _cheeked(body, n):
    """{name: Part} of a phalanx that ends in the last joint: two cheeks, a floor and a roof between them."""
    inside, every = _within(body, ROOM), (-3.0 * FAR, 3.0 * FAR)
    said = {'cheek %d left' % n: _within(body, (-FAR, ROOM[0])), 'cheek %d right' % n: _within(body, (ROOM[1], FAR)), 'floor %d' % n: inside.intersect(block(WHOLE, every, (0.0, FAR))),
            'roof %d' % n: inside.intersect(block(WHOLE, every, (-FAR, 0.0)))}
    return {name: hs.Part(solid, hs.PRINT) for name, solid in said.items()}


def chain(digit):
    """[(a wheel's name, its teeth, its axle off the last joint, which phalanx's axles it stands among)], from the hub on: a joint's wheel ends one and begins the next."""
    y, out = HUBS[digit][0], [('hub', form.HUB, HUBS[digit][0], 1)]
    for n, ((_behind_it, ahead, axles), idlers) in enumerate(zip(form.bones(digit), form.IDLERS[digit]), 1):
        out += [('idler %d%d' % (n, k), teeth, y + mm(at), n) for k, (teeth, at) in enumerate(zip(idlers, axles))] + [('%s wheel' % ahead, form.WHEELS[ahead], y + mm(axles[-1]), n)]
        y += mm(axles[-1])
    return out


def rolled(digit, turns):
    """{a wheel's name: how far it has turned, deg, in the axes of the phalanx it goes with} as the joints stand folded by `turns`: the last wheel stands still in the
    tip, and each one before it rolls on the next's teeth."""
    rows, (knuckle, middle, last) = chain(digit), turns
    out, turned = {'last wheel': 0.0}, -last                                                        # in the axes of the phalanx behind it the tip has turned with it
    for (name, teeth, *_), (_next, others, *_) in zip(rows[-2::-1], rows[:0:-1]):
        turned = -turned * others / teeth
        out[name] = turned
        if name == 'middle wheel':
            out[name] = turned - middle                                                             # it goes with the first phalanx, which the second has folded on
            turned = out[name]
        if name == 'hub':
            out[name] = turned - knuckle
    return out


def _wheels(digit, n):
    """{name: Part} of the wheels among the axles of a digit's `n`th phalanx, in mesh from the hub on, and of their pins. The last wheel is the tip's."""
    face, out, rows, phase = mm(form.FACES_M), {}, chain(digit), 0.0
    for (_before, teeth, at, _n), (name, count, y, m) in zip(rows, rows[1:]):
        phase = spur.meshed(phase, teeth, count, (at, 0.0), (y, 0.0))
        if m == n:
            out[name] = hs.Part(hand_drive.wheel(count, face, (y, 0.0), phase, bossed=_bossed(digit, name)), hs.STEEL)
            pin = name.replace('idler', 'pin') if name.startswith('idler') else name.replace('wheel', 'pin')
            out[pin] = hs.Part(hs.bar((LEFT, RIGHT), _pin(count), (y, 0.0)), hs.STEEL)
    return out


def _screws(digit, n):
    """{name: Part} of the screws that hold a phalanx together, and their nuts."""
    out, (head, high), (flats, thick) = {}, HEAD, NUT
    seat = LEFT + HEAD_BED[1]
    for k, at in enumerate(places(digit)):
        out['screw %d%d' % (n, k)] = hs.Part(hs.more(hs.bar((seat - high, seat), head, at), hs.bar((seat, RIGHT - PLAY), SCREW, at)), hs.STEEL)
        out['nut %d%d' % (n, k)] = hs.Part(hs.hexed((RIGHT - NUT_BED[1], RIGHT - NUT_BED[1] + thick), flats, at, SCREW), hs.STEEL)
    return out


def first(digit):
    """{name: Part} of a digit's first phalanx, its wheels, pins and screws."""
    body = _first(digit)
    prints = _cheeked(body, 1) if digit == 'thumb' else {'tray 1': hs.Part(_within(body, (SPLIT, FAR)), hs.PRINT), 'lid 1': hs.Part(_within(body, (-FAR, SPLIT)), hs.PRINT)}
    return {**prints, **_wheels(digit, 1), **_screws(digit, 1)}


def second():
    """{name: Part} of a finger's second phalanx, every finger's alike."""
    return {**_cheeked(_second(), 2), **_wheels('index', 2), **_screws('second', 2)}


def tip(digit):
    """{name: Part} of a digit's tip."""
    return {'tip': hs.Part(_tip(digit), hs.PRINT)}


#: Which phalanx a part goes with whose name does not tell it by its number.
WITH = {'tip': 3, 'last wheel': 3, 'middle wheel': 1, 'middle pin': 1, 'last pin': 3, 'tip pad': 3, 'middle band': 1, 'last band': 2}


def phalanx(name, digit='middle'):
    """Which phalanx of a digit the part `name` goes with: 1, 2 or 3; a thumb has no second, and what goes with a finger's is on its first."""
    n = WITH.get(name) or int(next(word for word in name.split() if word[0].isdigit())[0])
    return 1 if n == 2 and digit == 'thumb' else n


def bent(solid, digit, n, turns, rolls=None):
    """`solid` of a digit's `n`th phalanx as its hub, its middle joint - a thumb has none, and nought for it - and its last stand folded by `turns`, deg; a wheel
    first rolled on, (its axle, deg)."""
    if rolls:
        y, deg = rolls
        solid = solid.rotate((0.0, y, 0.0), (1.0, y, 0.0), deg)
    for (y, z), turn in reversed([*zip((HUBS[digit], JOINTS['middle'], JOINTS['last']), turns)][:n]):
        solid = solid.rotate((0.0, y, z), (1.0, y, z), -turn) if turn else solid
    return solid
