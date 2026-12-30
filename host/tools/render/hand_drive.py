"""The hand's drives as CAD solids, mm: a micro servo, its stages of stock wheels, a slip clutch.

    parts(layer)                 # {a part's name: its Part} of a finger's, in a lane's own axes (`machine.body.hand_form`), the servo in the palm's `layer`
    thumbed(servo_at, end)       # ... of one of the thumb's two, its lane's axes off its clutch's axle, the clutch's sleeve gone on to `end`

A clutch turns on a rod that stands still: a sleeve turned in one piece - a flange, a seat, two flats, a groove -, on its seat the first stage's big wheel
between two bronze rings, a plate on the flats, a disc spring, a snap ring of round wire. How hard it presses is set by shims under the ring: nothing works
loose. In a finger's the sleeve's end holds the boss of the second stage's pinion, bonded; a thumb's goes on as a tube, and what it turns is bonded on that.
The servo's pinion is bored for its spline and bonded on it; the big wheel's boss is turned off and its bore opened for the seat, the idlers' bosses turned
off: no other wheel is touched.
"""
from machine.body import hand_form as form
from tools.render import hand_shapes as hs, spur
from tools.render.cad_shapes import block, mm

#: Along a lane, mm: the clutch's flange from and to; a ring's thickness, the big wheel's face as turned, the plate's, the snap ring's wire; the seat's
#: diameter and the plate's flats on it; the groove's bottom's.
FLANGE, RING, WHEEL, PLATE, WIRE, SEAT, FLATS, GROOVE = (0.3, 1.2), 0.3, 3.0, 0.8, 0.8, 8.0, 7.0, 7.2
#: How deep the pinion's boss lies in the sleeve's end, mm: all of it.
BEDDED = mm(form.LONG_M - form.FACE_M)
#: The servo's spline's end off its lane's border: a finger's, a thumb's, whose case stands against the wall beside its wheels; the first stage's idler's face
#: from and to: clear of the ring round the servo's shaft, mm.
SPLINE_AT, THUMB_SPLINE_AT, FIRST_IDLER = 1.0, 1.3, (0.3, 4.3)
#: The first stage's idler's pin, from and to, a thumb's; the second's, from its lane's inside on, mm.
FIRST_PIN, THUMB_PIN, SECOND_PIN = (-0.9, 10.7), (-1.2, 5.6), 8.9
#: The edges of the servo's case cut off, and its lugs' corners' round, mm.
CASE_EDGE, LUG_ROUND = 0.6, 1.9
#: The spring's height as the clutch is set to a hand's full grip, mm: as thick as it is and what its cone has left.
SQUEEZED = 0.32


def clutch():
    """The clutch's places along its axle, mm: the big wheel's from and to, the plate's, the spring's, the snap ring's."""
    wheel = FLANGE[1] + RING
    plate = wheel + WHEEL + RING
    spring = plate + PLATE
    ring = spring + mm(form.DISC_M[3]) - SQUEEZED
    return (wheel, wheel + WHEEL), (plate, spring), (spring, ring), (ring, ring + WIRE)


def _flatted(x, at):
    """What the plate's flats take off the sleeve's seat."""
    y, z = at
    half = 0.5 * FLATS
    return [block(x, (y - SEAT, y + SEAT), (z + half, z + SEAT)), block(x, (y - SEAT, y + SEAT), (z - SEAT, z - half))]


def _clutched(at, turned, rod, end, *beds):
    """{name: Part} of a clutch about the axle `at`, its big wheel `turned`, its sleeve on a rod `rod` across gone on to `end`, `beds` cut in that."""
    wheel, plate, spring, ring = clutch()
    outer, inner = mm(form.RINGS_M)
    flats = _flatted((plate[0], ring[0]), at)
    sleeve = hs.less(hs.more(hs.bar(FLANGE, outer, at), hs.bar((FLANGE[1], end), SEAT, at)), hs.bar((FLANGE[0] - spur.THROUGH, end + spur.THROUGH), rod, at),
                     hs.bar(ring, outer, at, GROOVE), *beds, *flats)
    keyed = hs.less(hs.bar(plate, outer, at), hs.less(hs.bar((plate[0] - spur.THROUGH, plate[1] + spur.THROUGH), SEAT, at), *_flatted((plate[0] - 2.0 * spur.THROUGH, plate[1] + 2.0 * spur.THROUGH), at)))
    return {'clutch sleeve': hs.Part(sleeve, hs.STEEL), 'ring 1': hs.Part(hs.bar((FLANGE[1], wheel[0]), outer, at, inner), hs.BRONZE),
            'ring 2': hs.Part(hs.bar((wheel[1], plate[0]), outer, at, inner), hs.BRONZE), 'pressure plate': hs.Part(keyed, hs.STEEL),
            'disc spring': hs.Part(hs.coned(spring[0], mm(form.DISC_M[:3]), spring[1] - spring[0], at), hs.STEEL),
            'snap ring': hs.Part(hs.bar(ring, GROOVE + 2.0 * WIRE, at, GROOVE), hs.STEEL),
            'clutch wheel': hs.Part(spur.gear(mm(form.MODULE_M), form.STAGES[0][2], wheel, at, turned, bore=SEAT), hs.STEEL)}


def headed(at_x=SPLINE_AT):
    """Where along a lane the head of a servo's case is whose spline's end is at `at_x`, mm."""
    drawn = form.SERVO['drawn']
    return at_x + mm(drawn['spline'][1] + drawn['ring'][1])


def lugged(at_x=SPLINE_AT):
    """Where along a lane a servo's lugs are, mm."""
    (_long, _wide, tall), (_lugs, foot, top) = mm(form.SERVO['drawn']['case']), mm(form.SERVO['drawn']['lugs'])
    end = headed(at_x) + tall
    return end - top, end - foot


def lugs_from(y):
    """Where to the wrist the lugs of a servo begin whose shaft stands at `y`, mm: their middle is their holes'."""
    near, far, *_ = mm(form.SERVO['drawn']['holes'])
    return y + 0.5 * (far - near) - 0.5 * mm(form.SERVO['drawn']['lugs'][0])                    # known(the lugs' middle is their holes')


def servo(at, at_x=SPLINE_AT):
    """The servo as its maker draws it, its shaft at `at`, its spline's end at `at_x`, its short end to the fingers."""
    said, (y, z) = form.SERVO['drawn'], at
    (long, wide, tall), shaft, (lugs, _foot, _top) = mm(said['case']), mm(said['shaft']), mm(said['lugs'])
    (near, far, apart, bored), (ring, over), (spline, high) = mm(said['holes']), mm(said['ring']), mm(said['spline'])
    head, half, (low, top), begins = headed(at_x), (z - 0.5 * wide, z + 0.5 * wide), lugged(at_x), lugs_from(y)
    case = block((head, head + tall), (y - shaft, y - shaft + long), half).edges('|X').chamfer(CASE_EDGE)
    ears = block((low, top), (begins, begins + lugs), half).edges('|X').fillet(LUG_ROUND)
    holes = [hs.bar((low - spur.THROUGH, top + spur.THROUGH), bored, (y + on, z + side * 0.5 * apart)) for on in (-near, far) for side in (-1.0, 1.0)]
    return hs.more(hs.less(hs.more(case, ears), *holes), hs.bar((head - over, head), ring, (y, z)), hs.bar((at_x, at_x + high), spline, (y, z)))


def wheel(teeth, face, at, phase, *, bossed=True, bore=None):
    """A wheel as bought, its boss on its drive's side of its face, or turned off."""
    bored, across = mm(form.BOUGHT['wheels'][str(teeth)])
    boss = (across, face[0] - BEDDED, face[0]) if bossed else None
    return spur.gear(mm(form.MODULE_M), teeth, face, at, phase, bore=bored if bore is None else bore, boss=boss)


def _first_stage(servo_at, idler_at, clutch_at, at_x, pin):
    """{name: Part} of a servo, its pinion and the idler between that and the clutch's big wheel, whose tooth stands at nought."""
    driver, first, big = form.STAGES[0]
    turned = spur.meshed(0.0, big, first, clutch_at, idler_at)
    spline, high = mm(form.SERVO['drawn']['spline'])
    return {'servo': hs.Part(servo(servo_at, at_x), hs.SERVO),
            'servo pinion': hs.Part(wheel(driver, (at_x, at_x + high), servo_at, spur.meshed(turned, first, driver, idler_at, servo_at), bossed=False, bore=spline), hs.STEEL),
            'first idler': hs.Part(wheel(first, FIRST_IDLER, idler_at, turned, bossed=False), hs.STEEL), 'first pin': hs.Part(hs.bar(pin, mm(form.PIN_M), idler_at), hs.STEEL)}


def parts(layer):
    """{name: Part} of the finger's drive whose servo lies in `layer`."""
    hub_at, clutch_at, idler_at, face = (0.0, 0.0), mm(form.CLUTCH_AT), mm(form.idler()), mm(form.FACES_M)
    pinion, second, hub = form.STAGES[1]
    turned, boss = spur.meshed(0.0, hub, second, hub_at, idler_at), mm(float(form.BOUGHT['wheels'][str(pinion)][1]))
    bed = hs.bar((face[0] - BEDDED, face[0] + spur.THROUGH), boss, clutch_at)
    return {**_clutched(clutch_at, 0.0, mm(form.PIN_M), face[0], bed), **_first_stage(mm(form.SERVO_AT[layer]), mm(form.first_idler(layer)), clutch_at, SPLINE_AT, FIRST_PIN),
            'pinion': hs.Part(wheel(pinion, face, clutch_at, spur.meshed(turned, second, pinion, idler_at, clutch_at)), hs.STEEL),
            'second idler': hs.Part(wheel(second, face, idler_at, turned, bossed=False), hs.STEEL), 'hub': hs.Part(wheel(hub, face, hub_at, 0.0), hs.STEEL)}


def thumbed(servo_at, end):
    """{name: Part} of a drive of the thumb's: its servo's shaft at `servo_at`, m off its clutch's axle, the clutch's sleeve gone on to `end`, mm."""
    nought = (0.0, 0.0)
    return {**_clutched(nought, 0.0, mm(form.KNUCKLE_ROD_M), end), **_first_stage(mm(servo_at), mm(form.thumbed(servo_at)), nought, THUMB_SPLINE_AT, THUMB_PIN)}
