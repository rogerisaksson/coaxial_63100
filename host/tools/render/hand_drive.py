"""A finger's drive as CAD solids, mm: its micro servo, two stages of stock wheels, its slip clutch.

    parts(layer)                 # {a part's name: its Part} in a lane's own axes (`machine.body.hand_form`), the servo in the palm's `layer`

The clutch turns on a rod that stands still: a sleeve turned in one piece - a flange, a seat, two flats, a groove -, on its seat the first stage's big wheel
between two bronze rings, a plate on the flats, a disc spring, a snap ring of round wire. How hard it presses is set by shims under the ring: nothing works
loose. In the sleeve's end lies the boss of the second stage's pinion, bonded. The servo's pinion is bored for its spline and bonded on it; the big wheel's
boss is turned off and its bore opened for the seat, the two idlers' bosses turned off: no other wheel is touched.
"""
from machine.body import hand_form as form
from tools.render import hand_shapes as hs, spur
from tools.render.cad_shapes import block, mm

#: Along a lane, mm: the clutch's flange from and to; a ring's thickness, the big wheel's face as turned, the plate's, the snap ring's wire; the seat's
#: diameter and the plate's flats on it; the groove's bottom's.
FLANGE, RING, WHEEL, PLATE, WIRE, SEAT, FLATS, GROOVE = (0.3, 1.2), 0.3, 3.0, 0.8, 0.8, 8.0, 7.0, 7.2
#: How deep the pinion's boss lies in the sleeve's end, mm: all of it.
BEDDED = mm(form.LONG_M - form.FACE_M)
#: The servo's spline's end off its lane's border; the first stage's idler's face from and to: clear of the ring round the servo's shaft, mm.
SPLINE_AT, FIRST_IDLER = 1.0, (0.3, 4.3)
#: The first stage's idler's pin, from and to; the second's, from its lane's inside on, mm.
FIRST_PIN, SECOND_PIN = (-0.9, 10.7), 8.9
#: The edges of the servo's case cut off, and its lugs' corners' round, mm.
CASE_EDGE, LUG_ROUND = 0.6, 1.9
#: The spring's height as the clutch is set to a hand's full grip, mm: as thick as it is and what its cone has left.
SQUEEZED = 0.32


def _clutch():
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


def _clutched(at, wheel_phase):
    """{name: Part} of the clutch about the axle `at`."""
    wheel, plate, spring, ring = _clutch()
    outer, inner = mm(form.RINGS_M)
    end, rod = mm(form.FACES_M[0]), mm(form.PIN_M)
    boss = mm(float(form.BOUGHT['wheels'][str(form.STAGES[1][0])][1]))
    flats = _flatted((plate[0], ring[0]), at)
    sleeve = hs.less(hs.more(hs.bar(FLANGE, outer, at), hs.bar((FLANGE[1], end), SEAT, at)), hs.bar((FLANGE[0] - spur.THROUGH, end + spur.THROUGH), rod, at),
                     hs.bar((end - BEDDED, end + spur.THROUGH), boss, at), hs.bar(ring, outer, at, GROOVE), *flats)
    keyed = hs.less(hs.bar(plate, outer, at), hs.less(hs.bar((plate[0] - spur.THROUGH, plate[1] + spur.THROUGH), SEAT, at), *_flatted((plate[0] - 2.0 * spur.THROUGH, plate[1] + 2.0 * spur.THROUGH), at)))
    return {'clutch sleeve': hs.Part(sleeve, hs.STEEL), 'ring 1': hs.Part(hs.bar((FLANGE[1], wheel[0]), outer, at, inner), hs.BRONZE),
            'ring 2': hs.Part(hs.bar((wheel[1], plate[0]), outer, at, inner), hs.BRONZE), 'pressure plate': hs.Part(keyed, hs.STEEL),
            'disc spring': hs.Part(hs.coned(spring[0], mm(form.DISC_M[:3]), spring[1] - spring[0], at), hs.STEEL),
            'snap ring': hs.Part(hs.bar(ring, GROOVE + 2.0 * WIRE, at, GROOVE), hs.STEEL),
            'clutch wheel': hs.Part(spur.gear(mm(form.MODULE_M), form.STAGES[0][2], wheel, at, wheel_phase, bore=SEAT), hs.STEEL)}


def servo(layer):
    """The servo as its maker draws it, its spline's end at SPLINE_AT, its short end to the fingers."""
    said, (y, z), x = form.SERVO['drawn'], mm(form.SERVO_AT[layer]), SPLINE_AT
    (long, wide, tall), shaft, (lugs, foot, top) = mm(said['case']), mm(said['shaft']), mm(said['lugs'])
    (near, far, apart, bored), (ring, over), (spline, high) = mm(said['holes']), mm(said['ring']), mm(said['spline'])
    head = x + high + over
    half, end = (z - 0.5 * wide, z + 0.5 * wide), head + tall
    case = block((head, end), (y - shaft, y - shaft + long), half).edges('|X').chamfer(CASE_EDGE)
    begins = y + 0.5 * (far - near) - 0.5 * lugs                                                 # known(the lugs' middle is their holes')
    ears = block((end - top, end - foot), (begins, begins + lugs), half).edges('|X').fillet(LUG_ROUND)
    holes = [hs.bar((end - top - spur.THROUGH, end - foot + spur.THROUGH), bored, (y + on, z + side * 0.5 * apart)) for on in (-near, far) for side in (-1.0, 1.0)]
    return hs.more(hs.less(hs.more(case, ears), *holes), hs.bar((x + high, head), ring, (y, z)), hs.bar((x, x + high), spline, (y, z)))


def lugged():
    """Where along a lane the servo's lugs are, mm."""
    _long, _wide, tall = mm(form.SERVO['drawn']['case'])
    _lugs, foot, top = mm(form.SERVO['drawn']['lugs'])
    end = SPLINE_AT + mm(form.SERVO['drawn']['spline'][1] + form.SERVO['drawn']['ring'][1]) + tall
    return end - top, end - foot


def wheel(teeth, face, at, phase, *, bossed=True, bore=None):
    """A wheel as bought, its boss on its drive's side of its face, or turned off."""
    bored, across = mm(form.BOUGHT['wheels'][str(teeth)])
    boss = (across, face[0] - BEDDED, face[0]) if bossed else None
    return spur.gear(mm(form.MODULE_M), teeth, face, at, phase, bore=bored if bore is None else bore, boss=boss)


def parts(layer):
    """{name: Part} of the drive whose servo lies in `layer`."""
    hub_at, clutch_at, idler_at = (0.0, 0.0), mm(form.CLUTCH_AT), mm(form.idler())
    first_at, servo_at, face = mm(form.first_idler(layer)), mm(form.SERVO_AT[layer]), mm(form.FACES_M)
    (driver, first, big), (pinion, second, hub) = form.STAGES
    turned = spur.meshed(0.0, hub, second, hub_at, idler_at)
    first_turned = spur.meshed(0.0, big, first, clutch_at, first_at)
    spline, high = mm(form.SERVO['drawn']['spline'])
    out = _clutched(clutch_at, 0.0)
    out.update({
        'servo': hs.Part(servo(layer), hs.SERVO),
        'servo pinion': hs.Part(wheel(driver, (SPLINE_AT, SPLINE_AT + high), servo_at, spur.meshed(first_turned, first, driver, first_at, servo_at), bossed=False, bore=spline), hs.STEEL),
        'first idler': hs.Part(wheel(first, FIRST_IDLER, first_at, first_turned, bossed=False), hs.STEEL),
        'first pin': hs.Part(hs.bar(FIRST_PIN, mm(form.PIN_M), first_at), hs.STEEL),
        'pinion': hs.Part(wheel(pinion, face, clutch_at, spur.meshed(turned, second, pinion, idler_at, clutch_at)), hs.STEEL),
        'second idler': hs.Part(wheel(second, face, idler_at, turned, bossed=False), hs.STEEL),
        'hub': hs.Part(wheel(hub, face, hub_at, 0.0), hs.STEEL)})
    return out
