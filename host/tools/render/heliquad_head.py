"""A heliquad's rotor head as CAD solids: its shaft, its hub, its grips, its blades.

    pieces = heliquad_head.sprung()                # {name: solid}: the belt's roller on its arm, the arm's spring, its lock
    solid = heliquad_head.lever()                  # the pitch's lever on the housing's fin
    solid = heliquad_head.blade()                  # a blade along x, turning about its own middle of mass

The frame is the head's own: x out along the boom from the rotor's shaft, y up it, the slack strand of its belt on +z; the other
hand's is this one in a mirror. The belt comes out of the boom's tube between two rollers onto the rotor's pulley, all of it in
the housing (`heliquad_housing`). The roller on the slack strand is on an arm. A spring turns it and so sets the belt's tension as
Gates has it for this one, and the arm's own bolt locks it there: sprung in flight it would give way when a motor brakes and the
slack strand is the one that pulls.
The pitch is a tail rotor's: a rod in the boom, a lever, a slider round the shaft, a cross and three links up to the grips.
"""
import functools
import math

from machine.aircraft import heliquad_form as form
from tools.render.heliquad_housing import AIR, HIGH, LEVER, PEG, PIVOT, ROD_Y, SHAFT, SHELL, THICK, TOWER, WEB
from tools.render.heliquad_parts import PIN_R
from tools.render.sketched import across, facing, on, rod

#: A hub's boss's radius, its underside and its top off the disc; its axles, one a blade, turned of one piece with it: their radius, how far out they go, their thread's
#: radius and end. As the frame rolls at 25 rad/s a disc of two blades swings between nothing and 102 N m on it, half at either axle: 300 MPa of titanium. The
#: bearings on an axle: two 12 x 21 x 5 and one that takes the blade's pull, 1.24 kN: their outer radius, where each begins, how wide it is.
BOSS_R, BOSS, AXLE, RUN = 13.0, (-9.0, 11.0), (6.0, 26.5, 3.0, 31.5), (10.5, (14.8, 20.0, 25.4), 5.0)
#: The arm's two plates' thickness and their places off the belt's middle; the tension it sets a strand to, N, by Gates' formula for
#: a GT3 belt: 0.812 of one and a half times the motor's most, 2.98 N m, over its pulley's diameter, and what the belt's own
#: weight throws out; the spring that does, Lee Spring LTL075M 01 - its radius, its wire, its coils, how high it is, its torque a
#: quarter turn, N m - and its mirror, LTR075M 01.
ARM, TENSION, SPRING = (1.6, 5.4), 130.0, (8.09, 1.91, 4.25, 10.21, 1.04)
#: The slider's ring's radius and height; where a grip's ear takes its link, along the blade and behind it; how far over the ring its
#: cross lies, clear of the fork at any pitch. `servo_deg` of the servo is 9.5 mm of rod, 7.6 of slider and the blades at their linkage's end: with the weights on their grips two of them
#: then ask 17 N of the slider, 60 without.
RING, EAR, CROSS = (11.1, 7.0), (25.0, 16.0), 7.0
#: A blade's section, a symmetric one as thick as it is: the corners a side it is drawn through; where along the chord it turns, its bolt's place; its root's width and
#: thickness, and from where on out it is its whole section.
CORNERS, AXIS, TAB, WHOLE = 18, form.AXIS, (22.0, 5.0), (58.0, 88.0)
#: How far behind the line a blade is pitched about its bolt stands, mm: let go by its rod it lies near flat then (`heliquad_form.AXIS`).
BOLT_BACK = (form.HOLED - form.AXIS) * form.CHORD
#: A grip: its barrel's radius, from where to where; its fork: the air between its two plates, their thickness, how far out they go. A blade's root is made for a head that lets
#: it flap: here the frame's turning goes through it, so the plates hold the blade itself past its thin root, where it bears twice as much: 290 MPa at 25 rad/s, not 510.
BARREL, FORK = (13.0, 13.8, 33.4), (6.7, 3.0, 75.0)
#: A weight on a grip, a brass slug: its radius, how far out along the blade it stands; what a cm3 of it weighs, g.
SLUG, BRASS_G_CM3 = (5.0, 21.5), 8.5
#: How far off the disc the hub's cross bolt goes through its boss and its shaft.
BOLTED = -4.0
#: An eye on the pitch's rod: its radius, its thickness, how far off its pin the rod's tube ends - as far as leaves that half a metre, as it is sold - and how far into it its shank goes.
EYE = (2.1, 2.0, 7.2, 10.0)
#: How much of a blade's tip is painted, mm.
TIPPED = 36.0
#: A link from the ball on the cross up to the ear on the grip, mm.
LINK = form.DISC - LEVER[1] - 0.5 * RING[1] - CROSS - 1.75


def loaded():
    """(the belt's load on a roller, N, the arm's lever, mm, the spring's turn, deg) at TENSION a strand."""
    from tools.render import heliquad_belt
    run, (px, pz), (back, high) = heliquad_belt.path(), PIVOT, form.ROLLER_AT
    wrap, middle = run['last'] - run['first'], 0.5 * (run['last'] + run['first'])
    push = 2.0 * TENSION * math.sin(0.5 * wrap)
    lever_ = abs((-back - px) * math.cos(middle) + (high - pz) * math.sin(middle))
    return push, lever_, 90.0 * 1e-3 * push * lever_ / SPRING[4]


def _roller(x, z):
    """A roller on its pin, a flat sleeve on two bearings, as wide as the belt and a little more, three holes in it to draw it off by.
    known(shape: its rounds, its holes)."""
    wide, r = form.WIDE + 1.4, form.ROLLER_R
    solid = on(-0.5 * wide).center(x, -z).circle(r).circle(5.0).extrude(wide).edges().chamfer(0.4)
    solid = solid.cut(on(-wide).center(x, -z).polarArray(0.5 * (r + 5.0), 0.0, 360.0, 3).circle(1.1).extrude(2.0 * wide))
    return solid.add(on(-0.5 * wide).center(x, -z).circle(4.9).circle(1.6).extrude(wide)).add(on(0.9 - HIGH).center(x, -z).circle(1.5).extrude(2.0 * HIGH - 1.8))


@functools.cache
def rollers():
    """{'fixed', 'sprung'}: the two rollers, the one on the strand that pulls in the housing, the other on the arm."""
    (back, high) = form.ROLLER_AT
    return {'fixed': _roller(-back, -high), 'sprung': _roller(-back, high)}


@functools.cache
def sprung():
    """{'arm', 'spring'}: the slack strand's roller's arm, two plates on a post, and the spring round the post, wound; the screw through
    the post (`heliquad_housing.pins`) clamps the arm between the shells once the spring has set it. known(shape: the plates' ends'
    rounds, the post's bore, mm)."""
    import cadquery as cq
    (px, pz), (back, high), (thick, off), (r, wire, coils, tall, _torque) = PIVOT, form.ROLLER_AT, ARM, SPRING
    way, far = math.degrees(math.atan2(pz - high, back + px)), math.hypot(back + px, pz - high)
    plates = [on(y).center(0.5 * (px - back), -0.5 * (pz + high)).transformed(rotate=(0.0, 0.0, -way)).slot2D(far + 10.0, 10.0).extrude(thick) for y in (-off - thick, off)]
    room = HIGH - SHELL - 0.1
    post = on(-room).center(px, -pz).circle(r - wire - 0.5).circle(2.15).extrude(2.0 * room)
    hand = math.copysign(1.0, -back - px)                                # which side of its post the roller is on
    coil = cq.Wire.makeHelix((tall - wire) / coils, tall - wire, r - 0.5 * wire, lefthand=hand > 0.0)
    turned = cq.Workplane('XZ', origin=(r - 0.5 * wire, 0.0, 0.0)).circle(0.5 * wire).sweep(cq.Workplane(obj=coil), isFrenet=True)
    spring = turned.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0).translate((px, -0.5 * (tall - wire), pz))
    end = 0.5 * (tall - wire)
    for y, (x, z), out in ((-end, PEG, 1.5), (end, (px + hand * 7.4, pz + 5.2), 0.0)):      # its legs: onto the peg, onto the arm
        dx, dz = x - px, z - pz
        far_, r_ = math.hypot(dx, dz), r - 0.5 * wire
        a = math.atan2(dz, dx) + hand * (-1.0 if out else 1.0) * math.acos(min(1.0, r_ / far_))
        spring = spring.add(rod((px + r_ * math.cos(a), y, pz + r_ * math.sin(a)), (x + out * dx / far_, y, z + out * dz / far_ + (2.4 if out else 0.0)), 0.5 * wire))
    arm = plates[0].union(post).union(plates[1]).cut(on(-HIGH).center(px, -pz).circle(2.15).extrude(2.0 * HIGH)).cut(
        on(-HIGH).center(-back, -high).circle(1.52).extrude(2.0 * HIGH))
    return {'arm': arm, 'spring': spring}


@functools.cache
def lever():
    """The pitch's lever, its pivot at LEVER between the housing's webs: a leg down onto the rod, an arm out to the shaft, forked round
    it, a pin on each tine's end in the slider's ring. known(shape: its legs, its eyes and its fork, mm)."""
    x, y = LEVER
    leg = facing(-0.5 * THICK).center(x, 0.5 * (y + ROD_Y)).slot2D(y - ROD_Y + 7.0, 7.0, 90.0).extrude(THICK)
    wide, inside = RING[0] + 5.5, RING[0] + 0.8
    fork = on(y - 2.5).circle(wide).circle(inside).extrude(5.0).cut(on(y - 5.0).center(0.5 * wide + 3.0, 0.0).rect(wide, 3.0 * wide).extrude(10.0)).edges('|Y').fillet(1.2)
    fork = fork.union(on(y - 2.5).center(0.5 * (x - inside - 1.0), 0.0).rect(-x - inside - 1.0, THICK).extrude(5.0))
    pins = [facing(z).center(0.0, y).circle(1.2).extrude(wide - RING[0] + 1.6) for z in (RING[0] - 1.6, -wide)]
    return leg.union(fork).union(pins[0]).union(pins[1]).cut(facing(-10.0).center(x, y).circle(1.5).extrude(20.0)).cut(facing(-10.0).center(x, ROD_Y).circle(PIN_R + 0.02).extrude(20.0)).cut(
        facing(-0.5 * EYE[1] - 0.1).center(x, ROD_Y).rect(14.0, 2.0 * EYE[0] + 2.0).extrude(EYE[1] + 0.2))


@functools.cache
def lever_pins():
    """The lever's two pins: its pivot through both webs of the housing's fin, and the one the rod's eye is on. known(shape: a pin's
    fit, mm)"""
    x, y = LEVER
    half = 0.5 * THICK + AIR + WEB
    return facing(-half).center(x, y).circle(1.48).extrude(2.0 * half).add(facing(-0.5 * THICK).center(x, ROD_Y).circle(PIN_R).extrude(THICK))


@functools.cache
def eye(x=0.0, y=0.0):
    """The eye on an end of the pitch's rod, about its pin at (`x`, `y`). known(shape: its fit on it, mm)"""
    r, thick = EYE[:2]
    return facing(-0.5 * thick).center(x, y).circle(r).circle(PIN_R + 0.02).extrude(thick)


@functools.cache
def slider():
    """The slider's ring on the shaft over the housing, that the lever's fork holds and does not turn, its two holes as long as the fork's pins go in on their
    arc: in it, on a bearing, runs the sleeve that turns with the shaft and carries the pitch's cross (`spider`). known(shape: those holes)."""
    out, high = RING
    ring = on(LEVER[1] - 0.5 * high).circle(out).circle(out - 2.2).extrude(high).edges().chamfer(0.4)
    return ring.cut(facing(-20.0).center(-0.7, LEVER[1]).slot2D(4.0, 2.5, 0.0).extrude(40.0))


@functools.cache
def shaft():
    """A rotor's shaft from under its lower bearing up through its hub, hollow, its hub's bolt's hole through it. known(shape: how far past each it goes)."""
    tube = on(TOWER[0] - 2.0).circle(SHAFT[0]).circle(SHAFT[1]).extrude(form.DISC + 6.0 - TOWER[0] + 2.0).edges('>Y').chamfer(0.5)
    return tube.cut(facing(-20.0).center(0.0, form.DISC + BOLTED).circle(2.05).extrude(40.0))


def _starred(solid, arm, turned=0.0):
    """`solid` with `arm` stood out of it once a blade, the first `turned` deg round."""
    for k in range(form.BLADES):
        solid = solid.union(arm.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 360.0 / form.BLADES * k + turned))
    return solid


@functools.cache
def hub():
    """A rotor's hub on its shaft, a cross bolt through both: a boss, an axle a blade with its thread, and the bearings on it. known(shape: its bolt, its nuts)."""
    (low, top), (r, out, thread, end), (wide, spots, long) = BOSS, AXLE, RUN
    boss = on(low).circle(BOSS_R).extrude(top - low).edges().chamfer(1.4)
    axle = across(r).circle(r).extrude(out - r).union(across(out - 1.0).circle(thread).extrude(end - out + 1.0))
    solid = _starred(boss, axle).cut(on(-20.0).circle(SHAFT[0]).extrude(26.2)).cut(facing(-20.0).center(0.0, BOLTED).circle(2.05).extrude(40.0))
    for near, inner in zip(spots, (r, r, thread)):
        solid = _starred(solid, across(near).circle(wide - 0.05).circle(inner).extrude(long))
    bolt = facing(1.0 - BOSS_R).center(0.0, BOLTED).circle(2.0).extrude(2.0 * BOSS_R - 2.0)
    for z in (0.6 - BOSS_R - 3.0, BOSS_R - 0.6):
        bolt = bolt.union(facing(z).center(0.0, BOLTED).polygon(6, 7.6).extrude(3.0))
    return solid.add(bolt)


@functools.cache
def spider():
    """The pitch's cross on the slider's sleeve, `LEVER` over its boom, from its disc: an arm a blade out to its ear's link, a ball at its
    end. known(shape: its sleeve and its arms, mm)."""
    import cadquery as cq
    low, inside, (out, high) = LEVER[1] - form.DISC, SHAFT[0] + 0.15, RING
    sleeve = on(low - 0.5 * high - 2.0).circle(out - 2.4).circle(inside).extrude(high + CROSS + 3.0)
    far, round_ = math.hypot(*EAR), math.degrees(math.atan2(EAR[1], EAR[0]))
    top = low + 0.5 * high + CROSS
    arm = on(top).moveTo(inside + 1.0, -3.4).lineTo(far, -2.2).lineTo(far, 2.2).lineTo(inside + 1.0, 3.4).close().extrude(3.5)
    arm = arm.union(cq.Workplane('XY', origin=(far, top + 1.75, 0.0)).sphere(2.6))
    plate = sleeve.union(on(top).circle(out + 1.4).circle(inside).extrude(3.5).edges().chamfer(0.4))
    return _starred(plate, arm, round_).cut(on(low - 20.0).circle(inside).extrude(40.0))


@functools.cache
def link():
    """The link of the blade along x, from the cross's ball straight up to its grip's ear. known(shape: a link's rod and its ends, mm)."""
    import cadquery as cq
    (x, z) = EAR
    return rod((x, -LINK, -z), (x, 0.0, -z), 1.1).union(cq.Workplane('XY').sphere(2.9).translate((x, -LINK, -z))).union(
        on(-1.6).center(x, z).circle(3.1).extrude(3.2))


@functools.cache
def grip():
    """A blade's grip on its axle, along x: a barrel over its bearings, a fork of two long plates with its bolt, an ear for the pitch's link. known(shape: its plates'
    outline, its rounds, mm)."""
    (r, near, far), (air, thick, lip), half = BARREL, FORK, 0.5 * TAB[0]
    g = across(near).circle(r).extrude(far - near).edges().chamfer(1.0)
    plan = [(far - 3.0, half), (form.BOLT + 6.0, half), (lip - 6.0, half + 2.5), (lip, half - 2.0)]
    high = 0.5 * air + thick
    fork = on(-high).polyline(plan + [(x, -z) for x, z in reversed(plan)]).close().extrude(2.0 * high).edges('>Y or <Y').chamfer(0.9)
    g = g.union(fork).union(on(-2.5).center(EAR[0], EAR[1] - 4.0).rect(8.0, 16.0).extrude(5.0).edges('|Y').fillet(2.5))
    g = g.cut(on(-0.5 * air).center(far + 50.6, 0.0).rect(100.0, 60.0).extrude(air)).cut(across(near - 1.0).circle(RUN[0]).extrude(far - near - 1.4))
    g = g.cut(on(-20.0).center(form.BOLT, -BOLT_BACK).circle(1.55).extrude(40.0))
    low = form.EVENED[1] - 0.5e3 * form.EVENED[0] / (math.pi * SLUG[0] * SLUG[0] * BRASS_G_CM3)                          # a boss a weight, its foot on the bearings' wall
    for way in (1.0, -1.0):
        boss = on(RUN[0] + 0.6).center(SLUG[1], 0.0).circle(SLUG[0]).extrude(low - RUN[0] - 0.65).cut(on(RUN[0] + 0.8).center(SLUG[1], 0.0).circle(1.5).extrude(low))
        g = g.cut(on(RUN[0] + 0.8).center(SLUG[1], 0.0).circle(1.5).extrude(low) if way > 0.0 else on(-low - RUN[0] - 0.8).center(SLUG[1], 0.0).circle(1.5).extrude(low)).union(
            boss if way > 0.0 else boss.mirror('XZ'))
    return g.cut(on(-1.8).center(*EAR).rect(10.0, 10.0).extrude(3.6)).cut(on(-20.0).center(*EAR).circle(1.1).extrude(40.0))


@functools.cache
def bolt():
    """A blade's bolt, an M3 through its fork, its nut and the two washers that fill the fork beside the thin root. known(shape: its head, its washers)."""
    high, at = 0.5 * FORK[0] + FORK[1], (form.BOLT, -BOLT_BACK)
    out = on(-high - 2.4).center(*at).circle(1.5).extrude(2.0 * high + 4.8).union(on(high).center(*at).circle(2.75).extrude(2.8)).union(on(-high - 2.4).center(*at).polygon(6, 6.2).extrude(2.4))
    for low in (0.5 * TAB[1], -0.5 * FORK[0]):
        out = out.union(on(low).center(*at).circle(5.0).circle(1.5).extrude(0.5 * (FORK[0] - TAB[1])))
    return out


@functools.cache
def weights():
    """The two weights on a blade's grip, over its line and under it (`heliquad_form.EVENED`), a brass slug each on a boss of its barrel, an M3 through it: what a blade is flung flat by they
    take back. known(shape: a slug's edges, its screw's head, how far that goes in, mm)"""
    grams, off = form.EVENED
    high, out = 1e3 * grams / (math.pi * SLUG[0] * SLUG[0] * BRASS_G_CM3), None
    for way in (1.0, -1.0):
        slug = on(off - 0.5 * high).center(SLUG[1], 0.0).circle(SLUG[0]).extrude(high).edges().chamfer(0.5)
        slug = slug.cut(on(off + 0.5 * high - 3.0).center(SLUG[1], 0.0).circle(2.85).extrude(4.0)).add(on(off - 0.5 * high - 4.4).center(SLUG[1], 0.0).circle(1.5).extrude(high + 1.4)).add(
            on(off + 0.5 * high - 3.0).center(SLUG[1], 0.0).circle(2.75).circle(1.5).extrude(2.8))
        one = slug if way > 0.0 else slug.mirror('XZ')
        out = one if out is None else out.add(one)
    return out


def section(thick, corners):
    """A NACA 00xx, `thick` of its chord: [(how far back, half its thickness)], from its nose, shares of the chord.
    known(the NACA four-digit thickness)."""
    out = []
    for k in range(corners + 1):
        x = 0.5 * (1.0 - math.cos(math.pi * k / corners))
        out.append((x, 5.0 * thick * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1015 * x ** 4)))
    return out


def tipped():
    """A blade as it is painted: {'blade': all of it in to its tip, 'tip': that, TIPPED long}."""
    return {name: blade().intersect(across(low).rect(4.0 * form.CHORD, 4.0 * form.CHORD).extrude(long)) for name, low, long in (
        ('blade', 0.0, form.TIP - TIPPED), ('tip', form.TIP - TIPPED, TIPPED))}


@functools.cache
def blade():
    """A bought blade along x, AXIS of its chord on the axis, its nose toward -z, the way a rotor turns that is seen to go round by the left: a straight
    symmetric section, its root a flat tab with its bolt's hole that widens into it, its tip's corners cut. known(shape: its outline's corners, mm)."""
    import cadquery as cq
    c, half, (wide, thin), (begins, whole), tip = form.CHORD, section(form.DEEP / form.CHORD, CORNERS), TAB, WHOLE, form.TIP
    loop = [((x - AXIS) * c, y * c) for x, y in half] + [((x - AXIS) * c, -y * c) for x, y in reversed(half[:-1])]
    solid = cq.Workplane('ZY', origin=(begins, 0.0, 0.0)).moveTo(*loop[0]).spline(loop[1:], includeCurrent=True).close().extrude(begins - tip)
    nose, back = AXIS * c, -(1.0 - AXIS) * c                                 # on() has what is behind the axis under it
    plan = on(-c).polyline([(begins, 0.5 * wide - BOLT_BACK), (whole - 12.0, nose), (tip - 18.0, nose), (tip, 0.45 * nose), (tip - 2.0, 0.8 * back), (tip - 9.0, back), (
        whole + 14.0, back), (begins, -0.5 * wide - BOLT_BACK)]).close().extrude(2.0 * c)
    root = on(-0.5 * thin).center(0.5 * (form.ROOT + begins + 14.0), -BOLT_BACK).rect(begins + 14.0 - form.ROOT, wide).extrude(thin).edges('|Y and <X').fillet(7.0)
    return solid.intersect(plan).union(root).cut(on(-c).center(form.BOLT, -BOLT_BACK).circle(1.5).extrude(2.0 * c))
