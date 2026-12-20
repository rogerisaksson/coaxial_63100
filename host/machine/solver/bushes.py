"""A link's own plain bearing sized from its loads: a flanged bush either side of its hub's flange.

    from machine.solver import bushes
    outer = bushes.flange(along, tilt, inner, allow_pa, least, step)    # the faces' outer radius, m
    long = bushes.width(load, bore, allow_pa, least)                    # the two sleeves' length together, m
    drag = bushes.drag(mu, tilt, across, along, journal, face)          # what the fit drags about the axis, N m
    wall = bushes.rim(tilt, inside, allow_pa, least, step)              # the cap's rim's wall, m
    strain, gives = bushes.give(pressure_pa, modulus_pa, wide, thick)   # an elastomer layer under a face
    wall = bushes.mounted(torque, count, radius, bore, modulus_pa, strain, turn, pad, least, step)   # a unit's mount
    thick = bushes.keeper(edge, wide, lever, allow_pa, least, step)     # the keeper ring's thickness, m

A link on a bought drive ends in a hub with a flange. The hub turns on a collar of the drive's housing, round what
stands proud of the drive's face, and the hub's flange is caught between the housing's wall and a keeper ring
tied through that wall - screws into inserts set from the wall's far side, drawn into the print, never out of it:
no yoke goes round the housing. A flanged bush and a flat ring are the bearing, all of it inside that fit: the
sleeve bears what crosses the axis, the two faces what goes along it and what tilts the link - a couple of
pressure across them. A tilt drags 4 / pi of itself times the friction whatever the faces' radius, so the fit is
as slim as its pressure lets it. The drive hangs on the hub, afloat in its housing, and bears none of it. Under
each steel shim a face slides on, and under the journal's band, lies a layer of hard elastomer: held between two
faces a thin layer is stiffer than its stuff by what little of it is free to bulge (`stiff`), and gives a blow
that little way (`give`). Pure arithmetic, in products and quotients alone: no table is read here.
"""
import math


def edge(along, tilt, inner, outer):
    """The most pressure, Pa, on a pair of flat faces `inner` to `outer` m round with a flange caught between
    them: a load `along` N on one whole face, a tilt N m a couple of pressure rising across both to their edge."""
    a, b = outer * outer, inner * inner
    return along / (math.pi * (a - b)) + 4.0 * tilt * outer / (math.pi * (a * a - b * b))


#: Hard iteration ceiling for discrete sizing loops so invalid inputs cannot spin forever.
_MAX_STEPS = 100000


def flange(along, tilt, inner, allow_pa, least, step):
    """The faces' outer radius, m: `least` m of face, wider by `step` till their edge bears no more than `allow_pa`."""
    if not (step > 0.0 and allow_pa > 0.0 and least > 0.0):
        raise ValueError('flange requires positive step, allow_pa, and least')
    outer = inner + least
    for _ in range(_MAX_STEPS):
        if edge(along, tilt, inner, outer) <= allow_pa:
            return outer
        outer += step
    raise ValueError('flange did not converge within %d steps' % _MAX_STEPS)


def width(load, bore, allow_pa, least):
    """How long, m, the sleeves on a journal `bore` m round are together to bear `load` N at `allow_pa`: `least`
    at least."""
    return max(least, load / (bore * allow_pa))


def mean(inner, outer):
    """The radius, m, a flat face `inner` to `outer` m round drags at: its area's mean."""
    a, b = outer * outer, inner * inner
    return 2.0 * (outer * a - inner * b) / (3.0 * (a - b))


def drag(mu, tilt, across, along, journal, face):
    """The torque, N m, the fit drags about its axis at the friction `mu`: a tilt N m by 4 / pi - the faces'
    couple, whatever their radius -, a load across N at the journal's radius m, one along at the faces' (`mean`)."""
    return mu * (4.0 / math.pi * tilt + journal * across + face * along)


def pull(along, tilt, inner, outer):
    """What the keeper's screws hold, N: the load along and the half of the faces' couple that lifts the keeper."""
    a, b = outer * outer, inner * inner
    return along + 8.0 * tilt * (outer * a - inner * b) / (3.0 * math.pi * (a * a - b * b))


def keeper(edge_pa, wide, lever, allow_pa, least, step):
    """How thick, m, a keeper ring is: a plate held along its ties' circle, the faces' edge pressure `edge_pa` on
    a face `wide` m across, `lever` m from that circle to the face's middle - bent to `allow_pa` at the circle,
    `least` m at least and thicker by `step`."""
    if not (step > 0.0 and allow_pa > 0.0):
        raise ValueError('keeper requires positive step and allow_pa')
    thick = least
    for _ in range(_MAX_STEPS):
        if 6.0 * edge_pa * wide * lever <= allow_pa * thick * thick:
            return thick
        thick += step
    raise ValueError('keeper did not converge within %d steps' % _MAX_STEPS)


def ties(load, each, least):
    """How many ties hold `load` N, each no more than `each` N: `least` at least."""
    if not each > 0.0:
        raise ValueError('ties requires positive per-tie capacity')
    return max(least, math.ceil(load / each)) if load > 0.0 else least


def stiff(modulus_pa, wide, thick):
    """The modulus, Pa, a layer `thick` m of an elastomer shows squeezed between two faces `wide` m across that
    hold it: its own by 1 + 2 f f, f its loaded face over what is left free to bulge - a strip's width over twice
    its thickness."""
    f = wide / (2.0 * thick)
    return modulus_pa * (1.0 + 2.0 * f * f)


def give(pressure_pa, modulus_pa, wide, thick):
    """(the strain, how far it gives m) of a layer `thick` m of an elastomer under `pressure_pa`, between faces
    `wide` m across (`stiff`)."""
    strain = pressure_pa / stiff(modulus_pa, wide, thick)
    return strain, strain * thick


def mounted(torque, count, radius, bore, modulus_pa, strain, turn, *, pad, least, step):
    """How thick, m, the wall is that a unit hangs in by `count` screws on a circle `radius` m round, each through
    a bush of elastomer `pad` m thick let into the wall: as thick as the bush is long, by `step` from `least` till
    the elastomer, bearing its screw's share of `torque` N m on the screw's bore `bore` m, strains no more than
    `strain` (`stiff`: the bush's length its face, `pad` its layer) and the unit winds no more than `turn` rad
    in it (`wound`) - tight, not a soft seat."""
    limit = min(turn, strain * pad / radius)
    if not (step > 0.0 and limit > 0.0 and least > 0.0):
        raise ValueError('mounted requires positive step, least, and allowable wind')
    thick = least
    for _ in range(_MAX_STEPS):
        if wound(torque, count, radius, bore, modulus_pa, pad, thick) <= limit:
            return thick
        thick += step
    raise ValueError('mounted did not converge within %d steps' % _MAX_STEPS)


def wound(torque, count, radius, bore, modulus_pa, pad, thick):
    """How far, rad, a unit so hung turns in its wall under `torque` N m: what its bushes give over their circle's
    radius (`mounted`, `give`)."""
    return give(torque / (count * radius * bore * thick), modulus_pa, thick, pad)[1] / radius


def rim(tilt, inside, allow_pa, least, step):
    """How thick, m, the wall of a round rim `inside` m in radius is to carry a tilt N m along itself - the cap's
    rim, between its flange and its front -: a thin ring bent to `allow_pa`, `least` m at least, thicker by `step`."""
    if not (step > 0.0 and allow_pa > 0.0):
        raise ValueError('rim requires positive step and allow_pa')
    wall = least
    for _ in range(_MAX_STEPS):
        if tilt <= allow_pa * math.pi * (inside + 0.5 * wall) * (inside + 0.5 * wall) * wall:
            return wall
        wall += step
    raise ValueError('rim did not converge within %d steps' % _MAX_STEPS)
