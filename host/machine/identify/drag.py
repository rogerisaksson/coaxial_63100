"""Whether a drive's friction moved: its Coulomb and viscous share together, at the rate read.

    pick = drag.laid(at, drives, columns)                # where each drive's rate stands in a window's rows, laid once
    rate = drag.rates(rows, read, pick, rate)            # each drive's rate a window read its friction at, rad/s
    over = drag.named(over, theta, band, rate, at)       # the movers past their bands an alarm may name (`wear_told.told`)

Read apart the two take each other back where a friction falls off at low speed: an elbow's gearbox read f -0.6 N m and
b +0.66 N m s/rad as it swung in a walk, 0.05 N m in all at its 1 rad/s, and named b past its band of 0.3.
"""
from machine import blas


def laid(at, drives, columns):
    """1 where each of `drives` drives has its viscous column in a row of `columns`, its three from `at` on."""
    import numpy as np
    pick = np.zeros((drives, columns))
    pick[np.arange(drives), at + 3 * np.arange(drives) + 1] = 1.0
    return pick


def rates(rows, read, pick, rate):
    """Each drive's mean rate, whichever way, over the window's `rows` (samples, drives, columns) that are `read` (samples,
    drives), its column by `pick` (`laid`); its `rate` before where the window read none of it."""
    own = blas.einsum('sdp,dp->sd', rows, pick)
    many = blas.einsum('sd,sd->d', read, read)
    now = blas.einsum('sd,sd->d', own, read * (2.0 * (own > 0.0) - 1.0)) / (many + (many == 0.0))
    return now + rate * (now == 0.0)


def named(over, theta, band, rate, at):
    """`over`, the movers past their bands, less each drive's friction, its two from `at` on, where the whole of it at its
    `rate` moved less than its bands (`band`) would let it."""
    end = at + 2 * len(rate)
    whole = theta[at:end:2] + theta[at + 1:end:2] * rate
    by_f, by_b = band[at:end:2], band[at + 1:end:2] * rate
    least = by_f * (by_f < by_b) + by_b * (by_b <= by_f)
    moved = whole * whole >= least * least
    over[at:end:2] &= moved
    over[at + 1:end:2] &= moved
    return over
