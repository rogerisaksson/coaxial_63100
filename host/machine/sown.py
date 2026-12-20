"""Seeded draws whose bits are the same on every machine.

    sown.uniform(rng, -40.0, 40.0, 1000)     # as rng.uniform(-40.0, 40.0, 1000), on every machine

numpy's Generator.uniform lays `low + (high - low) * r` in C, and its macOS arm64 build fuses the product and the
sum into one rounding: 7 984 of 20 000 draws over (-40, 40) parted in their last bit from every other system's,
its raw doubles, its normals, its integers and its choices all the same. Laid here as two array operations it
is IEEE 754's on every machine, and the bits numpy's own gives where nothing is fused.
"""
from typing import Any


def uniform(rng: Any, low: Any = 0.0, high: Any = 1.0, size: Any = None) -> Any:
    """`size` draws of `rng` - numpy's Generator or the standard library's Random - even over [low, high): a number
    where `size` is None and the bounds are numbers, an array of the bounds' shape where they are arrays."""
    span = high - low
    if size is None:
        size = getattr(span, 'shape', None) or None     # a number's, and a 0-d array's, is none
    return low + span * (rng.random() if size is None else rng.random(size))
