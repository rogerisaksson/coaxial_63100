"""The native transport's slow moments, written where asked: what found a limb 16 s behind the wall.

    COAXIAL_NATIVE_TRACE=FILE python -X utf8 tools/dev/run_tests.py --file test_native.py   # FILE a JSON line each

A send (`native.Limb.send`) whose lock, catch-up or lag forgiven, or a pace (`native.Limb._pace`) whose gap,
lock or run took past `native.BURST_S` of the wall, a line each: on the N2 runner a limb fell 10-16 s behind
beside the page drawing and a send ran it through in one call. Unset, nothing is timed.
"""
import atexit
import json
import os
import time

#: Where the slow moments are written, a JSON line each; None: not asked, none timed.
TRACE = os.environ.get('COAXIAL_NATIVE_TRACE')


def traced(kind, **said):
    """A slow moment written to TRACE (unset: nothing): the wall's time, its kind, what it says."""
    if TRACE:
        with open(TRACE, 'a', encoding='utf-8') as f:
            f.write(json.dumps(dict(wall=round(time.perf_counter(), 3), kind=kind, **said)) + '\n')


def stop_limbs(limbs, timeout=2.0):
    """Stop every native limb pacer thread in `limbs` (a dict of limbs/dicts or an iterable)."""
    items = []
    for v in (limbs.values() if isinstance(limbs, dict) else limbs):
        items.extend(v.values() if isinstance(v, dict) else (v,))
    for limb in items:
        limb._stop.set()
        limb._wake.set()
    for limb in items:
        if limb._thread.is_alive():
            limb._thread.join(timeout=timeout)
        if hasattr(limb, 'close'):
            limb.close(timeout=0.0)


def make_limbs(pairs, make):
    """Build `{name: make(name, world)}`, stopping started limbs if a later one raises."""
    made = {}
    try:
        for name, world in pairs:
            made[name] = make(name, world)
    except BaseException:
        stop_limbs(made)
        raise
    return made


def track_limbs(limbs):
    """Register process-exit teardown for native limbs so timer holds are released cleanly."""
    atexit.register(stop_limbs, limbs)
