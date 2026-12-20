"""A craft's boards armed for its flight: stand-ins in turn, Renode's side by side, started at once."""
import threading
from concurrent.futures import ThreadPoolExecutor

from coaxial.simulated.sto import PILOT_VOLTS


def armed(flown, rigs, models, side_by_side, told):
    """(the rotors `flown.arm` armed of `rigs` under `models`, in their order; the first arming's
    failure, or None): emulated boards `side_by_side` - their arming waits on Renode's clock and its
    bus, 11 s a board one after another -, each held with its STO armed till every one is and the bus
    piloted once (`stood`), then each held armed at its rotor's start (`go`) till every one is, then
    all started at once on that command: started as each was armed, their rotors came up
    a board's arming's jitter apart. The stand-ins one after another, as they compute; `told` (k, n)
    as the k-th of n is armed."""
    outcomes, pairs = [], list(zip(rigs, models))     # the barriers' parties: the boards armed, no more
    if side_by_side:
        count, lock, armed = len(pairs), threading.Lock(), [0]
        # Every board's STO armed, then each bus's pilot once from the SIL (the barrier's action) - a board a
        # Renode, a bus a board; every board armed, then all started.
        def pilot():
            for rig in {rig.port: rig for rig, _model in pairs}.values():
                rig.pilot(PILOT_VOLTS)
        piloted = threading.Barrier(count, action=pilot)
        start = threading.Barrier(count)

        def go():
            with lock:
                armed[0] += 1
                told(armed[0], count)
            start.wait()

        def arm(pair):
            try:
                return flown.arm(pair[0], rotor_m=pair[1], go=go, stood=piloted.wait)
            except BaseException:
                piloted.abort()   # the others' pilot and start given up: one board short, none flies
                start.abort()
                raise
        with ThreadPoolExecutor(max_workers=count) as pool:
            futures = [pool.submit(arm, pair) for pair in pairs]
        outcomes = [(None, f.exception()) if f.exception() is not None else (f.result(), None) for f in futures]
    else:
        for k, pair in enumerate(pairs, 1):
            try:
                outcomes.append((flown.arm(pair[0], rotor_m=pair[1]), None))
            except BaseException as exc:
                outcomes.append((None, exc))
                break
            told(k, len(pairs))
    failed = [exc for _rotor, exc in outcomes if exc is not None]
    return ([rotor for rotor, _exc in outcomes if rotor is not None],
            next((exc for exc in failed if not isinstance(exc, threading.BrokenBarrierError)), None)
            or next(iter(failed), None))
