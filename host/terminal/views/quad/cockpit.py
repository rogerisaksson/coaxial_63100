"""The cockpit's figures off a flight: what its drives take of the pack together, against their top.

    watts, rated, top = cockpit.drawn(flight, rotors)   # W now, at I_MAX's top, at I_WEP's top - every stage's
"""
import functools

from machine.aircraft import pull


@functools.lru_cache(maxsize=None)
def stage_top(amps, rotor=pull.ROTOR):
    """What a drive's stage takes at most on a clamp of `amps`, W: at its steady top on a full pack (`pull.ceiling`),
    every amp across its magnets."""
    return pull.watts(pull.ceiling(pull.FULL_VOLTS, amps, rotor), amps, amps, rotor)


def drawn(flight, rotors):
    """(What the drives take of the pack together now - their stages' copper and back-EMF, braking less than none
    (`flightpack.drawn`) -, what they can on I_MAX, on I_WEP), W."""
    models = [rotor.get('rotor', pull.ROTOR) for rotor in rotors]
    return (float((flight.get('cells') or {}).get('watts', 0.0)),
            sum(stage_top(pull.I_MAX, model) for model in models),
            sum(stage_top(pull.I_WEP, model) for model in models))
