"""The STO chain in a word for the top row: lit while the pilot supplies the gate drivers.

Read off the gate drivers' state by a watcher on the view's rig: lit while the master's pilot is
heard, the chain releases FAULTOUT (PE15) and the drivers are supplied; otherwise dim, with why.
"""
import threading
import time
from typing import Any

from rich.text import Text

from coaxial.devices.gates import GateStage
from coaxial.errors import RigError
from coaxial.model.inverter import GATE_UVLO_V

#: How often the watcher reads, s, and how long a view-fed reading stays fresh before `watch` polls.
EVERY_S = 0.5
FRESH_S = 2.0 * EVERY_S

#: The gate drivers' state last read, or None: the one the band shows, with the view-feed timestamp.
SEEN: dict[str, Any] = {'state': None, 'fed_at': 0.0}


def note(state):
    """Record a fresh gate-driver state read by the active view so `watch` skips redundant bus polls."""
    if state is not None:
        SEEN['state'] = state
        SEEN['fed_at'] = time.perf_counter()


def watch(rig):
    """Read the chain every EVERY_S while `rig` is open; stopped and joined on `rig.close()`. A read refused
    leaves no state: kept, a board gone quiet showed its last STO ON."""
    stop = threading.Event()

    def run():
        while not stop.is_set() and rig.session is not None:
            if time.perf_counter() - SEEN['fed_at'] >= FRESH_S:
                try:
                    SEEN['state'] = rig.board.gate_drivers.state()
                except (RigError, OSError, AttributeError, KeyError):
                    SEEN['state'] = None
            stop.wait(EVERY_S)
        SEEN['state'] = None
        SEEN['fed_at'] = 0.0

    thread = threading.Thread(target=run, name='sto watch', daemon=True)

    def halt():
        stop.set()
        if thread.is_alive() and threading.current_thread() is not thread:
            thread.join(2.0)

    on_close = getattr(rig, '_on_close', None)
    if isinstance(on_close, list):
        on_close.append(halt)
    thread.start()
    return halt


def flag(state):
    """(word, why) for the chain in `state`, or None where the board says nothing of it (before
    MINOR 23). With AFE_ON low the pins read mid-scale and PE15 alone is heard."""
    if not state or state.get('nfault') is None:
        return None
    want = dict(GateStage.INTERLOCK)
    afe, vgate = state['afe_on'], state['vgate_mv']
    # Unread while the current loop holds the converters: PE15, U9's enable, alone.
    supplied = (not afe) or vgate is None or vgate >= GATE_UVLO_V * 1e3
    if state['nfault'] and supplied:
        return 'STO ON', ''
    if not afe:
        return 'STO OFF', 'AFE off'
    # The pins are unread while the drive holds the converters: judged only where read.
    if state.get('pilot_ok') and state['pilot_microvolts'] < want['Cinj'] * 1e6:
        return 'STO OFF', 'no pilot'
    if state.get('level_ok') and state['level_microvolts'] < want['Clevel'] * 1e6:
        return 'STO OFF', 'no keepalive'
    return 'STO OFF', 'PGD' if not state['nfault'] else 'no supply'


def chip():
    """The chip, or None: sodium while the drivers are supplied, the band's own dim otherwise."""
    said = flag(SEEN['state'])
    if said is None:
        return None
    word, why = said
    if not why:
        return Text(' %s ' % word, style='chip.sto')
    return Text(' %s: %s ' % (word, why), style='chip.sto.off')
