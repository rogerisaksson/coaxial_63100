#!/usr/bin/env python3
"""A craft's FuSta: its flight, its law and its drives, on a machine of its own for any terminal.

    python terminal/fusta_craft.py heliquad                     # any craft: quad, helicopter, heliquad, ornithopter, aerobat
    python terminal/fusta_craft.py quad --port 6311 --emulated  # its boards on Renode
    python terminal/views/show_heliquad.py --fusta 192.168.1.50 # its page, on another machine

As the robot's (`machine.process.fusta_net`): the soft loop runs here at its own pace, the terminal only draws what it is told and
says how far it has shown; every state passes the C supervisor (`wbc_fusa`), its bound a rotor's speed, that takes the drives'
torque away when the link falls silent. What it needs is little beside the robot's: a pass of the heliquad's law is 3.3 us on
one core of a desk, and the same C for a Cortex-M7 59 kB and some 40 000 cycles, a twentieth of a 2 ms tick of the STM32H753
the boards themselves are (docs/findings/heliquad.md).
"""
import argparse
import importlib
import os
import sys
import time

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from machine import aircraft  # noqa: E402
from machine.process import fusa_bridge, fusta_net, fusta_wire  # noqa: E402
from machine.rig.links import EMULATOR_URL  # noqa: E402
from terminal.views.quad import craft_hud, flying  # noqa: E402

#: How long between two looks at whether the flight still lives, s, and the supervisor's wait on a silent link.
LOOK_S, SILENT_S = 0.2, 2.0


class Served(flying.Flying):

    """A craft's flight as a FuSta serves it: its states alone, a fault in it raised here."""

    def latest(self, into=None):
        """The newest state, each since the last look put `into`, its linking's steps left out."""
        out: list = []
        last = super().latest(into=out)
        fault = next((state.get('error') for state in out if 'error' in state), None)
        if fault is not None:
            raise RuntimeError('the flight: ' + fault.strip().splitlines()[-1])
        if into is not None:
            into.extend(state for state in out if 'linking' not in state and 'unlinking' not in state)
        return last

    def heard(self):
        """What a robot's world has heard: a craft hears nothing."""
        return ()


def flight(craft, emulated=False):
    """The flight of `craft` as its page would lay it, its boards stand-ins or on Renode."""
    module, flown = importlib.import_module('machine.aircraft.' + craft), importlib.import_module('terminal.views.%s.flight' % craft)
    count = len(getattr(flown, 'ROTORS', craft_hud.ROTORS))
    return Served(module, flown, count, port=EMULATOR_URL if emulated else None), count


def serve(craft, host, port, emulated=False):
    """A `FuStaServer` of the flight of `craft` at (`host`, `port`), a bound a rotor on its supervisor."""
    world, count = flight(craft, emulated)
    try:
        return fusta_net.FuStaServer(host=host, port=port, world_factory=lambda _spec: world,
                                     fusa_bridge=fusa_bridge.for_rotors(count, watchdog_s=SILENT_S))
    except BaseException:
        world.close()
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('craft', choices=sorted(aircraft.CRAFTS))
    parser.add_argument('--bind', default='0.0.0.0', help='the interface the server listens on')
    parser.add_argument('--port', type=int, default=fusta_wire.DEFAULT_PORT)
    parser.add_argument('--emulated', action='store_true', help='the boards on Renode, not stand-ins')
    args = parser.parse_args(argv)
    server = serve(args.craft, args.bind, args.port, args.emulated)
    print('FuSta of the %s on %s:%d (UDP %d)' % (args.craft, *server.address, server.udp_port), flush=True)
    try:
        while server.world.alive():
            time.sleep(LOOK_S)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
