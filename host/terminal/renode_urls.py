"""The Renode URLs of the robot's buses (`limb_urls`): a Renode a board, or a limb's boards on one."""
import urllib.parse

from coaxial.simulated.link import SIMULATED_BUSES
from machine.rig.links import EMULATOR_URL
from machine.senses import edge
from tools.emu.probes import split
from tools.emu.protocol_emulator import BODIES

#: The head of an emulated board's URL, its query after.
EMULATOR = EMULATOR_URL + '?'


def limb_url(port, bus):
    """The Renode URL of the robot's bus `bus` (a label of `coaxial.simulated.link`'s fleet): its boards in the
    body's world for it at the line's error rate, what `port` asks laid over that."""
    asked = dict(urllib.parse.parse_qsl(urllib.parse.urlsplit(str(port)).query))
    return EMULATOR + urllib.parse.urlencode(
        {'limb': bus, 'nodes': len(SIMULATED_BUSES[bus][1]), 'world': BODIES['humanoid'][bus],
         'ber': edge.LINE_BER, **asked})


def limb_urls(port, bus, cores=None, count=None):
    """Per-unit Renode URLs for bus `bus`: 1 Renode per board when `cores` holds them, else `split`."""
    asked = dict(urllib.parse.parse_qsl(urllib.parse.urlsplit(str(port)).query))
    total_b = len(SIMULATED_BUSES[bus][1])
    n_boards = total_b if count is None else max(1, min(total_b, int(count)))
    if 'nodes' in asked:
        return [limb_url(port, bus)] * n_boards
    groups = split(n_boards, n_boards if cores is None else max(1, int(cores)))
    out = []
    for first, nodes in groups:
        url = EMULATOR + urllib.parse.urlencode(
            {'limb': bus, 'nodes': nodes, 'first': first, 'world': BODIES['humanoid'][bus],
             'ber': edge.LINE_BER, **asked})
        out.extend([url] * nodes)
    return out
