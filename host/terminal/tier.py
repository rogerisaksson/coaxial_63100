"""The terminal's tier, SIM, EMU or NAT: the boards its pages run on, kept from run to run.

    tier.kept()               # ('SIM', 'native://') on a first run, else the last run's
    tier.next_of('SIM')       # 'EMU': the front page's L steps through TIERS
    tier.port_of('NAT')       # the board's serial port, the one kept asked first
    tier.keep('EMU', 'emulator://')
    tier.of('emulator://')    # 'EMU'

SIM is software in the loop: the firmware's own C on this host (`native://`, `tools.cores.native`).
EMU is the firmware's image on Renode (`emulator://`). NAT is the board itself on its serial port,
or a HIL rig on it: a session asks the port named alone, never another in its stead
(`coaxial.comm.session.open_session`). The stand-in (`--simulated`) is none of them.
"""
import json
import os

from machine.rig.links import EMULATOR_URL, NATIVE_URL

#: The tiers in the order L steps through them, the first a first run's.
TIERS = ('SIM', 'EMU', 'NAT')
#: The URL a software tier's pages open; NAT's port is the board's own.
URLS = {'SIM': NATIVE_URL, 'EMU': EMULATOR_URL}
#: Where the tier is kept: beside the terminal's stall log (`terminal.ui.frame_watch.STALL_LOG`).
KEPT = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'), 'coaxial_63100',
                    'tier.json')


def of(port):
    """The tier a port names: SIM on native://, EMU on emulator://, NAT on a serial port."""
    return next((name for name, url in URLS.items() if str(port).startswith(url)), 'NAT')


def next_of(name):
    """The tier after `name` in TIERS, the first after the stand-in's None."""
    return TIERS[(TIERS.index(name) + 1) % len(TIERS)] if name in TIERS else TIERS[0]


def port_of(name, held=None):
    """The port tier `name` runs on: its URL; NAT's the serial port `held` where this host lists it,
    else the first it lists - a debug probe's before an adapter's -, else `held` or ''."""
    if name in URLS:
        return URLS[name]
    from coaxial.comm import ports
    listed = [device for device, _kind in sorted(ports.kinds(), key=lambda p: p[1] != ports.PROBE)]
    if held in listed:
        return held
    return listed[0] if listed else held or ''


def kept():
    """(tier, port) as the last run kept them; SIM's where none did or what it kept is unreadable."""
    try:
        with open(KEPT, encoding='utf-8') as f:
            got = json.load(f)
    except (OSError, ValueError):
        got = {}
    name = got.get('tier') if isinstance(got, dict) and got.get('tier') in TIERS else TIERS[0]
    return name, port_of(name, got.get('port') if name == 'NAT' else None)


def keep(name, port):
    """Tier `name` on `port`, the next run's."""
    os.makedirs(os.path.dirname(KEPT), exist_ok=True)
    with open(KEPT, 'w', encoding='utf-8', newline='\n') as f:
        json.dump({'tier': name, 'port': port}, f)
