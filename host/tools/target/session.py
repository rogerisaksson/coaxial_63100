#!/usr/bin/env python3
"""Hold the board's port so more than one thing can use it.

    python tools/target/session.py                 # serve COM4 until Ctrl+C
    python tools/target/session.py --port COM7
    python tools/target/session.py --status        # what is serving, if anything

The views, the session dashboard, switch.py, the MCP server and one-off
scripts reach the broker when it is up and open the port directly when it
is not; none is told which.

The board is one slave on one wire: requests are serialised, so two clients
interleave whole transactions, never frames. The broker shares the port, not
the wire.
"""
import argparse
import os
import signal
import sys
from contextlib import suppress

from coaxial.comm import broker
from machine.rig import links
from terminal.ui.screen import say


def status():
    """What is serving, and whether it actually answers."""
    said = broker.serving()
    if not said:
        say('ok', 'session', 'nothing is serving - every tool opens its own')
        return 0

    reached = broker.attach((said.get('host', broker.HOST),
                             said.get('tcp', broker.PORT)))
    if reached is None:
        # The file outlives a process that was killed, and a stale address
        # reads exactly like a live one until the connect fails.
        say('warn', 'session', 'a stale address for %s, pid %s - nothing '
                               'answers on it' % (said.get('serial'),
                                                  said.get('pid')))
        return 1

    say('ok', 'session', '%s, pid %s, %d baud'
        % (reached.port, said.get('pid'), reached.baud))
    reached.close()
    return 0


#: Process command-line markers identifying a running broker instance.
_BROKER_MARKERS = (os.path.basename(__file__).lower(), broker.__name__.rsplit('.', 1)[-1].lower())


def _is_broker_pid(pid):
    """Whether `pid` still refers to a running broker/session process."""
    try:
        import psutil
        cmd = ' '.join(psutil.Process(pid).cmdline()).lower()
        return any(marker in cmd for marker in _BROKER_MARKERS)
    except ImportError:
        return True
    except Exception:
        return False


def force():
    """Stop a serving broker outright, sessions or not."""
    said = broker.serving()
    if not said:
        say('ok', 'session', 'nothing is serving')
        return 0

    where = (said.get('host', broker.HOST), said.get('tcp', broker.PORT))
    if broker.stand_down(where):
        say('ok', 'session', 'it stood down on its own - nobody was using it')
        return 0

    pid = said.get('pid')
    try:
        pid_int = int(pid)
    except (TypeError, ValueError) as exc:
        say('fail', 'session', 'could not stop pid %s: %s' % (pid, exc))
        return 1
    if not _is_broker_pid(pid_int):
        say('warn', 'session', 'stale address file for pid %s (not a broker); removing' % pid_int)
        with suppress(OSError):
            os.remove(broker.WHERE)
        return 0
    say('warn', 'session', 'stopping pid %s, and every session on it' % pid_int)
    try:
        os.kill(pid_int, signal.SIGTERM)
    except OSError as exc:
        say('fail', 'session', 'could not stop pid %s: %s' % (pid_int, exc))
        return 1

    with suppress(OSError):
        os.remove(broker.WHERE)
    say('ok', 'session', 'port given back - the next session opens its own')
    return 0


def main():
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--port', default=links.PORT)
    p.add_argument('--baud', type=int, default=links.BAUD)
    p.add_argument('--hold', action='store_true',
                   help='stay up with no clients; otherwise the last session out takes it down')
    p.add_argument('--status', action='store_true')
    p.add_argument('--force', action='store_true',
                   help='stop a broker even though sessions hold it - for one '
                        'whose link is dead, where the refusal protects '
                        'sessions that cannot talk anyway')
    a = p.parse_args()

    if a.status:
        return status()

    if a.force:
        return force()

    if broker.attach() is not None:
        say('fail', 'session', 'one is already serving - see --status')
        return 1

    say('ok', 'serving', '%s at %d baud on %s:%d'
        % (a.port, a.baud, broker.HOST, broker.PORT))
    say('wait', 'holding',
        'Ctrl+C to give the port back' if a.hold
        else 'until the last session goes, or Ctrl+C')
    with suppress(KeyboardInterrupt):
        broker.serve(a.port, a.baud, until_idle=not a.hold)
    say('ok', 'session', 'port given back')
    return 0


if __name__ == '__main__':
    sys.exit(main())
