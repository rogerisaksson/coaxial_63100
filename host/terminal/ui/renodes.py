"""The Renodes this terminal runs, counted for the band beside the lit EMU chip (`stage.modes`).

    renodes.counted()     # the Renode processes under this terminal now, however deep; None till first counted
    renodes.label()       # 'RENODE 4', a braille spinner for the count while it is not known
"""
import threading
import time

#: How often the Renodes this terminal runs are counted, s: the band's count a quarter of a second behind at most,
#: read off the frame loop.
RENODES_EVERY_S = 0.25
#: [the count - None till counted -, its counting thread] (`counted`).
_RENODES: list = [None, None]


def invalidate():
    """Drop the cached count so the next read uses live managed PIDs or shows a spinner until re-counted."""
    _RENODES[0] = None


def _own_pids():
    """Live PIDs of Renode instances registered in `protocol_emulator` inside this process."""
    try:
        from tools.emu import protocol_emulator
    except ImportError:
        return frozenset()
    return protocol_emulator.live_pids()


def _spare_pids():
    """Live PIDs of unclaimed spare Renode processes held in `tools.emu.warm`."""
    try:
        from tools.emu import warm
    except ImportError:
        return frozenset()
    return warm.spare_pids()


def walk_renodes(root_pid, exclude=frozenset()):
    """Fallback descendant walk when `psutil.Process.children` hits AccessDenied on one child."""
    import psutil
    kids = {}
    names = {}
    for proc in psutil.process_iter(['pid', 'ppid', 'name']):
        try:
            pid, ppid, name = proc.info['pid'], proc.info['ppid'], proc.info['name'] or ''
        except psutil.Error:
            continue
        kids.setdefault(ppid, []).append(pid)
        names[pid] = name
    seen, stack, found = {root_pid}, list(kids.get(root_pid, ())), 0
    while stack:
        pid = stack.pop()
        if pid in seen:
            continue
        seen.add(pid)
        found += pid not in exclude and names.get(pid, '').lower().startswith('renode')
        stack.extend(kids.get(pid, ()))
    return found


def _count(me):
    """The Renode processes under process `me` now, or None where its children could not be listed: each child read
    alone - one gone between the list and its name passed over, not the count. Given up whole on any one gone, the
    count on the robot's page, whose processes come and go, stood at 0. Unclaimed warm spares are excluded."""
    import psutil
    own = _own_pids()
    excluded = own | _spare_pids()
    try:
        children = me.children(recursive=True)
    except psutil.AccessDenied:
        return len(own) + walk_renodes(me.pid, excluded)
    except psutil.Error:
        return len(own) or None
    found = 0
    for each in children:
        try:
            found += each.pid not in excluded and each.name().lower().startswith('renode')
        except psutil.Error:
            continue
    return len(own) + found


def counted():
    """The Renode processes this terminal runs now, under it however deep - a board page's its own, a quad's under
    its flight's process -, None till first counted; counted every RENODES_EVERY_S by a thread of its own, the
    process table read off the frame loop."""
    if _RENODES[1] is None:
        def count():
            import psutil
            me = psutil.Process()
            while threading.main_thread().is_alive():   # the terminal on its way out: the count with it
                got = _count(me)
                if got is not None:
                    _RENODES[0] = got
                time.sleep(RENODES_EVERY_S)
        _RENODES[1] = threading.Thread(target=count, name='renodes', daemon=True)
        _RENODES[1].start()
    own_n = len(_own_pids())
    cached = _RENODES[0]
    if cached is None:
        return own_n if own_n > 0 else None
    return max(own_n, cached)


def label(now=None):
    """'RENODE n', the Renodes under this terminal (`counted`) - a braille spinner for n while not yet known, never
    a 0 it has not counted."""
    found = counted()
    if found is None:
        from terminal.compiling import SPIN, SPIN_HZ
        now = time.monotonic() if now is None else now
        return 'RENODE %s' % SPIN[int(now * SPIN_HZ) % len(SPIN)]
    return 'RENODE %d' % found
