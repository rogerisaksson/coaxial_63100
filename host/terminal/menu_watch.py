"""What the front page runs beside its drawing: the link's watchers, the stand's solids, the model.

    watch = Watch(args, state, reads, moved, hosted)    # none of it started
    watch.start()                                       # up, beside the page
    watch.built(); watch.told()                         # a --frames run: the solids in, the link's first identity in
    watch.retier(); watch.refusta(host)                 # L's and the FuSta dialog's moves
    watch.end()                                         # all of it told to stop, and waited for a moment
"""
import threading
import time

from terminal import code_loaded
from terminal import compiling
from terminal import loader
from terminal import menu_hover
from terminal import menu_link
from terminal import menu_nodes
from terminal import menu_thumbs
from terminal import stand
from terminal import tier
from terminal.ui import worlds

#: How often the sources are looked at, s: a pull beside an open terminal leaves its machines' C behind.
LOOK_S = 3.0
#: What every machine's entry says from the look that finds the code moved till the terminal is begun again.
CHANGED = 'THE CODE HAS CHANGED'
#: How often a `--frames` run looks whether the link's first identity has come, s; how long the way out waits for the
#: page's threads, s, all of them together.
IDENTITY_POLL_S, LEAVE_S = 0.05, 0.15


class Watch:
    """The front page's threads by its command line's `args`, the model read into `state` where `reads`; `moved` is
    called with the port L moves the pages to, `hosted` with the FuSta's host, either None."""

    def __init__(self, args, state, reads, moved=None, hosted=None):
        self.args, self.state, self.reads, self.moved, self.hosted = args, state, reads, moved, hosted
        self.stop, self.linked, self.again = threading.Event(), threading.Event(), threading.Event()
        self.broker_thr = self.learn_thr = self.link_thr = self.warm_thr = None
        self.warmer = menu_hover.HoverWarmer(self.stop, args)

    def start(self):
        """The watchers up, the stand's solids and the model on their way."""
        menu_thumbs.reset_stop()
        self.broker_thr = threading.Thread(target=menu_link.watch_broker, args=(self.stop,), daemon=True)
        self.broker_thr.start()
        threading.Thread(target=self._looking, daemon=True).start()
        self._link_up()
        self.warm_thr = threading.Thread(target=stand.warm, args=(None if self.args.frames else self.stop,), daemon=True)
        self.warm_thr.start()
        if self.reads:
            threading.Thread(target=loader.preload, args=(self.state,), daemon=True).start()

    def _looking(self):
        """The machines asked for again as the sources move; `again` set once two looks alike find this process's own code moved."""
        machines = [machine for machine in (getattr(page, 'COMPILED', None) for page in loader.pages()) if machine is not None]
        was: dict = {}
        while not self.stop.wait(LOOK_S):
            now = {} if self.args.frames else code_loaded.moved()
            if now and now == was:
                self.again.set()
                return
            for machine in machines if now or was else ():
                (compiling.note(machine, CHANGED) if now else compiling.done(machine))
            if not now:
                compiling.look(machines)
            was = now

    def _link_up(self):
        """The pages' port asked what answers on it; the stand-in's identity read where the pages run on that."""
        if self.args.simulated:
            menu_link.BROKER['board'] = False
            self.learn_thr = threading.Thread(target=menu_link.learn, args=(self.args.port, True, self.linked), daemon=True)
            self.learn_thr.start()
        else:
            self.link_thr = threading.Thread(target=menu_link.watch_link, args=(self.args.port, self.linked), daemon=True)
            self.link_thr.start()

    def retier(self):
        """L: the pages' next tier on its port, kept; the link asked again there, what the last
        port's watcher learns after this not kept."""
        name = tier.next_of(None if self.args.simulated else tier.of(self.args.port))
        port = tier.port_of(name)
        with menu_link.BROKER_LOCK:
            self.linked.set()
            self.linked = threading.Event()
            menu_link.BROKER.update(board=None, identity=None, said=None)
        self.args.port, self.args.simulated = port, False
        tier.keep(name, port)
        self.warmer.cancel()
        worlds.let_go()
        menu_nodes.invalidate_capacity()
        if self.moved is not None:
            self.moved(port)
        self._link_up()

    def refusta(self, host):
        """The pages' Soft RT FuSta on `host` from here on."""
        self.args.fusta = host
        self.warmer.cancel()
        worlds.let_go()
        if self.hosted is not None:
            self.hosted(host)

    def built(self):
        """The stand's solids waited for."""
        if self.warm_thr is not None:
            self.warm_thr.join()

    def told(self):
        """The readout's identity waited for: the stand-in's, or what the link's watcher learns by its first probe."""
        if self.learn_thr is not None:
            self.learn_thr.join()
            return
        until = time.monotonic() + menu_link.FIRST_IDENTITY_S
        while (menu_link.BROKER['identity'] is None and menu_link.BROKER['said'] is None
               and time.monotonic() < until):
            time.sleep(IDENTITY_POLL_S)

    def end(self):
        """Everything told to stop, and waited for LEAVE_S."""
        self.stop.set()
        self.linked.set()
        self.warmer.cancel()
        menu_thumbs.stop()
        deadline = time.monotonic() + LEAVE_S
        for thr in (self.link_thr, self.broker_thr, self.learn_thr, self.warm_thr):
            if thr is not None and thr.is_alive():
                thr.join(timeout=max(0.0, deadline - time.monotonic()))
