"""A loop's cycle collector run in its idle time on a fixed cadence, not where an allocation falls.

    with collector.Idle() as swept:          # the heap so far frozen out, the automatic collector off
        while running:
            ... a frame's work ...
            swept.idle()                     # in the wait for the next frame: its young, older on their cadence

Held to a young threshold of 180 000, the robot's page collected in two frames of 1000 - 46 and 59 ms, the
frame 80-93 ms -; at 20 000 every pass 37-45 ms; at 2 000 frames still past 50 ms (`tools.render.frames`). A
pass's wall follows what it walks, the page's objects scattered over a large heap. Here the young is collected
each idle - a frame's worth, ~1 ms -, the older generations whole every OLD_EVERY idles, their survivors frozen
after: each such pass walks what was promoted since the last, not the view's whole heap again - the page's first,
its warm-up's caches in it, 85.7 ms; ten seconds' promotions 45 ms, a second's 11-15 ms, the frame past its
beat; ten frames' 5-6 ms, the frame within it. A frozen object is still freed by its count; a cycle it joins later
waits for the loop's end (`__exit__` unfreezes, the next `__enter__` collects whole).
"""
import gc

#: The older generations collected whole - their survivors frozen after - every this many idles.
OLD_EVERY = 10


def _kept():
    return None


class Idle:

    """The collector of a loop in its idle time (`idle`): the heap before it frozen out of every pass, the
    automatic collector off while it runs; as it was again after (`__exit__`)."""

    def __init__(self):
        self.idles, self.was = 0, (gc.isenabled(), gc.get_threshold())

    def __enter__(self):
        self.was = gc.isenabled(), gc.get_threshold()
        gc.collect()
        gc.freeze()
        gc.disable()
        return self

    def __exit__(self, *exc_info):
        enabled, threshold = self.was
        gc.set_threshold(*threshold)
        gc.unfreeze()
        (gc.disable, gc.enable)[enabled]()
        return False

    def idle(self):
        """An idle of the loop: the young collected, every OLD_EVERY the older generations whole and their
        survivors frozen. The generation collected."""
        self.idles += 1
        generation = (0, 2)[self.idles % OLD_EVERY == 0]
        gc.collect(generation)
        (_kept, gc.freeze)[generation == 2]()
        return generation
