"""A live loop's heap held still: no collector pass in the loop, its frames leaving no cycle.

    with collector.Held():                   # the heap so far collected and frozen, the automatic collector off
        while running:
            ... a frame's work, its wait for the next ...

Every frame's objects are freed by their count. A pass held a frame 46-88 ms where an allocation fell (young
threshold 180 000); passes in the loop's idle - its young each idle, the older generations every tenth - walked
~1 ms a frame and 5.5 ms a tenth and found nothing: the robot's page 0 objects of cyclic garbage a frame
(`tools/render/frames.py`). The cycles a page's frame made - a rich layout's render map keyed by the layout,
a ctypes array type made a call - are not made (`terminal.ui.laid`, `tools.cores.stand`); `tests/test_views_stutters`
holds the live pages' loops to none, and a page's drawing worker's memory stood flat over 80 s without a pass. A type
wgpu makes for a read (`ctypes.c_uint8 * n`, cached weakly by ctypes) is a cycle no pass frees here: made once a
size, then found again. A cycle made in a loop all the same waits for the loop's end: `__exit__` gives the collector
back as it was, the next `__enter__` collects whole.
"""
import gc


class Held:

    """A live loop's collector: the heap before it collected and frozen out of every pass, the automatic
    collector off while it runs, no pass in it; as it was again after (`__exit__`)."""

    def __init__(self):
        self.was = gc.isenabled(), gc.get_threshold()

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
