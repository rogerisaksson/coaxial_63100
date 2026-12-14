"""The Renodes this terminal runs, counted for the band beside the lit EMU chip (`stage.modes`).

    renodes.counted()     # the Renode processes under this terminal now, however deep
"""
import threading
import time

#: How often the Renodes this terminal runs are counted, s: a count a second for the band, off the frame loop.
RENODES_EVERY_S = 1.0
#: [the count, its counting thread] (`counted`).
_RENODES = [0, None]


def counted():
    """The Renode processes this terminal runs now, under it however deep - a board page's its own, a quad's under
    its flight's process -, counted every RENODES_EVERY_S by a thread of its own: the process table read off the
    frame loop."""
    if _RENODES[1] is None:
        def count():
            import psutil
            me = psutil.Process()
            while threading.main_thread().is_alive():   # the terminal on its way out: the count with it
                try:
                    _RENODES[0] = sum(1 for each in me.children(recursive=True)
                                      if each.name().lower().startswith('renode'))
                except psutil.Error:
                    pass
                time.sleep(RENODES_EVERY_S)
        _RENODES[1] = threading.Thread(target=count, name='renodes', daemon=True)
        _RENODES[1].start()
    return _RENODES[0]
