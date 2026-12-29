"""Red lines said under the tube, said again on the shell's screen once the tube is off."""
import functools

from terminal.ui import window

#: The red lines said while the tube held the alternate screen (`window.HELD`) - each red `say`, a page's traceback and
#: the line the loader holds the page with (`loader.run_page`, `loader.held`) -, drawn over there by the front page:
#: each the call that said it (`red`), said again on the shell's screen once the tube is off (`said_again`), in order,
#: the shell's scrollback keeping them.
FAILED: list = []


def red(how, *words):
    """A red line said now by `how(*words)`, and kept to be said so again where the tube holds the screen (FAILED)."""
    how(*words)
    if window.HELD[0]:
        FAILED.append(functools.partial(how, *words))


def later(how, *words):
    """A red line for the shell's screen alone, by `how(*words)`: kept where the tube holds the screen (FAILED), whose page
    says it its own way; said now where none does."""
    if window.HELD[0]:
        FAILED.append(functools.partial(how, *words))
    else:
        how(*words)


def said_again():
    """The red lines kept (FAILED) said again where the cursor stands, each as it was said, and let go."""
    for again in FAILED:
        again()
    FAILED.clear()
