"""What runs where, on every band: this host and each node, green, yellow or red (devices.versions)."""
from rich.text import Text

from coaxial.devices import versions


def chips(port=None):
    """The band's version chips: this host's, then each node met at `port` - every one met where none is named -
    in its colour (theme `version.*`), a count a colour past `versions.MOST` nodes."""
    out = Text()
    for words, colour in versions.chips(port):
        out.append(' %s ' % words, style='version.%s' % colour)
        out.append(' ', style='bar.dim')
    return out
