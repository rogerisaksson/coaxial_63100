"""A rich `Layout` that leaves no cycle behind its frame (`Laid`).

rich holds a layout in two cycles: its render map, the layout itself a key in it, and the placeholder a layout laid
with nothing to show draws, holding its layout. Each frame a tree was laid left that frame's drawing - its layouts,
segments, lines and texts - in cycles the collector alone frees (the menu 86 613 objects, the render page 218 575
over 12 s). The map let go once the lines are out and the placeholder holding its layout weakly, every frame's
objects are freed by their count, and a live loop runs with no collector pass (`machine.process.collector`).
"""
import weakref

from rich.align import Align
from rich.highlighter import ReprHighlighter
from rich.layout import Layout
from rich.panel import Panel
from rich.pretty import Pretty
from rich.text import Text

#: Fewest inner panel rows before reserving a dedicated top chrome row for FPS and badge.
PANELS_TOP_MIN_H = 6


class _Weak:
    """A layout laid with nothing to show, drawn as rich's own placeholder draws one (its name and size on a blue
    panel round the layout), its layout held weakly."""

    highlighter = ReprHighlighter()

    def __init__(self, layout, style=''):
        self._layout = weakref.ref(layout)
        self.style = style

    @property
    def layout(self):
        return self._layout()

    def __rich_console__(self, _console, options):
        width, height, layout = options.max_width, options.height or options.size.height, self.layout
        title = f'{layout.name!r} ({width} x {height})' if layout is not None and layout.name else f'({width} x {height})'
        yield Panel(Align.center(Pretty(layout), vertical='middle'), style=self.style, title=self.highlighter(title),
                    border_style='blue', height=height)


class Laid(Layout):
    """A `Layout` whose placeholder holds it weakly and whose render map is let go once its lines are out:
    nothing here asks for the map again (rich's `refresh_screen` would)."""

    def __init__(self, renderable=None, **kwargs):
        super().__init__(renderable, **kwargs)
        if not renderable:
            self._renderable = _Weak(self)

    def __rich_console__(self, console, options):
        try:
            yield from super().__rich_console__(console, options)
        finally:
            self._render_map = {}


def panel_grid(groups, in_h, height_of):
    """Build a vertical stack of panel rows with top/bottom chrome clearance bands."""
    body = Laid(name='body')
    row_layouts = []
    for r, row in enumerate(groups):
        strip = Laid(name='row%d' % r)
        if len(row) > 1:
            strip.split_row(*[Laid(cell) for cell in row])
            strip.minimum_size = max(height_of(cell) for cell in row)
        else:
            strip.update(row[0])
        if len(row) == 1 and isinstance(row[0], Text):
            strip.size = 1
        row_layouts.append(strip)
    content_h = sum(strip.size or strip.minimum_size or 1 for strip in row_layouts)
    top_h = 1 if in_h >= PANELS_TOP_MIN_H else 0
    spare = in_h - top_h - content_h
    bot_h = 2 if spare >= 2 else (1 if spare >= 1 else 0)
    bands = (([Laid(Text(' '), name='top', size=top_h)] if top_h else [])
             + row_layouts
             + ([Laid(Text(' '), name='bot', size=bot_h)] if bot_h else []))
    body.split_column(*bands)
    return body
