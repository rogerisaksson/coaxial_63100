"""A loop's panel in a notebook, in the terminal's motif.

The feedback loops in a list with + and -, the selected one's picture, its channels, its
slots' kinds and parameters, save. Every change applies to the running loop at once.
"""
import base64
import io

from machine.rig import ansi
from machine.rig.controller import Feedback
from machine.rig.roles import Part
from machine.rig.wiring import FRAME, LABEL, TITLE, diagram, feedback

NONE = '-'


def _hex(number):
    return '#%02x%02x%02x' % ansi.rgb(number)


#: The terminal's field: black, Consolas, ash labels, teal values, the amber action.
CSS = ('<style>'
       '.machine {background: #000; padding: 8px; font-family: Consolas, monospace}'
       '.machine .widget-label, .machine .widget-html-content {color: %s;'
       ' font-family: Consolas, monospace}'
       '.machine select, .machine input {background: #000; color: %s; border: 1px solid %s;'
       ' font-family: Consolas, monospace}'
       '.machine button {background: #000; color: %s; border: 1px solid %s;'
       ' font-family: Consolas, monospace}'
       '</style>') % (_hex(LABEL), _hex(ansi.TEAL), _hex(FRAME), _hex(ansi.AMBER),
                      _hex(ansi.AMBER))


def _png(text):
    buf = io.BytesIO()
    ansi.image(text).save(buf, 'PNG')
    return buf.getvalue()


def picture(loop, name):
    """One feedback loop drawn as the terminal draws it: PNG bytes."""
    return _png(feedback(loop, name))


def still(loop):
    """The whole loop drawn as the terminal draws it: PNG bytes."""
    return _png(diagram(loop))


def kinds(role):
    """Every part kind this process knows for a slot's role, by name."""
    return sorted(k for k, cls in Part.KINDS.items() if issubclass(cls, role))


def sink_keys(loop):
    return ['%s.%s' % (name, key) for name, sink in loop.sinks.items()
            for key in getattr(sink, 'WRITES', ())] + [k for k in loop.outputs]


class _Controls:

    """The panel's widgets on the running `loop`: the feedback loops listed, the selected one's picture, and its channels',
    slots' and parameters' fields, each change laid on the loop at once; saved to `path` where given."""

    def __init__(self, loop, path, w):
        self.loop, self.path, self.w = loop, path, w
        self.wide, self.fit = {'description_width': '84px'}, w.Layout(width='320px')
        self.listing = w.Select(options=list(loop.feedbacks), rows=6, layout=w.Layout(width='200px'))
        self.named = w.Text(placeholder='new loop', layout=w.Layout(width='200px'))
        self.add, self.drop = w.Button(description='+'), w.Button(description='-')
        for button in (self.add, self.drop):
            button.layout = w.Layout(width='48px')
        self.image = w.Image(format='png')
        self.detail, self.status = w.VBox(), w.HTML()
        self.save = w.Button(description='save' if path else 'save (no path)', disabled=not path)
        self.listing.observe(lambda c: self.show(c['new']), 'value')
        self.add.on_click(self.added)
        self.drop.on_click(self.removed)
        self.save.on_click(lambda _: setattr(self.status, 'value', 'saved %s' % loop.save(path)))
        self.refresh(self.listing.options[0] if self.listing.options else None)

    def channels(self):
        return [NONE] + self.loop.channels()

    def head(self, words):
        """A section's words over its fields."""
        return self.w.HTML('<span style="color:%s">%s</span>' % (_hex(TITLE), words))

    def pick(self, label, options, value, apply):
        """A drop-down of `options`, `apply` told the one picked, None for none."""
        options = options if value in options else options + [value]
        box = self.w.Dropdown(options=options, value=value, description=label, style=self.wide,
                              layout=self.fit)
        box.observe(lambda c: apply(None if c['new'] == NONE else c['new']), 'value')
        return box

    def rewired(self, name, f, field):
        """What lays a picked channel on the loop `f`'s `field`, its picture drawn again."""
        def apply(value):
            setattr(f, field, value)
            self.loop.add(name, f)
            self.image.value = picture(self.loop, name)
        return apply

    def swapped(self, name, f, slot):
        """What lays a new part of a picked kind in the loop `f`'s `slot`, its fields shown again."""
        def apply(kind):
            setattr(f, slot, Part.KINDS[kind]() if kind else None)
            self.loop.add(name, f)
            self.show(name)
        return apply

    def wired(self, name, f):
        """Loop `name`'s channels as fields: its setpoint's, its measurement's, its command's and its sink's."""
        w = self.w
        setpoint = w.Combobox(value=f.setpoint or '', options=self.channels()[1:],
                              description='setpoint', ensure_option=False, style=self.wide,
                              layout=self.fit)
        setpoint.observe(lambda c: self.rewired(name, f, 'setpoint')(c['new'] or None), 'value')
        command = w.Text(value=f.command or '', placeholder='%s/command' % name,
                         description='command', continuous_update=False, style=self.wide,
                         layout=self.fit)
        command.observe(lambda c: self.rewired(name, f, 'command')(c['new'] or None), 'value')
        return [self.head('channels'), setpoint,
                self.pick('measured', self.channels(), f.measured or NONE, self.rewired(name, f, 'measured')), command,
                self.pick('sink', [NONE] + sink_keys(self.loop), f.sink or NONE, self.rewired(name, f, 'sink'))]

    def slotted(self, name, f, slot, role):
        """Loop `name`'s `slot` as fields: the kind of part in it and that part's parameters."""
        part = getattr(f, slot)
        options = kinds(role) if slot == 'regulator' else [NONE] + kinds(role)
        current = type(getattr(part, 'part', part)).__name__ if part is not None else NONE
        rows = [self.head(slot), self.pick('kind', options, current, self.swapped(name, f, slot))]
        if part is None:
            return rows
        for param, value in part.params().items():
            field = self.w.FloatText(value=value, description=param, style=self.wide, layout=self.fit)
            field.observe(lambda c, part=part, param=param: part.configure(
                **{param: c['new']}), 'value')
            rows.append(field)
        return rows

    def show(self, name):
        """Loop `name` selected: its picture and its fields; nothing for None."""
        if name is None:
            self.image.value, self.detail.children = b'', ()
            return
        f = self.loop.feedbacks[name]
        self.image.value = picture(self.loop, name)
        rows = self.wired(name, f)
        for slot, role in Feedback.SLOTS.items():
            rows += self.slotted(name, f, slot, role)
        self.detail.children = rows

    def refresh(self, select=None):
        """The list as the loop has it, `select` or its first selected and shown."""
        listing = self.listing
        listing.options = list(self.loop.feedbacks)
        listing.value = select if select in self.loop.feedbacks else (
            listing.options[0] if listing.options else None)
        self.show(listing.value)

    def added(self, _):
        name = self.named.value.strip() or 'loop%d' % (len(self.loop.feedbacks) + 1)
        self.loop.add(name, Feedback())
        self.named.value = ''
        self.refresh(name)

    def removed(self, _):
        if self.listing.value is not None:
            self.loop.remove(self.listing.value)
            self.refresh()


def panel(loop, path=None):
    """The widget: returned, so a notebook shows it as the cell's value."""
    import ipywidgets as w
    c = _Controls(loop, path, w)

    class Panel(w.VBox):

        """The widget, and a still of the selected loop for a viewer with no kernel."""

        def _repr_mimebundle_(self, **kwargs):
            data = super()._repr_mimebundle_(**kwargs) or {}
            data['text/plain'] = 'the controller panel - run the cell for its controls'
            data['image/png'] = base64.b64encode(c.image.value or still(loop)).decode('ascii')
            return data

    left = w.VBox([c.listing, w.HBox([c.named]), w.HBox([c.add, c.drop]), c.save, c.status],
                  layout=w.Layout(width='220px'))
    box = Panel([w.HTML(CSS), w.HBox([left, c.image]),
                 w.Box([c.detail], layout=w.Layout(max_height='520px', overflow_y='auto'))])
    box.add_class('machine')
    return box
