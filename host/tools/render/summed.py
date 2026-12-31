"""Whether a solid is all that it was joined and cut of: each union and each cut held by its volumes.

    lost = summed.lost(lambda: heliquad_housing.cowl.__wrapped__())     # [a line]: a boolean whose volumes do not add up, and where it was asked

A kernel that joins two bodies whose faces lie on one another may leave a part out and call what is left a valid solid: a housing had no tower for its shaft's bearing so, on one machine, and
had it on another. What two bodies join to is as large as both less what they share, and what is cut is less by what it shared with the tool: the kernel is asked for that too, by itself.
"""
import os
import traceback

#: How much of what a boolean gives may be off what its volumes add up to, mm3, and a share of the larger body: a round face that is cut askew is told to some parts in a hundred thousand.
MM3, SHARE = 1.0, 1e-4
#: The kernel's own booleans of a shape.
BOOLEANS = ('fuse', 'cut')


def _volume(shape):
    return sum(solid.Volume() for solid in shape.Solids())


def _asked():
    """The line of a craft's drawing that asked for a boolean."""
    here, own = os.path.split(os.path.abspath(__file__))
    drawn = [(name, frame.lineno or 0) for frame in traceback.extract_stack() for folder, name in (os.path.split(os.path.abspath(frame.filename)),) if folder == here and name != own]
    return '%s:%d' % drawn[-1] if drawn else '?'


def _apart(name, body, tools, got, share):
    """How far, mm3, what a boolean `got` of a `body` and its `tools` is from what they are: together, less what the body `share`s with them."""
    own, more, common = _volume(body), sum(map(_volume, tools)), sum(_volume(share(body, tool)) for tool in tools)
    return _volume(got) - (own + more - common if name == 'fuse' else own - common), MM3 + SHARE * max(own, more)


def lost(made):
    """[a line]: each union, and each cut by one tool, that `made`() asks for and whose volumes do not add up. A cut by many at once is not told: they share one another's."""
    from cadquery.occ_impl import shapes
    out, busy = [], []

    def held(name, was, share):
        def boolean(self, *tools, **how):
            got = was(self, *tools, **how)
            if busy or len(tools) != 1:
                return got
            busy.append(name)
            off, most = _apart(name, self, tools, got, share)
            busy.clear()
            if abs(off) > most:
                out.append('%s: a %s is %+.0f mm3 off what its bodies are' % (_asked(), name, off))
            return got
        return boolean
    kept = {(kind, name): vars(kind)[name] for kind in (shapes.Shape, shapes.Mixin3D, shapes.Compound) for name in BOOLEANS if name in vars(kind)}
    share = shapes.Shape.intersect
    try:
        for (kind, name), was in kept.items():
            setattr(kind, name, held(name, was, share))
        made()
    finally:
        for (kind, name), was in kept.items():
            setattr(kind, name, was)
    return out
