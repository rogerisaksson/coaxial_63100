"""What the coaxial build wears over its links: hands, shoes, its seat's nets and its guards."""
from typing import Any

from coaxial.graphics import cloth_gloved, clothed, formed, guards, mecha_links, plated, sneaker
from coaxial.graphics.gynoid_form import Z0, figure_meshes
from coaxial.graphics.lit import paint
from coaxial.graphics.livery import TUBE
from coaxial.graphics.panels import OPEN
from coaxial.graphics.shapes import faced
from machine.body.guards import clears


def hands_and_shoes(bare, liked, dressed=False):
    """Return hand and sneaker part tuples for plated or dressed coaxial views, the sneakers white under the jeans."""
    return [] if bare else (cloth_gloved.bare() if cloth_gloved.WORN else _hands(liked)) + _shoes(paint(sneaker.SNEAKER) if dressed else TUBE)


def _hands(liked):
    """The hands of the figure `liked` as parts, in the tubes' ink, the triangles its form leaves open left out."""
    from coaxial.model.blocks import numpy as np
    out: list[Any] = []
    liked_list: list[Any] = list(liked or ())
    body = {p[1]: p for p in liked_list if p[0].startswith('form_')}
    hands: list[Any] = [body[s] for s in ('left_hand', 'right_hand') if s in body]
    if not hands:
        hands = [p for p in liked_list if p[0] in ('like_left_hand', 'like_right_hand')]
    for name, parent, *rest in hands:
        joints, offset = (rest[0], rest[1]) if len(rest) == 3 else ((), rest[0])
        c, t, u, m = rest[-1]
        t = t[~(m[t] == OPEN).any(axis=1)]
        used, inv = np.unique(t, return_inverse=True)
        out.append((name, parent, joints, offset, 0.0,
                    (c[used], inv.reshape(-1, 3), u[used], np.full(len(used), TUBE, np.uint32))))
    return out


def _shoes(ink):
    """The two sneakers as parts, their uppers in `ink`."""
    from coaxial.model.blocks import numpy as np
    out: list[Any] = []
    for side in ('left', 'right'):
        for seg, (c, t, u, _m) in sneaker.feet(side).items():
            out.append(('shell_' + seg, seg, (), Z0, 0.0, (c, t, u, np.full(len(c), ink, np.uint32))))
        for sname, par, off, ms in sneaker.soles(side):
            out.append((sname, par, (), off, 0.0, ms))
    return out


#: The mechanism's parts a guard clears and its struts stand on, by their names' starts: the drives, the links, the rods,
#: the shoulders' stages and the neck's.
HARD = ('drive_', 'coax_', 'coaxrod_', 'stage_', 'mecha_neck')


def _surfaced(liked):
    """{segment: the surface its guards are laid on, told by points over its faces}: the body's beside the figure
    `liked`, or with none the figure's own shell (`plated.own`) - a bench with no likeness drew a robot bare of every
    guard -, and its bust's and its hips' rise over that (`formed.under`)."""
    from coaxial.model.blocks import numpy as np
    body = {p[1]: faced(*p[-1][:2]) for p in (liked or ()) if p[0].startswith('form_')
            and (p[1] == 'torso' or p[1].partition('_')[2] in guards.LIMB)} or plated.own(*figure_meshes())
    rise: dict[str, Any] = formed.under()
    return {seg: np.vstack([points, rise[seg]]) if seg in rise else points for seg, points in body.items()}


def _beside(body, placed, rested):
    """({segment: (its surface's corners, the mechanism's points by it)}, {segment: its guards' struts' stand}): the
    mechanism of `rested` told by points on its faces (`shapes.faced`) - by its corners alone a guard cleared
    a part only where a corner of it stood, however the weld had laid them -, and each strut ended on the first of them
    it meets on its way to its tube (`stood.stand`), of its own limb's alone (`machine.body.guards.clears`). The trunk's as far out as its chest's drives stand and no further
    aside than its own width, as its sketch counts them (`leg_worn.CHEST_R`): within a limb's reach of its axis the bust's
    cups never saw the drives they lie over, and cut their fronts."""
    from tools.render import leg_worn, stood
    faces = [(par, faced(c, t)) for n, par, c, t in rested if n.startswith(HARD)]
    wide = {'torso': (leg_worn.CHEST_R, leg_worn.CHEST_X)}
    by = {seg: plated.beside(corners, placed[seg], [at for par, at in faces if par in clears(seg)], *wide.get(seg, ()))
          for seg, corners in body.items()}
    return by, {seg: stood.stand(points) for seg, (_corners, points) in by.items() if len(points)}


def guards_and_seats(out, liked):
    """Return buttock honeycomb seat nets and coaxial-cleared honeycomb limb and torso guards: laid on the surface under
    them (`_surfaced`), each clear of the mechanism by it and each strut stood on the first part it meets (`_beside`)."""
    placed, frames = clothed.at_rest(out, pose_fn=mecha_links.posed)
    rested = plated.standing(out, frames)
    surfaces, stands = _beside(_surfaced(liked), placed, rested)
    laid = guards.laid(surfaces, stands=stands)
    return plated.seats(placed, rested) + [(name, parent, (), offset, 0.0, mesh) for name, parent, offset, mesh in laid]
