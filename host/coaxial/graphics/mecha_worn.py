"""What the coaxial build wears over its links: hands, shoes, its seat's nets and its guards."""
from typing import Any

from coaxial.graphics import clothed, formed, guards, mecha_links, plated, sneaker
from coaxial.graphics.gynoid_form import Z0, figure_meshes
from coaxial.graphics.lit import paint
from coaxial.graphics.livery import TUBE
from coaxial.graphics.panels import OPEN


def hands_and_shoes(bare, liked, dressed=False):
    """Return hand and sneaker part tuples for plated or dressed coaxial views, the sneakers white under the jeans."""
    return [] if bare else _hands(liked) + _shoes(paint(sneaker.SNEAKER) if dressed else TUBE)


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


def guards_and_seats(out, liked):
    """Return buttock honeycomb seat nets and coaxial-cleared honeycomb limb and torso guards: laid on the body beside the
    figure `liked`, or with none on the figure's own shell (`plated.own`) - a bench with no likeness drew a robot bare
    of every guard -, and on its bust's and its hips' rise over that (`formed.under`)."""
    placed, frames = clothed.at_rest(out, pose_fn=mecha_links.posed)
    rested = plated.standing(out, frames)
    body = {p[1]: p[-1][0] for p in (liked or ()) if p[0].startswith('form_')
            and (p[1] == 'torso' or p[1].partition('_')[2] in guards.LIMB)} or plated.own(*figure_meshes())
    from coaxial.model.blocks import numpy as np
    rise: dict[str, Any] = formed.under()
    body = {seg: np.vstack([corners, rise[seg]]) if seg in rise else corners for seg, corners in body.items()}
    hard = [c for n, _par, c, _t in rested if n.startswith(('drive_', 'coax_', 'coaxrod_', 'stage_'))]
    surfaces = {seg: plated.beside(corners, placed[seg], hard) for seg, corners in body.items()}
    return plated.seats(placed, rested) + [(name, parent, (), offset, 0.0, mesh)
                                           for name, parent, offset, mesh in guards.laid(surfaces)]
