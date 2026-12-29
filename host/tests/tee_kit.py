"""What stands out through the robot's clothes: the jeans, the mechanism (test_views_cloth)."""
import numpy as np

#: How far out of the tee a corner of the jeans counts as through it, m, and how far along the tee's cloth from its nearest corner it may
#: lie and still be under it, no way past its hem.
OUT_M, BESIDE_M = 0.0005, 0.012


def through(worn, laid):
    """(how many of the jeans' corners stand out through the tee, how far the furthest does, m, how many lie under it) of the clothes `worn`
    (`cloth_worn.Worn`) as `laid` (places, facings): of the jeans what is held at rest, of the tee all but its sleeves."""
    from scipy.spatial import KDTree
    (places, facings), (tee, jeans), tucked = laid, worn.spans, worn.body.sewn.tucked
    body, held = (np.isin(worn.drawn[k][0][0], own).all(axis=1) for k, own in enumerate((tucked.over, tucked.held[0])))
    over, way, own = places[tee][body], facings[tee][body], places[jeans][held]
    near = np.asarray(KDTree(over).query(own)[1])
    off = own - over[near]
    out = np.einsum('nk,nk->n', off, way[near])
    under = np.einsum('nk,nk->n', off, off) - out * out < BESIDE_M ** 2
    return int((out[under] > OUT_M).sum()), float(out[under].max()), int(under.sum())


def within(worn, laid, frames, faces):
    """[how much of each garment of `worn`, as `laid`, lies in the shells it hangs on, a share of its corners]: `frames` the body's, `faces`
    {segment: each of its shells' (n, 4)}, the way a face looks and how far in it lies. The arms' own beside the trunk are the sleeves'."""
    from coaxial.graphics import cloth_world
    out = []
    for garment, span in zip(worn.garments, worn.spans):
        inside = np.zeros(len(laid[0][span]), bool)
        for seg in cloth_world.MEETS[garment.cut.name]:
            turn, spot = frames[worn.index[seg]]
            own = (laid[0][span] - spot) @ turn
            for shell in faces[seg] if seg not in cloth_world.BESIDE else ():
                inside |= (own @ shell[:, :3].T + shell[:, 3]).max(axis=1) < 0.0
        out.append(float(inside.mean()))
    return out
