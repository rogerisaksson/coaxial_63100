"""What of the robot's jeans stands out through the tee worn over them (test_views_cloth)."""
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
