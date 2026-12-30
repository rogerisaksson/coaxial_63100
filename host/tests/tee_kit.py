"""What stands out through the robot's clothes, and how its tee's back hangs (test_views_cloth)."""
import math

import numpy as np

#: How far out of the tee a corner of the jeans counts as through it, m, and how far along the tee's cloth from its nearest corner it may
#: lie and still be under it, no way past its hem.
OUT_M, BESIDE_M = 0.0005, 0.012
#: Where more of the tee is looked for beyond a corner that stands out, m: so far on the way its nearest corner of the tee faces, and how near
#: one of it is to lie over it. In the belly's folds, as the robot bows, the jeans' waist lies between two layers: out of the one, under the other.
BEYOND_M, OVER_M = (0.012, 0.022, 0.032, 0.042, 0.052, 0.062, 0.072, 0.082, 0.092), 0.008
#: The middle of a tee's back: within how far of the robot's, and how near a height a corner lies to be of it, m: the middle one of those, for
#: the furthest back of them is a fold's.
MIDDLE_M, NEAR_M = 0.05, 0.03


def through(worn, laid):
    """(how many of the jeans' corners stand out through the tee with none of it beyond them, how far the furthest does, m, how many lie under
    it) of the clothes `worn` (`cloth_worn.Worn`) as `laid` (places, facings): of the jeans what is held at rest, of the tee all but its
    sleeves."""
    from scipy.spatial import KDTree
    (places, facings), (tee, jeans), tucked = laid, worn.spans, worn.body.sewn.tucked
    body, held = (np.isin(worn.drawn[k][0][0], own).all(axis=1) for k, own in enumerate((tucked.over, tucked.held[0])))
    over, way, own = places[tee][body], facings[tee][body], places[jeans][held]
    tree = KDTree(over)
    near = np.asarray(tree.query(own)[1])
    off = own - over[near]
    out = np.einsum('nk,nk->n', off, way[near])
    under = np.einsum('nk,nk->n', off, off) - out * out < BESIDE_M ** 2
    through_ = np.flatnonzero(under & (out > OUT_M))
    beyond = own[through_][:, None] + np.array(BEYOND_M)[:, None] * way[near[through_]][:, None]
    through_ = through_[~(np.asarray(tree.query(beyond)[0]) < OVER_M).any(axis=1)] if len(through_) else through_
    return len(through_), float(out[through_].max(initial=0.0)), int(under.sum())


def within(worn, laid, frames, faces):
    """[how much of each garment of `worn`, as `laid`, lies in the shells it hangs on, a share of its corners]: `frames` the body's, `faces`
    {segment, or link (`cloth_shells.LINKS`): each of its shells' (n, 4)}, the way a face looks and how far in it lies. The arms' own beside
    the trunk are the sleeves'."""
    from coaxial.graphics import cloth_shells, cloth_world
    out = []
    for garment, span in zip(worn.garments, worn.spans):
        inside = np.zeros(len(laid[0][span]), bool)
        for seg in {*cloth_world.MEETS[garment.cut.name], *cloth_shells.LINKS}:
            turn, spot = frames[worn.index[seg]]
            own = (laid[0][span] - spot) @ turn
            for shell in faces[seg] if seg not in cloth_world.BESIDE else ():
                inside |= (own @ shell[:, :3].T + shell[:, 3]).max(axis=1) < 0.0
        out.append(float(inside.mean()))
    return out


def fallen(tee, heights):
    """(how far in the middle of a hung `tee`'s back lies at the second of `heights` from the straight way between the first and the last, how far in a
    cloth of no stiffness would, hung from the first over the last by its own weight down to the hem), m; `heights` over the pelvis, from the top."""
    from coaxial.graphics import cloth_tee
    middle = tee[(np.abs(tee[:, 0]) < MIDDLE_M) & (tee[:, 2] < 0.0)]
    top, small, low = (float(np.median(middle[np.abs(middle[:, 1] - height) < NEAR_M, 2])) for height in heights)
    straight = top + (low - top) * (heights[0] - heights[1]) / (heights[0] - heights[2])
    # As much of it hangs under each height: its way out from the plumb line goes by what that weighs.
    over = [math.log(height - cloth_tee.TEE_HEM_M) for height in heights]
    return small - straight, top + (low - top) * (over[0] - over[1]) / (over[0] - over[2]) - straight
