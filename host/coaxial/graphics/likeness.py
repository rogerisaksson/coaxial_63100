"""The robot's likeness: a figure's mesh from beside the tree, fitted to its skeleton, cut by segment.

A T-posed figure (`wavefront`: an OBJ, y up, +z ahead, its left +x) is read, its joints found on
it, what it wears dressed anew - the garments sewn for it laid on it, else a straight tee
(`garment`) -, its arms hung as the robot's hang and its lengths fitted to the robot's own -
trunk and limbs joint to joint, its spine on the robot's, its girth by its trunk's scale - and
its triangles laid on the segments they move with, bent at the joints as cloth is (`drape`,
`plated.BLENDS`). A cyborg: its face alone wears its maps' skin, the rest of its body a shell's paint;
its hair is its head's, what hangs free of the skull hung as the robot's ponytail swings. The
mesh is never the tree's: FOUND is where one lies (COAXIAL_LIKENESS, else the first T-posed one
under stunts/3d_models beside the repo), None where there is none and the robot is drawn as built.

    parts = likeness.worn(likeness.FOUND, inks, hung)   # [(name, parent[, joints], offset, mesh)]
"""
import glob
import os
import re

from coaxial.graphics import fall, garment, wavefront
from coaxial.graphics.likeness_fit import JAW_M, SEAM_M, fitted, joints, under_garment
from coaxial.graphics.lit import PAINTED, UNDER, WOVEN
from machine.body import figure

#: What of a figure is left out, by a word in its group's or its material's name: what its mouth
#: and lashes hide, and its shoes - the robot wears its own.
LEFT_OUT = ('tongue', 'teeth', 'eyelash', 'cornea', 'heel', 'shoe', 'boot', 'sandal')
#: What a group is by a word in its names: the figure's body, bare where no garment is over it.
BODY = ('skin', 'nail', 'eye', 'hair', 'scalp')
#: Hair this far behind the skull's back, m, hangs free of it (a ponytail stood 140 mm off); the
#: rings of triangles a body is kept under a garment's opening - a collar looked into showed a
#: hole about the neck; the folders up from the repo a figure is looked for beside: a worktree
#: stands three folders under its checkout; a T-posed figure's reach across,
#: a share of its height - arms out 0.95 and more, hung 45 deg 0.75, down 0.3-0.4.
FREE_M, RINGS, BESIDE, SPAN = 0.03, 4, 4, 0.85
#: A face's map's tints are worn TONE of themselves: the light raises a lit paint 1.3 fold and
#: the fold to cells 1.2 more - a face in its map's own tints was white where it was lit, its
#: eyes and lips lost; at 0.64 it was dim.
TONE = 0.72

#: The environment's word for the figure worn.
LIKENESS_ENV = 'COAXIAL_LIKENESS'
#: The skull's rows its back is told in, half a row's height and from one to the next, m; the top of what hangs, m, whose
#: middle the hair is tied at.
SKULL_ROW_M, TIE_M = 0.02, 0.03


def _t_posed(path):
    """Whether the figure at `path` stands T-posed: its corners reach SPAN of its height across."""
    with open(path, 'rb') as file:
        at = re.findall(rb'^v\s+(\S+)\s+(\S+)', file.read(), re.M)
    x, y = ([float(p[k]) for p in at] for k in (0, 1))
    return bool(at) and max(x) - min(x) >= SPAN * (max(y) - min(y))


def found(root=None):
    """Where a figure's mesh lies: COAXIAL_LIKENESS's file ('none' for none), else the first OBJ
    that stands T-posed under stunts/3d_models beside the repo `root` (the tree's unless told) -
    or beside the checkout a worktree of it stands in, BESIDE folders up at the most -, its
    folders in their numbers' order; None where there is none. A posed figure there is a
    reference, none to wear: seven of them laid beside the first, 'female_10' read before
    'female_1' and the page fell on a figure with no arms out to find."""
    said = os.environ.get(LIKENESS_ENV)
    if said is not None:
        return said if os.path.isfile(said) else None
    for beside in wavefront.roots(root, BESIDE):
        for got in sorted(glob.glob(os.path.join(beside, 'stunts', '3d_models', '*', '*.obj')), key=lambda path: [
                int(word) if word.isdigit() else word.lower() for word in re.split(r'(\d+)', path)]):
            if _t_posed(got):
                return got
    return None


FOUND = found()


def _sewn(path):
    """[(corners, triangles, each triangle's piece)]: the garments sewn for the figure at `path`,
    those thinned under worn/ beside it (`tools/sim/sewn.py`): a group a piece, named its
    garment's and a dot before its number."""
    from coaxial.model.blocks import numpy as np
    out = []
    for file in sorted(glob.glob(os.path.join(os.path.dirname(path), 'worn', '*.obj'))):
        v, groups, _at = wavefront.read(file)
        for sewn in sorted({names.split('.')[0] for names, _t in groups}):
            cut = [t for names, t in groups if names.split('.')[0] == sewn]
            ids, index = np.unique(np.concatenate(cut), return_inverse=True)
            out.append((v[ids], index.reshape(-1, 3), np.repeat(np.arange(len(cut)), [len(t) for t in cut])))
    return out


def _rings(flags, triangles, rounds):
    """`flags`, a corner's each, and those of every triangle with a flagged corner, `rounds`
    times over: a ring of triangles a round."""
    out = flags.copy()
    for _ in range(rounds):
        out[triangles[out[triangles].any(axis=1)]] = True
    return out


def worn(path, inks, hung):
    """[(name, parent[, joints], offset, mesh)]: the figure at `path` on the robot, a cyborg: a
    part ('like_' and its segment) each segment but its feet's, its hair one on its head and
    what of that hangs free of its skull one hung there by the joints `hung` (the robot's
    ponytail's). `inks` [(word, material)] a group's paint by a word in its names, the first in
    them: 'face' its face's skin with no map of its own, 'skin' its limbs' - a shell's, no
    skin's -, 'joint' the dark of its neck and at its wrists. What it wears over its trunk gives way to the
    garments sewn for it, else a tee (`garment.dressed`). Of its body under its clothes what
    stands by their openings alone is kept, of a garment under another what that leaves bare,
    and what is left under a garment is UNDER (`lit`): no cloth is stood through - a hip bent,
    jeans whole under a tee stood out of it. The feet are left out. A mesh's uv is each corner's
    share of its shoulder's turns (`fitted`) and how folded it lies, its arms hung."""
    from coaxial.model.blocks import numpy as np
    v, groups, at = wavefront.read(path)
    groups = [(names, t) for names, t in groups if not any(word in names for word in LEFT_OUT)]
    # Each group's corners in its map's paint, its triangles those its map shows.
    maps = {names: wavefront.painted(path, names, at, t) for names, t in groups}
    tints = {names: got[0] for names, got in maps.items() if got}
    groups = [(names, got[1] if got else t) for names, t in groups for got in [maps[names]]]

    def corners(pick):
        return v[np.unique(np.concatenate([t.ravel() for names, t in groups if pick(names)] or [np.zeros(0, int)]))]

    def dressed(names):
        return not any(word in names for word in BODY)
    j, bare = joints(corners(lambda names: 'hair' not in names)), corners(lambda names: 'skin' in names)
    base, wide, front, back = garment.neck(bare, j)
    j['neck'], j['under'] = (base, wide + garment.NECK_M, (front + back) / 2.0), 2.0 * j['arm'][0] - base
    # The figure's face: its skin over its chin - the lowest of it over its neck's root that stands JAW_M
    # ahead of its neck.
    chin = bare[(bare[:, 1] > base) & (bare[:, 2] > front + JAW_M), 1].min(initial=j['crown'])
    tops = [names for names, t in groups if dressed(names) and v[t][:, :, 1].mean() > j['hip']]
    sewn = garment.dressed(_sewn(path), corners(lambda names: names in tops), corners(
        lambda names: dressed(names) and names not in tops), bare, j) if tops else []
    if tops:
        # The bust under the tee as the tee's: BUST of it, ahead of the chest at the shoulders' height.
        top, skin = corners(lambda names: names in tops), np.zeros(len(v), bool)
        skin[np.concatenate([t.ravel() for names, t in groups if 'skin' in names])] = True
        chest = (fall.extent(top[np.abs(top[:, 0]) < j['pit']], j['arm'][0]) or (0.0, 0.0, 0.0))[1]
        bust = skin & (np.abs(v[:, 0]) < j['pit']) & (v[:, 1] < j['arm'][0]) & (v[:, 1] > j['hip']) & (v[:, 2] > chest)
        v[bust, 2] = chest + fall.BUST * (v[bust, 2] - chest)
    # What it wore in their place goes: over its trunk, and under that where jeans are laid.
    laid, own = any(names == 'jeans' for names, *_rest in sewn), len(v)
    groups = [(names, t) for names, t in groups if names not in tops and not (laid and dressed(names))]
    lit = [np.ones(len(v))]
    for names, more, triangles, shade in sewn:
        groups.append((names, triangles + len(v)))
        v = np.vstack([v, more])
        lit.append(np.ones(len(more)) if shade is None else shade)
    lit = np.concatenate(lit)
    rest, along, share, spread = fitted(v, j)
    # How folded a corner lies at rest: its edges arms out over hung, the most of them.
    edges = np.concatenate([t for _names, t in groups])
    a, b = edges.ravel(), np.roll(edges, 1, axis=1).ravel()
    slack = np.ones(len(v))
    np.maximum.at(slack, a, np.linalg.norm(spread[a] - spread[b], axis=1) / np.maximum(np.linalg.norm(rest[a] - rest[b], axis=1), 1e-6))
    frames = {seg: (np.array(place), np.array(turn)) for seg, (place, turn) in figure.frames(
        {}, (0.0, 0.0, 0.0), figure.IDENT).items()}
    upper, fore = (float(np.linalg.norm(frames['left_' + b][0] - frames['left_' + a][0]))
                   for a, b in (('upper_arm', 'forearm'), ('forearm', 'hand')))
    # What covers what: its body 0, what it wears 1, what it wears over that 2. A corner one of
    # a higher covers is covered; its skin is kept RINGS rings of triangles from what is not.
    rank, skin = np.zeros(len(v), int), np.zeros(len(v), bool)
    for names, t in groups:
        rank[t] = (1 + (names == 'tee')) * dressed(names)
        skin[t] |= 'skin' in names
    over = [under_garment(v, j, rank == r) for r in (1, 2)]
    covered = np.where(rank == 0, over[0] | over[1], (rank == 1) & over[1])
    shown = _rings(skin & ~covered, np.concatenate([t for names, t in groups if 'skin' in names]), RINGS)
    # The hair free of the skull: under the head's joint, or FREE_M behind the skull's back there.
    head_y = frames['head'][0][1]
    skull = rest[skin & (rest[:, 1] > head_y)]
    rows = np.arange(head_y, skull[:, 1].max(initial=head_y) + 0.01, SKULL_ROW_M)
    behind = np.array([skull[np.abs(skull[:, 1] - y) < SKULL_ROW_M, 2].min(initial=0.0) for y in rows]) - FREE_M
    shell, face, joint = (dict(inks)[word] for word in ('skin', 'face', 'joint'))
    limbs = (np.abs(v[:own, 0]) > j['pit']) | (v[:own, 1] < j['crotch'])
    cut = {}
    for names, t in groups:
        ink, bared = tints.get(names), 'skin' in names or 'nail' in names
        if bared:
            # No skin's but its face's: its limbs a shell's, and what of its trunk its clothes
            # leave bare - its neck, in its collar - a joint's dark, its drives seen in it.
            ink, told = np.full(len(v), shell, np.int64), face if ink is None else (ink & ~0xFFFFFF) | sum(
                (((ink >> s) & 255) * TONE).astype(np.int64) << s for s in (16, 8, 0))
            ink[:own] = np.where((v[:own, 1] > chin) & ('skin' in names), told, np.where(limbs, shell, joint))
        else:
            ink = ink | WOVEN * dressed(names) if ink is not None else next(m for word, m in inks if word in names)
        if isinstance(ink, int) and ink >= PAINTED:        # a paint, each corner lit as its folds shade it
            rgb = np.clip(np.array([(ink >> s) & 255 for s in (16, 8, 0)]) * lit[:, None], 0, 255).astype(np.int64)
            ink = (ink & ~0xFFFFFF) | rgb[:, 0] << 16 | rgb[:, 1] << 8 | rgb[:, 2]
        mid, reach = rest[t].mean(axis=1), along[t].mean(axis=1)
        side = np.where(mid[:, 0] > 0.0, 'left_', 'right_')
        limb = np.where(reach > upper + fore - 0.015, 'hand', np.where(reach > upper - 0.03, 'forearm', 'upper_arm'))
        high = np.where(mid[:, 1] > head_y - 0.02, 'head', np.where(
            mid[:, 1] > frames['neck'][0][1] - 0.02, 'neck', np.where(
                mid[:, 1] > frames['torso'][0][1] - 0.035, 'torso', np.where(
                    mid[:, 1] > -0.11, 'pelvis', np.where(
                        mid[:, 1] > frames['left_shank'][0][1] + 0.035, 'thigh', 'shank')))))
        seg = np.where(reach > -0.5, np.char.add(side, limb), np.where(
            np.isin(high, ('thigh', 'shank')), np.char.add(side, high), high))
        if dressed(names):                     # a collar lies on the shoulders: nodded with the neck, it stood up behind
            seg = np.where(np.isin(seg, ('neck', 'head')), 'torso', seg)
        if 'hair' in names:
            seg = np.where((mid[:, 1] < head_y) | (mid[:, 2] < np.interp(mid[:, 1], rows, behind)), 'fall', 'hair')
        keep = shown[t].any(axis=1) & (v[t][:, :, 1].min(axis=1) >= j['ankle']) if 'skin' in names else ~(
            covered[t].all(axis=1) & dressed(names))
        for name in np.unique(seg[keep]):
            cut.setdefault(str(name), []).append((t[keep & (seg == name)], ink, bared))
    out = []
    for seg, pieces in cut.items():
        place, turn = frames['head' if seg in ('hair', 'fall') else seg]
        ids, index = np.unique(np.concatenate([t.ravel() for t, _ink, _bared in pieces]), return_inverse=True)
        paint = np.zeros(len(v), np.int64)
        for t, ink, bared in pieces:
            paint[t] = ink if isinstance(ink, int) else ink[t]
            paint[t[(np.abs(along[t] - upper - fore) < SEAM_M) & bared]] = joint
        paint[ids] |= UNDER * (covered[ids] & (paint[ids] >= PAINTED))
        local = (rest[ids] - place) @ turn
        mesh = (index.reshape(-1, 3), np.stack([share[ids], slack[ids]], 1), paint[ids])
        if seg == 'fall':                      # hung where it leaves the head: the top of what hangs
            tie = local[local[:, 1] > local[:, 1].max() - TIE_M].mean(axis=0)
            out.append(('like_fall', 'head', hung, tuple(tie), (local - tie, *mesh)))
        else:
            out.append(('like_' + seg, 'head' if seg == 'hair' else seg, (0.0, 0.0, 0.0), (local, *mesh)))
    return out
