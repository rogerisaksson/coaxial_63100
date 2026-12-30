"""A robot's tables put together: one laid over another, its stacks, its rods, its cells."""

from machine.errors import MachineError

#: The keys that place a part, by its section, each group another way: `over` naming one of a group drops the others'.
_EXCLUSIVE = {
    'mounts': ({'at'}, {'z_m'}, {'x_m', 'dy_m'}, {'along_m'}),
    'boards': ({'stack_on', 'gap_m'}, {'on', 'at', 'face', 'twin_m'}),
}


def _clean_modes(base, over, groups):
    chosen = [g for g in groups if over.keys() & g]
    if not chosen:
        return base
    drop = set().union(*(g for g in groups if g not in chosen))
    return {k: v for k, v in base.items() if k not in drop}


def merged_table(base, over, section=None):
    """`base` with `over` laid on it: a table merged key by key, a key `over` sets to false gone, anything else
    `over`'s; mutually exclusive placement keys in `[mounts]` and `[boards]` replace cleanly."""
    out = dict(base)
    groups = _EXCLUSIVE.get(section or '')
    for k, v in over.items():
        if v is False:
            out.pop(k, None)
            continue
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            b_sub = _clean_modes(base[k], v, groups) if groups else base[k]
            out[k] = merged_table(b_sub, v, k if section is None else None)
        else:
            out[k] = v
    return out


def build_stacks(base, drives):
    """A build's stacks, {kind: [motor, gearbox, inverter]}: `base`'s with its `[drives]` laid on them - a
    motor the kinds' it names (`motors`), a kind new to the build in its place there; the gearbox and the
    inverter it states every stack's; then a gearbox or an inverter the kinds' named under it (`gearboxes`,
    `inverters`)."""
    out = {kind: list(stack) for kind, stack in base.items()}
    for motor, kinds in drives.get('motors', {}).items():
        for kind in kinds:
            out.setdefault(kind, [motor, None, None])[0] = motor
    for at, one, table in ((1, 'gearbox', 'gearboxes'), (2, 'inverter', 'inverters')):
        if one in drives:
            for stack in out.values():
                stack[at] = drives[one]
        for part, kinds in drives.get(table, {}).items():
            for kind in kinds:
                out[kind][at] = part
    return out


def _rod_mirrored(p, rods, sec):
    """The other side's rod where the text tells none: the first's, mirrored."""
    s_rod = {**p, 'joint': p['joint'], 'crank_x': -float(p['crank_x']), 'ball_x': -float(p['ball_x'])}
    if 'bend' in p:
        b = p['bend']
        s_rod['bend'] = [-float(b[0]), float(b[1]), float(b[2])]
    rods[sec] = s_rod


def _rod_told(rods_in, sec, rods, p):
    """The other side's rod as the text tells it, the first's mirrored where that is silent."""
    raw_s = rods_in[sec]
    s_rod = dict(rods[sec])
    s_rod['joint'] = str(raw_s.get('joint', p['joint']))
    for k_inh in ('crank_deg', 'ball_deg', 'stroke'):
        if k_inh not in raw_s and k_inh in p:
            s_rod[k_inh] = p[k_inh]
    if 'crank_x' not in raw_s:
        s_rod['crank_x'] = -float(p['crank_x'])
    if 'ball_x' not in raw_s:
        s_rod['ball_x'] = -float(p['ball_x'])
    rods[sec] = s_rod


def resolve_linkage(link: dict) -> dict:
    """Resolve paired and default rod attributes (`[linkage.rods]` + `[linkage.pairs]`)."""
    pairs = {str(k): str(v) for k, v in link.get('pairs', {}).items()}
    rods_in = link.get('rods', {})
    rods = {}
    for k, r in rods_in.items():
        if isinstance(r, dict):
            rods[k] = {'joint': k, 'ahead': 0.0, **r}
    for pri, sec in pairs.items():
        if pri not in rods:
            continue
        p = rods[pri]
        if sec not in rods:
            _rod_mirrored(p, rods, sec)
        else:
            _rod_told(rods_in, sec, rods, p)
    return {**link, 'rods': rods}


def celled(name, pack, cells):
    """A `[pack]` that names its `cell`: the library's cell's mass, charge, ohms, limits and rest curve are its
    `cell_*`, in place of what cell a build under it carried."""
    if pack['cell'] not in cells:
        raise MachineError('%s: %s is no cell in the library (%s)' % (name, pack['cell'], ', '.join(cells)))
    return {**pack, **{'cell_' + k: v for k, v in cells[pack['cell']].items()}}
