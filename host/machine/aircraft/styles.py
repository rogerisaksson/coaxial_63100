"""A figure's style: its knobs turned from the card's standard toward its craft's limit.

    (defstunt rolling_harrier .. (knob roll aggressive ROLL_MOST) (knob speed extreme HARRIER_LEAST))
    (stage harrier (stunt rolling_harrier) (duration 4.0s) (style 1.0 0.0 0.0))   ; fast, not extreme

A stage's `(style aggressive extreme smack)`, each 0-1, takes each of its stunt's knobs from the stunt's own value
(the standard) toward the knob's limit by its kind's share; smack takes both kinds to it. A knob on a turning field
keeps the figure's angle: its stage's seconds stretched or shrunk as its rate is.
"""

#: A knob's kinds: how fast the figure turns, and how hard the regime it is flown in.
KINDS = ('aggressive', 'extreme')
#: A row's turning fields, turns a second (`turn` deg a second): a knob on one keeps the angle, not the seconds.
TURNS = ('roll', 'flip', 'turn')


def _is_knob(clause):
    return isinstance(clause, list) and bool(clause) and clause[0] == 'knob'


def knob(clause, val):
    """(field, kind, limit) of a stunt's `(knob FIELD KIND LIMIT)`, `val` reading the limit's word."""
    if len(clause) != 4 or not all(isinstance(w, str) for w in clause[1:]) or clause[2] not in KINDS:
        raise SyntaxError(f'expected (knob FIELD {"|".join(KINDS)} LIMIT), not {clause!r}')
    return clause[1], clause[2], float(val(clause[3]))


def knobs(rows, val):
    """(its other clauses, its knobs) of a stunt's `rows`."""
    return [r for r in rows if not _is_knob(r)], tuple(knob(r, val) for r in rows if _is_knob(r))


def over(inherited, own):
    """A stunt's knobs: its base's, each field its own knob names taken by that one."""
    named = {field for field, _kind, _limit in own}
    return tuple(k for k in inherited if k[0] not in named) + own


def _turned(laid, field, share, limit):
    """(the field's value, the seconds' stretch or None) of one knob turned by `share` from `laid` to `limit`: a
    turning field's size so, its sign kept."""
    if field not in TURNS:
        return laid + share * (limit - laid), None
    size = abs(laid) + share * (abs(limit) - abs(laid))
    return (size if laid >= 0.0 else -size), (abs(laid) / size if size > 0.0 else 1.0)


def styled(row, turns, style, seconds):
    """(row, seconds) of a stunt's `row` flown at `style` (aggressive, extreme, smack) over `seconds` as laid, each of
    its knobs `turns` (field, kind, limit) turned by its kind's share; a knob turns a figure's turn, never starts one,
    and the seconds follow the turn's rate so the angle stays the laid one."""
    aggressive, extreme, smack = (min(1.0, max(0.0, float(k))) for k in style)
    share = {'aggressive': max(aggressive, smack), 'extreme': max(extreme, smack)}
    got = {f: _turned(float(row.get(f, 0.0)), f, share.get(k, 0.0), lim)
           for f, k, lim in turns if f not in TURNS or row.get(f, 0.0)}
    stretch = {round(s, 9) for _v, s in got.values() if s is not None}
    if len(stretch) > 1:
        raise SyntaxError(f'a style turns the knobs of one stunt at one rate, not {sorted(stretch)!r}')
    return dict(row, **{f: v for f, (v, _s) in got.items()}), seconds * (stretch.pop() if stretch else 1.0)
