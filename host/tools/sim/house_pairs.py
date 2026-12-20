"""The lodge bench's runs told: two trees' in pairs, and a verb's mean parts.

    print('\n'.join(house_pairs.paired(runs, rows, others)))        # `house.one`'s rows here and there, a run each
    print(house_pairs.mean_parts(runs, rows, 'sit_chair'))          # where the runs' seconds went
"""
#: Two trees' times are apart past this, s; a part of them is told past this.
APART_S, PART_S = 0.3, 0.05


def _seconds_apart(apart):
    """How much later or sooner the paired runs reached their goal here, `apart` s each."""
    import statistics
    return 'paired %d: %+.2f s median, %+.2f mean (here faster %d, slower %d)' % (
        len(apart), statistics.median(apart) if apart else 0.0, statistics.mean(apart) if apart else 0.0,
        sum(d < -APART_S for d in apart), sum(d > APART_S for d in apart))


def _flipped(trios):
    """Each run whose result differs, there's and here's."""
    return ['(%s %s %s) %s->%s' % (*run[1:4], there.get('result'), here.get('result'))
            for run, here, there in trios if here.get('result') != there.get('result')]


def _paired_verb(verb, trios):
    """`paired`'s lines of `verb`, `trios` its runs' [(the run, its row here, its row there)]."""
    tally = lambda rs: ' '.join('%s %d' % (c, sum(1 for r in rs if r.get('result') == c)) for c in ('ok', 'fell', 'short'))
    both = [(here, there) for _run, here, there in trios if here.get('result') == there.get('result') == 'ok'
            and here.get('reached') is not None and there.get('reached') is not None]
    lines = ['%s: here %s | there %s | %s' % (verb, tally([t[1] for t in trios]), tally([t[2] for t in trios]),
                                              _seconds_apart([here['reached'] - there['reached'] for here, there in both]))]
    told = [(here['parts'], there['parts']) for here, there in both
            if here.get('parts') is not None and there.get('parts') is not None]
    if told:
        lines.append('   parts apart: ' + ', '.join('%s %+.2f' % m for m in _parts_apart(told) if abs(m[1]) >= PART_S))
    return lines + ['   flipped: ' + ' '.join(_flipped(trios))]


def _parts_apart(told):
    """[(a part, how much longer it took here than there, s)] over the pairs `told` [(here's parts, there's)], in mean."""
    tags = sorted({t for here, there in told for t in list(here) + list(there)})
    return [(t, sum(here.get(t, 0.0) - there.get(t, 0.0) for here, there in told) / len(told)) for t in tags]


def paired(runs, rows, others):
    """Lines, a verb each, of `rows` (this tree's runs, `one`'s fields) beside `others` (the same `runs` on another
    tree): ok, fell and short on each, the paired runs ok on both - their seconds to the goal (`reached`) apart, by
    median and mean, and how many each way past 0.3 s -, their mean part apart where both tell `parts`, and the runs
    whose result differs."""
    trios = list(zip(runs, rows, others))
    return [line for verb in sorted({a[4] for a in runs})
            for line in _paired_verb(verb, [trio for trio in trios if trio[0][4] == verb])]


def mean_parts(runs, rows, verb):
    """A line of `verb`'s mean seconds in each phase and doing over the runs that ended well, the longest first."""
    told = [r['parts'] for a, r in zip(runs, rows) if a[4] == verb and r.get('result') == 'ok' and r.get('parts')]
    mean = {t: sum(pt.get(t, 0.0) for pt in told) / len(told) for t in {t for pt in told for t in pt}} if told else {}
    return '%s parts: %s' % (verb, ', '.join('%s %.2f' % kv for kv in sorted(mean.items(), key=lambda kv: -kv[1]) if kv[1] >= PART_S))
