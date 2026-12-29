"""A run's own numbers in the law's modules have a compiled law of their own (`tools.cores.kept.told`)."""
import json
import subprocess
import sys

#: Specs of `tools.sim.handover`, one after another in one process: the texts' alone, a number of the law's, that with a text's,
#: another value of the number, a map's number, the texts' again.
SPECS = ('drive=0.9', 'dip=0.0', 'dip=0.0,drive=0.9', 'dip=0.001', 'stride.LEADS=0.4', 'ax=0.02')


def test_a_runs_own_number_has_a_law_of_its_own(report, _g=None):
    """A knob that is a text's leaves the law the sources'; one that sets a number of the law's modules has its law kept in a
    folder its own, the same for the same number. Kept by the sources' stamp alone, every spec of a sweep walked on one law,
    alike to the last digit."""
    told = ('import json; from tools.sim import knobs; from tools.cores import kept; out = []\n'
            'for spec in %r:\n    knobs.arranged(spec); out.append(kept.folder())\nprint(json.dumps(out))' % (SPECS,))
    ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', told], capture_output=True, text=True, encoding='utf-8', check=False)
    try:
        text, dip, with_text, other, mapped, again = json.loads(ran.stdout.splitlines()[-1])
    except (IndexError, ValueError):
        return report.check("a run's own number has a law of its own", False, ran.stderr[-400:])
    report.check("a text's knob is walked on the sources' own law, before a number and after", text == again and text not in (dip, other, mapped), text)
    report.check("a number's law is its own, whatever text goes with it, and another's another",
                 dip == with_text and len({dip, other, mapped}) == 3, [dip, other, mapped])
