"""The crafts' prompts through the local model, in Swedish and English (test_live_gynoid)."""
import importlib

#: What an operator says each craft, and what of its words that may be told; None: nothing it flies, HELP: what it can be told.
SAID = {
    'aerobat': (('gör en knivpassage längs banan', {'knife pass'}), ('häng på propellern och snurra', {'torque-roll'}), ('slå en snabb roll', {'snap-roll', 'rifle-roll'}),
                ('flyg hinderbanan', {'course'}), ('tumla runt', {'lomcevak', 'waterfall'}), ('återgå till det vanliga programmet', {'program'}),
                ('fly upside down along the runway', {'inverted-harrier'}), ('vad kan du göra?', {'help'}), ('baka en kaka', {None})),
    'heli700': (('gör en tic-toc längs efter banan', {'tic-toc run', 'tic-toc pass'}), ('gör en tratt', {'funnel'}), ('hovra upp och ner', {'inverted'}),
                ('gör en piruett', {'pirouette'}), ('full gas rakt upp', {'full tilt', 'rocket'}), ('skrapa bladen i banan', {'blade scrape', 'tic-toc run', 'pad scrape'}),
                ('visa hela uppvisningen', {'show'}), ('vilka kommandon har du?', {'help'}), ('do a stall turn', {'stall-turn'})),
    'quad': (('gör en loop', {'loop', 'power loops'}), ('två volter i rad', {'double-flip', 'power loops'}), ('sprinta längs banan', {'sprint'}),
             ('flyg en korkskruv', {'corkscrew'}), ('kör hinderbanan', {'course'}), ('hjälp', {'help'})),
    'ornithopter': (('dyk', {'dive'}), ('gunga med vingarna', {'wing-rock'}), ('stig i en spiral', {'spiral'}), ('gör en roll', {'roll', 'double-roll'}),
                    ('flyg banan med hindren', {'course'})),
}
#: The share of them that may be answered otherwise: a small model's.
AMISS = 0.1


def test_the_crafts_told_in_swedish(report):
    """Each craft's prompt asked of the local model in Swedish and English over that craft's own words (`pilot.plan`): nine in ten
    answered with a word that says what was meant, no word for what it cannot fly, the help where that is asked for."""
    from coaxial_ollama import gynoid, pilot
    from machine.aircraft import repertoire
    from terminal.views.quad.flight_chat import NOUNS
    name = gynoid.model()
    if name is None:
        report.skip('the crafts told in Swedish', 'no local model here (ollama pull %s)' % gynoid.MODELS[0])
        return
    amiss, asked = [], 0
    for kind, rows in SAID.items():
        rep = repertoire.of(importlib.import_module('terminal.views.%s.flight' % kind))
        said = {word: act.said for word, act in rep.acts.items()}
        for text, meant in rows:
            plan, asked = pilot.plan(text, 'hover', name, 'model ' + NOUNS.get(kind, kind), said), asked + 1
            told = 'help' if plan.get('help') else plan['cmds'][0]['told'] if plan['cmds'] else None
            amiss += [] if told in meant else ['%s "%s": %s' % (kind, text, told)]
    report.check('%d prompts to four crafts, nine in ten meant as they were said' % asked, len(amiss) <= AMISS * asked, amiss or 'all of them')
