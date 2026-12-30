"""The pages' prompts, the robot's and each craft's: the chat dock their one surface.

The local model is asked off the page's thread when one is here, the plain words' rules when none (`prompted.Dock`)."""
import importlib
import sys
from types import SimpleNamespace as SN

from tools.dev.focus import chosen
from views_kit import Report, typed


def test_the_prompt_lives_in_the_chat_dock(report):
    """/ opens the prompt in the chat dock; without a model the keyword rules compile chair, bed,
    door and the tour; with one the plan is asked off the page's thread and sent as it lands."""
    from terminal.views import gym, humanoid_keys, show_humanoid, viewpoint
    sent, pad = [], humanoid_keys.PAD
    st = {'body': SN(send=lambda **cmd: sent.append(cmd)), 'pad': humanoid_keys.pad(), 'tour': None,
          **viewpoint.HOME, 'now': {'doing': 'rest', 'where': (0.0, 0.9, 0.0)}}
    from coaxial_ollama import gynoid as llm
    was = llm.model, llm.plan
    try:
        llm.model = lambda timeout=0.5: None
        act = lambda s: typed(pad, s, st)
        act('/sit in the chair\r')
        act('/go to bed')
        cb_open = str(show_humanoid.chat_box(st, 80).renderable)
        for q in ('\r', '/exit out the door\r', '/tour the room\r'):
            act(q)
        cb_done = str(show_humanoid.chat_box(st, 80).renderable)
        report.check('/ prompts in the chat dock alone, no model here: the keyword rules; chair/bed/door/tour compiled',
                     sent == [{'say': 'sit_chair'}, {'say': 'lie_bed'}, {'say': 'exit_door'}]
                     and 'go to bed' in cb_open and 'say=sit_chair' in cb_open and gym.touring(st)
                     and '> sit in the chair' in cb_open and 'cmd: tour=start' in cb_done
                     and ('/', 'CHAT') in pad['bar'], (sent, cb_open[-60:]))
        sent.clear()
        gym.cancel_tour(st)
        llm.model = lambda timeout=0.5: 'a model'
        llm.plan = lambda q, doing, name, rows=None, timeout=60.0: {'thought': 'lie down', 'cmds': [{'say': 'lie_floor'}],
                                                                    'tour': False}
        act('/lay on floor\r')
        thinking = str(show_humanoid.chat_box(st, 80).renderable)
        st['asking'].join(5.0)
        before = list(sent)
        gym.drain_plan(st)
        report.check("a model here: asked off the page's thread, the plan sent as it lands, the chat thinking meanwhile",
                     before == [] and sent == [{'say': 'lie_floor'}] and 'thinking (a model)' in thinking, (before, sent))
    finally:
        llm.model, llm.plan = was


def _paged(name):
    """(the `held` state of the page of the craft of the module `name` as its prompt has it, what it sends its flight)."""
    from machine.aircraft import repertoire
    from terminal.views.quad import flight_chat
    sent, flown = [], importlib.import_module('terminal.views.%s.flight' % name)
    dock = flight_chat.dock(name, repertoire.of(flown))
    held = {'dock': dock, 'recording': None, 'line': True, 'told': (), 'stage': 'idle', 'chat_rows': [dock.greeting],
            'send': lambda **cmd: sent.append(cmd)}
    return held, sent


def test_a_crafts_prompt_is_its_own(report):
    """/ on a craft's page opens its prompt, that takes every key; its words are its own show's: the aerobat flies a knife pass and no
    funnel, the helicopter a funnel and no knife pass. With a model the word is asked off the page's thread; what the craft has
    left is told in the chat, and that it waits once that is flown."""
    from coaxial_ollama import gynoid as llm, pilot
    from terminal.views.quad import flight_chat, keys
    was = llm.model, llm.warm, pilot.plan
    try:
        llm.model, llm.warm, got = (lambda timeout=0.5: None), (lambda name: None), {}
        for name in ('aerobat', 'heli700'):
            held, sent = _paged(name)
            for prompt in ('/fly a knife pass\r', '/do the funnel\r', '/bake a cake\r', '/the obstacle course please\r'):
                typed(keys.PAD, prompt, held)
            got[name] = [cmd['told'] for cmd in sent], held['line'], str(held['dock'].box(held, 120).renderable)
        report.check('each craft flies its own figures by the plain words, and what it cannot fly tells it nothing',
                     got['aerobat'][0] == ['knife pass', 'course'] and got['heli700'][0] == ['funnel', 'course'], {k: v[0] for k, v in got.items()})
        report.check('the open prompt takes the keys of the page', got['aerobat'][1] and 'tell the aerobat' in got['aerobat'][2]
                     and 'tell the helicopter' in got['heli700'][2], got['aerobat'][2][-120:])
        llm.model = lambda timeout=0.5: 'a model'
        pilot.plan = lambda text, doing, name, craft, said, timeout=60.0: {'thought': said['dash'], 'cmds': [{'told': 'dash'}], 'tour': False}
        held, sent = _paged('aerobat')
        flight_chat.heard(held, ('knife pass',), 'knife pass')
        typed(keys.PAD, '/fort fram\r', held)
        thinking = str(held['dock'].box(held, 120).renderable)
        held['asking'].join(5.0)
        before = list(sent)
        held['dock'].drain(held)
        flight_chat.heard(held, ('dash',), 'dash')
        flight_chat.heard(held, (), 'wait')
        told = [str(row[1]) for row in held['chat_rows']]
        report.check("a model here: asked off the page's thread, its word sent as it lands, after what the craft is at; flown, it waits",
                     before == [] and sent == [{'told': 'dash'}] and 'thinking (a model)' in thinking
                     and any('told=dash, after knife pass' in row for row in told) and told[-1].startswith('Flown.'), (sent, told[-4:]))
    finally:
        llm.model, llm.warm, pilot.plan = was


def test_the_help_is_the_machines_own(report):
    """help in the prompt puts up what this machine can be told, in place of the page's keys: the robot's errands and moves, the
    aerobat's passes, the helicopter's; ? alone has the page's keys as ever. What stands beside a word is said to its reader, no
    docstring of the code's: no name of its own in it, and room for it in a third of the help."""
    from terminal.ui import bindings
    from terminal.views import gym_chat, humanoid_keys
    from terminal.views.quad import keys
    kept, words, beside = dict(bindings.UX), {}, []
    try:
        robot = {'pad': humanoid_keys.pad(), 'now': None}
        for name, (held, pad) in {'robot': (robot, humanoid_keys.PAD), **{name: (_paged(name)[0], keys.PAD) for name in ('aerobat', 'heli700')}}.items():
            bindings.UX.update(help=False, up=0.0)
            typed(pad, '/help\r', held)
            dock = held.get('dock', gym_chat.DOCK)
            groups = dict(dock.helped(held, pad)['groups'])
            words[name] = {word for rows in groups.values() for key, what in rows for word in ([key] if key else what.split(', '))}
            beside += ['%s %s: %s' % (name, key, what) for rows in groups.values() for key, what in rows if key and ('`' in what or '_' in what or len(what) > 90)]
            rows = max(len(rows) for rows in groups.values())
            bindings.UX.update(help=False, up=0.0)
            report.check('%s: its own words under their headings, the page\'s keys once they are down' % name,
                         rows <= 12 and dock.helped(held, pad) is pad and dict(pad['groups']).keys() != groups.keys(), (rows, sorted(groups)))
        report.check('what stands beside a word is said to its reader', not beside, beside[:3] or 'no name of the code\'s')
        report.check('a chair is the robot\'s, a knife pass the aerobat\'s, a funnel the helicopter\'s',
                     'sit chair' in words['robot'] and 'knife pass' in words['aerobat'] and 'funnel' in words['heli700']
                     and not words['robot'] & {'knife pass', 'funnel'} and 'funnel' not in words['aerobat'],
                     {name: len(said) for name, said in words.items()})
    finally:
        bindings.UX.clear()
        bindings.UX.update(kept)


ROSTER = (test_the_prompt_lives_in_the_chat_dock, test_a_crafts_prompt_is_its_own, test_the_help_is_the_machines_own)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
