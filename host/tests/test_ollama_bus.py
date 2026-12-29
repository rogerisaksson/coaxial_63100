#!/usr/bin/env python3
"""Nodes, segments, unit ids, broadcast."""
import sys

from coaxial.errors import DeviceStateError

from ollama_support import Scope, run_file, toolmod

def test_bus(report):
    """Five segments, one per limb plus the axis."""
    from coaxial.simulated import (SIMULATED_BUSES, bus_nodes,
                                   SimulatedSession as Sim)
    from coaxial_mcp import tools as mcp
    from coaxial_ollama import debug
    from coaxial_ollama import words

    session = Sim()

    segments = mcp.HANDLERS['devices'](session, op='buses')
    report.check('every segment is listed, with what it serves',
                 all('%s ' % label in segments and serves in segments
                     for label, (serves, _) in SIMULATED_BUSES.items()),
                 segments.splitlines()[2][:46])
    report.check('and the one the tools are on is marked',
                 [l for l in segments.splitlines() if ' * ' in l][0]
                 .startswith('AX'),
                 [l for l in segments.splitlines() if ' * ' in l][0][:30])

    listed = mcp.HANDLERS['devices'](session)
    report.check('the list carries the bus, because a node number alone '
                 'names nothing',
                 listed.splitlines()[1].split()[:2] == ['bus', 'node'],
                 listed.splitlines()[1])
    report.check('every node on every segment is in it',
                 sum(len(nodes) for _, nodes in SIMULATED_BUSES.values())
                 == len(listed.splitlines()) - 2,
                 '%d rows' % (len(listed.splitlines()) - 2))

    # The same joint at the same unit id on both sides is the property the
    # segments buy: the bus says which leg, the number says which joint.
    for unit in (1, 2, 3, 4):
        left = bus_nodes('LL')[unit][2]
        right = bus_nodes('RL')[unit][2]
        report.check('unit %d is the same joint on both legs' % unit,
                     left.replace('left', '') == right.replace('right', ''),
                     '%s / %s' % (left, right))
    report.check('and the arms are numbered the same way down the limb',
                 [bus_nodes('LA')[u][2].replace('left ', '')
                  for u in (1, 2, 3, 4)]
                 == ['shoulder', 'elbow', 'wrist', 'gripper'])

    # Selecting, by number-with-bus and by what the node calls itself.
    mcp.HANDLERS['devices'](session, op='use', bus='RL', unit=2)
    report.check('op=use moves the bus as well as the node',
                 (session.bus, session.unit) == ('RL', 2),
                 '%s %d' % (session.bus, session.unit))
    report.check('and every other tool follows both',
                 'right knee' in mcp.HANDLERS['board_info'](session,
                                                            kind='identity'))

    mcp.HANDLERS['devices'](session, name='left gripper')          # a name and no op picks it: the list came back
    report.check('a node can be picked by name across every segment',
                 (session.bus, session.unit) == ('LA', 4),
                 '%s %d' % (session.bus, session.unit))

    # 'knee' is one node on each leg, which is exactly what a symmetric machine
    # makes ambiguous - so it names both rather than picking.
    both = mcp.HANDLERS['devices'](session, op='use', name='knee')
    report.check('a name on two segments names both, and moves nothing',
                 'LL 2' in both and 'RL 2' in both
                 and (session.bus, session.unit) == ('LA', 4), both[:52])

    absent = mcp.HANDLERS['devices'](session, op='use', bus='LL', unit=9)
    report.check('a node nobody is at is refused, with who is',
                 absent.startswith('ERR no node at LL 9')
                 and (session.bus, session.unit) == ('LA', 4), absent[:46])

    mcp.HANDLERS['devices'](session, op='use', bus='AX', unit=3)
    mcp.HANDLERS['afe_power'](session, action='on')
    report.check('a reading comes from the node that is selected',
                 'samples @' in mcp.HANDLERS['analog_read'](session,
                                                            samples=8))

    report.check('and the model is offered the tool at all',
                 all('devices' in words.SETS[name]
                     for name in ('read', 'code', 'pins')))

    # Node 0 is the Modbus broadcast address, not a node.
    mcp.HANDLERS['devices'](session, op='use', unit=0)
    report.check('unit 0 is selectable even though it never answers',
                 session.unit == 0, str(session.unit))
    for tool in ('analog_read', 'digital_read', 'board_info'):
        try:
            mcp.HANDLERS[tool](session)
            report.check('%s on the broadcast address is refused' % tool,
                         False, 'it answered')
        except DeviceStateError as exc:
            report.check('%s on the broadcast address is refused' % tool,
                         'broadcast address' in str(exc), str(exc)[:40])
    sent = mcp.HANDLERS['afe_power'](session, action='on')
    report.check('but an order still goes out, and says it was not confirmed',
                 'every node' in sent and 'no read-back' in sent, sent[:52])
    report.check('a read-back action is refused rather than half-done',
                 mcp.HANDLERS['afe_power'](session, action='read')
                 .startswith('ERR'))

    # The prompt is the one place an operator sees where the tools are pointed,
    # and with five segments the bus has to be in it.
    talk = debug.Chat.__new__(debug.Chat)
    talk.toolbox = toolmod.Toolbox(session, scope=Scope())
    talk.origin = ('Simulated', False)
    # Short on purpose: the bus already carries the side, so the joint goes in
    # without it.
    for bus, unit, expect, ok in (('RL', 2, 'RL 2 knee', False),
                                  ('LA', 1, 'LA 1 shoulder', False),
                                  ('AX', 0, 'AX ALL NODES', 'all')):
        session.use(unit, bus=bus)
        tag, got_ok = talk.prompt_tag()
        report.check('the prompt says %r' % expect, expect in (tag or ''), tag)
        report.check('   ...and the spinner paints it %s'
                     % ('red' if ok == 'all' else 'yellow'),
                     got_ok == ok, repr(got_ok))


def test_the_operators_word_picks_the_node(report):
    """The joint the operator names is the node picked, whatever the model calls it (`joints.named`, `joints.picked`): the left
    foot was picked for `v\u00e4nster fotled`. A node on the other side is refused, picked by op=use or by its name alone."""
    from coaxial_ollama import joints, tools as toolmod
    from coaxial.simulated import SimulatedSession
    for text, joint in (('prata med v\u00e4nster fotled', 'left ankle'), ('byt till v\u00e4nster fot', 'left foot'), ('v\u00e4lj h\u00f6ger kn\u00e4t', 'right knee'),
                        ('talk to the left elbow', 'left elbow'), ('g\u00e5 till huvudet', 'head'), ('prata med kn\u00e4t', None),
                        ('h\u00f6ger kn\u00e4 och v\u00e4nster h\u00f6ft', None), ('ta ett foto till v\u00e4nster', None), ('lista noderna', None)):
        report.check('%r names %s' % (text, joint), joints.named(text) == joint, joints.named(text))
    for asked, args, bus, unit in (('prata med v\u00e4nster fotled', {'op': 'use', 'name': 'left foot'}, 'LL', 3),
                                   ('talk to the left elbow', {'op': 'use', 'bus': 'LE'}, 'LA', 2),
                                   ('byt till v\u00e4nster axel', {'name': 'v\u00e4nster axel'}, 'LA', 1)):
        session = SimulatedSession()
        box = toolmod.Toolbox(session)
        box.asked = asked
        box.call('devices', args)
        report.check('%r with %s picks %s %d' % (asked, args, bus, unit), (session.bus, session.unit) == (bus, unit), (session.bus, session.unit))
    session = SimulatedSession()
    box, was = toolmod.Toolbox(session), (session.bus, session.unit)
    box.asked = 'the left arm, please'
    for args in ({'op': 'use', 'name': 'right elbow'}, {'name': 'right elbow'}):
        said = str(box.call('devices', args))
        report.check('the other side is refused, %s' % args, said.startswith('ERR you asked for the left side') and (session.bus, session.unit) == was, said[:60])


ROSTER = (
    (test_bus, ('bus', 'tools')),
    (test_the_operators_word_picks_the_node, ('bus', 'tools')),
)


if __name__ == '__main__':
    sys.exit(run_file(ROSTER))
