"""test_hotswap's terminal wire: the robot's world takes none of its own process's commands."""


def test_a_terminals_wire_carries_no_checkpoint_hot_swap_or_link(report):
    """The robot's world's `send` - what FuSta's wire reaches, its peers on the network - takes none of the commands
    the robot's own process gives (`worker.OWN`): a checkpoint sent there unpickled any file a peer named, a hot swap
    ran the code it carried. Each refused with nothing sent; a say goes on."""
    import queue
    from typing import Any
    from machine.errors import MachineError
    from machine.process import worker
    world: Any = worker.Running.__new__(worker.Running)   # its send alone: no process started
    world._commands = queue.Queue()
    refused = []
    for key, value in (('checkpoint', {'action': 'reload', 'path': 'planted.pkl'}),
                       ('hotswap', {'type': 'core', 'kind': 'python', 'name': 'planted', 'source': 'x = 1'}),
                       ('link', 'tuner')):
        try:
            world.send(**{key: value, 'say': 0})
        except MachineError:
            refused.append(key)
    world.send(say=0)
    sent = []
    while not world._commands.empty():
        sent.append(world._commands.get_nowait())
    report.check("a terminal's wire carries no checkpoint, hot swap or link; a say goes on",
                 refused == ['checkpoint', 'hotswap', 'link'] and sent == [{'say': 0}], (refused, sent))
