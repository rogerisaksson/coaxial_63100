"""What the machine layer raises: one class, a refusal in words."""
from typing import TypeVar

_T = TypeVar('_T')


class MachineError(Exception):
    """A refusal or a failure, in words; a board family's errors subclass it."""


class BusFault(MachineError):
    """A bus whose frames are refused systematically: the robot's drives shut down."""


def require(ok, message, kind: type[Exception] = MachineError):
    """Raise `kind(message)` unless `ok` is truthy."""
    if not ok:
        raise kind(message)


def checked(value: _T | None, message: str, kind: type[Exception] = MachineError) -> _T:
    """Return `value` if not None, else raise `kind(message)`."""
    if value is None:
        raise kind(message)
    return value


def noop(*_args):
    """Do nothing and return None; the idle slot of flat dispatch tables."""
    return None


def each(calls, quiet=()):
    """Every one of `calls` made, whatever the one before it raised - an off that raised left the offs after it
    undone, a drive refusing its own left its gates on -; what `quiet` names (a board gone quiet) passed over, and
    anything else raised again once every call has run, the first."""
    first = None
    for call in calls:
        try:
            call()
        except quiet:
            pass
        except BaseException as exc:            # every off is tried before a bug or an interrupt is raised again
            first = exc if first is None else first
    if first is not None:
        raise first

