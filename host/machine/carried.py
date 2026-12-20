"""A function handed back with what it was laid with, set on it: the type its readers are told."""
from typing import Any, Protocol, cast


class Carried(Protocol):
    """A callable whose attributes hold what it was laid with: its pointers' arrays kept alive, its library,
    its tables, the ways a giver flies."""

    def __call__(self, *args: Any, **kwargs: Any) -> Any: ...

    def __getattr__(self, name: str) -> Any: ...

    def __setattr__(self, name: str, value: Any) -> None: ...


def carrying(fn: Any, **held: Any) -> Carried:
    """`fn` with each of `held` set on it by its name, typed as what carries them."""
    for name, value in held.items():
        setattr(fn, name, value)
    return cast(Carried, fn)
