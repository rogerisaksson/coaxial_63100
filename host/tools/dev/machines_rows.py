"""Which test walks each object that stands in two flags or more, and which wait."""

#: {'path:Class' or 'path:dict[]': the kit in host/tests that tells it every word in every state it comes to}: none, every object
#: stands in one value - 44 stood in two flags or more, their walks kept (tests/walked_*_kit.py).
WALKED: dict[str, str] = {}
#: Those no test walks yet: none. A name is not added - a new object in two flags is given one value, or walked.
WAITING: tuple[str, ...] = ()
