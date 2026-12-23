"""The image step of an open: each node against this checkout's build, one question where needed.

    owning.own(rig)          # Coaxial63100.open()'s step on a real board: a chain of one
    owning.own_all(rigs)     # a chain's, every node opened first (coaxial.node.discover)

Every node is told (coaxial.devices.versions): its image, its bootloader, its stage, its colour - the verdict
against this checkout's build. Where one is not green, every stage is disarmed and no other session shares a board,
one question asks (docs/BOOT.md): YES loads this checkout's build onto each node behind, node by node - into RAM,
its versions read back, then its store -, stopping at the first that fails; LATER keeps the boards as they are, run
by the host that matches them - this one where it speaks to every node, else the newest commit that builds their
image, laid from git (`lineage.plan`, tools/target/hosts.py) -; NO leaves them untouched. Stated: an answer's word -
BASELINE among them, a supported baseline run against or loaded -, a callable given the `Offer` (the terminal's
question), or True: $COAXIAL_IMAGE_ANSWER. With nobody to ask, a stage armed, a board shared or a host laid from git
nothing is asked: a line a node, green and yellow opened as they stand, red refused. Nothing here waits on a person.
"""
import os
import sys

from coaxial.comm.session import standing
from coaxial.devices import baselines, boot as bootmod, images, lineage, loads, versions
from coaxial.devices.answers import (ANSWER_ENV, BASELINE, BUILDS, HOST_WITH, KEPT, LATER, LOADED, NO, UNBUILT,
                                     UPDATE_WITH, YES, Offer, baseline_for, baseline_words, parsed)
from coaxial.comm.broker_client import UNNAMED, who
from coaxial.errors import RigError

#: LATER's plan once taken, for the terminal to run the host it names (`handed`).
_HANDED = [None]


class Declined(RigError):

    """The answer was no: the board is untouched and the open is off."""


class Unanswered(RigError):

    """Nobody was there to answer and no choice was stated, and a node is one this host cannot speak to."""


class Later(RigError):

    """The answer was later: the boards are as they are, and a host from git runs them (`plan`)."""

    def __init__(self, plan):
        self.plan = plan
        super().__init__('the answer was later: host %s from git %s runs the boards as they are - %s'
                         % (plan.version, lineage.short(plan.commit), HOST_WITH % lineage.short(plan.commit)))


def behind(path):
    """What the build tree holding `path` would still build - '' for nothing, as for an image no tree of this
    checkout built ($COAXIAL_IMAGE's). Ninja's dry run, 0.05 s: asked on every open of a real board."""
    from tools.target import current
    return current.late(path)


def _stated(rig, offer, live, quiet):
    """(answer, the baseline it names or None) to `offer`: the rig's own word, its callable's - not asked where
    `quiet` says why nothing is -, the environment's; (None, None) where none. An emulated node is this host's own
    to load: YES where nothing was stated and the board is not `live`."""
    asked = rig.own_image
    if callable(asked) and not isinstance(asked, baselines.Baseline):
        asked = None if quiet else asked(offer)
    elif asked is True:
        asked = os.environ.get(ANSWER_ENV, '') or (None if live else YES)
    return parsed(asked)


def _others(rig):
    """The other sessions that share the board through a broker, each as it named itself (`broker_client.who`);
    none on a port of this process's own."""
    if not rig.origin.label.endswith('- shared'):
        return []
    sessions = getattr(rig.board.transport, 'sessions', None)
    clients = getattr(rig.board.transport, 'clients', None)
    if sessions is not None:
        named = list(sessions())
    else:                                   # a transport that counts and names none; one that does neither
        named = [UNNAMED] * (clients() if clients is not None else 2)
    if who() in named:
        named.remove(who())
    else:
        named = named[1:]                   # this session, told by a broker that names none
    return named


def _verified(rig, want, answer):
    """The board read back after a load: the firmware its image's header states and the protocol expected, or
    a refusal naming what answered instead."""
    info = rig.board.probe()
    got = (info.get('firmware'), (info['proto_major'], info['proto_minor']))
    if got != (want.firmware, tuple(want.proto)):
        raise RigError('unit %d took the image (%d B, crc %08x) by answer %r and reports firmware %s, protocol '
                       '%d.%d where its build states firmware %s, protocol %d.%d'
                       % ((rig.unit, want.size, want.crc, answer, got[0]) + got[1]
                          + (want.firmware,) + tuple(want.proto)))


def _back(rig, was, why):
    """The board put back on the image its store still holds, `was`, after a load that answered wrong
    (`boot.restore`): a refusal saying `why` and which image runs now."""
    try:
        bootmod.restore(rig.board, (was.size, was.crc))
        rig.board.probe()
        back = 'the board is back on the image before (%d B, crc %08x), out of its store' % (was.size, was.crc)
    except RigError as exc:
        back = 'and the image before (%d B, crc %08x) could not be put back: %s' % (was.size, was.crc, exc)
    return RigError('%s; nothing was written to the store, %s' % (why, back))


def _load(rig, was, answer, image, now):
    """`image` onto the board through its bootloader, the store written last: loaded into RAM alone and run
    (`boot.load`: the application polled until it names the image's size and CRC), its versions read back -
    and only then persisted, by a second pass that streams nothing. Until that pass the store holds the image
    before, `was`: a load that answers wrong is undone out of it (`_back`), one that stops midway leaves its node
    for the next open to put back (`boot.resumed`), and one that never answers leaves it there for a power
    cycle. The load is recorded once the store holds it, and said in a line."""
    print('coaxial: unit %d runs image (%d B, crc %08x); loading %s (%d B, crc %08x) through the unit\'s '
          'bootloader' % (rig.unit, was.size, was.crc, now.name, now.size, now.crc), file=sys.stderr)
    try:
        bootmod.load(rig.board, image, persist=False)
    except RigError as exc:
        raise RigError('%s; the load stopped with nothing written to the store, which still holds the image '
                       'before (%d B, crc %08x): the next open, or a reset, puts a node that waits in its '
                       'bootloader back on it, and a power cycle one that answers nothing'
                       % (exc, was.size, was.crc)) from exc
    try:
        _verified(rig, now, answer)
    except RigError as exc:
        raise _back(rig, was, str(exc)) from exc
    bootmod.load(rig.board, image, persist=True)
    rig.board.probe()
    loads.told(rig.origin.port, rig.unit, answer, loads.BOOTLOADER, was, now)
    print('coaxial: unit %d on %s: loaded %s (%d B, crc %08x), sealed, running; was %s (%d B, crc %08x)'
          % (rig.unit, rig.origin.port, now.firmware, now.size, now.crc, was.firmware, was.size, was.crc),
          file=sys.stderr)


def _refuse_shared(rig, offer):
    others = _others(rig)
    if others:
        raise RigError('%s\n  and %d other session%s the board (%s) - close them, and the next open asks '
                       'again; nothing is loaded under a session that runs'
                       % (offer.said(), len(others), ' shares' if len(others) == 1 else 's share',
                          '; '.join(others)))


def for_blank(rig):
    """(path, image, its identity, the answer, the baseline or None) a node blank in its bootloader is loaded
    with: this checkout's build, or the baseline a stated answer names - the newest with none named. Nobody is
    asked: a blank node holds nothing to lose, nor anything to run as it is. None where no image is at hand."""
    asked = rig.own_image
    answer, want = parsed(os.environ.get(ANSWER_ENV, '') if asked is True or callable(asked) else asked)
    if answer == NO:
        return None
    if answer == BASELINE:
        row = want or baselines.newest()
        found = baselines.cached(row)
        if found is None:
            raise RigError(baseline_words((UNBUILT, row), want is not None))
        return found + (images.of_baseline(row, found[1]), BASELINE, row)
    found = bootmod.host_image()
    return None if found is None else found + (images.of_build(*found), YES, None)


def _named(rig):
    """The baseline the rig's stated answer names - its own word's or the environment's - or None: one named
    is put on the board though the board runs this checkout's build."""
    asked = os.environ.get(ANSWER_ENV, '') if rig.own_image is True else rig.own_image
    return None if callable(asked) and not isinstance(asked, baselines.Baseline) else parsed(asked)[1]


def _stands_in(rig):
    """What answers in the place of the port `rig` asked for, in words; None where that port answered itself."""
    asked, answers = str(rig.port or ''), str(rig.origin.port)
    if not asked or asked == answers:
        return None
    if rig.origin.kind == 'emulator':
        return ('nothing answered on %s - %s stands in, an emulated board: its versions are its own, no board\'s'
                % (asked, answers))
    return 'asked on %s, the board answers on %s: the versions are that board\'s' % (asked, answers)


def _seen(rig, against):
    """`rig`'s node told against this host's build `against`: its image, its bootloader's version - its version
    record read first, which says how much of `state` the node tells -, and what stands in for the port asked."""
    try:
        if not rig.board.version_info:
            rig.board.probe()
        state = rig.board.boot.state()
    except RigError:
        state = None                        # before MINOR 18: no device 11 in the application
    node = versions.seen(rig.origin.port, rig.unit, images.of_board(rig.board, state), against,
                         (state or {}).get('boot'))
    instead = _stands_in(rig)
    return versions.told(node._replace(why='%s; %s' % (node.why, instead)) if instead else node)


def _armed(rig):
    """Whether `rig`'s stage is armed - MOE set -; None where its gates cannot be read."""
    try:
        return bool(rig.board.gate_drivers.is_on())
    except RigError:
        return None


def _quiet(pairs):
    """Why nothing is asked of a person, or None: a stage armed or unread, a board others share, a host from git."""
    armed = [node.unit for _rig, node in pairs if node.armed is not False]
    if armed:
        return ('unit%s %s: a stage armed or unread - nothing asked, nothing loaded while one is'
                % ('' if len(armed) == 1 else 's', ', '.join(map(str, armed))))
    shared = [rig.unit for rig, _node in pairs if _others(rig)]
    if shared:
        return 'unit%s %s: shared with other sessions - nothing asked' % ('' if len(shared) == 1 else 's',
                                                                         ', '.join(map(str, shared)))
    return 'this host was laid from git to run the boards as they are' if versions.host().from_git else None


def _commands(node):
    """What a line says after a node behind: the update's statement, and the node's own host where one is known."""
    if node.colour == versions.GREEN:
        return ''
    held = lineage.host_for(node.image)
    return ' - update: %s%s' % (UPDATE_WITH, '; its host: ' + HOST_WITH % lineage.short(held.commit)
                                if isinstance(held, lineage.Match) else '')


def _as_they_are(behind, offer, why):
    """Nothing asked or LATER on this host: a line a node, the nodes behind run as they stand - refused where one is
    red, which nothing here speaks to."""
    print('coaxial: %s' % why, file=sys.stderr)
    for node in offer.nodes:
        print('coaxial: %s%s' % (versions.line(node), _commands(node)), file=sys.stderr)
    red = [node.unit for node in offer.nodes if node.colour == versions.RED]
    if red:
        raise Unanswered('%s\n  %s; unit%s %s red - this host speaks to none of %s: update with %s'
                         % (offer.said(), why, '' if len(red) == 1 else 's', ', '.join(map(str, red)),
                            'it' if len(red) == 1 else 'them', UPDATE_WITH))
    for rig, node in behind:
        rig.image_loaded, rig.baseline = (None, False), baselines.known(node.image.size, node.image.crc)


def _update(behind, offer, answer, path, image, host):
    """This checkout's build onto each of `behind` in the order of the line, each verified and told green: stopped
    at the first that fails, the rest left as they were and said."""
    for rig, node in behind:
        if node.armed is not False:
            raise RigError('unit %d: a stage armed or unread - nothing is loaded while one is' % node.unit)
        _refuse_shared(rig, offer)
    done = []
    for rig, node in sorted(behind, key=lambda pair: (pair[1].port, pair[1].unit)):
        try:
            _load(rig, node.image, answer, image, host)
        except RigError as exc:
            left = [n for r, n in behind if r is not rig and r not in done]
            raise RigError('%s%s' % (exc, ''.join('; unit %d left as it was: %s' % (n.unit, images.line(n.image))
                                                  for n in left))) from exc
        rig.image_loaded, rig.baseline = (path, True), None
        versions.told(_seen(rig, host)._replace(armed=False))
        done.append(rig)


def _baseline(behind, offer, want):
    """BASELINE on each of `behind`: its own kept where it holds one, else the one named - the newest with none -
    loaded the same way."""
    for rig, node in behind:
        how, row = baseline_for(node.image, want)
        if how == KEPT:
            rig.image_loaded, rig.baseline = (None, False), row
            continue
        found = baselines.cached(row) if how == LOADED else None
        if found is None:
            raise RigError(baseline_words((UNBUILT, row), want is not None))
        if node.armed is not False:
            raise RigError('unit %d: a stage armed or unread - nothing is loaded while one is' % node.unit)
        _refuse_shared(rig, offer)
        kept, old = found
        _load(rig, node.image, BASELINE, old, images.of_baseline(row, old))
        rig.image_loaded, rig.baseline = (kept, True), row


def handed():
    """LATER's plan the terminal is to run, told once; None where none was taken."""
    was, _HANDED[0] = _HANDED[0], None
    return was


def handing():
    """Whether LATER's plan waits for the terminal (`handed`)."""
    return _HANDED[0] is not None


def own(rig):
    """The image step on one board (`own_all`)."""
    own_all([rig])


def _say_stand_ins(rigs):
    """A line for each rig a port answered in another's place - nothing answering there -, before its versions."""
    for rig in rigs:
        said = _stands_in(rig)
        if said:
            print('coaxial: unit %d: %s' % (rig.unit, said), file=sys.stderr)


def _built(rigs, found):
    """This checkout's build as `images.Image`, `found` its (path, image): refused where a real board's open finds
    its tree behind its sources - the latest is the build that tree has nothing left to build."""
    path, image = found
    late = any(standing(rig.origin) == 'live' for rig in rigs) and behind(path)
    if late:
        raise RigError('this checkout\'s build %s is behind its sources (%s), so it is not the latest: %s '
                       'builds it' % (path, late, BUILDS))
    return images.of_build(path, image)


def _met(rigs, host, path):
    """(every node told against `host`, the nodes behind it - with a stated baseline that names one, a board that
    runs the build too -): each other rig's image left as it runs."""
    pairs = [(rig, _seen(rig, host)) for rig in rigs]
    named = _named(rigs[0]) if len(rigs) == 1 else None
    behind_ = [(rig, node) for rig, node in pairs
               if node.image.size and (node.colour != versions.GREEN or named is not None)]
    for rig, _node in [pair for pair in pairs if not any(pair[0] is held for held, _n in behind_)]:
        rig.image_loaded = (path, False)    # this checkout's build, or a debugger's start: left alone
    return pairs, behind_


def _offered(pairs, behind_, host):
    """(the offer, the nodes behind) once every stage was read: armed or not, as the question asks before it asks."""
    pairs = [(rig, versions.told(node._replace(armed=_armed(rig)))) for rig, node in pairs]
    behind_ = [(rig, node) for rig, node in pairs if any(rig is held for held, _n in behind_)]
    nodes = tuple(node for _rig, node in pairs)
    plan = lineage.plan(nodes, lineage.Versions(host.firmware, host.firmware, versions.host().proto, baselines.OLDEST))
    return Offer(nodes, host, _proven(plan, nodes), baseline_for(behind_[0][1].image),
                 cost(plan) if plan.offered and plan.commit else ''), pairs, behind_


def _declined(behind_):
    """No: a refusal naming each node kept and the image it keeps."""
    return Declined('unit%s %s keep%s %s: the answer was no, the boards untouched'
                    % ('' if len(behind_) == 1 else 's', ', '.join(str(node.unit) for _rig, node in behind_),
                       's' if len(behind_) == 1 else '', ', '.join('%d B, crc %08x' % (node.image.size, node.image.crc)
                                                                for _rig, node in behind_)))


def own_all(rigs):
    """The image step on `rigs` - a chain's nodes, or one board - (the module's words): each returns with
    `image_loaded` (path, whether loaded) and `baseline`, the baseline it runs against, None on this build."""
    _say_stand_ins(rigs)
    found = bootmod.host_image()
    if found is None:                       # no build at hand: each node told by its versions, nothing compared
        for rig in rigs:
            _seen(rig, versions.against())
        return None
    host = _built(rigs, found)
    pairs, behind_ = _met(rigs, host, found[0])
    if not behind_:
        return None
    offer, pairs, behind_ = _offered(pairs, behind_, host)
    quiet = _quiet(pairs)
    answer, want = _stated(rigs[0], offer, any(standing(rig.origin) == 'live' for rig in rigs), quiet)
    if answer is None:
        return _as_they_are(behind_, offer, quiet or 'nobody is here to ask, and no answer was stated')
    if answer == NO:
        raise _declined(behind_)
    if answer == BASELINE:
        return _baseline(behind_, offer, want)
    if answer == LATER:
        return _later(behind_, offer, *found, host)
    return _update(behind_, offer, YES, *found, host)


def cost(plan):
    """What laying LATER's host costs, in words (tools/target/hosts.py): its build proven, or what comes first."""
    from tools.target import hosts
    return hosts.said(plan.commit)


def _matched(plan, nodes):
    """The nodes LATER's host matches: those whose own host it is."""
    return [node for node in nodes if node.colour != versions.GREEN
            and getattr(lineage.host_for(node.image), 'commit', None) == plan.commit]


def _proven(plan, nodes):
    """`plan` where LATER's host was built here and its image is a node's it matches - or not built here yet -; not
    offered, and said why, where its build here is another image."""
    if not (plan.offered and plan.commit):
        return plan
    from tools.target import hosts
    built = hosts.proven(plan.commit)
    if built is None or any((node.image.size, node.image.crc) == built for node in _matched(plan, nodes)):
        return plan
    return plan._replace(offered=False, why='host %s from git %s builds %d B, crc %08x here, not the image its unit%s '
                         'run%s - only the update' % ((plan.version, lineage.short(plan.commit)) + built + (
                             ('', 's') if len(_matched(plan, nodes)) == 1 else ('s', ''))))


def _later(behind, offer, path, image, host):
    """LATER: the boards as they are - run here where this host speaks to every node, or by a host laid from git,
    the units its plan names loaded first; refused in words where nothing matches."""
    plan = offer.plan
    if versions.host().from_git:
        return _as_they_are(behind, offer, 'later: %s' % _quiet([]))
    if not plan.offered:
        raise RigError('%s\n  later: %s' % (offer.said(), plan.why))
    if plan.commit is None:
        return _as_they_are(behind, offer, 'later: %s' % plan.why)
    from tools.target import hosts
    laid = hosts.lay(plan.commit, told=lambda words: print(words, file=sys.stderr))
    built, matched = (hosts.proven(plan.commit) if laid is not None else None), _matched(plan, offer.nodes)
    if built is None or not any((node.image.size, node.image.crc) == built for node in matched):
        raise RigError('%s\n  later: host %s from git %s %s - nothing proves it runs unit %s, so only the update'
                       % (offer.said(), plan.version, lineage.short(plan.commit),
                          'could not be laid here' if laid is None else
                          'did not build here' if built is None else 'builds %d B, crc %08x here' % built,
                          ', '.join(str(node.unit) for node in matched)))
    if plan.first:
        _update([(rig, node) for rig, node in behind if node.unit in plan.first], offer, LATER, path, image, host)
    _HANDED[0] = plan
    raise Later(plan)
