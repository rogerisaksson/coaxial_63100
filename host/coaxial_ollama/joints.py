"""The one joint an operator's sentence names, Swedish or English, as its node calls itself."""
import re

#: The words of a side; of a joint a side goes with, and of one alone; what a Swedish noun ends on.
SIDES = {'v\u00e4nster': 'left', 'vanster': 'left', 'left': 'left', 'h\u00f6ger': 'right', 'hoger': 'right', 'right': 'right'}
PAIRED = {'axel': 'shoulder', 'armb\u00e5ge': 'elbow', 'armbage': 'elbow', 'handled': 'wrist', 'grip': 'gripper', 'gripdon': 'gripper',
          'h\u00f6ft': 'hip', 'hoft': 'hip', 'kn\u00e4': 'knee', 'kna': 'knee', 'fotled': 'ankle', 'fot': 'foot',
          **{name: name for name in ('shoulder', 'elbow', 'wrist', 'gripper', 'hip', 'knee', 'ankle', 'foot')}}
SINGLE = {'b\u00e4cken': 'pelvis', 'backen': 'pelvis', 'midja': 'waist', 'midjan': 'waist', 'nacke': 'neck', 'huvud': 'head',
          **{name: name for name in ('pelvis', 'waist', 'neck', 'head')}}
ENDINGS = ('', 'n', 'en', 't', 'et')


def sides(text):
    """The sides the words of `text` name."""
    return {SIDES[w] for w in re.findall(r'[^\W\d_]+', str(text or '').lower()) if w in SIDES}


def named(text):
    """The one joint `text` names ('left ankle'); None for none, for two, or for a paired one without its side. The host's to read:
    asked for the left ankle in Swedish, gemma4:e4b picked the left foot."""
    words = re.findall(r'[^\W\d_]+', str(text or '').lower())

    def told(table):
        return {table[stem] for w in words for stem in table for end in ENDINGS if w == stem + end}
    side, paired, single = sides(text), told(PAIRED), told(SINGLE)
    if len(paired) + len(single) != 1 or (paired and len(side) != 1):
        return None
    return '%s %s' % (*side, *paired) if paired else next(iter(single))


def picked(asked, args):
    """`args` of a `devices` call, its node the one joint `asked` names where the call picks one: the operator's word for it, not
    the model's."""
    joint = named(asked) if args and args.get('op') in (None, 'use') else None
    return {'op': 'use', 'name': joint} if joint else args


def wrong_side(asked, args):
    """The refusal of a `devices` call that picks a node - by op=use, or by a name or a unit alone (`bus.devices`) - on the other side
    of the machine from the one `asked` for; None where it does not."""
    picks = args.get('op') == 'use' or not args.get('op') and (args.get('name') or args.get('unit') is not None)
    wanted = sides(asked)
    if not picks or len(wanted) != 1:
        return None
    target, bus = args.get('name') or args.get('bus'), str(args.get('bus') or '').upper()[:1]
    got = sides(target) or {'L': {'left'}, 'R': {'right'}}.get(bus, set())
    if got and got != wanted:
        return ('ERR you asked for the %s side and this selects the %s one (%r). Nothing moved; say it again or give the bus and node.'
                % (wanted.pop(), got.pop(), target))
    return None
