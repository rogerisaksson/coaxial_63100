"""CLI for compiling, live hot-swapping, and checkpoint-iterating LLM-generated cores and engrams."""
import argparse
import json
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.process import hotswap, worker
from machine.world import physics


def _parse_floats(raw: str | None):
    if raw is None:
        return None
    return [float(x.strip()) for x in raw.split(',') if x.strip()]


def _compiled(spec) -> int:
    """`--compile`: what the spec's cores and engrams built to, as JSON."""
    summary = [{'type': r['type'], 'kind': r['kind'], 'name': r['name'],
                'compiled_c': r.get('compiled_c', False), 'warnings': r.get('warnings', []),
                'compile_ms': r['compile_ms']} for r in hotswap.compile_batch(spec)]
    sys.stdout.write(json.dumps(summary, indent=2) + '\n')
    return 0


def _placed(args) -> dict[str, Any]:
    """How a reloaded robot is laid: at rest, where, which way, what it is said."""
    kw: dict[str, Any] = {'zero_vel': bool(args.zero_vel)}
    if args.where:
        kw['where'] = _parse_floats(args.where)
    if args.yaw_deg is not None:
        kw['yaw_deg'] = args.yaw_deg
    if args.say:
        kw['say'] = args.say
    return kw


def _attached(args) -> int:
    """`--attach`: a live robot's checkpoint saved or reloaded, its cores and engrams swapped, or its state asked."""
    payload: dict[str, Any] = {}
    if args.save:
        payload['checkpoint'] = {'action': 'save', 'name': args.save, 'path': args.checkpoint_file}
    elif args.reload or args.checkpoint_file:
        named = {k: v for k, v in (('name', args.reload), ('path', args.checkpoint_file)) if v}
        payload['checkpoint'] = {'action': 'reload', **named, **_placed(args)}
    if args.unload is not None:
        payload['hotswap'] = ({'action': 'unload', 'all': True} if args.unload == '*'
                              else {'action': 'unload', 'target': args.unload})
    elif args.swap:
        payload['hotswap'] = hotswap.normalize_specs(args.swap)
    reply = hotswap.remote(args.attach, payload or {'hotswap': {'action': 'status'}})
    sys.stdout.write(json.dumps(reply, indent=2) + '\n')
    return 0 if reply.get('ok', True) else 1


def _candidates(told) -> list:
    """The bundles `told`, JSON itself or a file of it: a list's, an object's `candidates`, or the object alone."""
    if told.strip().startswith(('[', '{')):
        raw = json.loads(told)
    else:
        with open(told, encoding='utf-8') as f:
            raw = json.load(f)
    if isinstance(raw, dict) and 'candidates' in raw:
        return raw['candidates']
    return raw if isinstance(raw, list) else [raw]


def _settled(args):
    """A session in `--scene` stood its settle steps, kept as checkpoint 'base'."""
    s = worker.session()
    if args.scene != 'flat':
        worker.apply(s, {'scenario': args.scene})
    for _ in range(max(0, args.settle_steps)):
        worker.stepped(s)
    hotswap.save_state(s, 'base')
    return s


def _iterated(args) -> int:
    """`--iterate`: each candidate bundle run from the one checkpoint, their results as JSON."""
    candidates = _candidates(args.iterate)
    prev = (physics.ROOM, physics.CAMERA, physics.SIGHT)
    physics.ROOM = physics.CAMERA = physics.SIGHT = 0.0
    try:
        s = None if args.checkpoint_file else _settled(args)
        results = hotswap.iterate(candidates, s=s, checkpoint_name='base',
                                  path=args.checkpoint_file, steps=args.steps, jobs=args.jobs, **_placed(args))
        sys.stdout.write(json.dumps(results, indent=2) + '\n')
        return 0
    finally:
        physics.ROOM, physics.CAMERA, physics.SIGHT = prev


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--compile', metavar='SPEC', help='compile and validate core/engram JSON file or string')
    parser.add_argument('--attach', type=int, metavar='PORT', help='attach to live `--telemetry PORT` robot')
    parser.add_argument('--swap', metavar='SPEC', help='hot-swap core/engram JSON spec on attached session')
    parser.add_argument('--unload', nargs='?', const='*', metavar='TARGET',
                        help='unload named core/engram slot (or all when omitted)')
    parser.add_argument('--save', metavar='NAME', help='save named checkpoint on attached session')
    parser.add_argument('--reload', metavar='NAME', help='reload named checkpoint on attached session')
    parser.add_argument('--checkpoint-file', metavar='PATH', help='checkpoint `.pkl` file path for save/reload/iterate')
    parser.add_argument('--where', help='comma-separated pelvis coordinates `x,z` or `x,y,z` in meters')
    parser.add_argument('--yaw-deg', type=float, help='robot heading override in degrees on reload')
    parser.add_argument('--zero-vel', action='store_true', help='zero generalized velocities on reload')
    parser.add_argument('--say', help='say command triggered immediately after reload')
    parser.add_argument('--iterate', metavar='SPEC',
                        help='JSON file/string listing candidate bundles to evaluate from a MuJoCo state')
    parser.add_argument('--scene', default='flat', help='floor scenario when running `--iterate` without `--checkpoint-file`')
    parser.add_argument('--settle-steps', type=int, default=300, help='initial settle steps before capturing checkpoint')
    parser.add_argument('--steps', type=int, default=500, help='simulation passes per candidate during `--iterate`')
    parser.add_argument('--jobs', type=int, default=0, help='parallel worker processes for `--iterate` (0 = all cores)')
    args = parser.parse_args(argv)

    if args.compile:
        return _compiled(args.compile)
    if args.attach is not None:
        return _attached(args)
    if args.iterate:
        return _iterated(args)
    parser.print_help()
    return 2


if __name__ == '__main__':
    sys.exit(main())
