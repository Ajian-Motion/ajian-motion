"""Generate an open-rig motion from a scene, a pose sequence or a curated example."""
import argparse
import json
import os
from pathlib import Path
import subprocess

from movement.format import (ROOT, DEFAULT_KEYS, KEY_COUNTS, read, rows, fit_sparse,
                             gait, rig_info)
from movement.export import bvh, transfer


def rebuild(track, keys=DEFAULT_KEYS, fps=60):
    card = fit_sparse(track, keys)
    packet = dict(mode='6.3', rig=rig_info(), card=card, fps=fps)
    cmd = [os.environ.get('AJIAN_NODE', 'node'), str(ROOT/'runtime/render.js'),
           str(ROOT/'model/synthetic.json')]
    poses = json.loads(subprocess.check_output(cmd, input=json.dumps(packet, allow_nan=False).encode()))
    result = dict(duration=card['duration'], poses=rows(poses), controller='6.3',
                  inputTicks=card['grid'])
    if 'props' in track:
        result['props'] = track['props']
    return result


def render_scene(scene, keys=DEFAULT_KEYS):
    from movement.compose import author
    if any(ev['kind'] == 'walk' for ev in scene['events']):
        return dict(author(scene), controller='walking-scene')
    if any(ev['kind'] == 'gesture' for ev in scene['events']):
        from movement.gesture_pose import overlay
        body = rebuild(author(scene, defer_gestures=True), keys)
        return overlay(body, scene['events'])
    return rebuild(author(scene), keys)


def main():
    catalog = {e['id']: e for e in read(ROOT/'examples/index.json')}
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--example', choices=tuple(catalog))
    source.add_argument('--input', type=Path, help='Neutral skeleton clip or an explicitly timed card')
    source.add_argument('--scene', type=Path, help='Timed event recipe')
    source.add_argument('--route', type=Path, help='Speed levels and path headings in JSON')
    source.add_argument('--move', type=Path, help='Key poses and floor times, or orders to stand, walk, run, turn and be shoved, in JSON, solved under the laws of motion')
    source.add_argument('--list', action='store_true')
    source.add_argument('--check', type=Path, help='Measure a finished JSON clip and name the times to watch')
    p.add_argument('--keys', type=int, choices=KEY_COUNTS, help='Key pose count for stationary motions (default 21)')
    p.add_argument('--speed', type=float, help='Walking, running or peak sprint speed in m/s')
    p.add_argument('--turn', type=float, help='Total turn in degrees, positive right and negative left')
    p.add_argument('--seed', type=int, help='Repeatable variation of a gait or a physics move, also overrides the seed of a route or a move file')
    p.add_argument('--set', nargs='+', action='extend', metavar='NAME=VALUE', help='Settings of a physics example, such as height=0.6 travel=-0.3 gravity=1.62 for a jump, or speed=1.1 steps=6 turn=90 for a walk')
    p.add_argument('--quick', action='store_true', help='Let the body answer orders by reflex, in a fraction of a second. For examples 44-49 and move files with orders')
    p.add_argument('--seconds', type=float, help='Gait duration in seconds')
    p.add_argument('--vrm', type=Path, help='Experimental retarget to a user-owned VRM. Use a new .npz output.')
    p.add_argument('--avoidance', type=float, default=None, help='VRM skirt clearance gain from 0 to 1')
    p.add_argument('--out', type=Path, help='Write a new .json or .bvh file (or .npz for VRM). With --check, an optional .json for the measurements')
    args = p.parse_args()
    if args.list:
        for key, e in catalog.items():
            print(str(e['number']).zfill(2), key.ljust(15), e['solver'].ljust(7), e['title'])
        return
    path = args.out
    if args.check:
        from movement.check import check
        if path and (path.suffix.lower()!='.json' or path.exists()):p.error('Choose an unused .json path for the measurements')
        if any(v is not None for v in (args.keys,args.speed,args.seconds,args.turn,args.seed,args.route,args.vrm,args.avoidance,args.set)) or args.quick:p.error('--check takes only --out')
        found, text = check(args.check)
        print(text)
        if path:
            path.parent.mkdir(exist_ok=True,parents=True)
            with path.open('x',encoding='utf8') as f:
                json.dump(found,f,allow_nan=False,separators=(',',':'))
        return
    if args.vrm:
        if not path or path.suffix.lower()!='.npz':p.error('VRM output requires .npz')
        if args.avoidance is not None and not 0<=args.avoidance<=1:p.error('Avoidance must be in [0,1]')
    elif args.avoidance is not None:p.error('--avoidance requires --vrm')
    elif not path or path.suffix.lower() not in ('.json','.bvh'):
        p.error('Select a new output file ending in .json or .bvh')
    if path.exists():
        p.error('Choose an unused output path')
    e = catalog.get(args.example)
    solver = 'route' if args.route else 'physics' if args.move else e['solver'] if e else 'poses'
    if solver != 'gait' and any(v is not None for v in (args.speed,args.seconds,args.turn)):
        p.error('Speed, duration and turn apply to gait examples. For a route, edit the JSON.')
    if solver not in ('gait', 'route', 'physics') and args.seed is not None:
        p.error('Seed applies only to gait examples, routes and physics moves')
    if args.set and (solver != 'physics' or args.move or 'move' in e):
        p.error('--set applies to the built-in physics skills. For a move file, edit the JSON.')
    quick = '--quick applies to orders: examples 44-49 and move files that hold some'
    if args.quick and solver != 'physics':
        p.error(quick)
    if solver != 'poses' and args.keys is not None:
        p.error('Key count applies only to planted-foot reconstructions')
    if solver in ('gait', 'route'):
        try:
            if solver == 'route':
                from movement.stride import route
                result = route(read(args.route), seed=args.seed)
            else:
                result = gait(args.example, args.speed, args.seconds, turn=args.turn, seed=args.seed)
        except (ValueError, OSError) as exc:
            p.error(str(exc))
    elif solver == 'physics':
        from movement import physics
        try:
            if args.move or 'move' in e:
                recipe = read(args.move or ROOT/e['move'])
                if not isinstance(recipe, dict):
                    raise ValueError('A move file holds one object, with seconds and poses or with orders')
                if args.quick and 'orders' not in recipe:
                    raise ValueError(quick)
                result = physics.move(recipe=recipe if args.seed is None else dict(recipe, seed=args.seed), quick=args.quick)
            else:
                settings = dict(e['settings'], **physics.parse(args.set))
                if args.quick and e['skill'] not in ('walk', 'run', 'shove'):
                    raise ValueError(quick)
                result = physics.move(e['skill'], settings if args.seed is None else dict(settings, seed=args.seed), quick=args.quick)
        except (ValueError, OSError) as exc:
            p.error(str(exc))
    elif solver == 'clip':
        result = read(ROOT/e['path'])
        result['controller'] = 'template'
    elif args.scene:
        scene = read(args.scene)
        if args.keys is not None and any(ev['kind']=='walk' for ev in scene['events']):
            p.error('A walking scene runs on its own controller')
        result = render_scene(scene, args.keys or DEFAULT_KEYS)
    else:
        track = read(args.input if args.input else ROOT/e['path'])
        if 'grid' in track and args.keys is not None:
            p.error('The explicit input grid already specifies the key count')
        result = rebuild(track, args.keys or DEFAULT_KEYS)
    path.parent.mkdir(exist_ok=True,parents=True)
    if args.vrm:
        transfer(path,result,args.vrm,1.0 if args.avoidance is None else args.avoidance)
    elif path.suffix.lower()=='.bvh':
        bvh(path,result)
    else:
        with path.open('x',encoding='utf8') as f:
            json.dump(result,f,allow_nan=False,separators=(',',':'))
    if solver == 'physics':
        left = result['move']['nowhere']['force']
        print('physics', len(result['poses']), 'frames, %.4f body weights from nowhere' % left)
        if left > physics.TRUE:
            print('The body cannot do all of this. '+('Ask for a slower pace, a wider turn or a weaker shove.' if 'chose' in result['move']
                  else 'Give it more height or time, or ask for less turning.'))
        return
    print(result['controller'], len(result['poses']), 'frames,', len(result.get('inputTicks',[])), 'key poses')

if __name__=='__main__':
    main()
