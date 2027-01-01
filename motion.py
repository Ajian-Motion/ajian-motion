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
    expanded = read(ROOT/'examples/expanded/index.json')
    catalog.update({e['id']:e for e in expanded})
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--example', choices=tuple(catalog))
    source.add_argument('--input', type=Path, help='Neutral skeleton clip or an explicitly timed card')
    source.add_argument('--scene', type=Path, help='Timed event recipe')
    source.add_argument('--route', type=Path, help='Speed levels and path headings in JSON')
    source.add_argument('--list', action='store_true')
    source.add_argument('--generate', choices=sorted(read(ROOT/'skills65/inputs.json')),
                        help='Generate on request without a library clip')
    source.add_argument('--describe', choices=sorted(read(ROOT/'skills65/inputs.json')),
                        help='Inspect editable controller defaults')
    source.add_argument('--find', metavar='TEXT', help='Find a preset by ID, category, or title')
    source.add_argument('--show', metavar='ID', help='Show settings for a preset')
    source.add_argument('--preset', metavar='ID', help='Generate a full-body motion from a preset')
    p.add_argument('--set', action='append', default=[], metavar='NAME=VALUE',
                   help='Override a preset setting. May be repeated.')
    source.add_argument('--check', type=Path, help='Measure a finished JSON clip and name the times to watch')
    p.add_argument('--keys', type=int, choices=KEY_COUNTS, help='Key pose count for stationary motions (default 21)')
    p.add_argument('--speed', type=float, help='Walking, running or peak sprint speed in m/s')
    p.add_argument('--turn', type=float, help='Total turn in degrees, positive right and negative left')
    p.add_argument('--seed', type=int, help='Repeatable gait variation, also overrides a route seed')
    p.add_argument('--seconds', type=float, help='Gait duration in seconds')
    p.add_argument('--vrm', type=Path, help='Experimental retarget to a user-owned VRM. Use a new .npz output.')
    p.add_argument('--avoidance', type=float, default=None, help='VRM skirt clearance gain from 0 to 1')
    p.add_argument('--out', type=Path, help='Write a new .json or .bvh file (or .npz for VRM). With --check, an optional .json for the measurements')
    args = p.parse_args()
    if args.describe:
        print(json.dumps(read(ROOT/'skills65/inputs.json')[args.describe],ensure_ascii=False,indent=2))
        return
    if args.preset and args.preset.startswith('@'):
        p.error('Use --generate for on-demand controllers')
    if args.set and not (args.preset or args.generate or args.example and catalog[args.example]['solver']=='skill'):
        p.error('--set needs a preset or a 6.5 example')
    if args.find is not None or args.show is not None:
        from movement.presets import search
        return search(args,p)
    if args.list:
        for key, e in catalog.items():
            print(str(e['number']).zfill(2), key.ljust(15), e['solver'].ljust(7), e['title'])
        return
    path = args.out
    if args.check:
        from movement.check import check
        if path and (path.suffix.lower()!='.json' or path.exists()):p.error('Choose an unused .json path for the measurements')
        if any(v is not None for v in (args.keys,args.speed,args.seconds,args.turn,args.seed,args.route,args.vrm,args.avoidance)):p.error('--check takes only --out')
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
    solver = 'skill' if args.preset or args.generate else 'route' if args.route else e['solver'] if e else 'poses'
    if solver != 'gait' and any(v is not None for v in (args.speed,args.seconds,args.turn)):
        p.error('Speed, duration and turn apply to gait examples. For a route, edit the JSON.')
    if solver not in ('gait', 'route') and args.seed is not None:
        p.error('Seed applies only to gait examples and routes')
    if solver != 'poses' and args.keys is not None:
        p.error('Key count applies only to planted-foot reconstructions')
    if solver == 'skill':
        from movement.presets import render
        try:
            result = render('@'+args.generate if args.generate else args.preset or e['preset'],args.set)
        except ValueError as exc:
            p.error(str(exc))
    elif solver in ('gait', 'route'):
        try:
            if solver == 'route':
                from movement.stride import route
                result = route(read(args.route), seed=args.seed)
            else:
                result = gait(args.example, args.speed, args.seconds, turn=args.turn, seed=args.seed)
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
    print(result['controller'], len(result['poses']), 'frames,', len(result.get('inputTicks',[])), 'key poses')

if __name__=='__main__':
    main()
