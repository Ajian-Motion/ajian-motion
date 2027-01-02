"""Run a single controller family in its own process to isolate solver versions."""
from pathlib import Path
import os, sys, json, importlib, copy
import numpy as np

HOME = Path(__file__).resolve().parent
CATALOG = json.loads((HOME / 'presets.json').read_text(encoding='utf8'))
COMPAT = json.loads((HOME / 'compatibility.json').read_text(encoding='utf8'))
CATALOG.update({k:v['recipe'] for k,v in COMPAT.items()})
INPUTS = json.loads((HOME / 'inputs.json').read_text(encoding='utf8'))
# Controller defaults are not precomputed clips. Only materialize a request
# after the user asks for a named generator.
CONTROLLERS = json.loads((HOME / 'controllers.json').read_text(encoding='utf8'))
active = None

def setup(area):
    global active
    if area not in {k.split('/')[0] for k in CATALOG} | {v['family'] for v in INPUTS.values()}:
        raise ValueError('Unknown family')
    if active == area:
        return
    if active is not None:
        raise RuntimeError('Use a new process to switch families')
    active = area
    os.environ['AM12_MODELS'] = str(HOME / 'models')
    sys.path[:0] = [str(HOME/'variants'/area), str(HOME/'engine'), str(HOME)]

def parameters(key, changes):
    record = INPUTS[key[1:]] if key.startswith('@') else CATALOG[key]
    cfg = copy.deepcopy(record['params'])
    nested = cfg.get('params', {}) if record['mode'] == 'FreeTerrain' else {}
    for field, value in changes.items():
        target = cfg if field in cfg else nested
        if field not in target or isinstance(target[field], (dict, list)):
            raise ValueError('Expected an editable scalar from --show, got '+field)
        if isinstance(value, (list,dict)) or (isinstance(value,(float,int)) and not np.isfinite(value)):
            raise ValueError('Expected a finite scalar for '+field)
        if isinstance(target[field], (int,float)) and not isinstance(value,(int,float)):
            raise ValueError('Expected a number for '+field)
        target[field] = value
    for opts in (cfg,nested):
        if 'hz' in opts and (type(opts['hz']) is not int or not 24 <= opts['hz'] <= 120):
            raise ValueError('Use an integer frame rate from 24 to 120')
        if 'seed' in opts and (type(opts['seed']) is not int or not 0 <= opts['seed'] < 2**32):
            raise ValueError('Use a non-negative integer seed under 2^32')
    return cfg

def sequence(key, changes):
    direct = key.startswith('@')
    record = INPUTS.get(key[1:]) if direct else CATALOG.get(key)
    if record is None:
        raise ValueError('Unknown controller or preset')
    area = record['family'] if direct else key.split('/')[0]
    setup(area)
    import scenery65
    scenery65.current = {}
    cfg = parameters(key,changes)
    mode = record['mode']
    fps = cfg.get('hz',cfg.get('params',{}).get('hz',60))
    props, events = {}, []
    if (HOME/'variants'/area/'entry13.py').exists():
        from entry13 import solve_preset
        x, props, events = solve_preset(mode,copy.deepcopy(cfg))
    elif area == 'pursuit':
        from regather13 import perform, generate
        from objects12 import object_tracks
        opts = cfg.copy()
        if mode == 'PursuitStep':
            design = {k:opts.pop(k) for k in ('gather','turn','timing')}
            x,a = perform(opts,design,True)
        else:
            x,a = generate(opts,True)
        props, events = object_tracks(a.scene,fps,len(x)),a.events
    else:
        module,name = CONTROLLERS[mode]
        func = getattr(importlib.import_module(module),name)
        x,a = func(copy.deepcopy(cfg),True)
        scene = getattr(a,'scene',None)
        scenery65.capture(scene)
        if scene and scene.get('objects'):
            from objects12 import object_tracks
            props = object_tracks(scene,fps,len(x))
        events = getattr(a,'events',[])
    if x.shape != (len(x),207) or len(x)<2 or not np.isfinite(x).all():
        raise ValueError('Expected 51 finite local rotations per frame')
    if np.max(abs(np.linalg.norm(x[:,3:].reshape(-1,4),axis=1)-1))>.001:
        raise ValueError('Invalid rotation')
    from kin12 import qtime
    x = x.copy()
    x[:,3:] = qtime(x[:,3:].reshape(-1,51,4)).reshape(len(x),-1)
    scene = scenery65.current
    return x,props,events,scene,fps,cfg

def as_json(value):
    if isinstance(value, np.ndarray): return value.tolist()
    if isinstance(value, np.generic): return value.item()
    raise TypeError(type(value).__name__)

def clip(key, changes):
    record = CATALOG.get(key)
    if record and 'program' in record:
        folder = str(HOME/'gift')
        if folder not in sys.path:
            sys.path.insert(0,folder)
        from launch import run
        opts = parameters(key, changes)
        return run(key,record,opts)
    x,props,events,scene,fps,cfg = sequence(key,changes)
    shapes = {obj['name']:obj.get('blocks',[]) for obj in scene.get('objects',[])}
    objects = {}
    for name,arr in props.items():
        if len(arr)!=len(x) or not np.isfinite(arr).all():
            raise ValueError('Invalid object track')
        objects[name] = dict(shape='assembly',parameter=1,xyz_xyzw=arr[:,:7].astype(float).round(6).tolist(),
                            parts=shapes.get(name,[]),scale=arr[:,7:10].astype(float).round(5).tolist())
    if scene.get('kind')=='relief':
        objects['terrain'] = dict(shape='relief', parameter=1, grid=scene,
                                  xyz_xyzw=[[0,0,0,0,0,0,1]]*2)
    if scene.get('blocks'):
        objects['environment'] = dict(shape='assembly',parameter=1,parts=scene['blocks'],
                                      xyz_xyzw=[[0,0,0,0,0,0,1]]*2)
    return dict(duration=(len(x)-1)/fps,poses=x.round(6).tolist(),controller='skills-6.5',preset=key,
                settings=cfg,events=events,props=objects)

if __name__=='__main__':
    key,changes = sys.argv[1:]
    result = clip(key,json.loads(changes))
    print(json.dumps(result,allow_nan=False,default=as_json,separators=(',',':')))
