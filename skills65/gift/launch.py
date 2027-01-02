"""Execute an Ajian Motion recipe without reading the animation library."""
from pathlib import Path
import sys
import os
import copy
import numpy as np
HOME=Path(__file__).resolve().parent
SKILLS=HOME.parent


def clip_from_stage(stage):
    from objects12 import object_tracks
    data=stage.actors[0].finish()
    count=len(data)
    scene=stage.scene
    tracks=object_tracks(scene,60,count)
    parts={entry['name']:entry.get('blocks',[]) for entry in scene.get('objects',[])}
    props={}
    dims={o['name']:o['stretch'] for o in scene.get('objects',[]) if 'stretch' in o}
    for name,a in tracks.items():
        if name in dims:
            v=np.asarray(dims[name],dtype=np.float64)
            if v.shape==(count,):
                v=np.column_stack((np.ones_like(v),v,np.ones_like(v)))
            if v.shape!=(count,3) or np.any(v<0) or not np.isfinite(v).all():
                raise ValueError('Expected non-negative XYZ scales at each frame for '+name)
            a[:,7:10]*=v
        props[name]=dict(shape='assembly',parameter=1,parts=parts[name],
          xyz_xyzw=a[:,:7].round(6).tolist(),scale=a[:,7:10].round(5).tolist())
    if scene.get('kind')=='relief':
        grid={k:scene[k] for k in ('x0','z0','nx','nz','dx','dz','heights')}
        props['terrain']=dict(shape='relief',parameter=1,grid=grid,xyz_xyzw=[[0,0,0,0,0,0,1]]*2)
    if scene.get('blocks'):
        props['environment']=dict(shape='assembly',parameter=1,parts=scene['blocks'],
                                  xyz_xyzw=[[0,0,0,0,0,0,1]]*2)
    return package(data,stage.events,props)


def package(data,events=(),props=None):
    from kin12 import qtime
    x=np.array(data,float,copy=True)
    if x.ndim!=2 or x.shape[1]!=207 or not np.isfinite(x).all():
        raise ValueError('Expected 51 finite body rotations')
    sec=(len(x)-1)/60
    if not .1<=sec<=30:
        raise ValueError('Use a duration between 0.1 and 30 seconds')
    x[:,3:]=qtime(x[:,3:].reshape(-1,51,4)).reshape(len(x),204)
    cues=sorted([[str(name),round(float(t),5)]for name,t in events if 0<=t<=sec],key=lambda p:p[1])
    return dict(duration=sec,poses=x.round(6).tolist(),events=cues,props=props or {})


RESIDENTS=('daily', 'machine', 'festival', 'town', 'home', 'shop', 'porch', 'market', 'house', 'garden')
ROUTINES=('ball','work','life','mix','room','juggle','yard')
LEGACY_GRIP=('life','ball')


def solo(task,o):
    family,sep,routine=task.partition('.')
    if sep and family in ROUTINES:
        from importlib import import_module
        from contextlib import contextmanager

        @contextmanager
        def grip_version():
            # These archived takes have different trained handle profiles.
            # Keep the original solver local to each single-process recipe.
            if family not in LEGACY_GRIP:
                yield
                return
            import grip_classic
            previous=sys.modules.get('bar_grasp')
            sys.modules['bar_grasp']=grip_classic
            try:
                yield
            finally:
                if previous is None:
                    sys.modules.pop('bar_grasp',None)
                else:
                    sys.modules['bar_grasp']=previous

        with grip_version():
            fn=getattr(import_module('legacy_'+family),'make_'+family)
            sc=fn(routine,o)
    elif task in ('shopping','beamway','shuttle'):
        import star_pass
        fn=getattr(star_pass,task)
        sc=fn(o)if task=='shuttle'else fn()
    elif task=='dribble':
        from dribble import dribble
        sc=dribble(**o).stage
    elif task=='reach':
        from moving_reach import moving_reach
        from assembly import Stage
        v=moving_reach(**o)
        sc=Stage('Reach',v.actor)
        if o.get('begin') is not None:sc.labels(('Anticipate',o['begin']))
        if o.get('end') is not None:sc.labels(('Release',o['end']))
    elif task=='hammer':
        from mallet import strike
        import props1k
        sc=props1k.hammer(strike(**o))
    elif task=='earth':
        from spade import scoop
        import props1k
        sc=props1k.earth(scoop(**o))
    elif task=='plants':
        from watering import motion,Watering
        from water_scene import visual
        sc=visual(motion(Watering(**o)),water=True)
    elif task=='pressure':
        from pressure_feet import pressure
        import props1k
        prop=o.pop('object')
        if prop not in ('crate','cart','freight'):raise ValueError('Unknown cart')
        sc=props1k.cart(pressure(**o),prop)
    elif task=='frame':
        from portage import transport
        import props1k
        sc=props1k.frame_load(transport(**o))
    elif task=='timber':
        from shoulder_carry import shoulder,Carry
        import props1k
        d={k:o.pop(k)for k in list(o)if k in Carry.__dataclass_fields__}
        if d.get('kind','beam')!='beam':raise ValueError('Beam controller only')
        sc=props1k.beam(shoulder(**o,load=Carry(**d)))
    elif task=='tea':
        from service_tray import Tray,carry_tray
        import props1k
        tray=Tray(**{k:o.pop(k)for k in list(o)if k in Tray.__dataclass_fields__})
        sc=props1k.tea(carry_tray(**o,tray=tray))
    else:
        raise ValueError('Unknown daily movement')
    return clip_from_stage(sc)


def run(key,record,options):
    program=record['program']
    task=record['task']
    cfg=copy.deepcopy(options)
    os.environ['AM12_MODELS']=str(SKILLS/'models')
    if program=='field':
        if str(HOME/'field') not in sys.path:
            sys.path.insert(0,str(HOME/'field'))
        import sports
        data=sports.action(task,cfg)
    elif program in ('solo','resident'):
        for d in (SKILLS.parent,SKILLS,SKILLS/'engine',HOME/'solo'):
            if str(d) not in sys.path:sys.path.insert(0,str(d))
        if program=='resident':
            domain, job = task.split('.', 1)
            if domain not in RESIDENTS or domain != key.partition('/')[0]:
                raise ValueError('Unknown resident scene')
            if not .75 <= cfg['tempo'] <= 1.25:
                raise ValueError('Use a tempo between 0.75 and 1.25')
            from importlib import import_module
            motion = import_module('art_' + domain).MOVES[job]
            data=clip_from_stage(motion(key.partition('/')[2], **cfg))
        else:
            data=solo(task,cfg)
    else:
        raise ValueError('Unknown motion program')
    data.update(controller='skills-6.5',preset=key,settings=options)
    return data
