"""Build a standalone, character-free preview using only this checkout."""
from pathlib import Path
import base64
import hashlib
import json
from movement.body import body_info
from movement.format import ROOT, read, rig_info, fit_sparse, KEY_COUNTS

def text(path):
    return (ROOT/path).read_text(encoding="utf-8")

def main(out=ROOT/'index.html'):
    cards = []
    for meta in read(ROOT/'examples/index.json'):
        track = read(ROOT/meta['path'])
        entry = dict(meta)
        if meta['solver']=='poses':
            entry['cards'] = {n:fit_sparse(track,n) for n in KEY_COUNTS}
            entry['props'] = track.get('props',{})
        else:
            entry['track'] = track
            if 'move' in meta:
                entry['recipe'] = read(ROOT/meta['move'])
            if meta['solver']=='gait' and 'turns' in meta:
                entry['turnTracks'] = {side: read(ROOT/file) for side,file in meta['turns'].items()}
        cards.append(entry)
    # Not a clip but a body to steer. Its picture in the menu is a moment of a run.
    moment = read(ROOT/'examples/run-stop.json')['poses'][150]
    cards.insert(0, dict(id='play', number=0, title='Play it yourself', solver='live', angle=32, track=dict(duration=1, poses=[moment, moment])))
    data = dict(entries=cards, rig=rig_info(), model=read(ROOT/'model/synthetic.json') if any(x.get('cards') for x in cards) else None,
                cuttingShaders=read(ROOT/'viewer/cutting-shaders.json'),
                asset=read(ROOT/'viewer/character.json'),
                locales=read(ROOT/'viewer/locales.json'),
                body=body_info(),
                moves=read(ROOT/'model/moves.json'),
                gaits=read(ROOT/'model/gaits.json'),
                reflexes=read(ROOT/'model/reflexes.json'),
                terms=dict(ja=text('licenses/AJIAN-CHARACTER.ja.md'),en=text('licenses/AJIAN-CHARACTER.md'),zh=text('licenses/AJIAN-CHARACTER.zh-CN.md')))
    # Ignore UI language and line ending changes. Renew consent when the terms change.
    terms = json.dumps([data['asset']['license'], data['terms']], sort_keys=True)
    data['agreementId'] = hashlib.sha256(terms.encode()).hexdigest()
    js = ['const LIBRARY='+json.dumps(data,separators=(',',':'),allow_nan=False).replace('</','<\\/')+';']
    # The lab gives everything between the two marks to its helpers, which run in threads of their own.
    kernel = 'const KERNEL="%s";' % base64.b64encode((ROOT/'runtime/kernel.wasm').read_bytes()).decode()
    js.append('/*SOLVER*/\n'+'\n;\n'.join([kernel]+[text('runtime/%s.js' % name) for name in ('physics','kernel','moves','steps','reflexes','live')])+'\n/*SOLVER*/')
    for script in ['runtime/dense.js','runtime/sparse.js','viewer/geometry.js','viewer/actor.js','viewer/cutting.js','viewer/stage.js','viewer/lab.js','viewer/pilot.js','viewer/studio.js']:
        js.append(text(script))
    body='\n;\n'.join(js)
    if '</script' in body.lower():raise ValueError('Unexpected script end')
    html=text('viewer/template.html').replace('/*STYLES*/',text('viewer/studio.css')).replace('/*BUNDLE*/',body)
    out.write_text(html, encoding='utf-8', newline='\n')
    print('Built',out.name,'with',len(cards)-1,'examples')

if __name__=='__main__':
    main()
