"""Build a standalone, character-free preview using only this checkout."""
from pathlib import Path
import hashlib
import json
from movement.format import ROOT, read, rig_info, fit_sparse, KEY_COUNTS

SCRIPTS = (
    'runtime/dense.js', 'runtime/sparse.js', 'viewer/geometry.js', 'viewer/actor.js',
    'viewer/cutting.js', 'viewer/stage.js', 'viewer/studio.js',
)
STYLE = 'viewer/studio.css'

def text(path):
    return (ROOT/path).read_text(encoding="utf-8")

def examples():
    return read(ROOT/'examples/index.json') + read(ROOT/'examples/expanded/index.json')

def library(*, standalone):
    cards = []
    for meta in examples():
        if not standalone and meta['solver']!='poses':
            cards.append(meta)
            continue
        track = read(ROOT/meta['path'])
        entry = dict(meta)
        if meta['solver']=='poses':
            entry['cards'] = {n:fit_sparse(track,n) for n in KEY_COUNTS}
            entry['props'] = track.get('props',{})
        else:
            entry['track'] = track
            if meta['solver']=='gait' and 'turns' in meta:
                entry['turnTracks'] = {side: read(ROOT/file) for side,file in meta['turns'].items()}
        cards.append(entry)
    data = dict(entries=cards, presets=read(ROOT/'skills65/library.json'), rig=rig_info(), model=read(ROOT/'model/synthetic.json') if any(x.get('cards') for x in cards) else None,
                cuttingShaders=read(ROOT/'viewer/cutting-shaders.json'),
                asset=read(ROOT/'viewer/character.json'),
                locales=read(ROOT/'viewer/locales.json'),
                terms=dict(ja=text('licenses/AJIAN-CHARACTER.ja.md'),en=text('licenses/AJIAN-CHARACTER.md'),zh=text('licenses/AJIAN-CHARACTER.zh-CN.md')))
    # Ignore UI language and line ending changes. Renew consent when the terms change.
    terms = json.dumps([data['asset']['license'], data['terms']], sort_keys=True)
    data['agreementId'] = hashlib.sha256(terms.encode()).hexdigest()
    return data

def library_script(data):
    return 'const LIBRARY='+json.dumps(data,separators=(',',':'),allow_nan=False).replace('</','<\\/')+';'

def page(*, styles, scripts, policy):
    return (text('viewer/template.html')
            .replace('/*POLICY*/', policy)
            .replace('<!--STYLES-->', styles)
            .replace('<!--SCRIPTS-->', scripts))

def standalone_page(data):
    js = [library_script(data)]
    for script in SCRIPTS:
        js.append(text(script))
    body='\n;\n'.join(js)
    if '</script' in body.lower():raise ValueError('Unexpected script end')
    return page(styles=f'<style>{text(STYLE)}</style>', scripts=f'<script>{body}</script>',
                policy="script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'none'")

def main():
    data = library(standalone=True)
    output = ROOT/'dist'/'index.html'
    output.parent.mkdir(exist_ok=True)
    output.write_text(standalone_page(data), encoding='utf-8', newline='\n')
    print('Built',output.relative_to(ROOT),'with',len(data['entries']),'examples')

if __name__=='__main__':
    main()
