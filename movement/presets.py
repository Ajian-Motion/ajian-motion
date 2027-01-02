"""Public preset discovery and reproducible execution on the portable skeleton."""
import json
import os
import sys
import subprocess
from .format import ROOT, read

LIBRARY = ROOT / 'skills65'

def catalog():
    entries = read(LIBRARY/'presets.json')
    aliases = read(LIBRARY/'compatibility.json')
    return entries | {key: info['recipe'] for key,info in aliases.items()}

def search(args, parser):
    recipes = catalog()
    if args.show:
        if args.show not in recipes:
            parser.error('Unknown preset. Search with --find first.')
        print(json.dumps(recipes[args.show], indent=2, ensure_ascii=False))
        return
    index = read(ROOT/'skills65/library.json')
    needle = args.find.casefold()
    found = False
    for row in index:
        fields = [row[field] for field in ('key','mode','name','title','en','ja','group')]
        fields.extend(row['family'].values())
        if row.get('section') == 'npc':
            fields.append('NPC daily life 日常 暮らし')
        fields.append(str(row['featured'] or ''))
        if all(term in ' '.join(fields).casefold() for term in needle.split()):
            print(row['key'].ljust(34),row['mode'].ljust(18),row['en'],row['name'])
            found = True
    if not found:
        parser.error('No results. Try --find suitcase, --find stair or --find bucket')

def render(key, changes):
    if not (key[1:] in read(LIBRARY/'inputs.json') if key.startswith('@') else key in catalog()):
        raise ValueError('Unknown preset. Try --find or --show.')
    opts = {}
    for pair in changes:
        k, sep, value = pair.partition('=')
        if not k or not sep or not value or k in opts:
            raise ValueError('Use one --set key=value per setting.')
        try:
            opts[k] = json.loads(value)
        except json.JSONDecodeError:
            opts[k] = value
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    command = [sys.executable, '-I', '-B', '-X', 'utf8', str(LIBRARY/'solve.py'), key,
               json.dumps(opts,allow_nan=False)]
    result = subprocess.run(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    if result.returncode:
        detail = result.stderr.decode('utf8','replace').strip().splitlines()
        raise ValueError(detail[-1] if detail else 'Generation failed')
    return json.loads(result.stdout)
