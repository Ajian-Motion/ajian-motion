'use strict'
/* The teacher of the move experts. No recordings and no other data: only the recipes, the body and the laws of motion.
   It draws random settings of a skill and solves each one from rough key poses, tightening the laws step by step.
   In a second round, give it the trained experts. It then starts from their answers, which settles neighbouring
   settings on the same way of doing the move.

   python -m movement.body local/moves/body.json
   node learning/moves_teacher.js local/moves/body.json backflip 240 local/moves/1
   node learning/moves_teacher.js local/moves/body.json backflip 480 local/moves/2 --model local/moves/1.json --batch 1 */
const fs = require('node:fs'), path = require('node:path'), {spawn} = require('node:child_process'), {parseArgs} = require('node:util')
const Moves = require('../runtime/moves.js')
const {positionals: [bodyFile, skill, count, folder], values: {workers, model, batch, part}} = parseArgs({
  allowPositionals: true,
  options: {workers: {type: 'string', default: '8'}, model: {type: 'string', default: ''}, batch: {type: 'string', default: '0'}, part: {type: 'string'}}
})

if (part === undefined) {
  if (!(skill in Moves.skills) || !(+count > 0) || !folder) throw Error('Give the body file, one of ' + Object.keys(Moves.skills).join(', ') + ', a number of lessons and a folder')
  fs.mkdirSync(folder, {recursive: true})
  for (let i = 0; i < +workers; i++)
    spawn(process.execPath, [__filename, bodyFile, skill, String(Math.ceil(count/workers)), folder, '--model', model, '--batch', batch, '--part', String(i)], {stdio: 'inherit'})
} else {
  const maker = Moves.create(JSON.parse(fs.readFileSync(bodyFile, 'utf8'))), {settings, side} = Moves.skills[skill]
  let state = 7919*(+part + 1 + 64*batch) + skill.length             // another batch, other settings
  const random = () => ((state = (Math.imul(state, 1664525) + 1013904223) >>> 0)/4294967296)
  const solve = (plan, guess, options) => {
    let step, cost = Infinity
    const run = maker.engine.solve(plan, guess, {...options, watch: w => { cost = w.cost }})
    while (!(step = run.next()).done);
    return {...step.value, cost}
  }
  const draw = () => {
    const s = {habits: Array.from({length: 6}, () => 1.8*random() - .9)}
    for (const k in settings) {
      const [least, most] = settings[k]
      s[k] = k === side ? most*random() : least + (most - least)*random()
    }
    if (skill === 'backflip' && random() < .4) s.twist = 0        // most backflips do not twist
    return s
  }
  const experts = model && Moves.experts(JSON.parse(fs.readFileSync(model, 'utf8')))
  const out = [], started = Date.now()
  let lost = 0
  while (out.length < +count) {
    const recipe = Moves.recipe(skill, draw()), {plan, guess} = maker.plan(recipe)
    const r = experts ? solve(plan, maker.recall(experts, plan), {stages: [[1000, 6], [30000, 40]], enough: 3e-4}) : solve(plan, guess, {enough: 3e-4})
    // Only movements that keep the laws become lessons: under a hundredth of the body's weight from nowhere.
    if (!(r.force < .008 && r.twist < .005)) { if (++lost > +count + 5) throw Error('Too many failures'); continue }
    out.push({x: Moves.question(recipe).x, y: Buffer.from(Float32Array.from(maker.lesson(plan, r.q)).buffer).toString('base64'), cost: r.cost, steps: r.steps, force: r.force, twist: r.twist})
  }
  fs.writeFileSync(path.join(folder, `${skill}-${batch}-${part}.json`), JSON.stringify({skill, inputs: out[0].x.length, moments: Buffer.from(out[0].y, 'base64').length/4/maker.engine.nd, freedoms: maker.engine.nd, lessons: out}))
  const mid = k => out.map(o => o[k]).sort((a, b) => a - b)[out.length >> 1]
  console.log(skill, part, out.length, 'lessons,', lost, 'dropped,', ((Date.now() - started)/1000/out.length).toFixed(1), 's each, steps', mid('steps'), 'cost', mid('cost').toFixed(2), 'force', mid('force').toFixed(4))
}
