'use strict'
/* The exam of the move experts, on settings they never practised.
   Each movement is started four ways: from the expert, from a quadratic fit of the same lessons, from the nearest known
   lesson and from rough key poses. For each it prints how far the start is from the solved movement, how much force it
   needs from nowhere before any solving, and how many solver steps it takes until the laws hold.

   node learning/moves_exam.js local/moves/body.json local/moves/exam.json local/moves/moves.json [skill] [count] */
const fs = require('node:fs'), Moves = require('../runtime/moves.js')
const [, , bodyFile, examFile, modelFile, only, count = '12'] = process.argv
const read = f => JSON.parse(fs.readFileSync(f, 'utf8'))
const maker = Moves.create(read(bodyFile)), {engine} = maker, exam = read(examFile), experts = Moves.experts(read(modelFile))
const middle = v => [...v].sort((a, b) => a - b)[v.length >> 1]

for (const skill in exam) {
  if (only && only !== skill) continue
  const {settings, side} = Moves.skills[skill], names = Object.keys(settings), rows = {}
  exam[skill].x.slice(0, +count).forEach((x, i) => {
    const s = {habits: x.slice(names.length)}
    names.forEach((k, a) => {
      const [least, most] = settings[k]
      s[k] = k === side ? most*(x[a] + 1)/2 : least + (most - least)*(x[a] + 1)/2
      if (k === 'height') {  // the expert hears the time in the air, which is a whole number of frames
        const [low, high] = [least, most].map(h => Math.round(60*Math.sqrt(8*h/9.81))/60)
        s[k] = Math.max(least, Math.min(most, 9.81*(low + (high - low)*(x[a] + 1)/2)**2/8))
      }
    })
    const {plan, guess} = maker.plan(Moves.recipe(skill, s)), answer = name => maker.unfold(plan, Float64Array.from(exam[skill][name][i]))
    const truth = engine.state(plan.n), other = engine.state(plan.n)
    engine.place(truth, answer('truth'), plan.ref)
    const starts = {expert: maker.recall(experts, plan), quadratic: answer('quadratic'), nearest: answer('nearest'), 'rough poses': guess}
    for (const name in starts) {
      engine.place(other, starts[name], plan.ref)
      let off = 0
      for (let k = 0; k < truth.P.length; k++) off += (truth.P[k] - other.P[k])**2
      const watch = [], began = performance.now()
      const run = engine.solve(plan, starts[name], {...(name === 'rough poses' ? {} : {stages: Moves.POLISH}), watch: w => watch.push(w)})
      let step
      while (!(step = run.next()).done);
      (rows[name] ||= []).push({off: 100*Math.sqrt(3*off/truth.P.length), before: maker.nowhere(plan, starts[name]).force, steps: step.value.steps, seconds: (performance.now() - began)/1000, force: step.value.force, cost: watch.at(-1).cost})
    }
  })
  console.log(`${skill}: ${rows.expert.length} unseen settings (middle value, worst in brackets)`)
  for (const name in rows) {
    const of = (k, d) => middle(rows[name].map(r => r[k])).toFixed(d), worst = (k, d) => Math.max(...rows[name].map(r => r[k])).toFixed(d)
    console.log(`  ${name.padEnd(12)} joints ${of('off', 1)} cm off (${worst('off', 1)}) | from nowhere ${of('before', 2)} body weights (${worst('before', 2)}) | after ${of('steps', 0)} steps (${worst('steps', 0)}), ${of('seconds', 2)} s: ${of('force', 4)} (${worst('force', 4)}), cost ${of('cost', 2)}`)
  }
}
