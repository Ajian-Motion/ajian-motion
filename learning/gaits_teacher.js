'use strict'
/* Solves the table of gaits in model/gaits.json. No recordings and no other data: only the body and the laws of motion.
   Each gait picks its own step length, rhythm and roll of the foot, beginning with those of its slower or faster
   neighbour. What is saved are the control poses of one step. The speeds in between, every twentieth of a metre a second,
   take over the timing of the two next to them and are solved as well, so that a live body finds any speed ready.

   python -m movement.body local/steps/body.json
   node learning/gaits_teacher.js local/steps/body.json model/gaits.json */
const fs = require('node:fs'), {spawn} = require('node:child_process')
const Steps = require('../runtime/steps.js')
const CHAINS = [['stand', 0], ['walk', 1.4, 1.2, 1, .8, .6], ['walk', 1.4, 1.6, 1.8, 2, 2.2], ['run', 3, 2.5, 2.1, 1.8], ['run', 3, 3.5, 4, 4.5, 5]]
const KINDS = ['stand', 'walk', 'run']
const [,, bodyFile, target, part] = process.argv
if (!bodyFile || !target) throw Error('Give the body file and the file to write')

if (part !== undefined) {
  const kit = Steps.create(JSON.parse(fs.readFileSync(bodyFile, 'utf8'))), [kind, ...speeds] = CHAINS[part], out = []
  let start = null
  for (const speed of speeds) {
    start = kit.run(kit.gait(kind, speed, start))
    const {step, roll, rate, control, lacks} = start
    out.push({kind, speed, step, roll, rate, control: Array.from(control.subarray(0, Steps.BLOCKS*kit.engine.nd))})
    console.error(kind.padEnd(5), speed.toFixed(1), 'm/s ', Math.round(60/step), 'steps a minute,', (speed*step).toFixed(2), 'm each,', lacks.force.toFixed(4), 'body weights from nowhere')
  }
  process.stdout.write(JSON.stringify(out))
} else {
  const chains = CHAINS.map((_, i) => new Promise((done, fail) => {
    const child = spawn(process.execPath, [__filename, bodyFile, target, String(i)], {stdio: ['ignore', 'pipe', 'inherit']}), text = []
    child.stdout.on('data', d => text.push(d))
    child.on('close', code => code ? fail(Error('Chain ' + i + ' failed')) : done(JSON.parse(Buffer.concat(text).toString())))
  }))
  Promise.all(chains).then(all => {
    const gaits = all.flat().filter((g, i, list) => list.findIndex(o => o.kind === g.kind && o.speed === g.speed) === i)
      .sort((a, b) => a.speed - b.speed)
    // What one more metre costs is the slope of the cost over the speed. A parabola through all speeds gives it without noise.
    for (const kind of ['walk', 'run']) {
      const own = gaits.filter(g => g.kind === kind), sum = f => own.reduce((s, g) => s + f(g), 0)
      const A = [0, 1, 2].map(i => [0, 1, 2].map(k => sum(g => g.speed**(i + k))).concat(sum(g => g.rate*g.speed**i)))
      for (let i = 0; i < 3; i++) for (let r = 0; r < 3; r++) if (r !== i) { const f = A[r][i]/A[i][i]; A[r] = A[r].map((v, k) => v - f*A[i][k]) }
      const [, b, c] = A.map((row, i) => row[3]/row[i])
      const kit = Steps.create(JSON.parse(fs.readFileSync(bodyFile, 'utf8'))), slope = v => +(b + 2*c*v).toFixed(4)
      for (const g of own) g.worth = slope(g.speed)
      for (let i = 0; i < own.length - 1; i++) for (let v = Math.round(20*own[i].speed) + 1; v < Math.round(20*own[i + 1].speed); v++) {
        const speed = v/20, {step, roll, control, lacks} = kit.run(kit.like(kind, speed, Steps.between(...[own[i], own[i + 1]].map(g => ({...g, control: Float64Array.from(g.control)})), speed)))
        gaits.push({kind, speed, step, roll, worth: slope(speed), control: Array.from(control.subarray(0, Steps.BLOCKS*kit.engine.nd))})
        if (lacks.force > .003) console.error(kind, speed, 'keeps', lacks.force.toFixed(4), 'body weights from nowhere')
      }
    }
    gaits.sort((a, b) => a.kind === b.kind ? a.speed - b.speed : KINDS.indexOf(a.kind) - KINDS.indexOf(b.kind))
    const scale = 1e-4, numbers = Int16Array.from(gaits.flatMap(g => g.control), v => {
      if (Math.abs(v/scale) > 32767) throw Error('A number is too large for the table')
      return Math.round(v/scale)
    })
    const file = {version: 1, scale, count: numbers.length, gaits: gaits.map(({kind, speed, step, roll, worth = 0}) => ({kind, speed, step: +step.toFixed(5), roll, worth})), weights: Buffer.from(numbers.buffer).toString('base64')}
    fs.writeFileSync(target, JSON.stringify(file) + '\n')
    console.error('Wrote', gaits.length, 'gaits to', target)
  }).catch(e => { console.error(e.message); process.exitCode = 1 })
}
