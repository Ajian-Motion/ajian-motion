'use strict'
// Checks that the compiled solver does what the readable one does, run by test_kernel.py. The argument names the check,
// stdin is the body. Stdout is one JSON object of findings.
const fs = require('node:fs')
const path = require('node:path')
const Kernel = require('../runtime/kernel.js')
const Moves = require('../runtime/moves.js')
const Steps = require('../runtime/steps.js')
const body = JSON.parse(fs.readFileSync(0, 'utf8')), {nj} = {nj: body.names.length}
const read = file => JSON.parse(fs.readFileSync(path.join(__dirname, '../model', file), 'utf8'))
const table = Steps.gaits(read('gaits.json')), experts = Moves.experts(read('moves.json'))
const finish = run => { let step; while (!(step = run.next()).done); return step.value }
const far = (a, b) => { if (a.length !== b.length) return 1e9; let most = 0; for (let i = 0; i < a.length; i++) { const d = Math.abs(a[i] - b[i]); if (!(d <= most)) most = d } return Number.isFinite(most) ? most : 1e9 }
const few = [[1000, 2, true], [30000, 3]]        // a few steps of each kind are enough, each one starts from the last

// Some of everything that a plan can hold. Each gives a movement or an answer of solve().
const plans = {
  walk: kit => finish(kit.like('walk', 1.45, table('walk', 1.45))),
  run: kit => finish(kit.like('run', 3.3, table('run', 3.3))),
  ...Object.fromEntries(Object.entries({
    shove: [['walk', 1.3], ['walk', 1.3], 12, {push: {side: .5, front: .6, up: .1}}],
    faster: [['walk', 1.3], ['run', 3], 12, {turn: 1}],
    start: [['stand', 0], ['walk', 1.3], 0, {}],
    stop: [['walk', 1.3], ['stand', 0], 12, {}]
  }).map(([name, [a, b, from, job]]) => [name, kit => {
    const steady = ([kind, speed]) => finish(kit.like(kind, speed, table(kind, speed))), p = steady(a), q = steady(b)
    return finish(kit.bridge({a: p, b: q, ...job, ...kit.ways(p, q, from, job)[0], stages: few}))
  }]))
}

const checks = {
  // The same steps, to the last digits that rounding leaves alone.
  same(name) {
    const [slow, fast] = [null, Kernel.ready()].map(module => plans[name](Steps.create(body, module))), out = {}
    for (const part of ['q', 'forces', 'control']) out[part] = far(slow[part], fast[part])
    out.cost = Math.abs((slow.cost ?? slow.rate) - (fast.cost ?? fast.rate))
    if (slow.answer) Object.assign(out, {steps: Math.abs(slow.answer.steps - fast.answer.steps), pace: far(slow.answer.pace, fast.answer.pace), lacks: Math.max(...['force', 'twist', 'slide', 'dip'].map(k => Math.abs(slow.lacks[k] - fast.lacks[k])))})
    // What a later shove asks a movement for: its effort and its clocks
    if (slow.answer) {
      const told = m => { const e = new Float64Array(3 * nj), all = []; for (let t = m.from - 4; t < m.to + 4; t++) { m.effort(t, e); all.push(...e, m.h(t)) } return all }
      out.effort = far(told(slow), told(fast))
    }
    return out
  },
  // A jump looks the same in the mirror, a flip does not
  moves(skill) {
    const [slow, fast] = [null, Kernel.ready()].map(module => finish(Moves.create(body, module).perform(Moves.recipe(skill, {}), {fps: 60, experts})))
    return {poses: far(slow.q, fast.q), steps: Math.abs(slow.steps - fast.steps), force: fast.force}
  },
  // Several solves that take turns get the same answers as one after the other, and a second one is not misled by the first.
  turns() {
    const kit = Steps.create(body), walk = finish(kit.like('walk', 1.3, table('walk', 1.3))), jobs = [{push: {side: .5}}, {push: {front: -.6}}, {turn: 1}]
    const begin = job => kit.bridge({a: walk, b: walk, ...job, ...kit.ways(walk, walk, 12, job)[0], stages: few})
    const alone = jobs.map(job => finish(begin(job))), at = jobs.map(begin), mixed = []
    while (mixed.filter(Boolean).length < at.length) at.forEach((run, i) => { if (!mixed[i]) { const step = run.next(); if (step.done) mixed[i] = step.value } })
    return {far: Math.max(...alone.map((r, i) => far(r.q, mixed[i].q)))}
  },
  // Only what is loose may move. What holds the rest still must not make the laws harder to keep.
  loose() {
    const kit = Steps.create(body), {nd, first, count} = kit.engine, walk = finish(kit.like('walk', 1.3, table('walk', 1.3))), job = {push: {side: .5, front: .3}}
    const way = kit.ways(walk, walk, 12, job)[1], {plan, control} = finish(kit.bridge({a: walk, b: walk, ...job, ...way})), loose = new Uint8Array(nd)
    body.names.forEach((n, j) => { if (/hips|Leg|Foot|Toes/.test(n)) loose.fill(1, first[j], first[j] + count[j]) })
    const {first: from, last} = plan.ends, off = control.map((v, i) => { const p = Math.floor(i / nd); return p < from || p >= last ? v : v + .02 * Math.sin(p * 1.7 + (i % nd) * 3.3) * (i % nd < 3 ? .1 : 1) })
    const r = finish(kit.engine.solve(plan, null, {control: off, stages: [[30000, 4]], loose}))
    let held = 0, moved = 0
    for (let i = 0; i < off.length; i++) { const d = Math.abs(r.control[i] - off[i]); if (loose[i % nd]) moved = Math.max(moved, d); else held = Math.max(held, d) }
    return {held, moved, force: r.force}
  },
  // A plan that holds nonsense is refused, not solved
  nonsense() {
    const kit = Steps.create(body), walk = finish(kit.like('walk', 1.3, table('walk', 1.3))), {plan} = walk
    try { finish(kit.engine.solve({...plan, time: null, rest: plan.rest.map(() => NaN)}, null, {control: walk.control, stages: few})); return {said: ''} } catch (e) { return {said: e.message} }
  }
}
process.stdout.write(JSON.stringify(checks[process.argv[2]](process.argv[3])))
