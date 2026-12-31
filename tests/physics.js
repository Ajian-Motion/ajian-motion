'use strict'
// Checks of the solver itself, run by test_physics.py. Stdin is the body. Stdout is one JSON object of findings.
const fs = require('node:fs')
const path = require('node:path')
const Moves = require('../runtime/moves.js')
const body = JSON.parse(fs.readFileSync(0, 'utf8'))
const experts = Moves.experts(JSON.parse(fs.readFileSync(path.join(__dirname, '../model/moves.json'), 'utf8')))
const maker = Moves.create(body)
const {engine} = maker
const finish = run => { let step; while (!(step = run.next()).done); return step.value }

// The same numbers on every machine.
let seed = 12345
const random = () => ((seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296) - .5

// Between two movements that differ a little, the cost must change by the mean slope times the step. Any slip in the
// hand-written derivatives shows here. The poses are bad on purpose and the body sinks into the floor, so that every
// request and every limit is at work. Each unknown sways on its own, so that a small term cannot hide behind a large one.
function slopes(mirror, law) {
  const short = {seconds: 1, gravity: 9.81, flights: [{leave: .35, land: .6}], holds: [{from: .4, to: .55}, {from: .3, to: .6, what: 'legs'}], poses: [
    {at: 0, hold: true}, {at: .2, lean: 25, hip: 95, knee: 110, arm: -50, spread: 20, ...(mirror ? {} : {side: 20, twist: 30, left: {arm: 40}})},
    {at: .45, spine: 40, hip: 120, knee: 140, arm: 70, elbow: 60, spread: -30, ...(mirror ? {} : {turn: 40, tilt: 20})}, {at: 1, hold: true}]}
  const {plan, guess} = maker.plan(short, {fps: 30, mirror}), {nd} = engine, {into, sign} = engine.reduction(mirror)
  const look = q => finish(engine.solve(plan, q, {stages: [[law, 0]], slope: true}))
  const sway = (q, size, only) => {
    const out = q.slice(), ways = new Map()
    for (let k = 0; k < nd; k++) {
      if (into[k] < 0 || (only !== undefined && into[k] !== only)) continue
      if (!ways.has(into[k])) ways.set(into[k], [2 * random(), 6 * random()])
      const [far, phase] = ways.get(into[k])
      for (let t = 0; t < plan.n; t++) out[t * nd + k] += size * (k < 3 ? .1 : 1) * sign[k] * far * Math.sin(t * .4 + phase)
    }
    return out
  }
  const start = sway(guess, 1.2)
  for (let t = 0; t < plan.n; t++) start[t * nd + 1] -= .15
  const from = look(start)
  let worst = 0
  for (const one of new Set(into.filter(v => v >= 0))) {
    const to = look(sway(start, 3e-5, one))
    let told = 0, size = 0
    for (let j = 0; j < to.control.length; j++) {
      const part = .5 * (from.slope[j] + to.slope[j]) * (to.control[j] - from.control[j])
      told += part
      size += Math.abs(part)
    }
    worst = Math.max(worst, Math.abs(told - (to.cost - from.cost)) / size)
  }
  return worst
}

const out = {slopes: [slopes(false, .01), slopes(true, .01), slopes(false, 1000)]}

// An expert starts closer to the laws than the written poses, in every skill. Even before any solving its body flies like
// a thrown one: the mass centre falls at g, neither more nor less.
const {nc, nj} = engine
const falls = ({n, dt, on, gravity, ref}, q) => {
  const s = engine.state(n), centre = (t, i) => s.MC[3 * t * nj + i]
  engine.place(s, q, ref)
  let worst = 0, frames = 0
  for (let t = 1; t < n - 1; t++) {
    if (on.subarray(t * nc, (t + 1) * nc).some(v => v)) continue
    frames++
    for (let i = 0; i < 3; i++) worst = Math.max(worst, Math.abs((centre(t + 1, i) + centre(t - 1, i) - 2 * centre(t, i)) / dt ** 2 + (i === 1 ? gravity : 0)))
  }
  return frames > 20 ? worst : Infinity
}
out.starts = {}
for (const skill in Moves.skills) {
  const {plan, guess} = maker.plan(Moves.recipe(skill, {seed: 77})), answer = maker.recall(experts, plan)
  out.starts[skill] = {written: maker.nowhere(plan, guess).force, expert: maker.nowhere(plan, answer).force, falls: falls(plan, answer)}
}

// A move to the left is the mirror image of the same move to the right. Three steps are enough to see it. Later steps
// let the last digits grow.
const twins = [.4, -.4].map(travel => {
  const h = Moves.habits(5).map(v => travel < 0 ? -v : v)
  const {plan} = maker.plan(Moves.recipe('sideflip', {travel, habits: h}))
  return {plan, q: finish(engine.solve(plan, maker.recall(experts, plan), {stages: [[30000, 3]]})).q}
})
out.twins = Math.max(...maker.mirrored(twins[1].q).map((v, i) => Math.abs(v - twins[0].q[i])))

// What an expert learns from a movement gives the movement back. Metres between the joints on average.
out.lessons = twins.map(({plan, q}) => {
  const [a, b] = [q, maker.unfold(plan, maker.lesson(plan, q))].map(v => { const s = engine.state(plan.n); engine.place(s, v, plan.ref); return s.P })
  let sum = 0
  for (let i = 0; i < a.length; i += 3) sum += Math.hypot(a[i] - b[i], a[i + 1] - b[i + 1], a[i + 2] - b[i + 2])
  return 3 * sum / a.length
})

// An answer that leads nowhere is thrown away, and the written poses get their turn. Each solve counts its steps from one.
{
  const {plan, guess} = maker.plan(Moves.recipe('jump', {seed: 4}), {fps: 30}), seen = []
  const wild = guess.map((v, i) => i % engine.nd < 6 ? v : v + 6 * random())
  out.found = finish(maker.settle(plan, guess, wild, {watch: w => { seen.push(w) }})).force
  out.lost = seen[seen.findIndex((w, i) => i && w.steps === 1) - 1].force
}

// Every slip in a recipe is named.
const star = JSON.parse(fs.readFileSync(path.join(__dirname, '../docs/star-jump.json'), 'utf8'))
const refused = change => { try { Moves.written({...star, ...change}); return '' } catch (e) { return e.message } }
const pose = change => refused({poses: star.poses.map((p, i) => i === 2 ? {...p, ...change} : p)})
out.refused = Object.entries({
  pose: refused({pose: []}), seconds: refused({seconds: 90}), up: refused({travel: {up: 1}}), travel: refused({travel: 1}),
  'needs a flight': refused({flights: [], travel: {front: 1}}), 'Flight 1': refused({flights: [{leave: .95, land: star.seconds - .2}]}),
  start: refused({flights: [{start: 1, land: 1.4}]}), 'Flight 1 left': refused({flights: [{leave: 1, land: 1.4, left: 1.3}]}),
  'Hold 1': refused({holds: [{from: 1, to: 1.3, what: 'feet'}]}), till: refused({holds: [{from: 1, till: 1.3}]}),
  'Pose 2': refused({poses: [...star.poses].reverse()}), elbows: pose({elbows: 20}), 'left is written': pose({left: 5}),
  'hold is true': pose({hold: 'no'}), grip: pose({left: {grip: 2}}), angle: pose({knee: '40'})
}).filter(([word, said]) => !said.includes(word))
out.taken = refused({})

// Each hand closes on its own.
{
  const fist = {seconds: 1, poses: [{at: 0, hold: true, right: {grip: 1}}, {at: 1, hold: true, right: {grip: 1}}]}
  const {plan, guess} = maker.plan(Moves.written(fist)), open = maker.plan(Moves.written({...fist, poses: [{at: 0, hold: true}, {at: 1, hold: true}]}))
  const [a, b] = [maker.bake(plan, guess), maker.bake(open.plan, open.guess)].map(rows => rows.subarray(207 * 30, 207 * 31))
  out.fists = [...Array(51).keys()].filter(i => [3, 4, 5, 6].some(k => Math.abs(a[4 * i + k] - b[4 * i + k]) > .05))
}
process.stdout.write(JSON.stringify(out))
