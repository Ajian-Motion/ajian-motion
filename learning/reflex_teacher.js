'use strict'
/* Lessons for the reflexes. The body lives through random minutes: it walks, runs, turns, stops and is shoved at any
   moment, also in the middle of catching itself. Every way it could react is solved to the end by the solver. What it
   knew, what it could have done and what that cost is written down. No recording is used.

     node learning/reflex_teacher.js local/moves/body.json local/reflexes/0 --seed 0 --minutes 10

   With --reflexes model/reflexes.json the solver begins with what an earlier network says. That takes half the time and
   gets stuck less often, and every other reaction is then lived on as that network would have done it.

   One file of numbers, one record after the other: HEAD numbers, of which the fifth is the length of the record, FALLS
   footfalls of 8, CLOCKS and CLOCKS, then for every control pose up to the last free one the movement so far, the one it
   leads to, the solution, how long a frame lasts in the first, as usual, and in the solution, and how far the heading of
   the first and of the plan have come since the change. */
const fs = require('node:fs'), path = require('node:path'), Steps = require('../runtime/steps.js'), Reflexes = require('../runtime/reflexes.js')
const HEAD = 64, FALLS = 12, CLOCKS = 16, KINDS = ['stand', 'walk', 'run']
const run = it => { let s; while (!(s = it.next()).done); return s.value }
const clamp = (v, a, b) => Math.max(a, Math.min(b, v))

// Everything about one way, seen from the place and the heading at which it begins.
function lesson(kit, r, more) {
  const {nd} = kit.engine, {plan, a, b, from, to, felt} = r, {last, base} = plan.ends, zero = from - 3, heading = a.heading(from), goal = kit.placed(b, r.final)
  const c = Math.cos(heading), s = Math.sin(heading), x0 = base[3 * nd], z0 = base[3 * nd + 2]
  const out = new Float32Array(HEAD + 8 * FALLS + 2 * CLOCKS + (3 * nd + 5) * (last + 1))
  // The moment the next foot lands, in frames from now. Each step has its place on one beat, however the foot rolls.
  const next = r.falls(from - 48, to + 48).filter(f => Math.min(...f.on) > from && f.on[0] < 1e5).sort((p, q) => p.i - q.i)[0], beat = next ? 1 + 24 * next.i - from : 1
  // placed() turns about the origin, this undoes it
  const local = (v, o) => { const x = v[o] - x0, z = v[o + 2] - z0; v[o] = c * x - s * z; v[o + 2] = s * x + c * z }
  const {pace} = plan, x = r.answer.pace
  out.set([more.session, more.event, more.way, more.ways, out.length, r.cost, r.lacks.force, r.lacks.twist, r.answer.steps,
    KINDS.indexOf(a.kind), a.speed, a.to === undefined && a.kind === 'stand' ? 1 : 0, KINDS.indexOf(b.kind), b.speed, r.final - a.final, felt ? 1 : 0, felt?.side || 0, felt?.front || 0, felt?.up || 0,
    from - zero, to - from, plan.n, r.control.length / nd, last, more.soon, x.length - 1, r.lead ?? -1, a.h(from), b.h(to), b.step, ...b.roll.on, ...b.roll.off,
    r.final - heading, a.roll ? 1 : 0, from, beat])
  let o = HEAD
  const near = r.falls(from - 48, to + 48).filter(f => f.off[2] > from - 30).slice(0, FALLS)
  for (const f of near) { out.set([1, f.right ? 1 : 0, ...[...f.on, ...f.off].map(t => clamp(t - from, -200, 200))], o); o += 8 }
  o = HEAD + 8 * FALLS
  out.set(pace.usual.slice(0, CLOCKS), o); out.set(x.slice(0, CLOCKS), o + CLOCKS); o += 2 * CLOCKS
  const row = new Float64Array(nd)
  for (let p = 0; p <= last; p++) {
    for (const m of [a, goal]) { m.pose(p + zero / 3, row); local(row, 0); out.set(row, o); o += nd }
    row.set(r.control.subarray(p * nd, (p + 1) * nd)); local(row, 0); out.set(row, o); o += nd
    const t = Math.min(3 * p, plan.n - 2), i = pace.node[t], usual = i < 0 ? pace.length[t] : Math.exp(pace.usual[i] + (pace.usual[i + 1] - pace.usual[i]) * pace.share[t])
    out.set([a.h(zero + t), usual, plan.clock[t], a.heading(zero + 3 * p) - heading, r.heading(zero + 3 * p) - heading], o); o += 5
  }
  return out
}

function chance(seed) { let a = seed * 7919 + 17; return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296 } }

// What could happen next. Speeds are whole twentieths, as the live body uses them.
function happening(rnd, s) {
  const pick = (...list) => { let u = rnd() * list.reduce((a, [w]) => a + w, 0); for (const [w, v] of list) if ((u -= w) < 0) return v; return list.at(-1)[1] }
  const bell = () => (rnd() + rnd() + rnd() - 1.5) / 1.5, speed = () => pick([.24, {stand: 1}], [.4, {walk: Math.round(20 * (.6 + 1.45 * rnd())) / 20}], [.36, {run: Math.round(20 * (2.1 + 2.6 * rnd())) / 20}])
  const shove = () => { const way = 2 * Math.PI * rnd(), strength = .1 + 1.1 * rnd() ** .8; return {front: strength * Math.cos(way), side: strength * Math.sin(way)} }
  const turn = () => pick([.5, 60 * bell()], [.35, 150 * bell()], [.15, 360 * (rnd() - .5)])
  return pick([.45, () => ({shove: shove()})], [.25, speed], [.2, () => ({turn: turn()})], [.1, () => ({...speed(), turn: turn()})])()
}
// Or somebody steers, a little further every moment. Now and then they want another speed, or it is shoved.
function steering(rnd) {
  let rate = 0, left = 0
  return (s, gap) => {
    if ((left -= gap) < 0) { rate = rnd() < .2 ? 0 : (rnd() < .5 ? -1 : 1) * (30 + 220 * rnd()); left = .3 + 1.5 * rnd() }
    const u = rnd(), other = u < .5 ? happening(rnd, s) : {}
    return other.shove ? other : {...other, turn: rate * gap + 6 * (rnd() - .5)}
  }
}

function main() {
  const [bodyFile, out, ...rest] = process.argv.slice(2), named = name => { const i = rest.indexOf('--' + name); return i < 0 ? undefined : rest[i + 1] }, option = (name, usual) => Number(named(name) ?? usual)
  const root = path.resolve(__dirname, '..'), read = f => JSON.parse(fs.readFileSync(f, 'utf8')), rnd = chance(option('seed', 0)), stop = Date.now() + 6e4 * option('minutes', 1)
  const kit = Steps.create(read(bodyFile)), gaits = Steps.gaits(read(root + '/model/gaits.json')), known = named('reflexes'), reflexes = known && Reflexes.create(kit, read(known))
  const file = fs.openSync(out + '.f32', 'w')
  let session = option('seed', 0) * 100000, records = 0, events = 0, failed = 0
  const began = Date.now()
  while (Date.now() < stop) {
    session++
    const first = rnd(), order = first < .35 ? {stand: 1} : first < .7 ? {walk: Math.round(20 * (.6 + 1.45 * rnd())) / 20} : {run: Math.round(20 * (2.1 + 2.6 * rnd())) / 20}
    let s = run(kit.begin({...order, ...(order.stand ? {} : {steps: 2 + 2 * rnd()})}, {gaits})), gap = .2
    const steers = rnd() < .45 && steering(rnd)
    for (let event = 0; event < (steers ? 20 : 12) && Date.now() < stop; event++) {
      let what = steers ? steers(s, gap) : happening(rnd, s), had = 0
      // a stand that is told to stand would not do anything
      if (s.aim.kind === 'stand' && what.stand && !what.turn) what = {shove: {front: .9 * (rnd() - .5), side: .9 * (rnd() - .5)}}
      const lessons = [], tell = r => lessons.push(r)
      let next, prices = null
      // Ways that will never be taken need not be solved as well.
      const hint = reflexes && (job => {
        prices ??= reflexes.weigh(kit.ways(job.a, job.b, job.from, job), job).map(w => w.price)
        return {...reflexes.hint(job), enough: reflexes.weigh([job], job)[0].price > prices[0] + 6 ? 3e-3 : 3e-4}
      })
      try { next = run(kit.advance({...s, parts: [], events: []}, what, {gaits, tell, hint, order: 1})) } catch (e) { failed++; console.error(JSON.stringify(what), e.message); break }
      if (lessons.some(r => !(r.lacks.force < .03))) failed++
      for (const [way, r] of lessons.entries()) {
        const soon = (() => { if (!r.push) return 3; let t = 3; for (let q = 0; q < .1 && t < r.to - r.from; t++) q += r.a.h(r.from + t - 3); return t })()
        const row = lesson(kit, r, {session, event, way, ways: lessons.length, soon}); fs.writeSync(file, row); records++; had++
      }
      events++
      if (!had) { s = {...next, until: next.until + 3 * Math.floor(8 * rnd())}; continue }
      // When does the next thing happen? Often soon, in the middle of it all.
      const u = rnd(), seconds = gap = steers ? .08 + .27 * rnd() : u < .25 ? .1 + .5 * rnd() : u < .6 ? .5 + rnd() : 1.5 + 2 * rnd()
      let best = lessons.reduce((p, q) => q.cost < p.cost ? q : p)
      if (reflexes && rnd() < .5) {
        const {a, b, from, push, final} = best, quick = run(reflexes.react(a, b, from, {push, turn: final - a.final}))
        if (quick.lacks.force < .03) best = quick
      }
      let t = best.from, sum = 0
      while (sum < seconds) sum += best.h(t++)
      t = Math.max(best.from + 3, 3 * Math.round(t / 3))
      if (best.kind === 'stand' && t >= best.to) s = {...next, m: best.after, at: 0, until: 0, still: 1}
      else s = {...next, m: best, at: best.from, until: t, still: 0}
    }
  }
  fs.closeSync(file)
  const {engine} = kit, {nd} = engine
  fs.writeFileSync(out + '.json', JSON.stringify({head: HEAD, falls: FALLS, clocks: CLOCKS, freedoms: nd, records, events, failed, twin: [...kit.twin], sign: [...kit.sign], first: engine.first, names: kit.engine.body.names}))
  console.log(`${out}: ${records} ways of ${events} happenings in ${((Date.now() - began) / 6e4).toFixed(1)} minutes, ${failed} failed`)
}
module.exports = {lesson, HEAD, FALLS, CLOCKS, KINDS, run}
if (require.main === module) main()
