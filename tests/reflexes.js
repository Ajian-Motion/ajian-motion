'use strict'
// Checks of the body that answers by reflex and can be played with, run by test_reflexes.py. The argument names the
// check, stdin is the body. Stdout is one JSON object of findings.
const fs = require('node:fs')
const path = require('node:path')
const Steps = require('../runtime/steps.js')
const Reflexes = require('../runtime/reflexes.js')
const Live = require('../runtime/live.js')
const body = JSON.parse(fs.readFileSync(0, 'utf8')), model = name => JSON.parse(fs.readFileSync(path.join(__dirname, '../model', name), 'utf8'))
const gaits = Steps.gaits(model('gaits.json')), file = model('reflexes.json'), kit = Steps.create(body), reflexes = Reflexes.create(kit, file), {engine} = kit, {nd, nc} = engine
const finish = run => { let step; while (!(step = run.next()).done); return step.value }
const steady = (kind, speed) => finish(kit.steadily(kind, speed, {gaits}))
const chance = seed => () => { seed |= 0; seed = seed + 0x6D2B79F5 | 0; let t = Math.imul(seed ^ seed >>> 15, 1 | seed); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296 }

// Plays for some seconds, sixty pictures each, and looks at what a player would see. act hears of every picture. clip is
// what the viewer would save.
function play(ask, seconds, act, place = {}) {
  const one = Live.player(kit, ask, {place}), seen = {joints: 0, drift: 0, force: 0, steps: 0, answers: 0, sink: 0}, down = Array(nc).fill(null)
  const clip = {duration: seconds - 1 / 60, poses: [], shoves: [], move: {version: 1}}; let p0, v0, last, blow
  for (let i = 0; i < seconds * 60; i++) {
    act(one, i / 60)
    if (one.news !== last) { last = one.news; if (last.force !== undefined) { seen.answers++; seen.force = Math.max(seen.force, last.force); seen.steps = Math.max(seen.steps, last.steps) } }
    const hit = one.blow(), S = one.pose(), p = S.P.slice(), c = S.C, f = one.floor()
    if (!hit) blow = null; else { if (!blow) clip.shoves.push(blow = {from: i, rows: []}); blow.rows.push(hit) }
    if (p0) {
      const v = p.map((x, k) => 60 * (x - p0[k]))
      if (v0) for (let j = 0; j < v.length; j += 3) seen.joints = Math.max(seen.joints, 60 * Math.hypot(v[j] - v0[j], v[j + 1] - v0[j + 1], v[j + 2] - v0[j + 2]))
      v0 = v
    }
    // A point of the sole that is down and carries weight stays where it is, and on the floor.
    for (let k = 0; k < nc; k++) {
      const [x, y, z] = c.subarray(3 * k, 3 * k + 3); if (!(f[3 * k + 1] > .1)) { down[k] = null; continue }
      seen.sink = Math.max(seen.sink, Math.abs(y)); if (y > .004) { down[k] = null; continue }
      down[k] ??= [x, z]; seen.drift = Math.max(seen.drift, Math.hypot(x - down[k][0], z - down[k][1]))
    }
    clip.poses.push(Array.from(one.row())); p0 = p; one.step(1 / 60)
  }
  return {one, seen, clip}
}

const checks = {
  // The compiled layers say what the plain ones say, and the weights fill the file to the last byte.
  layers() {
    const plain = Reflexes.create(kit, file, null), walk = steady('walk', 1.3), job = {a: walk, b: walk, push: {side: .4, front: -.2}}, ways = kit.ways(walk, walk, 36, job)
    const all = r => r.weigh(ways, job).map(w => [w.name, w.price, ...w.thought]), a = all(plain), b = all(reflexes)
    return {ways: a.length, far: Math.max(...a.map((row, i) => Math.max(...row.map((v, k) => k ? Math.abs(v - b[i][k]) : v === b[i][k] ? 0 : 1)))), bytes: Buffer.from(file.weights, 'base64').length, layers: file.layers}
  },

  // Whatever happens, and also when it happens in the middle of something, the answer obeys the laws after a few steps.
  lawful(seed) {
    const rnd = chance(Number(seed)), out = [], gear = () => { const u = rnd(); return u < .2 ? ['stand', 0] : u < .6 ? ['walk', Math.round(20 * (.6 + 1.4 * rnd())) / 20] : ['run', Math.round(20 * (2.1 + 2.3 * rnd())) / 20] }
    while (out.length < 24) {
      let g = steady(...gear()), m = g, from = 36
      for (let k = 0; k < 4; k++) {
        const still = m.kind === 'stand' && m.to === undefined, u = rnd(), way = 2 * Math.PI * rnd(), size = .1 + .7 * rnd()
        const push = u < .5 ? {front: size * Math.cos(way), side: size * Math.sin(way)} : null, turn = u > .7 ? 2.4 * (rnd() - .5) : 0, b = u > .5 && u < .85 ? steady(...gear()) : g
        if (b === g && !turn && !push) continue
        const a = m.kind === 'stand' && !still ? {...m, speed: kit.speedAt(m, from)} : m, r = finish(reflexes.react(a, b, still ? 0 : from, {turn, push}))
        out.push({way: r.name, force: r.lacks.force, twist: r.lacks.twist, steps: r.answer.steps})
        m = kit.brief(r); g = b; from = r.from + 3 * Math.ceil(2 + 14 * rnd())
        if (from - 3 > m.to || m.kind === 'stand' && from >= m.to) { m = m.after; from = Math.max(from, 36) }
      }
    }
    return out
  },

  // A movement as plain numbers is the same movement: what happens next comes out the same to the last digit.
  brief() {
    const walk = steady('walk', 1.2), run = steady('run', 3), stand = steady('stand', 0), out = []
    for (const [b, job, next, late] of [[run, {turn: .8}, {push: {side: .5}}, 24], [stand, {}, {push: {front: .4}}, 15], [walk, {push: {side: -.5}}, {turn: -1}, 30]]) {
      const r = finish(reflexes.react(walk, b, 36, job)), go = m => finish(reflexes.react(m.kind === 'stand' ? {...m, speed: kit.speedAt(m, r.from + late)} : m, b, r.from + late, next))
      const p = go(r), q = go(kit.brief(r)); out.push({ways: [p.name, q.name], far: p.control.length === q.control.length ? Math.max(...p.control.map((v, i) => Math.abs(v - q.control[i]))) : 1})
    }
    return out
  },

  // Somebody steers and shoves. Nothing jumps, a planted foot stays, and it ends up doing what it was told.
  live() {
    const rnd = chance(5), face = 1.9; let next = 1.5
    const {one, seen, clip} = play(Live.here(Live.mind(kit, reflexes, gaits)), 16, (one, t) => {
      one.steer(t < .5 ? {stand: 1} : t < 4 ? {walk: 1.3, face: .8 * Math.sin(1.1 * t)} : t < 9 ? {run: 3.2, face: 1.9 - .5 * Math.sin(t)} : t < 13 ? {walk: 1.1, face} : {stand: 1})
      if (t > next && t < 12) { const way = 2 * Math.PI * rnd(), size = .2 + .5 * rnd(); next = t + 1.1 + rnd(); one.shove({x: size * Math.cos(way), z: size * Math.sin(way)}) }
    }, {x: 2, z: -1, face: .4})
    return {...seen, kind: one.kind, turned: Math.abs(one.facing - face), clip}
  },

  // The mind needs its time, here nine pictures. The first answer comes late, and nobody sees a jump. Then the body has
  // learned to ask ahead of time.
  late() {
    const ask = Live.here(Live.mind(kit, reflexes, gaits)), post = []; let tick = 0
    const slow = Live.line((question, hear) => { const go = () => ask(() => question, hear); if (question.add) go(); else post.push([tick + 9, go]) })
    const go = (one, t) => {
      tick++; while (post.length && post[0][0] <= tick) post.shift()[1]()
      one.steer(t < 1 ? {stand: 1} : t < 3 ? {walk: 1.4, face: 0} : {run: 3, face: .8}); if (Math.abs(t - 2) < .001 || Math.abs(t - 5) < .001) one.shove({x: .5, z: 0})
    }
    const {one, seen} = play(slow, 8, go)
    return {...seen, kind: one.kind, speed: one.speed}
  },

  // Across threads the same answers arrive, and a question that cannot be answered does not stop the next ones.
  async threads() {
    const code = `const {parentPort: port, workerData: {body, root}} = require('node:worker_threads'), read = f => JSON.parse(require('node:fs').readFileSync(root + f))
      const [Steps, Reflexes, Live] = ['steps', 'reflexes', 'live'].map(f => require(root + 'runtime/' + f + '.js')), kit = Steps.create(body)
      Live.serve(port, Live.mind(kit, Reflexes.create(kit, read('model/reflexes.json')), Steps.gaits(read('model/gaits.json'))))`
    const helper = new (require('node:worker_threads').Worker)(code, {eval: true, workerData: {body, root: path.join(__dirname, '../')}})
    const ask = Live.call(helper), near = Live.here(Live.mind(kit, reflexes, gaits)), tell = (ask, q) => new Promise(done => ask(() => q, done)), all = [{id: 7, add: {walk: 1.2}}, {id: 7, track: 0, at: 30, push: {x: .3, z: .2}}, {id: 7, track: 1, at: 40, order: {stand: 1}}]
    const far = [], close = []; for (const q of all) { far.push(tell(ask, q)); close.push(await tell(near, q)) }
    const bad = await tell(ask, {id: 7, track: 2, at: 45, order: {walk: 1, face: NaN}}), after = await tell(ask, {id: 7, track: 2, at: 50, order: {walk: 1}})
    const same = JSON.stringify(await Promise.all(far)) === JSON.stringify(close); helper.terminate()
    return {same, trouble: !!bad.trouble, after: after.way}
  }
}
Promise.resolve(checks[process.argv[2]](process.argv[3])).then(found => process.stdout.write(JSON.stringify(found)))
