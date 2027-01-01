'use strict'
// Checks of the body that chooses its own steps, run by test_steps.py. The argument names the check, stdin is the body.
// Stdout is one JSON object of findings.
const fs = require('node:fs')
const path = require('node:path')
const Steps = require('../runtime/steps.js')
const body = JSON.parse(fs.readFileSync(0, 'utf8'))
const table = Steps.gaits(JSON.parse(fs.readFileSync(path.join(__dirname, '../model/gaits.json'), 'utf8')))
const kit = Steps.create(body), {engine} = kit, {nd} = engine
const finish = run => { let step; while (!(step = run.next()).done); return step.value }
const steady = (kind, speed) => finish(kit.like(kind, speed, table(kind, speed)))

const checks = {
  // Between two movements that differ a little, the cost must change by the mean slope times the step, for every number
  // of the pose and for every clock. Any slip in the hand-written derivatives shows here.
  slopes() {
    const walk = steady('walk', 1.3), run = steady('run', 3), stand = steady('stand', 0), out = {}
    engine.soft.close = 1e-14              // forces are solved to the last digit, so that nothing else can blur the picture
    const cases = {push: [walk, walk, 12, {turn: 1, push: {side: .5, front: .6, up: .1}}], faster: [walk, run, 12, {turn: 1}], start: [stand, walk, 0, {}], stop: [walk, stand, 12, {}]}
    for (const [name, [a, b, from, job]] of Object.entries(cases)) {
      const {answer, plan} = finish(kit.bridge({a, b, ...job, ...kit.ways(a, b, from, job)[0], stages: [[1000, 6]]})), {ends, pace} = plan
      const look = (control, x) => finish(engine.solve({...plan, time: null, pace: {...pace, x}}, null, {control, stages: [[1000, 0]], slope: true}))
      // Off the best answer, each number in its own way
      const sway = (c, size, only) => c.map((v, i) => {
        const p = Math.floor(i / nd), k = i % nd
        return p < ends.first || p >= ends.last || (only !== undefined && k !== only) ? v : v + size * (k < 3 ? .1 : 1) * Math.sin(p * 7.1 + k * 3.3 + (only === undefined ? 0 : 1))
      })
      const x = Float64Array.from(answer.pace, (v, i) => v + (pace.free[i] ? .05 * Math.sin(3 * i + 1) : 0)), base = sway(answer.control, .01), here = look(base, x)
      let poses = 0, clocks = 0
      const told = (from, to, step, size = 0, sum = 0) => {
        step.forEach((d, i) => { const part = .5 * d * (from[i] + to[i]); sum += part; size += Math.abs(part) })
        return [sum, size]
      }
      for (let k = 0; k < nd; k++) {
        const there = look(sway(base, 1e-5, k), x), [sum, size] = told(here.slope, there.slope, there.control.map((v, i) => v - here.control[i]))
        poses = Math.max(poses, Math.abs(sum - (there.cost - here.cost)) / size)
      }
      x.forEach((_, i) => {
        if (!pace.free[i]) return
        const y = x.slice(); y[i] += 1e-5
        const there = look(base, y), [sum, size] = told(here.paceSlope, there.paceSlope, y.map((v, i) => v - x[i]))
        clocks = Math.max(clocks, Math.abs(sum - (there.cost - here.cost)) / size)
      })
      out[name] = {poses, clocks}
    }
    return out
  },

  // Whatever the speed, on the table or between two entries, a first look at a gait is close to lawful and a short solve
  // makes it so. Speed and direction are those asked for, and a step is the mirror image of the one before.
  gaits() {
    const out = []
    for (const [kind, speed] of [['walk', .6], ['walk', .93], ['walk', 1.37], ['walk', 2.2], ['run', 1.8], ['run', 2.8], ['run', 4.2], ['run', 5], ['stand', 0]]) {
      const known = table(kind, speed), rough = finish(kit.like(kind, speed, known, true)), m = finish(kit.like(kind, speed, known)), p = new Float64Array(nd), q = p.slice()
      m.pose(4, p); m.pose(4 + 2 * Steps.BLOCKS, q)
      let seconds = 0
      for (let t = 0; t < 2 * Steps.N; t++) seconds += m.h(t)
      out.push({kind, speed, rough: rough.lacks.force, force: m.lacks.force, twist: m.lacks.twist, side: q[0] - p[0], front: (q[2] - p[2]) / seconds, repeats: Math.max(...q.map((v, i) => i === 0 || i === 2 ? 0 : Math.abs(v - p[i]))), pace: 60 * 2 / seconds})
    }
    return out
  },

  // A shove to the left is the mirror image of the same shove to the right.
  twins() {
    const stand = steady('stand', 0), cost = [1, -1].map(s => {
      const job = {turn: 0, push: {side: .9 * s, front: .2}, counts: [2], leads: [s > 0 ? 0 : 1]}
      return finish(kit.bridge({a: stand, b: stand, ...job, ...kit.ways(stand, stand, 0, job)[0], stages: [[1000, 8, true], [30000, 4]]})).cost
    })
    return {cost, names: [1, -1].map(s => kit.ways(stand, stand, 0, {push: {side: .9 * s}, leads: [s > 0 ? 0 : 1]}).map(w => w.name))}
  },

  // Nothing is worked out twice. A second shove leaves the answer to the first as it was.
  memory() {
    const known = Steps.memory(), found = [], team = {heard: known.heard, tell(k, a) { found.push(k); known.tell(k, a) }}
    const go = orders => { const from = found.length; return {clip: finish(kit.perform(Steps.written({orders}), {gaits: table, team})), news: found.length - from} }
    const first = go([{walk: 1.3, seconds: .8}, {shove: {front: .5}, steps: 6}]), orders = [{walk: 1.3, seconds: .8}, {shove: {front: .5}, steps: 6}]
    const again = go(orders), at = first.clip.move.chose[0].at + .9, more = Steps.shoved(orders, first.clip, at, {side: .4}), second = go(more)
    const last = Math.floor(at * 60) - 3, far = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])))
    return {
      first: first.news, again: again.news, same: JSON.stringify(first.clip) === JSON.stringify(again.clip), second: second.news, orders: more,
      at: second.clip.move.chose.map(c => c.at), wanted: at, before: Math.max(...first.clip.poses.slice(0, last).map((row, i) => far(row, second.clip.poses[i]))),
      cheapest: [first, second].every(({clip}) => clip.move.chose.every(({way, tried}) => tried[0][0] === way && tried.every(([, cost]) => cost >= tried[0][1])))
    }
  },

  // Work that was dropped halfway goes on where it stopped, with something else in between, and ends the same.
  dropped() {
    const begin = (orders, team) => kit.perform(Steps.written({orders}), {gaits: table, team}), count = it => { let n = 0, step; while (!(step = it.next()).done) n++; return [n, JSON.stringify(step.value)] }
    const light = [{stand: .3}, {shove: {front: .3}, stand: .3}], [whole, clip] = count(begin(light, Steps.memory())), known = Steps.memory(), half = begin(light, known)
    for (let i = 0; i < whole / 2; i++) half.next()
    count(begin([{walk: 1}, {shove: {front: .2}, steps: 1}], {heard: () => null, tell() {}}))
    const [rest, again] = count(begin(light, known))
    return {rest: rest / whole, same: clip === again}
  },

  // A body that has not come to rest yet can be shoved again or sent off. It reacts at that moment, whether a foot is in
  // the air or both are down, and nothing before it changes. One case at a time, as each takes a while.
  restless(name) {
    const shoved = [{stand: .3}, {shove: {front: .6}, stand: .6}], again = {shove: {side: -.5}, stand: .4}, stopped = [{walk: 1.2, steps: 1}, {stand: .5}]
    const [start, wait, next] = {air: [shoved, .35, again], floor: [shoved, 1.45, again], off: [stopped, .5, {walk: 1.2, steps: 1}]}[name]
    const known = Steps.memory(), go = orders => finish(kit.perform(Steps.written({orders}), {gaits: table, team: known}))
    const calm = go(start), {move, poses} = go([start[0], {...start[1], seconds: wait}, next]), [first, second] = move.chose, last = Math.floor(second.at * 60 - 1e-6)
    return {way: second.way, wait, after: second.at - first.at, force: move.nowhere.force, same: JSON.stringify(calm.poses.slice(0, last)) === JSON.stringify(poses.slice(0, last))}
  },

  // Shoved in the middle of a turn, it goes on turning without a jump and still ends up facing where it was told to.
  turning() {
    const walk = steady('walk', 1.3), way = (a, job, from, i) => finish(kit.bridge({a, b: walk, ...job, ...kit.ways(a, walk, from, job)[i], stages: [[30000, 0]]}))
    const turn = way(walk, {turn: 2}, 24, 1), most = (m, from, to) => { let v = 0; for (let t = from; t < to; t++) v = Math.max(v, Math.abs(m.heading(t + 1) - m.heading(t))); return v }
    return [12, 24, 36, 48].map(late => { const from = turn.from + late, m = way(turn, {push: {side: .4}}, from, 1); return {jump: most(m, from - 3, m.to + 6), calm: most(turn, turn.from, turn.to), end: m.heading(m.to + 6)} })
  },

  // Whoever changes their mind in the middle of a shove still gets the rest of it, and the same one in all.
  interrupted() {
    const walk = steady('walk', 1.3), go = (a, from, job) => finish(kit.bridge({a, b: walk, ...job, ...kit.ways(a, walk, from, job)[1], stages: [[1000, 4], [30000, 10]]}))
    const sum = (m, from) => { let s = 0; for (let t = from; t < from + 30; t++) s += m.hits?.impulse[3 * (t - m.hits.zero) + 2] || 0; return 9.81 * s }
    const shoved = go(walk, 24, {push: {front: .5}}), turned = go(shoved, 30, {turn: .2}), again = go(kit.brief(shoved), 30, {push: {front: .3}}), calm = go(shoved, 48, {turn: .2})
    return {whole: sum(shoved, 21), rest: sum(shoved, 30), kept: sum(turned, 30), added: sum(again, 30), later: calm.hits, felt: turned.felt.front, force: [turned, again].map(m => m.lacks.force)}
  },

  // Each way has a helper of its own, so there are never more than four.
  ways() {
    const bodies = [['stand', 0], ['walk', 1.4], ['run', 3], ['run', 5]].map(g => steady(...g)), some = (list, f) => Math.max(...list.map(f))
    return {most: some(bodies, a => some(bodies, b => some([0, 1, 3], turn => some([.2, .45, 1.4], s => some([0, 1, 2, 3, 4, 5], d =>
      kit.ways(a, b, a.kind === 'stand' ? 0 : 36, {turn, push: {front: s * Math.cos(d), side: s * Math.sin(d)}}).length)))))}
  },

  // Every slip in the orders is named, and a clip can be cut short anywhere.
  orders() {
    const refused = orders => { try { Steps.written({orders}); return '' } catch (e) { return e.message } }, walk = {walk: 1.3}
    const wrong = Object.entries({
      'needs a list': refused('walk'), 'between 1 and 40': refused([]), 'The first order': refused([{steps: 3}]), 'Order 1 is written': refused(['walk']),
      'unknown word wlak': refused([{wlak: 1}]), 'choose one of stand': refused([{walk: 1, run: 2}]), 'walk is a speed from 0.6 to 2.2': refused([{walk: 5}]),
      'stand is a time': refused([{stand: 90}]), 'Order 2 says nothing': refused([walk, {}]), 'takes no steps': refused([{stand: 1}, {turn: 90}, {steps: 2}]),
      'steps goes': refused([walk, {steps: 0}]), 'choose one of steps and seconds': refused([walk, {steps: 2, seconds: 1}]), 'seconds goes': refused([{walk: 1, seconds: 0}]),
      'turn is an angle': refused([walk, {turn: 270}]), 'shove is front': refused([walk, {shove: {left: 1}}]), 'up to 2': refused([walk, {shove: {front: 9}}])
    }).filter(([word, said]) => !said.includes(word))
    const skill = (name, settings) => { try { Steps.recipe(name, settings); return '' } catch (e) { return e.message } }
    wrong.push(...Object.entries({'has no setting': skill('walk', {sped: 1}), 'goes from 0.6 to 2.2': skill('walk', {speed: 9}), 'whole number': skill('walk', {steps: 2.5}), 'Unknown skill': skill('crawl')}).filter(([word, said]) => !said.includes(word)))
    const chose = [{order: 2, at: 1}, {order: 4, at: 3}], long = [{stand: 1}, {run: 3, steps: 4}, {steps: 2}, {stand: .5}], cut = time => Steps.shoved(long, {move: {chose}}, time, {front: 1})
    return {wrong, taken: refused([{stand: .5}, {walk: 1.3, steps: 4}, {shove: {side: .8}, seconds: 1}, {turn: 90, steps: 4}, {run: 3}, {stand: .8}]), cuts: [cut(.4), cut(2.25), cut(3.5)]}
  }
}
process.stdout.write(JSON.stringify(checks[process.argv[2]](process.argv[3])))
