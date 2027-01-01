'use strict'
// What ajian-live.js promises to a game. The argument is the built file. Prints what came out as JSON.
const A = require(require('node:path').resolve(process.argv[2]))
const times = ([a, b, c, d], [e, f, g, h]) => [d * e + a * h + b * g - c * f, d * f - a * g + b * h + c * e, d * g + a * f - b * e + c * h, d * h - a * e - b * f - c * g]
const back = ([x, y, z, w]) => [-x, -y, -z, w], turn = (q, v) => times(times(q, [...v, 0]), back(q)).slice(0, 3), unit = v => { const n = Math.hypot(...v); return v.map(x => x / n) }
const add = (a, b, s = 1) => a.map((v, i) => v + s * b[i]), far = (a, b) => Math.hypot(...add(a, b, -1))
let seed = 5; const rnd = () => { seed = seed * 16807 % 2147483647; return seed / 2147483647 - .5 }

// As much of a bone of three.js as the kit uses. world: where it is and how it is turned.
class Bone {
  constructor(parent, world) {
    const p = parent ? parent.world() : {at: [0, 0, 0], turn: [0, 0, 0, 1], size: 1}
    this.parent = parent; this.size = (world.size ?? p.size) / p.size; this.at = turn(back(p.turn), add(world.at, p.at, -1)).map(v => v / p.size); this.turn = times(back(p.turn), world.turn)
    this.position = {set: (...v) => { this.at = v }}; this.quaternion = {set: (...v) => { this.turn = v }}
    const w = this.world(), axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => turn(w.turn, v).map(x => x * w.size)); this.matrixWorld = {elements: [...axes[0], 0, ...axes[1], 0, ...axes[2], 0, ...w.at, 1]}
  }
  world() {
    if (!this.parent) return {at: this.at, turn: this.turn, size: this.size}
    const p = this.parent.world(); return {at: add(p.at, turn(p.turn, this.at), p.size), turn: times(p.turn, this.turn), size: p.size * this.size}
  }
}
// It stands with its arms stretched out and looks somewhere. Its bones are turned anyhow, one more is hidden in its back, and it was made in centimetres and lying down.
function stranger(size, away) {
  const at = A.rest.map(([x, y, z]) => [-x, y, z]), look = [0, Math.sin(away / 2), 0, Math.cos(away / 2)], any = () => unit([rnd(), rnd(), rnd(), rnd()]), below = (i, j) => i >= 0 && (i === j || below(A.parents[i], j))
  for (const [side, x] of [['left', 1], ['right', -1]]) {
    const i = A.names.indexOf(side + 'UpperArm'), [a, b] = unit(add(at[A.names.indexOf(side + 'LowerArm')], at[i], -1)), half = (x > 0 ? -Math.atan2(b, a) : Math.PI - Math.atan2(b, a)) / 2, q = [0, 0, Math.sin(half), Math.cos(half)], o = at[i]
    at.forEach((v, k) => { if (below(k, i)) at[k] = add(o, turn(q, add(v, o, -1))) })
  }
  const root = new Bone(null, {at: [0, 0, 0], turn: unit([-1, 0, 0, 1]), size: .01}), all = [], bones = {}
  A.names.forEach((n, i) => {
    const world = {at: turn(look, at[i]).map(v => v * size), turn: any()}; let p = i ? all[A.parents[i]] : root
    if (n === 'chest') p = new Bone(p, {at: add(world.at, [.01, -.05, .02]), turn: any()})
    bones[n] = all[i] = new Bone(p, world)
  })
  return {all, bones}
}

(async () => {
  const world = await A.start({threads: 2}), one = world.body({x: 1, z: -2, face: .7}, {rank: 1}), other = world.body({x: 3}), soon = ms => new Promise(done => setTimeout(done, ms))
  for (let i = 0; i < 1000 && !(one.ready && other.ready); i++) await soon(5)
  for (let i = 0; i < 180; i++) { one.steer(i < 80 ? {x: .4, z: 1.3} : {x: 3, z: .5}); if (i === 120) one.shove({x: -.5, z: .6}); one.step(1 / 60); other.steer({stand: 1}); other.step(1 / 60); await soon(4) }
  const row = Array.from(one.row()), turns = [], at = []
  A.names.forEach((_, i) => { const q = [row[3 + 4 * i], -row[4 + 4 * i], -row[5 + 4 * i], row[6 + 4 * i]], p = A.parents[i], [x, y, z] = i ? add(A.rest[i], A.rest[p], -1) : row; turns[i] = i ? times(turns[p], q) : q; at[i] = i ? add(at[p], turn(turns[p], [-x, y, z])) : [-x, y, z] })
  const worn = [[1, 0], [1.3, 2]].map(([size, away]) => {
    const {all, bones} = stranger(size, away), wear = A.three(bones); wear(one); wear(one)
    const off = all.map((b, i) => far(b.world().at, at[i].map(v => v * size))); return {size: wear.size / size, limbs: Math.max(...off.filter((_, i) => !/Thumb|Index|Middle|Ring|Little/.test(A.names[i]))), fingers: Math.max(...off)}
  })
  const S = one.pose(), same = Math.max(...A.joints.map((n, j) => far(at[A.names.indexOf(n)], [-S.P[3 * j], S.P[3 * j + 1], S.P[3 * j + 2]])))
  let wrong = ''; try { one.steer({x: NaN}) } catch (e) { wrong = e.message }
  one.leave(); one.shove({x: 1}); world.stop()
  process.stdout.write(JSON.stringify({kind: one.kind, speed: one.speed, way: one.news.way, other: other.kind, load: other.floor().reduce((sum, v, i) => i % 3 === 1 ? sum + v : sum, 0), same, worn, wrong}))
})()
