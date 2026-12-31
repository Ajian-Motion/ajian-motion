'use strict'
// Node offline adapter. Stdin is a fitted card, or a recipe for a move. Stdout is a uniform clip.
const fs = require('node:fs')
const packet = JSON.parse(fs.readFileSync(0, 'utf8'))
const {rig, card, mode} = packet
if (mode === 'physics') {
  const Moves = require('./moves.js')
  try {
    const recipe = packet.recipe ? Moves.written(packet.recipe) : Moves.recipe(packet.skill, packet.settings)
    const experts = Moves.experts(JSON.parse(fs.readFileSync(process.argv[2], 'utf8')))
    const run = Moves.create(packet.body).perform(recipe, {fps: packet.fps, experts})
    let step
    while (!(step = run.next()).done);
    process.stdout.write(JSON.stringify(step.value.clip))
  } catch (e) {
    process.stderr.write(e.message)
    process.exitCode = 2
  }
  return
}
let engine
if (mode === '6.2') engine = require('./dense.js').create(rig, card)
else if (mode === '6.3') {
  const {PhaseNetwork, Rebuild63} = require('./sparse.js')
  const file = process.argv[2]
  const p = JSON.parse(fs.readFileSync(file, 'utf8'))
  const raw = Buffer.from(p.weights, 'base64')
  if (raw.length !== p.count * 4) throw Error('Incomplete model')
  const floats = new Float32Array(raw.buffer, raw.byteOffset, p.count)
  const brain = PhaseNetwork.create(PhaseNetwork.load(p.names, floats))
  engine = Rebuild63.create(rig, card, brain)
} else throw Error('Expected 6.2 or 6.3')
const n = Math.round(packet.fps * engine.duration) + 1
const data = engine.bake(n)
if (data.length !== 207*n || !data.every(Number.isFinite)) throw Error('Invalid poses')
process.stdout.write(JSON.stringify(Array.from({length:n}, (_,i)=>Array.from(data.subarray(i*207,(i+1)*207)))))
