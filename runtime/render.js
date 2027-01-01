'use strict'
// Node offline adapter. Stdin is a fitted card, a recipe for a move, or orders for the legs. Stdout is a uniform clip.
const fs = require('node:fs'), os = require('node:os'), {Worker, isMainThread, parentPort, workerData} = require('node:worker_threads')
if (!isMainThread) {
  const Steps = require('./steps.js')
  parentPort.on('message', Steps.member(Steps.create(workerData.body), Steps.gaits(workerData.gaits), m => parentPort.postMessage(m), setImmediate))
} else main().catch(e => { console.error(e.message); process.exitCode = 2 })

async function main() {
  const packet = JSON.parse(fs.readFileSync(0, 'utf8')), read = i => JSON.parse(fs.readFileSync(process.argv[i], 'utf8'))
  if (packet.mode !== 'physics') return rebuild(packet)
  const Moves = require('./moves.js'), Steps = require('./steps.js')
  const walks = packet.recipe ? 'orders' in packet.recipe : packet.skill in Steps.skills, kit = walks ? Steps : Moves
  const recipe = packet.recipe ? kit.written(packet.recipe) : kit.recipe(packet.skill, packet.settings)
  if (walks) return process.stdout.write(JSON.stringify(packet.quick ? reflex(packet, recipe, read(3), read(4)) : await journey(packet, recipe, read(3))))
  const run = Moves.create(packet.body).perform(recipe, {fps: packet.fps, experts: Moves.experts(read(2))})
  let step
  while (!(step = run.next()).done);
  process.stdout.write(JSON.stringify(step.value.clip))
}

// Every order is answered by reflex, in a hundredth of a second instead of seconds.
function reflex({body, fps}, recipe, gaits, file) {
  const Steps = require('./steps.js'), kit = Steps.create(body), {react} = require('./reflexes.js').create(kit, file)
  return kit.run(kit.perform(recipe, {fps, gaits: Steps.gaits(gaits), rough: true, react}))
}

// The ways the body could take are solved side by side. The answer is the same with any number of helpers.
async function journey({body, fps}, recipe, gaits) {
  const Steps = require('./steps.js'), table = Steps.gaits(gaits)
  // No order has more than four ways, so more helpers than that would only wait.
  const size = Math.max(1, Math.min(4, Math.trunc(process.env.AJIAN_THREADS) || os.availableParallelism() - 1))
  const known = Steps.memory(), crew = size > 1 ? Array.from({length: size}, () => new Worker(__filename, {workerData: {body, gaits}})) : []
  let news = () => {}, failed = null
  crew.forEach((w, number) => {
    w.on('message', m => { known.tell(m.key, m.answer); for (const o of crew) if (o !== w) o.postMessage(m); news() })
    w.on('error', e => { failed = e; news() })
    w.postMessage({recipe, number, of: size})
  })
  const team = size > 1 ? {...known, mine: () => false} : null
  try {
    const run = Steps.create(body).perform(recipe, {fps, gaits: table, team})
    for (;;) {
      const step = run.next()
      if (step.done) return step.value
      if (step.value === 'wait') await new Promise(done => { news = done; if (failed) done() })
      if (failed) throw failed
    }
  } finally { for (const w of crew) w.terminate() }
}

function rebuild(packet) {
  const {rig, card, mode} = packet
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
}
