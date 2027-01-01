'use strict'
// The panel of the physics moves without a browser. The argument is the built page. Prints what came out as JSON.
const fs = require('node:fs')
const vm = require('node:vm')
const page = fs.readFileSync(process.argv[2], 'utf8')
const code = page.slice(page.indexOf('<script>') + 8, page.lastIndexOf('</script>')).split('const Pilot=')[0]
// Everything up to the panel, in a world without a window and without threads.
const world = vm.createContext({document: {currentScript: {text: code}}, navigator: {}, performance, console, atob})
const {LIBRARY, MoveLab, Moves, Steps} = vm.runInContext(code + '\n;({LIBRARY,MoveLab,Moves,Steps})', world)
const lab = MoveLab.create({body: LIBRARY.body, experts: LIBRARY.moves, gaits: LIBRARY.gaits, reflexes: LIBRARY.reflexes})
const force = clip => clip.move.nowhere.force

function ask(recipe, layer, atOnce) {
  let clip = lab.ask(recipe, layer, atOnce), shown = 0
  while (lab.busy) { const better = lab.work(9); if (better) { clip = better; shown++ } }
  return {layer, atOnce: !!atOnce, force: force(clip), poses: clip.poses.length, shown, solving: !!clip.solving}
}

const found = []
for (const entry of LIBRARY.entries) {
  if (entry.solver !== 'physics') continue
  const kit = (entry.skill ? entry.skill in Steps.skills : entry.recipe.orders) ? Steps : Moves, seen = []
  if (kit === Steps) seen.push(ask(entry.skill ? kit.recipe(entry.skill, entry.settings) : kit.written(entry.recipe), 'physics', true))
  else if (entry.skill) {
    // Somebody drags the first slider a little way towards its end.
    const [name, [, most, usual]] = Object.entries(kit.skills[entry.skill].settings)[0], from = entry.settings[name] ?? usual
    const recipe = kit.recipe(entry.skill, {...entry.settings, [name]: +(from + .3 * (most - from)).toFixed(2)})
    for (const layer of ['poses', 'network', 'physics']) seen.push(ask(recipe, layer))
  } else seen.push(ask(kit.written(entry.recipe), 'physics'))
  found.push({id: entry.id, seen})
}
found.push({id: 'solved shove', seen: [ask(Steps.recipe('shove', {speed: 1.3, strength: .8, direction: 40, seed: 3}), 'physics')]})
process.stdout.write(JSON.stringify(found))
