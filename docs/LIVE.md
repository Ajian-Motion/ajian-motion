**English**　 · 　[简体中文](LIVE.zh-CN.md)　 · 　[日本語](LIVE.ja.md)

# Play it live

The body from [Steps](STEPS.md) also moves in real time. You steer it like a character in a game and shove it whenever you like. It picks its own footfalls, keeps its balance and obeys the same laws of motion. One reaction takes about a hundredth of a second to work out. No clips are played.

## Try it

Open **Play it yourself** at the top of the viewer. Steer with the arrow keys or WASD and hold Shift to run, or push the round pad. Drag from the body to shove it. **Export JSON** saves the last minute as a clip.

There is also a small game. This command writes `local/ajian-live.js` and `local/crowd.html`:

```sh
python build_live.py
```

Open `local/crowd.html` and run through the crowd. Whoever you hit is shoved and catches itself. Add `?people=60` to the address for a bigger crowd.

## Put it into your game

`ajian-live.js` is one file of 4 MB and needs nothing else. It was tried in Chrome, in Firefox, in WebKit, which is the engine of Safari, and in Node.js.

```html
<script src="ajian-live.js"></script>
<script>
  let one
  AjianLive.start().then(world => { one = world.body({x: 0, z: 0, face: 0}) })

  // for every picture of your game
  function update(seconds) {
    if (!one?.ready) return
    one.steer({x: 0, z: 1.4})   // where to, in metres a second
    one.step(seconds)
    draw(one.row())             // your part: put the pose on a character
  }
</script>
```

In Node.js write `const AjianLive = require('./ajian-live.js')`.

| Call | What it does |
| --- | --- |
| `AjianLive.start({threads: 1})` | Starts helpers that think in threads of their own, and waits about half a second until they are ready. Where threads are not allowed it works without them. |
| `world.body({x, z, face}, {rank: 0})` | A new body in this place. When many want an answer at once, those with a higher `rank` come first. Give it to the player's hero. |
| `one.steer({x, z})` | Where to and how fast. Call it for every picture, it only thinks when something has changed. Below 0.3 m/s the body stands, up to about 2 it walks, up to 5 it runs. `{walk: 1.4, face: 0.5}`, `{run: 3}` and `{stand: 1}` say it in words. |
| `one.shove({x, z})` | A shove on the chest, in metres a second for the whole body. 0.5 is firm, 1.2 is hard. |
| `one.step(seconds)` | Lets time pass. |
| `one.row()` | The pose as 207 numbers, in the order of a [clip](FORMAT.md#full-tracks): where the hips are, then a rotation for each of 51 joints. |
| `one.pose()` | The same as places and turns: `P` holds three numbers for each of the 21 joints in `AjianLive.joints`, `R` a 3 × 3 matrix for each. `MC` is the mass centre. |
| `one.floor()` | How hard the floor pushes on each of twelve points of the soles, in body weights. Good for the sound of a step. |
| `one.blow()` | The shove that acts on it at this moment: the force in body weights and the point of the chest where it acts, six numbers. `null` if there is none. |
| `one.news` | The last answer: which way it took, what else it tried, how long that took and how much force came from nowhere. |
| `one.leave()`, `world.stop()` | Takes one body out, or ends all helpers. |

Angles are radians. `y` is up. A body with `face: 0` looks along `z`, one with a quarter turn along `x`. Bodies do not feel each other. Your game notices when two of them touch and shoves both, as [the small game](../viewer/crowd.html) does in a few lines.

## On a character of three.js

```js
const wear = AjianLive.three({hips, spine, chest, neck, head, leftUpperArm, leftLowerArm /* and so on */})

wear(one)   // for every picture, after one.step()
```

Hand over the bones under the names of VRM while the character stands upright at rest with its soles at a height of 0. Only `hips` is required. The arms may rest in any pose, the bones may point anywhere, and there may be others in between. With a VRM the bones come from `vrm.humanoid.getRawBoneNode(name)`.

A taller character takes longer steps, so it travels faster than the body inside. `wear.size` says by how much. Divide what you ask for by it, and multiply the place of the body with it.

For other engines use `one.row()`. `AjianLive.names`, `parents` and `rest` describe its 51 joints. Each rotation is relative to the parent and to a rest pose in which the arms hang down and every joint is aligned with the world. Seen from the body, `x` points to its right, as in Unity. Engines in which `x` points to its left take the position `(-x, y, z)` and the rotation `(x, -y, -z, w)`.

## How fast it is

One reaction on an Apple M5 Max, with one thread thinking. The rows answer the same 375 moments, the first row only a third of them. The network had practised none. In half of them the body is shoved.

| | Middle value | 9 of 10 below | Slowest |
| --- | ---: | ---: | ---: |
| Every way solved to the end, in JavaScript | 3.5 s | 7.6 s | 15 s |
| The same, compiled | 1.0 s | 2.2 s | 4.4 s |
| By reflex | 0.011 s | 0.018 s | 0.082 s |

To move one body costs the game itself about 0.005 ms for each picture. In the small game 61 bodies ran at a steady 60 pictures a second in Chrome, and a reaction took 16 ms. When many are hit at once they wait for each other: with 60 bodies and one helper, nine of ten shoves were answered within 0.13 seconds. On processor cores that need two and a half times as long a body still plays well. It notices how long its answers take and asks that much earlier.

## How right it is

[The checker](CHECK.md) sees only the finished clip and the shoves, and it does not trust the solver. It was given eleven minutes of random play with 426 shoves. On average 0.005 body weights came from nowhere. In 99 of 100 pictures it was less than 0.024, in the worst one 0.21. In six more minutes the points of the soles were followed while they carried weight. They drift by 0.2 mm (middle value), in 99 of 100 steps by less than 4 mm. Once a heel skidded for 3 cm.

You can check a minute of your own. Play, press **Export JSON** and run `python motion.py --check play.json`.

## How it works

1. **Reflexes.** To find a reaction from nothing, the solver of [Steps](STEPS.md#how-it-works) solves up to four ways to the end, each in about thirty steps. A small network has practised with 85,000 ways that were solved like that. It hears how the body moves, what hit it and when each foot is planned to land. It answers at once with the price of each way and with the whole movement to come. See [the model card](../model/MODEL.md#reflexes).
2. **A few steps of the solver.** The best way goes to the solver. It starts so close that two to six steps are enough, in which only the hips and the legs still move away from the answer of the network. Then it measures what is left. If more than 0.01 body weights come from nowhere, a planted foot slides or a foot dips into the floor, it tries again from the movement that is under way, and then the second best way.
3. **The same solver, compiled.** `runtime/kernel.c` takes the same steps as the readable `runtime/physics.js`, in WebAssembly and 3.7 times as fast.
4. **A thread of its own.** No picture waits for an answer. The body carries on until it comes, and learns to ask ahead of time. If it still comes late, the two movements pass smoothly into each other.

The command line can use the reflexes as well. With `--quick` the whole command takes about a second instead of several:

```sh
python motion.py --example errand --quick --out local/errand.json
```

## What it leaves out

- What [Steps](STEPS.md#what-it-leaves-out) leaves out is missing here too. It never falls, the floor is flat and empty, and it has no hands to hold on with.
- It follows a stick like somebody with weight, not like a figure on a board. From standing it walks after about a second and runs after 1.6. A quarter turn takes a second at a walk and 0.8 at a run, and so does stopping from a run.
- It answers well, not perfectly. The full solver compares every way to the end and lets the arms and the trunk join in, so its movement costs a little less. With the reflexes its joints work about 4% harder (middle value). In one answer of a hundred a heel skids for a moment or dips into the floor by up to a centimetre.
- It practised shoves of up to 1.2 m/s, walks of 0.6 to 2.05 and runs of 2.1 to 4.7 m/s. Beyond that it is less sure of itself. It never goes slower than 0.6 or faster than 5 m/s.
- It cannot be blended with clips, aim, carry or climb. In a game it is the part that walks, runs and keeps its balance.

---

[Ajian Motion](../README.md)
