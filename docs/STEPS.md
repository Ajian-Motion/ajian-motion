**English**　 · 　[简体中文](STEPS.zh-CN.md)　 · 　[日本語](STEPS.ja.md)

# Steps

Examples 44–49 walk, run, turn, stop and catch themselves after a shove. Nobody tells the feet where to go. You give an order, and the body tries several ways to carry it out: how many steps, which foot first, when each foot lands. It takes the way that costs it least. The laws are those of the [physics moves](PHYSICS.md): gravity, the floor and the muscles, without a recording or a network connection.

## Shove it in the viewer

Open **47 · Walk, turn and stop**. Press on the body, drag and let go. The arrow shows the direction and the strength of your shove. The body reacts from that very moment, by [reflex](LIVE.md#how-it-works). You can shove it again while it is still catching itself. **Export JSON** saves what happened. To steer the body as well, open [Play it yourself](LIVE.md).

**Ways it weighed** lists what the body tried for the order that is running. The first line is the way it took. A bar shows how much dearer another way would have been. Often two ways cost almost the same, and then a slightly different shove leads to a different step. After a shove by hand the prices are what the reflexes expect, and a ~ stands in front of them.

The **Poses** button shows the same journey as a plain blend from one gait to the next, without the laws. The bar **Force from nowhere** tells the two apart.

## Give orders on the command line

```sh
python motion.py --example shove --out local/shove.json
python motion.py --example shove-side --set strength=0.6 direction=-90 --out local/from-the-right.json
python motion.py --example walk-turn --set speed=1.5 steps=8 turn=-90 --seed 3 --out local/turn.json
python motion.py --check local/turn.json
```

This needs Node.js, like the other physics moves. On a fast computer solving takes about as long as the clip plays. The command works with up to four threads. Set `AJIAN_THREADS` to 1, 2 or 3 to use fewer. The clip stays the same. With `--quick` the body answers every order by [reflex](LIVE.md#how-it-works), and the whole command takes about a second.

| ID | Settings, from least to most |
| --- | --- |
| `shove`, `shove-side`, `shove-run` | `speed` 0–4 · `strength` 0.1–1.4 · `direction` −180–180 |
| `walk-turn` | `speed` 0.6–2.2 · `steps` 2–12 · `turn` −180–180 |
| `run-stop` | `speed` 1.8–5 · `steps` 3–16 · `turn` −90–90 |

`speed` is in metres a second. In a shove, 0 means standing, and from about 2 the body runs. `strength` says how much faster the shove alone would make the whole body, in metres a second. It acts on the chest for a fifth of a second. `direction` is where it pushes to, in degrees: 0 forward, 90 to the actor's right, 180 backward. `turn` is positive to the right. A seed adds the small differences between left and right that people have.

## Write a journey

Example 49 comes from a short file, [errand.json](errand.json). Copy it to `local/` and change it.

```json
{
  "label": "Errand",
  "seed": 3,
  "orders": [
    {"stand": 0.3},
    {"walk": 1.3, "steps": 3},
    {"shove": {"side": 0.8}, "steps": 3},
    {"turn": 90, "steps": 3},
    {"run": 3, "steps": 5},
    {"stand": 0.6}
  ]
}
```

```sh
python motion.py --move local/my-errand.json --out local/my-errand-1.json
```

Open the result in the viewer with **Open motion**. You can shove it there as well.

| Word | Meaning |
| --- | --- |
| `stand` | Come to a stop and stand for so many seconds, up to 10 |
| `walk`, `run` | Go at this speed in metres a second, 0.6–2.2 or 1.8–5 |
| `turn` | Turn by so many degrees on the way, up to 180, positive to the right |
| `shove` | Be shoved: `front`, `side` and `up` in metres a second for the whole body, each up to 2 |
| `steps` | The next order comes after so many steps. 3 if you leave it out |
| `seconds` | The next order comes after so many seconds instead, even in the middle of a stop |

One order may hold several words, such as `{"run": 3, "turn": 45}`. The first order says how the movement begins: `stand`, `walk` or `run`. A journey has up to 40 orders.

## How it works

1. **Steady steps.** For standing and 98 speeds a solver has found one step that can go on for ever. At 17 of them the body chose its own timing: how long the step takes, and when heel, ball and toes meet and leave the floor. The others lie in between and take over the timing of their neighbours. See [the table](../model/MODEL.md#steady-steps).
2. **Ways.** For every order the body makes two to four plans of footfalls. A walking body goes on left, right, left and has a choice only in the number of steps. A standing one may begin with either foot. After a light shove it may also stay where it is.
3. **A bridge for each way.** The solver joins the present movement to the steady step the order asks for. It changes the poses, the push of the floor and the rhythm of the steps together. In the first tenth of a second after a shove the muscles only carry on as before, because people, too, need about that long.
4. **The choice.** Every way is solved to the end. Its price is the effort of the muscles, the distance from relaxed habits, and how far it falls behind the speed and direction of the order. The body takes the cheapest. In the viewer up to four helpers work side by side, each in a thread of its own. The answer does not depend on how many there are.

`--check` measures the result with separate code. It takes the shove as given and says so in a line of its own.

## What it leaves out

- It never falls. A body that knows everything about the next seconds always finds a way to stay up. People are caught by surprise.
- The floor is flat and empty. There are no stairs, slopes or obstacles, and no hands to hold on with.
- It carries out orders. It does not choose where to go, and it cannot read a route file. For long curves use the [locomotion controls](MOTIONS.md#turning-and-changing-pace).
- The prices of effort were set by hand. They were then tuned at one walking speed, two running speeds and the change between the two, until step rate, joint angles and floor forces came close to typical values for people. So the solver did not discover the step rate at those speeds by itself. A few habits were set by eye: how far the body leans into a new speed, and that it looks where it is going to turn.
- After a hard shove from the side the arms may swing wide and the legs may cross. That is balance at work, not a style.
- The body has the proportions of the portable skeleton. Fingers and toes follow simple rules.

## Where the ideas come from

The code is new and written for this project. The approach follows the same published work as the [physics moves](PHYSICS.md#where-the-ideas-come-from), with two ideas from walking research: people choose the step that costs them least at a given speed, and they catch themselves by choosing where and when to step.

---

[Ajian Motion](../README.md)
