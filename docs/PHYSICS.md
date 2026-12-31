**English**　 · 　[简体中文](PHYSICS.zh-CN.md)　 · 　[日本語](PHYSICS.ja.md)

# Physics moves

Examples 36–43 jump, flip, twist and leap. They are neither recorded nor animated by hand. You ask for a move and a solver finds a movement that gravity, the floor and the muscles can produce. It runs on your computer and inside the viewer, without a network connection.

## Try it in the viewer

Open **37 · Backflip** and drag **Height**, **Twist** or **Gravity**. The move changes at once and improves while it plays. On a fast computer it obeys the laws after about three seconds, on one four times slower after about eight. The Moon takes longer. **New take** keeps the settings and changes the small habits: which arm leads, how the feet stand, where the weight falls.

The three buttons show the stages of the work.

| Stage | What you see | Force from nowhere in a backflip |
| --- | --- | ---: |
| Poses | The written key poses, joined by smooth curves | 1.15 body weights |
| Network | The first answer of a small network that has practised this skill | 0.07 |
| Physics | The solved movement | under 0.01 |

**Force from nowhere** is the push a movement needs beyond its own weight and the floor. A person sees it as floating, gliding or being turned by an invisible hand. The arrows show how the floor pushes on each foot. The checkered disc is the mass centre. In the air it can only follow a parabola, whatever the arms and legs do.

## Generate a move

```sh
python motion.py --example backflip --out local/backflip.json
python motion.py --example backflip --set height=0.6 twist=360 --seed 7 --out local/twist.json
python motion.py --example jump --set gravity=1.62 --out local/moon-jump.json
python motion.py --check local/twist.json
```

This needs Node.js, like pose reconstruction. The command prints how much force from nowhere is left. **Copy prompt** in the viewer gives your agent the same command with your slider settings.

| ID | Settings, from least to most |
| --- | --- |
| `jump` | `height` 0.15–0.6 · `travel` −0.4–1.2 · `arms` 0.4–1 |
| `backflip`, `full-twist` | `height` 0.38–0.75 · `travel` −0.7–0.1 · `tuck` 0.75–1.1 · `twist` −360–360 |
| `front-flip` | `height` 0.38–0.75 · `travel` 0–1 · `tuck` 0.75–1.1 |
| `side-flip` | `height` 0.4–0.75 · `travel` −0.9–0.9 · `tuck` 0.75–1.1 |
| `spin-jump` | `height` 0.2–0.6 · `turn` −540–540 · `arms` 0.4–1 |

`height` is about how far the body rises in the air and `travel` how far away the feet land, both in metres. Positive travel goes forward, in a side flip to the actor's right. `twist` and `turn` are degrees, positive to the right. `arms` and `tuck` say how much the arms help and how tightly the body folds. Every skill also takes `gravity` from 1.6 to 15 m/s² (Moon 1.62, Mars 3.71, Earth 9.81). Settings you leave out keep the values of the example. `full-twist` is the backflip with `height` 0.6 and `twist` 360 already set.

## Write your own move

Examples 42 and 43 come from short files, [star-jump.json](star-jump.json) and [leap.json](leap.json). Copy one to `local/` and change it. No training is needed for a new move.

```sh
python motion.py --move local/my-leap.json --out local/my-leap-1.json
```

| Field | Meaning |
| --- | --- |
| `label`, `seconds` | A name and the length of the clip, 0.6–8 s |
| `poses` | 2–40 poses, each with a time `at`. The first is at 0. The first and the last say `"hold": true` and stand still. |
| `flights` | A list of the times in the air, each with `leave` and `land` in seconds. A foot can have its own times in `left` or `right`, as in the leap. |
| `travel` | Where the feet end up after the flights, `front` and `side` in metres |
| `holds` | Optional list, each with `from` and `to` in seconds. `"what": "shins"` keeps the hands on the shins, `"legs"` keeps the legs side by side. |
| `gravity`, `seed` | Optional. A seed adds the small differences between left and right that people have. |

A pose lists angles in degrees away from a relaxed stance. Leave out what does not matter.

| Part | Words and their positive direction |
| --- | --- |
| Whole body | `lean` forward, `turn` right, `tilt` right, `spin` right about its own length |
| Trunk and head | `spine` rounds forward, `twist` turns the chest right, `side` bends right, `nod` down, `look` right |
| Legs | `hip` lifts the thigh forward, `knee` bends, `point` stretches the foot, `toes` bend up, `splay` moves the legs apart |
| Arms | `arm` lifts forward, `spread` lifts to the side, `elbow` bends, `roll` turns the forearm outward, `wrist` bends toward the palm, `shrug` lifts the shoulder, `grip` from −1 open to 1 closed |

Put limb words inside `left` or `right` to move one side alone. `weight` makes a pose matter more or less than the usual 1.2.

The four words for the whole body count from the start, whole turns included. A backflip ends at `lean` −360. A pose that leaves one of them out passes smoothly between its neighbours. A pose marked `hold` stands at the nearest whole turn, so a jump that ends facing left needs `turn` −90 there too. The feet land turned the same way.

The time in the air sets the height. On Earth 0.4 s lifts the body 0.20 m, 0.6 s 0.44 m and 0.7 s 0.60 m. The built-in moves leave the floor after about 1 s and take 1.6 s to land and stand up again.

The poses are wishes. The solver keeps what the laws allow and changes the rest. If more than 0.02 body weights stay unexplained, the body cannot do all of it. Give it more time in the air or on the floor, or ask for less turning.

## How it works

1. **A rough movement.** Smooth curves join the key poses. The hips follow the feet on the floor and a parabola in the air.
2. **An expert's guess.** Each of the five built-in skills has its own small network. It hears the settings and answers with the path of the mass centre and the pose around it. In the air that path is always a true parabola, so even the guess flies like a thrown body. The experts learned from movements that the solver found by itself. They never saw a recording. See [the model card](../model/MODEL.md#move-experts).
3. **The solver.** The body has 16 weighted segments and 54 ways to move, with a control pose every twentieth of a second. The solver changes the whole movement at once until every part receives the force its motion needs. The floor may push on the soles but never pull, and only as far sideways as friction allows. If a guess leads nowhere, the solver starts again from the written poses. Soft limits hold the joints to human range and strength and keep the limbs from passing through each other.

`--check` measures the result again with separate code.

## What it leaves out

- Only the soles can push. Cartwheels, handstands, falls, walls and props are out of reach for now.
- The body has the proportions of the portable skeleton and average segment weights. The strength limits are round numbers for an athletic adult. In a hard take-off or landing a joint may pass its limit by up to a third for a few frames, after a full twist by up to a half.
- In 36–43 the feet stand still before, between and after the flights. [Steps](STEPS.md) and jumps cannot be joined yet, so there is no run-up.
- The fingers follow `grip`. They are not solved.
- The laws hold from frame to frame, 60 times a second. A finer simulation of the same take-off lands a full twist about 14 degrees away, the other examples within 4.
- The result is a clip. 36–43 cannot react to a push while they play. [44–49](STEPS.md) can.
- Locomotion 08–10 and the saved tracks do not go through the solver. `--check` shows what they need from nowhere.

## Where the ideas come from

The code is new and written for this project. The approach follows published work: spacetime constraints (Witkin and Kass 1988), physical motion from simple animation (Liu and Popović 2002), trajectory optimisation with contacts (Mordatch, Todorov and Popović 2012) and networks trained on optimised trajectories (Mordatch and others 2015). Segment weights follow de Leva (1996).

---

[Ajian Motion](../README.md)
