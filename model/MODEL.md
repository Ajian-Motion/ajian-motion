**English**　 · 　[简体中文](MODEL.zh-CN.md)　 · 　[日本語](MODEL.ja.md)

# Motion 6.3 · Synthetic reconstruction model

The supplied model helps interpolate upper-body trajectories between sparse poses. The surrounding solver applies the skeleton and leg constraints. The model has 636,118 parameters. Browser inference uses runtime/sparse.js. The reconstruction CLI uses Node. The curated viewer plays the selected tracks directly and requires no network weights. Gait controllers and recorded project examples have their own playback paths.

## Provenance

This build uses weights trained from synthetic trajectories created by learning/synthetic.py. It ships no third-party motion library or private research checkpoint. This checkpoint has different training inputs from the internal experiments. Treat visual comparisons with a previous private build as a separate test.

The recorded training run uses seed 6413 and a batch of 96 for 2,400 steps. Its split contains 12,288 training examples, 768 validation examples and 1,024 held-out synthetic examples. See [metrics](metrics.json). The error columns use arm lengths, and arm lengths per tick for velocity. The included test rows for 3, 5 and 7 poses cover the training evaluation procedure. They do not measure a human preference for the CLI’s 7, 13 or 21 settings.

## Reproduce locally

From the program folder with Python, NumPy and PyTorch installed, run `python learning/train.py local/trained`. Use a new destination. Training can use CPU or an available CUDA device. Floating point results may vary. Keep the supplied checkpoint intact while comparing results. For an alternate build use a separate checkout, substitute its model/synthetic.json, then run `python build_viewer.py` and `python tests/smoke.py`.

No character file is needed for training. The included model and generated training code are covered by the program's MIT license. See [the license map](../NOTICE.md).

## Move experts

`moves.json` holds five small networks for the [physics moves](../docs/PHYSICS.md), one for each built-in skill. They follow the idea of one expert per category. An expert hears the settings of a move and six small habits, and answers with the whole movement: 54 numbers at 61 moments before, during and after the flight. The first three say where the mass centre is, the others give the pose around it. In the air the mass centre is set on an exact parabola, so the answer falls as it should before any solving. An expert mixes 40 movement shapes with about 7,800 trained weights. The solver then makes the whole movement obey the laws of motion.

**Why the mass centre.** In a flip the hips race around the mass centre, so a small slip in the pose looks like a great force. On 72 backflips they had never practised, experts trained on the same lessons to give the path of the hips left 0.44 body weights from nowhere (middle value). With the path of the mass centre they leave 0.07.

**Provenance.** The experts learned only from movements that the solver found by itself, starting from short written recipes and a skeleton with weight. No recording, no clip of this library and no other model was used. In the first round the solver worked from the written poses alone, on 240 random settings per skill. The two later rounds each started from the experts of the round before and solved 480 other settings per skill. The published experts learned from the third round. Only movements with less than 0.008 body weights from nowhere became lessons.

**On settings they never practised.** 15% of the lessons were held back. The middle value of 12 of them for each skill, before the solver starts:

| Skill | Written poses | Nearest known move | Quadratic fit of the same lessons | Expert | Solver steps, from poses and from the expert |
| --- | ---: | ---: | ---: | ---: | ---: |
| Jump | 0.86 | 0.09 | 0.04 | 0.05 | 32 · 15 |
| Backflip | 1.22 | 0.09 | 0.08 | 0.08 | 36 · 20 |
| Front flip | 1.09 | 0.09 | 0.06 | 0.05 | 47 · 29 |
| Side flip | 1.76 | 0.06 | 0.04 | 0.04 | 41 · 14 |
| Spin jump | 0.72 | 0.04 | 0.05 | 0.04 | 28 · 14 |

The numbers are force from nowhere in body weights. Speaking of the mass centre helps all of them, so even a plain quadratic fit does well. The expert comes closest to the solved movement, most clearly in the backflip and the front flip. There its joints are 4 to 5 cm off, those of the quadratic fit 6 to 7 cm. The nearest known move needs about as many solver steps as the expert and in three of the five skills fewer, but it would have to carry all 2,400 lessons, more than ten times the size. The solver brings every start below 0.01.

The experts practised on Earth only. With another gravity the guess is rougher. For a backflip it leaves about 0.4 body weights on Mars and 2.3 on the Moon. That is still less than half of what the written poses leave, so the solver starts from it there too.

**Reproduce.** These commands made the published file, in 42 minutes on an Apple M5 Max. They need PyTorch and a shell like those of macOS and Linux. `--workers` is part of the recipe, because every worker draws its own settings. Another version of Node or PyTorch may change the numbers a little.

```sh
mkdir -p local/moves
python -m movement.body local/moves/body.json
for skill in jump backflip frontflip sideflip spin; do
  node learning/moves_teacher.js local/moves/body.json $skill 240 local/moves/1 --workers 12
done
python learning/moves_student.py local/moves/body.json local/moves/1 --out local/moves/1.json
for round in 2 3; do
  for skill in jump backflip frontflip sideflip spin; do
    node learning/moves_teacher.js local/moves/body.json $skill 480 local/moves/$round --model local/moves/$((round-1)).json --batch $((round-1)) --workers 12
  done
  python learning/moves_student.py local/moves/body.json local/moves/$round --out local/moves/$round.json --exam local/moves/exam-$round.json
done
node learning/moves_exam.js local/moves/body.json local/moves/exam-3.json local/moves/3.json
```

Copy `local/moves/3.json` to `model/moves.json` in a separate checkout, then run `python build_viewer.py` and the tests. A new skill is a recipe in `runtime/moves.js` with its ranges. It works without an expert from the first day and gets faster with one.

## Steady steps

`gaits.json` is a table for [steps](../docs/STEPS.md), not a network. In 22 kB it holds standing, walking at nine speeds from 0.6 to 2.2 m/s and running at eight from 1.8 to 5 m/s. Every entry is one step that can go on for ever: how long it takes, when heel, ball and toes meet and leave the floor, and eight poses of 54 numbers. The next step is its mirror image.

**Provenance.** The solver found all of them by itself from a skeleton with weight, the laws of motion, a few habits and the prices of effort in `runtime/steps.js`. No recording, no clip of this library and no other model was used. The prices were tuned. See [what steps leave out](../docs/STEPS.md#what-it-leaves-out).

**In between.** At a speed that is not in the table the solver starts from a mix of its two neighbours. In the tests such a mix needs at most 0.04 body weights from nowhere, and the solved step less than 0.003.

**Reproduce.** This takes about half a minute on an Apple M5 Max.

```sh
mkdir -p local/steps
python -m movement.body local/steps/body.json
node learning/gaits_teacher.js local/steps/body.json local/steps/gaits.json
```

Copy the result to `model/gaits.json` in a separate checkout, then run `python build_viewer.py` and the tests.

---

[Ajian Motion](../README.md)
