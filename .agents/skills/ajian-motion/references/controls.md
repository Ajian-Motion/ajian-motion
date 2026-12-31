# Local animation controls

Use the project root as the working directory. Read examples/index.json for the exact names, durations and gait recipes. Each command below creates a new file. Change the output name if it exists.

```sh
python motion.py --list
python motion.py --example 06-wave --out local/turn-wave.json
python motion.py --example chop-wrist --out local/cuts.json
python motion.py --example run --speed 3.42 --seconds 4 --turn 60 --seed 244 --out local/run.bvh
python motion.py --route docs/day1-route.json --out local/route.json
python motion.py --example backflip --set height=0.6 twist=360 --seed 7 --out local/twist.json
python motion.py --move docs/leap.json --out local/leap.json
```

## Dispatch

- **Reconstruction** • custom planted-foot input accepts --keys 7, 13 or 21. The selected library contains gait and stored tracks. Leave --keys off when using --example.
- **Gait** • `--example walk` at 0.85–1.48 m/s, `run` at 1.92–4.05 or `sprint` with a peak of 4.10–6.20. Set `--speed` and `--seconds` (1.5–9). Set `--turn` to a total angle in degrees from −180 to 180, measured from the actor’s perspective. Positive turns right. For repeatability set `--seed` to an integer from 0 to 4294967295. Read a clip's `stride` metadata for its settings.
- **Route** • use [the recipe](../../../../docs/day1-route.json) and [the controls](../../../../docs/MOTIONS.md#turning-and-changing-pace) for starts, stops and changes of speed along one path. Copy the recipe to a new local file and edit `levels` and `turns`. Keep headings continuous and place them by distance. If the turn is too sharp, spread it out. Only `--seed` can override the route from the command line. Do not pass these controls to a stored track or a timed scene.
- **Physics** • `--example jump`, `backflip`, `full-twist`, `front-flip`, `side-flip` or `spin-jump` with `--set NAME=VALUE …` and `--seed`. `--move FILE` solves a new recipe of key poses and floor times. `star-jump` and `leap` are such recipes. See [the settings and the words of a pose](../../../../docs/PHYSICS.md#generate-a-move). Only the soles can push, so cartwheels, falls and props are out of reach. Do not pass `--speed`, `--turn` or `--seconds`.
- **Steps** • `--example shove`, `shove-side`, `shove-run`, `walk-turn` or `run-stop` with `--set NAME=VALUE …` and `--seed`. `errand` is a list of orders. `--move FILE` solves a new list: stand, walk, run, turn, shove, and steps or seconds until the next order. See [the settings and the words of an order](../../../../docs/STEPS.md#give-orders-on-the-command-line). The floor is flat, the body never falls and it cannot follow a route file. Do not pass `--speed`, `--turn` or `--seconds`.
- **Tracks** • 06-wave, 04-shoes, tray-stop, run-hello, raise-cup, offer-left, set-case, forward, back, left, right, open, align, sit, chop-wrist. These replay saved trajectories. Use the Hands view on 35. Its knife, cucumber and grip timing come from the matching cutting take.
- **Timed input** • read docs/FORMAT.md. Explicit poses use --input. A full moving trajectory can be loaded directly into the viewer. Passing it to the planted-foot solver will fail.
- **Check** • `python motion.py --check FILE` measures a finished JSON clip: planted feet, pops, finger joints, gravity and standing balance. Add --out for the measurements as JSON. See docs/CHECK.md for the limits.
- **Transfer** • for a user-supplied compatible VRM, append --vrm FILE --avoidance 0.5 and choose an .npz output. This experimental bridge adjusts the arms for supported skirt rigs. Use 0 for no avoidance. The web viewer takes neutral motion JSON only.

## Scene recipe

Use --scene with an editable JSON file the user supplies or you author. A scene has a plain label, seconds in 1.2–18 and an events array. Use side left or right from the actor's perspective. Angles use degrees, distances metres. Times start at 0.01 seconds or later. End each event at least 0.01 seconds before the clip ends. Prefer a short lead and recovery. Check movement/compose.py for limits and accepted fields.

| Kind | Fields beyond kind, at and duration |
| --- | --- |
| look | yaw, pitch, roll |
| nod, shake | amount, cycles |
| bow | amount |
| shift | side, amount |
| wave | side, cycles, size, yaw |
| arm | side, lift, spread, bend, twist, wrist, roll |
| gesture | form, purpose, side, locus, visibility, knowledge, referent, feature, range, emphasis |
| squat | depth |
| rotate | joint, xyz in degrees |
| walk | count, stride, side |

Use at least 0.86 s for an arm gesture. Limit waves to 1.8 cycles/s. A walking scene accepts a single walking passage with 2–14 steps, 0.42–0.92 seconds per step, 0.15–0.54 m stride. Allow 0.24 s before and 0.28 s after it. This route bypasses the planted-foot model. Face controls and arbitrary text-to-motion are outside the portable skeleton interface.

Dialogue can use a pause, gaze, nod, or hand movement. Add a `gesture` event only when the requested performance calls for one. The `auto` form acts within that cue. Use [conversational gestures](../../../../docs/FORMAT.md#show-a-location-and-a-width) for a point, a palm, a mimed grip, a width, a traced path, a landmark or a beat. Allow 0.86 s or more. Specify a visible target and direction for a point. Check both hands are free for a width or landmark. A hold extends an existing gesture. Inspect the decisions with `movement.gesture_pose.plan_scene(events)` when a hand stays quiet.
