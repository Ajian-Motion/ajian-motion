**English**　 · 　[简体中文](FORMAT.zh-CN.md)　 · 　[日本語](FORMAT.ja.md)

# Motion inputs and exports

## Full tracks

Use examples/06-wave.json as a reference. Each JSON clip contains duration in seconds and poses at equally spaced times including both endpoints. A row has 207 finite numbers. The first three are the pelvis position in metres. The next 51 groups of four are local rotation quaternions in XYZW order, relative to the portable rest pose in rig.json. The coordinate system uses +Y up, +Z forward and +X toward the actor's right. Read the ordered ids and names in rig.json. The ids are sparse. They index the parent and rest tables, not columns of a pose row. Normalize rotations and keep quaternion signs continuous over time.

The optional props dictionary is keyed by object name. Each entry has shape, numeric parameter and xyz_xyzw samples. Those samples run from the start to the end of the clip independently of the pose count. See examples/raise-cup.json. The viewer draws simplified objects. Hand contact and expression tracks are not solved by importing a prop.

The viewer accepts dense JSON via Open motion. It validates the frame count, duration, finite values and quaternion norms. Export JSON saves body motion, prop paths and limited motion metadata. The Ajian mesh and bind data stay out of those exports.

Generated gait and route clips carry an optional `stride` object with generation settings. For a route, use the object at `stride.route` as the recipe. Load the full output with **Open motion**. See [locomotion](MOTIONS.md#turning-and-changing-pace).

Physics moves carry a `move` object with the skill and its settings or the label of the recipe, the gravity and the force from nowhere that is left. Next to `poses`, `floor` holds twelve numbers for every pose: for the left foot and then the right, the push of the floor (x, y, z in body weights) and the point where it presses (x, y, z in metres). To write a move, see [Physics moves](PHYSICS.md#write-your-own-move).

In [clips that find their own steps](STEPS.md), a journey keeps its list in `move.orders`. `move.chose` says for every order when it began, which way the body took and the price of each way it tried. Only the difference between two prices has a meaning. `shoves` lists the pushes from outside: `from` is the first frame, and every row of `rows` holds the force (x, y, z in body weights) and the point where it acts (x, y, z in metres).

## Chopping

For chop-wrist keep the kitchen block and knife trajectory together. They carry seven contact times, blade poses, slice positions and the timing of the hand controls. On import the player uses the bundled cutting stage with the matching frame count and duration. The local AC02 file supplies the grip shapes and skinning. BVH contains body animation only.

## Reconstruction and controllers

Use --input with planted-foot poses lasting 0.1 to 30 seconds. For explicitly timed sparse input add a grid field with 3 to 21 strictly increasing integer ticks from 0 to 40. The first must be 0 and the last 40. Leave at least two ticks between neighbors. Pass exactly one pose per tick and omit --keys. The normalized time of a tick is its value divided by 40. Render to JSON before opening in the viewer.

For dense input, --keys accepts 7, 13 or 21. The engine samples a 41-tick timeline before selecting keys. At 21 poses the required two-tick spacing fills that grid with every second tick. The other counts permit different spacings. Time is unchanged. Foot travel belongs in a gait controller, a walking event or a complete track.

Use --scene with a new JSON recipe in local/. One scene describes one clip. See [controls](../.agents/skills/ajian-motion/references/controls.md) for timing and limits.

## Other outputs

- BVH contains 51 joints. Offsets and translation use centimetres. Rotations use ZXY degrees. It contains no character, prop geometry or facial rig.
- An experimental --vrm path accepts a user-owned compatible local humanoid model with --out local/target.npz. Use --avoidance in [0,1] to vary clearance. The NPZ contains frames, seconds, hips_index, parents and names. It is for external tools. Start.html always previews Ajian. This option is outside the AC02 release checks.


## Try a timed greeting

Save this as `local/hello.json` in the engine directory. Use a fresh output path.

```json
{
  "label": "Hello",
  "seconds": 4,
  "events": [
    {
      "kind": "shift",
      "at": 0.2,
      "duration": 3.45,
      "side": "right",
      "amount": 0.025
    },
    {
      "kind": "wave",
      "side": "right",
      "at": 0.55,
      "duration": 2.9,
      "cycles": 2,
      "size": 0.64
    },
    {
      "kind": "nod",
      "at": 1.1,
      "duration": 0.86,
      "cycles": 1,
      "amount": 8
    }
  ]
}
```

```sh
python motion.py --scene local/hello.json --keys 21 --out local/hello-21.json
```

## Show a location and a width

Hand gestures are optional in dialogue. Add a `gesture` event only where a hand movement helps convey the line. You can also use a nod, a look or a pause on its own. `form: auto` selects a gesture for that event only.

The [editable scene](hands.json) points left, holds the point, then shows the width of a gate with both hands. At 4.8 s the same detail comes up again. The hands stay down. Change the last feature to `height` and generate another file to see a new gesture.

```sh
python motion.py --scene docs/hands.json --out local/hands.json
python motion.py --check local/hands.json
```

Choose **Open motion** and inspect the index finger at 1.0 s and palm spacing at 3.6 s. A `gesture` event needs `at` and `duration` (at least 0.86 s including recovery). All other fields are optional. Defaults appear first.

| Field | Values |
| --- | --- |
| `form` | `auto`, `point`, `extent` (width), `palm`, `handle` (mime), `path`, `landmark` (one hand traces past the other), `beat`, `hold` |
| `purpose` | `inform`, `quiet`, `reason`, `ask`, `offer`, `contrast`, `correct`, `emphasize`, `repair`, `confirm`, `search` |
| `side` | `auto`, `left`, `right` for the leading hand |
| `locus` | `unknown`, `left`, `right`, `center` from the speaker's perspective |
| `visibility` | `unknown`, `visible`, `hidden` for the listener |
| `knowledge` | `unknown`, `new`, `shared`, `disputed` for the feature |
| `referent`, `feature` | 1–48 characters each. Omit or use `-` for unknown. |
| `range`, `emphasis` | 0–1, default 0.5 and 0. Range scales the gesture. Emphasis tightens the lead fingers. |

A point requires `visible` and a supplied or remembered direction. Automatic `inform` can omit an established feature. Use `new` to show it again. `quiet` and `confirm` request no stroke. A `hold` or `search` can extend a matching gesture that overlaps or ends exactly at its start.

Arm, wave and arm rotation events reserve their side first. Gestures then claim free hands in time order, with input order breaking ties. A blocked request warns and leaves the existing motion alone. Both `extent` and `landmark` require two hands. The planner uses timed descriptions without speech analysis, collision detection or prop contact. Use `movement.gesture_pose.plan_scene(events)` to inspect the choices. For planted scenes, `--keys` controls body reconstruction. The engine then applies the timed hand movements at the output frame rate. Walking scenes use their own frame-by-frame controller.

---

[Ajian Motion](../README.md)
