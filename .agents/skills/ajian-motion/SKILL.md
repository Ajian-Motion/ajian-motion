---
name: ajian-motion
description: Generate, adapt and preview procedural humanoid motion with Ajian Motion 6.5. Use for gesture recipes, turns and changes of speed, timed pose reconstruction, 500 motion presets including stairs, turning and tool use, 48 featured examples including wrist-led chopping, JSON or BVH export, and optional local VRM transfer. 适用于阿笺动作生成、关键姿势重建、步态、动作模板和骨骼导出。モーションの生成、プレビュー、ポーズ補間、書き出しに使用します。
---

# Ajian Motion

Find the toolkit root by walking up from this skill to the directory containing motion.py and examples/index.json. If this skill was installed separately, use the user's checkout. Check the project README and run `python motion.py --list` from there. Use the environment with NumPy and SciPy, plus Node for pose reconstruction. The supplied test character is Ajian AC02. Use the kit's Start.html for preview. If this workspace contains only engine sources, use index.html and let the user choose their Ajian-AC02.ajian file.

Keep the original menu numbers. For a request by number, resolve 08–35 in examples/index.json and 36–65 in examples/expanded/index.json. Number 35 is the seven-cut wrist-led take. Use the whole JSON for object playback. Export BVH only when body motion on its own is wanted.

## Full-body presets in 6.5

Read docs/PRESETS.md in the user's language. For an extracted Full Kit use its ajian-motion directory. For a source checkout work next to motion.py. Use the user's local folder first. Only download if requested. Never replace an installed 6.5 with an older release.
For "use this animation" offer the matching file under Motions/JSON or Motions/BVH. For "generate" actually run the generator. Use python motion.py --find stair and python motion.py --show stairFlow/ArmDownFree. Example:

```sh
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.json
python motion.py --check local/descent.json
```

Use --describe and --generate for on-demand suitcase, bucket, crate, pickup, pickup-run and shovel actions. These have no library examples. For lifting, weight is a fraction of body mass, fill is 0 to 1 and side=1 is the right hand. The JSON includes available objects, the BVH is body-only. Inspect time, support and wrist motion in the viewer. The checker assumes flat ground and may flag stair or seated poses. State limitations where an object, contact or style has no corresponding controller.

## NPC life

Run `python motion.py --find npc` for the 180 activity presets. Inspect the selected ID with `--show`. Example: `python motion.py --preset shop/WrapGift --set tempo=1.1 --out local/wrapped.json`. Tempo ranges from 0.75 to 1.25. For a new gesture, compose a timed scene, and keep its JSON next to the exports. A prop or interaction that is not supported by a recipe can require a new task controller.

## Make the requested movement

Use the bundled viewer for previews unless the user requests a custom interface. Open the full kit's `Start.html` or the source checkout's `index.html`, then use **Open motion** for the generated JSON. **Skeleton only** works without character assets or consent. Leave the character agreement to the user. The viewer remembers their choice locally.

1. Read [Controls](references/controls.md) for the relevant example, accepted ranges and export paths. Match intent to a controller. Preserve the requested side, timing, distance, object, destination and ending. Describe any approximation.
2. For walking, running or sprinting choose 09, 08 or 10 with the requested pace and signed turn. Use one `--route` for continuous changes of pace. Keep existing `--scene` walk events on the timed scene path. For other requests choose the relevant example. For an original gesture, write a new scene under local/ using the event schema in Controls. Coordinate weight, torso, gaze direction and hands with overlapping timing. Give the off-hand a purpose or leave it relaxed. Avoid mandatory extra steps or exaggerated arm swings.
3. Use the actual command line. For stationary work start with 21 key poses. Honor a requested 7 or 13. A moving gait and a complete trajectory have separate routes. An explicit timed card already supplies its own keys. Keep original examples unchanged and use fresh output names.
4. Export the neutral JSON first for the viewer, then BVH if requested. Inspect duration, finite rotations and contacts relevant to the request. Run `python motion.py --check` on the JSON and look at each time it names. If a browser is available, inspect the motion at normal speed and check the transition of interest. State which checks actually ran. Give the user the output location and a quick way to see it in Start.html via Open motion (index.html for a source-only checkout).
5. Explain whether the result came from a new event recipe, a gait controller, reconstruction of an example, or a stored trajectory. If a task needs a new controller, flag the missing constraint. Do not pass off a similar template as the requested action.

## Character boundary

Use Ajian AC02 for previews. Never create a substitute character. If the file is missing, keep the motion output and say which file is needed. Read licenses/AJIAN-CHARACTER.md before directing someone to the character. Let the recipient personally accept the terms in the player and use their local file if prompted. Never accept for them or redistribute, alter, embed or upload their character assets. For commercial use choose a character the user can license independently. Keep exports and private files out of source control. This workflow grants no publishing permission.
