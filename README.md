**English**　 · 　[简体中文](README.zh-CN.md)　 · 　[日本語](README.ja.md)　 · 　[Support on Patreon](https://patreon.com/TYDevLab)

# Ajian Motion

**[Preview 500 motions in 3D and download individual BVH or JSON files](https://ajian-motion.github.io/ajian-motion/gallery/)**

[**Community Motion Packs**](https://github.com/Ajian-Motion/ajian-motion/discussions/categories/show-and-tell) · Share or download a set of animations and vote for the whole pack. Check each creator’s license before use.

**6.5.1** · [Full Kit](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Full-Kit.zip) · [500 animations only](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Animations.zip) · [Source + motion library](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Source.zip)

The Full Kit includes Ajian AC02 for preview under [separate character terms](licenses/AJIAN-CHARACTER.md). The generator runs locally with the included parameters. You do not need the original training data, which is not distributed with the generator.

Created by [@ycwdjb599-hub](https://github.com/ycwdjb599-hub) (TY) ❤️

**Start here** · Copy this prompt into Codex or your preferred AI coding agent.

```text
Set up Ajian Motion 6.5 from the main branch of https://github.com/Ajian-Motion/ajian-motion or use my local 6.5 folder. Read AGENTS.md and the bundled Skill. Use an isolated environment and requirements.txt. Run python motion.py --show stairFlow/ArmDownFree, then generate a stair descent with a fresh seed using --preset. Save JSON and BVH to new local files, check the JSON and show me how to load it in index.html or Start.html. I handle any character license myself.
```

**An open-source engine for procedural human animation.** Set a stride, time a wave or reconstruct a gesture from a few poses. Preview the motion on Ajian, then export the result as JSON or BVH.

You can retarget the generated animation to any character with a compatible humanoid rig, **including characters you create yourself**.

## 1,000-star collection

Thank you for 1,000 GitHub stars! This collection features 500 animations, with 311 new selections and 189 from the previous release. Eleven earlier variations remain available by their original CLI IDs. The NPC life filter includes 180 actions for shops, homes, gardens, workshops and performances. Watch someone wrap a gift, turn a page or scatter grain for pigeons.

[Browse the 311 additions](https://ajian-motion.github.io/ajian-motion/gallery/?set=new#basketball/LeftCorner)  ·  [Watch the 180 NPC animations](https://ajian-motion.github.io/ajian-motion/gallery/?set=npc&play=tour#shop/WrapGift)

## 6.5 · Full-body motion · 500 ready-to-use animations

Try a sprint up the stairs, a sharp turn or a vault. Change the inputs and generate a new take from the same controller.

Open index.html from source or Start.html in the Full Kit. The viewer features 48 examples. Click **500 Presets** and select Motions/JSON once per session. Browse the files directly in **Motions/index.html**.

The library contains 500 distinct body tracks with matching JSON and BVH files. The 30 featured full-body examples are part of that set. Try 36 for stairs, 37 for a sprint turn, 38 for a vault and 65 for continuous parkour. JSON includes available prop paths. BVH contains skeletal motion in centimetres.

[6.5 · ZIP](https://github.com/Ajian-Motion/ajian-motion/archive/refs/heads/main.zip)  ·  [JSON + BVH](https://github.com/Ajian-Motion/ajian-motion/tree/main/Motions)  ·  [Preset guide](docs/PRESETS.md)


The viewer opens in English the first time. You can switch to Simplified Chinese or Japanese in the upper right. Choose **Skeleton only** to preview without the character.

[Quick start](docs/START.md)　·　[Codex prompts](docs/CODEX.md)　·　[Motion catalog](docs/MOTIONS.md)　·　[Contribute](CONTRIBUTING.md)

https://github.com/user-attachments/assets/8c3f7da9-b5dd-4124-b28f-92c16dbbc24f

*Ajian Motion · 15-second Blender showcase with custom choreography and facial animation.*

> The [MIT license](LICENSE) covers the engine, example motions and standalone motion data generated from the bundled inputs. Ajian AC02 has [separate, non-commercial terms](licenses/AJIAN-CHARACTER.md). The source archive contains no character.

## Start with a movement

Extract the full kit. Open **Start.html** in desktop Chrome or Edge with WebGL 2. Read the character terms and choose **Start with Ajian**. No installation is needed to watch.

| Try | What to look for |
| --- | --- |
| **08 · Coordinated run** | Switch to Side. Watch the arms move against the stride. |
| **12 · Turn and wave** | Drag to a three-quarter view and follow the head, shoulders and hand. |
| **17 · From low to high** | Slow the lift to 0.5× and watch the knees straighten as the cup rises. |
| **35 · Quick wrist chops** | Choose Hands for a close-up of the seven cuts. Choose Overview to pull back. |

## Make your own with Codex

Open the extracted folder in Codex and paste this request. The [bundled Skill](.agents/skills/ajian-motion/SKILL.md) describes the supported controls.

> Read AGENTS.md and the Ajian Motion Skill. Make a new four-second greeting. Shift the weight slightly to the right, then have the character wave twice with her right hand while nodding once. Keep both feet planted. Save the editable scene and generated JSON in a new local folder and show me how to preview them. Leave the character agreement to me.

## Work from the command line

Use Python 3.10 or 3.11 with NumPy and SciPy. For pose reconstruction, also install Node.js (tested with Node 24). Follow the [setup instructions](docs/START.md), then run these commands from the directory containing `motion.py`.

```sh
python motion.py --list
python motion.py --example run --seconds 4 --speed 3.42 --turn 60 --out local/run.json
python motion.py --example 06-wave --out local/wave.bvh
python motion.py --check local/run.json
```

Choose **Open motion** and select `local/run.json`. Import the BVH into a compatible animation editor. Use a new output name on each run. `--check` measures a finished clip against the floor and gravity and names the times to watch. See [Check a motion](docs/CHECK.md).

**Optional dialogue gestures**　Add a [timed hand gesture](docs/FORMAT.md#show-a-location-and-a-width) to point, show a width or emphasize a word. Omit `gesture` to keep the existing motion. Try [the six-second scene](docs/hands.json).

## What 6.5 does

- **Generate** Walk, run or sprint through a curve. Change pace on a single continuous route. Compose gestures from timed events such as a look, weight shift or wave.
- **Reconstruct** planted-foot motion with 7, 13 or 21 key poses. The default is 21. The [6.3 pose-reconstruction model](model/MODEL.md) was trained on synthetic trajectories.
- **Reuse** 15 saved motion tracks. The viewer plays these as authored. Changing the reconstruction setting affects custom input only.
- **Export** 51 joints. JSON can keep prop paths. BVH carries body motion alone. Transfer to a compatible VRM is experimental.

The public tools accept motion data and timed events. Video capture, lip sync and facial performance need separate tools. Object contact can require editing.

## Where we’re going

We’re working on smoother transitions, more convincing hand contact and full-body coordination. A small example that shows where motion breaks down is particularly useful. See [Contributing](CONTRIBUTING.md).

Personal, non-commercial tests and sharing non-commercial renders of Ajian are allowed. Keep the character, embedded player and full kit local. Do not modify, redistribute or use the character commercially.

[Motion format](docs/FORMAT.md)　·　[Changes](CHANGELOG.md)　·　[Licenses](NOTICE.md)
