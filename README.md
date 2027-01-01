**English**　 · 　[简体中文](README.zh-CN.md)　 · 　[日本語](README.ja.md)　 · 　[Support on Patreon](https://patreon.com/TYDevLab)

# Ajian Motion

Created by [@ycwdjb599-hub](https://github.com/ycwdjb599-hub) (TY) ❤️

**Start here** · Copy this prompt into Codex or your preferred AI coding agent.

```text
Set up Ajian Motion for me. Download the Full Kit ZIP and SHA256SUMS.txt from
https://github.com/Ajian-Motion/ajian-motion/releases/latest
Verify the ZIP's SHA-256, then extract it into a new folder.
Read AGENTS.md and ajian-motion/.agents/skills/ajian-motion/SKILL.md.
Use an isolated environment. Keep the character files local and unchanged.
Generate a 4-second run as JSON. Open Start.html and show me how to load it.
I'll review and accept the character license myself.
Then ask me what motion I'd like to create next.
```

**An open-source engine for procedural human animation.** Set a stride, time a wave or reconstruct a gesture from a few poses. Preview the motion on Ajian, then export the result as JSON or BVH.

You can retarget the generated animation to any character with a compatible humanoid rig, **including characters you create yourself**.

**[Download the full kit · v6.4.0](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.4.0/Ajian-Motion-6.4.0-Full-Kit.zip)**　 Includes Ajian AC02 · 18 motions · Offline viewer

**Day 1 · Walk, run and sprint.** Select 08, 09 or 10, choose straight, left or right, then use **Copy prompt** to regenerate that movement with Codex. Adjust the angle, speed or duration in the prompt.

**[Get the nine motions · JSON + BVH](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.4.0/Ajian-Motion-6.4.0-Day1-Motions.zip)**　·　[Movement controls](docs/MOTIONS.md)

**New · Play it live.** Open **Play it yourself**, steer with WASD and shove the body whenever you like. It works out every reaction in about a hundredth of a second. One script puts it into your own game, with a whole crowd if you want. [Play it live](docs/LIVE.md)

**New · Moves solved by physics.** Open 36–41 and drag a slider. Jumps, flips, twists and a leap come from a solver that allows only what gravity, the floor and muscles can do. No recording is involved. [Physics moves](docs/PHYSICS.md)

**New · Shove it.** Open 47, press on the body, drag and let go. It weighs several ways to step and catches itself with the one that costs it least. [Steps](docs/STEPS.md)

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
| **Play it yourself** | Run, turn sharply and shove the body while it is still turning. |
| **37 · Backflip** | Drag Height, Twist or Gravity. Watch the flip settle while the force from nowhere falls. |
| **47 · Walk, turn and stop** | Drag from the body to shove it. Watch where it puts its feet. |

## Make your own with Codex

Open the extracted folder in Codex and paste this request. The [bundled Skill](.agents/skills/ajian-motion/SKILL.md) describes the supported controls.

> Read AGENTS.md and the Ajian Motion Skill. Make a new four-second greeting. Shift the weight slightly to the right, then have the character wave twice with her right hand while nodding once. Keep both feet planted. Save the editable scene and generated JSON in a new local folder and show me how to preview them. Leave the character agreement to me.

## Work from the command line

Use Python 3.10 or 3.11 with NumPy and SciPy. For pose reconstruction and physics moves, also install Node.js (tested with Node 24). Follow the [setup instructions](docs/START.md), then run these commands from the directory containing `motion.py`.

```sh
python motion.py --list
python motion.py --example run --seconds 4 --speed 3.42 --turn 60 --out local/run.json
python motion.py --example 06-wave --out local/wave.bvh
python motion.py --example backflip --set height=0.6 --out local/backflip.json
python motion.py --check local/run.json
```

Choose **Open motion** and select `local/run.json`. Import the BVH into a compatible animation editor. Use a new output name on each run. `--check` measures a finished clip against the floor and gravity and names the times to watch. See [Check a motion](docs/CHECK.md).

**Optional dialogue gestures**　Add a [timed hand gesture](docs/FORMAT.md#show-a-location-and-a-width) to point, show a width or emphasize a word. Omit `gesture` to keep the existing motion. Try [the six-second scene](docs/hands.json).

## What 6.4 does

- **Generate** Walk, run or sprint through a curve. Change pace on a single continuous route. Compose gestures from timed events such as a look, weight shift or wave.
- **Solve** jumps, flips, leaps and moves you write yourself under the laws of motion. See [Physics moves](docs/PHYSICS.md).
- **Play** the body in real time, in the viewer or in a game of your own. See [Play it live](docs/LIVE.md).
- **Step** Give orders to walk, run, turn and stop, or shove the body. It picks its own footfalls. See [Steps](docs/STEPS.md).
- **Reconstruct** planted-foot motion with 7, 13 or 21 key poses. The default is 21. The [The 6.3 pose-reconstruction model](model/MODEL.md) was trained on synthetic trajectories.
- **Reuse** 15 saved motion tracks. The viewer plays these as authored. Changing the reconstruction setting affects custom input only.
- **Export** 51 joints. JSON can keep prop paths. BVH carries body motion alone. Transfer to a compatible VRM is experimental.

The public tools accept motion data and timed events. Video capture, lip sync and facial performance need separate tools. Object contact can require editing.

## Where we’re going

We’re working on smoother transitions, more convincing hand contact and full-body coordination. A small example that shows where motion breaks down is particularly useful. See [Contributing](CONTRIBUTING.md).

Personal, non-commercial tests and sharing non-commercial renders of Ajian are allowed. Keep the character, embedded player and full kit local. Do not modify, redistribute or use the character commercially.

[Motion format](docs/FORMAT.md)　·　[Changes](CHANGELOG.md)　·　[Licenses](NOTICE.md)
