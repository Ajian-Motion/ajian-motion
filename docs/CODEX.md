**English**　 · 　[简体中文](CODEX.zh-CN.md)　 · 　[日本語](CODEX.ja.md)

# Work with Codex

Open the full kit or the source checkout in Codex. Copy one request below. For source-only use, you can export JSON without loading Ajian.

## A first run

> Read AGENTS.md. Find the folder containing motion.py, read .agents/skills/ajian-motion/SKILL.md there, then list the supported examples. Use an isolated local environment. Generate a four-second run at 3.42 m/s. Also export the saved motion 35 with all seven cuts and prop data. Give me two new JSON files, explain which motion was generated and show me how to open them. Keep the character unchanged and local. I will review the license myself.

## Turn during a sprint

> Use the Ajian Motion Skill. Generate a 4.4-second sprint that accelerates to 5.8 m/s and turns 47 degrees to the left while still running. Use seed 2511. Save fresh JSON and BVH files under local/. Check the JSON and tell me how to play it. Leave character consent to me.

[Movement controls](MOTIONS.md)

## A flip under the laws of motion

> Use the Ajian Motion Skill. Generate a backflip with a full twist to the right, 0.6 m high, with seed 7. Then write a new move file for a jump that turns half a circle to the left, and solve it. Save both as JSON under local/ and check each one. Tell me how much force from nowhere is left and how to play them. Leave character consent to me.

[Physics moves](PHYSICS.md)

## A body that catches itself

> Use the Ajian Motion Skill. Write a journey file: stand for half a second, walk at 1.4 m/s, get shoved to the left after four steps, turn 90 degrees to the right three steps later, then stop. Solve it, save the JSON under local/ and check it. Tell me which way the body took after the shove, what the other ways would have cost and how to play it. Leave character consent to me.

[Steps](STEPS.md)

## A body to play with

> Use the Ajian Motion Skill. Build ajian-live.js and let me steer my three.js character with WASD. It should run while I hold Shift and catch itself when something hits it. Play a step sound whenever a foot lands. Leave the character's own file as it is and tell me how to open the page.

[Play it live](LIVE.md)

## A new gesture

> Use the Ajian Motion Skill. Compose a four-second stationary greeting, shifting weight to the right and waving twice with the right hand while nodding once. Save the scene separately. Generate one version with 7 keys and another with 21. Keep the timing identical. Report which commands ran and where to preview both tracks.

[Skill](../.agents/skills/ajian-motion/SKILL.md) · [JSON](FORMAT.md)

---

[Ajian Motion](../README.md)
