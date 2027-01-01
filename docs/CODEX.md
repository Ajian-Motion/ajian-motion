**English**　 · 　[简体中文](CODEX.zh-CN.md)　 · 　[日本語](CODEX.ja.md)

# Work with Codex

[6.5 · Preset guide](PRESETS.md)　Try a sprint up the stairs, a sharp turn or a vault. Change the inputs and generate a new take from the same controller.

Open the full kit or the source checkout in Codex. Copy one request below. For source-only use, you can export JSON without loading Ajian.

## A first run

> Read AGENTS.md. Find the folder containing motion.py, read .agents/skills/ajian-motion/SKILL.md there, then list the supported examples. Use an isolated local environment. Generate a four-second run at 3.42 m/s. Also export the saved motion 35 with all seven cuts and prop data. Give me two new JSON files, explain which motion was generated and show me how to open them. Keep the character unchanged and local. I will review the license myself.

## Turn during a sprint

> Use the Ajian Motion Skill. Generate a 4.4-second sprint that accelerates to 5.8 m/s and turns 47 degrees to the left while still running. Use seed 2511. Save fresh JSON and BVH files under local/. Check the JSON and tell me how to play it. Leave character consent to me.

[Movement controls](MOTIONS.md)

## A new gesture

> Use the Ajian Motion Skill. Compose a four-second stationary greeting, shifting weight to the right and waving twice with the right hand while nodding once. Save the scene separately. Generate one version with 7 keys and another with 21. Keep the timing identical. Report which commands ran and where to preview both tracks.

[Skill](../.agents/skills/ajian-motion/SKILL.md) · [JSON](FORMAT.md)

---

[Ajian Motion](../README.md)
