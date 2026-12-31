# Ajian Motion

For motion requests, read [.agents/skills/ajian-motion/SKILL.md](.agents/skills/ajian-motion/SKILL.md) and the README in the user's language. Run commands from the folder containing motion.py. Use the gait examples for 08–10, or `--route` for continuous speed changes. Use the physics examples 36–43 or `--move` for jumps, flips and leaps. Use 44–49 or a `--move` list of orders for steps, turns, stops and shoves that obey the laws of motion. Keep outputs in unique paths under local/. Keep local character assets and embedded previews out of uploads, commits, and issue reports. Never accept the character agreement for someone else. The engine works without loading the character. A full kit has Start.html one folder above this file.

For code changes, preserve the 51-joint interchange format, run `python tests/smoke.py` and rebuild the character-free viewer with `python build_viewer.py` if its inputs change. Keep all three language editions in sync.
