# Ajian Motion

For motion requests, read [.agents/skills/ajian-motion/SKILL.md](.agents/skills/ajian-motion/SKILL.md) and the README in the user's language. Run commands from the folder containing motion.py. Use the gait examples for 08–10, or `--route` for continuous speed changes. Keep outputs in unique paths under local/. Keep local character assets and embedded previews out of uploads, commits, and issue reports. Never accept the character agreement for someone else. The engine works without loading the character. A full kit has Start.html one folder above this file.

For code changes, preserve the 51-joint interchange format, run `python tests/smoke.py` and rebuild the character-free viewer with `python build_viewer.py` if its inputs change. Keep all three language editions in sync.

For version 6.5, read docs/PRESETS.md or its Chinese or Japanese edition. Look up numbers 36–65 in examples/expanded/index.json. Use --find, --show and --preset to generate new motions. The 500 preset recipes work without the optional Motions folder. For a request to reuse a clip, use Motions/JSON or Motions/BVH. Never assume a named preset is a separate action class. Test output paths must be new.

## Reviewable changes

Start from the current main branch. Check open issues and pull requests for work on the same files. Keep a feature, its tests and related documentation together on a focused branch. Link the issue in the PR and open a draft early for changes to shared interfaces.

Keep new source and authored data readable. Use multiline formatting for structured data. Generate local previews under local/ or dist/. Keep bulk regenerated files in a separate commit or release PR. Include the regeneration command and any changed preset IDs so a reviewer can reproduce the change. Keep hand-authored inputs, license notices and required tests visible in review.
