# Ajian Motion

Keep local character assets and embedded previews out of uploads, commits, and issue reports. Never accept the character agreement for someone else.

## Generating or reusing motions

For motion requests, read the [motion skill](.agents/skills/ajian-motion/SKILL.md) and the README in the user's language. Run commands from the folder containing `motion.py`. Use a new path under `local/` for each output, including test runs. The engine works without loading the character. A full kit has `Start.html` one folder above this file.

- For a numbered example, run `python motion.py --list` and match the number to its example ID. Use the entries marked `gait` for walking, running or sprinting, and `--route` for continuous speed changes.
- To generate a motion from a preset, read the [preset guide](docs/PRESETS.md) in the user's language. Use `--find` to locate a preset, `--show` to inspect its settings and `--preset` to generate it. Multiple presets can share a controller.
- To reuse an existing clip, look in `Motions/JSON` or `Motions/BVH`. Preset generation works without the optional `Motions` folder.

## Developing Ajian Motion

Before changing the project, read the [development workflow](agent-docs/development.md). Check upstream issues, pull requests and active branches for overlapping work. Plan to share ongoing work early with the user's authorization.

For code changes, preserve the 51-joint interchange format and run the smoke test. Rebuild the character-free viewer when its inputs change. See the [contribution guide](CONTRIBUTING.md) for both commands. Keep all three language editions in sync.
