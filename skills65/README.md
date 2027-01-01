# Full-body controllers

[Preset guide](../docs/PRESETS.md) · [简体中文](../docs/PRESETS.zh-CN.md) · [日本語](../docs/PRESETS.ja.md)

- Use `python motion.py --find stair` to discover a recipe, `--show` to see scalars and `--preset` to synthesize it. `--generate` invokes an on-demand controller without a library clip.
- `presets.json` contains 200 published recipes. `library.json` is the localized index. `inputs.json` stores defaults for generation-only tasks.
- `solve.py` selects a controller in an isolated Python process. The basic interface uses the callables in `controllers.json`. A family can override modules or implement an entry point in `variants/<family>`. Use one process per family.
- `engine/` holds kinematics, body coordination, foot placement and prop solvers. `models/` contains inference weights, fitted curves, control grids and calibration arrays. Learned parameters and procedural rules work together. The training corpus is not bundled. The portable skeleton lives in `rig.json` at the repository root.
- `scenery65.py` captures procedural geometry. JSON includes settings, event timing and available props with positions in metres and XYZW rotations. BVH stores the body in centimetres.
- For a fix, include the exact recipe, the timestamp and the expected result. Run `python tests/smoke.py` and `python build_viewer.py` from the project root. Check results using the skeleton viewer. Keep local character assets out of contributions.
