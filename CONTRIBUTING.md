**English**　 · 　[简体中文](CONTRIBUTING.zh-CN.md)　 · 　[日本語](CONTRIBUTING.ja.md)

# Contributing to Ajian Motion

## Show us the motion

Open an issue with the version, operating system, browser or Python and Node versions, and the command or menu number. Describe what you expected, what happened and the exact time to watch. A short permitted render and a small, shareable input help us reproduce it. For example, tell us when a planted heel slides or a wrist snaps on contact. `python motion.py --check FILE` prints such times for a JSON clip. See [Check a motion](docs/CHECK.md).

## Send a change

1. Work in a fork on a focused branch. Keep local work in `local/`. Discuss changes to the interchange format first.
2. Follow the [quick start](docs/START.md). In an active project environment run `python tests/smoke.py`. If viewer inputs changed, run `python build_viewer.py` as well. Keep the viewer free of character data.
3. Open a pull request. Explain the original problem, your approach, how to reproduce it, what you tested and any limitations. Note the origin and license of new data or dependencies.

English, Chinese and Japanese reports are welcome. Only contribute material you may share under the project’s terms. Never attach Ajian model or prop files, embedded viewers, private animation libraries, credentials or the full kit. The [license map](NOTICE.md) describes the boundaries.

## Review a change before release

Check [open issues](https://github.com/Ajian-Motion/ajian-motion/issues) and [pull requests](https://github.com/Ajian-Motion/ajian-motion/pulls) for related work. If someone is already working on it, share your test case there. Small fixes can go straight to a PR. For a bigger change, open a draft while the approach is still easy to discuss.

Keep the fix, its tests and related documentation together. Give reviewers the affected preset ID, command and a timestamp. For example, try one stair motion from the repository root.

```sh
python motion.py --preset stairFlow/ArmDownFree --out local/stair-review.json
```

Open the JSON in the viewer. Leave unrelated exports alone. If a release needs a library rebuild, put generated files in a separate commit or PR with the build command. GitHub collapses generated diffs by default. You can expand them to inspect the output.

---

[Ajian Motion](README.md)
