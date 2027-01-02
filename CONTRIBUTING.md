**English**　 · 　[简体中文](CONTRIBUTING.zh-CN.md)　 · 　[日本語](CONTRIBUTING.ja.md)

# Contributing to Ajian Motion

## Show us the motion

Open an issue with the version, operating system, browser or Python and Node versions, and the command or menu number. Describe what you expected, what happened and the exact time to watch. A short permitted render and a small, shareable input help us reproduce it. For example, tell us when a planted heel slides or a wrist snaps on contact. `python motion.py --check FILE` prints such times for a JSON clip. See [Check a motion](docs/CHECK.md).

## Send a change

Check upstream [issues](https://github.com/Ajian-Motion/ajian-motion/issues), [pull requests](https://github.com/Ajian-Motion/ajian-motion/pulls) and [branches](https://github.com/Ajian-Motion/ajian-motion/branches) for related work. Coordinate with anyone working on the same change. For larger changes, describe the goal in an issue and agree on a first step. Discuss changes to the interchange format first.

1. In your fork, start a focused branch from the latest upstream `main`. Keep local work in `local/`.
2. Push the branch early and keep it up to date. For work in progress, link the branch from an upstream issue or open a draft PR so others can see what you're working on.
3. Follow the [quick start](docs/START.md). In an active project environment run `python tests/smoke.py`. If viewer inputs changed, run `python build_viewer.py` as well. Keep the viewer free of character data.
4. When ready, open a PR against upstream `main` or mark your draft ready for review. Link any related issue. Explain the original problem, your approach, how to reproduce it, what you tested and any limitations. Note the origin and license of new data or dependencies.

English, Chinese and Japanese reports are welcome. Only contribute material you may share under the project’s terms. Never attach Ajian model or prop files, embedded viewers, private animation libraries, credentials or the full kit. The [license map](NOTICE.md) describes the boundaries.

---

[Ajian Motion](README.md)
