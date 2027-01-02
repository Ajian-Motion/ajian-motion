[English](CONTRIBUTING.md)　 · 　**简体中文**　 · 　[日本語](CONTRIBUTING.ja.md)

# 参与 Ajian Motion

## 怎么反馈

提交 Issue 时写上版本、操作系统、浏览器或 Python 与 Node 版本，附上命令或动作编号。说明预期、实际表现和具体时间点。比如「脚跟什么时候滑动」「哪次碰到物品时手腕突然翻转」。欢迎附上允许分享的短片和最小输入。`python motion.py --check FILE` 可以列出 JSON 动作中这类时间点，详见[检查动作](docs/CHECK.zh-CN.md)。

## 怎么提交改进

先查看上游仓库的 [Issue](https://github.com/Ajian-Motion/ajian-motion/issues)、[PR](https://github.com/Ajian-Motion/ajian-motion/pulls) 和[分支](https://github.com/Ajian-Motion/ajian-motion/branches)，了解相关工作。如果已有其他人在做相同的改动，请与对方协调分工。较大的改动可以先在 Issue 中说明目标，商定第一步。如需改变数据格式，先讨论兼容性。

1. 在自己的 Fork 中基于上游最新的 `main` 建分支，一次集中处理一个问题。本地输出放在 `local/`。
2. 尽早推送分支，并随工作进展持续更新。开发期间，请在上游 Issue 中附上分支链接，或发起草稿 PR，方便其他人了解你正在做的改动。
3. 按[快速开始](docs/START.zh-CN.md)配置环境。激活环境后运行 `python tests/smoke.py`。修改播放器相关输入时再执行 `python build_viewer.py`。源码版播放器不得内嵌人物。
4. 准备好后，向上游的 `main` 发起 PR，或将草稿 PR 标记为可供审阅。关联相关 Issue，说明原问题、改动思路、复现步骤、做过的验证和已知局限。新增数据或依赖请注明来源和许可。

欢迎使用中文、英文或日文交流。只提交有权按对应许可分享的内容。请勿附带人物模型、道具包、内嵌人物的网页、私有动作库、凭据或完整体验包。详见[许可范围](NOTICE.md)。

---

[Ajian Motion](README.zh-CN.md)
