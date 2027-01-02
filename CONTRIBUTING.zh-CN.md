[English](CONTRIBUTING.md)　 · 　**简体中文**　 · 　[日本語](CONTRIBUTING.ja.md)

# 参与 Ajian Motion

## 怎么反馈

提交 Issue 时写上版本、操作系统、浏览器或 Python 与 Node 版本，附上命令或动作编号。说明预期、实际表现和具体时间点。比如「脚跟什么时候滑动」「哪次碰到物品时手腕突然翻转」。欢迎附上允许分享的短片和最小输入。`python motion.py --check FILE` 可以列出 JSON 动作中这类时间点，详见[检查动作](docs/CHECK.zh-CN.md)。

## 怎么提交改进

1. 在自己的 Fork 中建分支，一次集中处理一个问题。本地输出放在 `local/`。如需改变数据格式，先讨论兼容性。
2. 按[快速开始](docs/START.zh-CN.md)配置环境。激活环境后运行 `python tests/smoke.py`。修改播放器相关输入时再执行 `python build_viewer.py`。源码版播放器不得内嵌人物。
3. 发起 PR，说明原问题、改动思路、复现步骤、做过的验证和已知局限。新增数据或依赖请注明来源和许可。

欢迎使用中文、英文或日文交流。只提交有权按对应许可分享的内容。请勿附带人物模型、道具包、内嵌人物的网页、私有动作库、凭据或完整体验包。详见[许可范围](NOTICE.md)。

## 在发布前一起评审

先查看[现有问题](https://github.com/Ajian-Motion/ajian-motion/issues)和[进行中的 PR](https://github.com/Ajian-Motion/ajian-motion/pulls)。已有相关改动时，可以直接在原讨论里补充测试用例。小修复可以直接提 PR。较大的改动建议先开草稿 PR，方便大家尽早讨论。

把修复、相关测试和说明放在一起，写明动作编号、复现命令和需要观察的时间点。例如，在仓库根目录只生成一个下楼动作。

```sh
python motion.py --preset stairFlow/ArmDownFree --out local/stair-review.json
```

在播放器中打开生成的 JSON。保留无关导出文件。发布时如需重建整个动作库，请把生成文件拆到单独的提交或 PR，并附构建命令。GitHub 默认折叠标记为自动生成的文件，需要时可展开检查。

---

[Ajian Motion](README.zh-CN.md)
