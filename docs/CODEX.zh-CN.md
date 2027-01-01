[English](CODEX.md)　 · 　**简体中文**　 · 　[日本語](CODEX.ja.md)

# 用自己的 Codex 生成

[6.5 · 动作预设指南](PRESETS.zh-CN.md)　试试冲上楼梯、急停折返或翻越围栏。可以直接使用完成的动作，也可以改参数生成自己的版本。

在 Codex 中打开完整体验包或源码目录，任选下面一段复制。只拿到源码也能生成 JSON。

## 第一次尝试

> 请读 AGENTS.md，找到含 motion.py 的目录，阅读该目录的 .agents/skills/ajian-motion/SKILL.md，列出支持的示例。使用独立的本地环境，生成 4 秒、速度 3.42 米每秒的跑步，再导出已保存的 35 号切菜，保留全部七刀和道具数据。给我两份新 JSON，说明哪段是现场生成的、怎么打开。人物留在本地，保持原样，协议由我确认。

## 边冲刺边转弯

> 请用 Ajian Motion Skill 生成 4.4 秒的冲刺，加速到每秒 5.8 米，在跑动中向人物自己的左边转 47 度，种子用 2511。把 JSON 和 BVH 存入 local 下的新文件。检查 JSON，告诉我怎么播放。人物协议由我确认。

[查看移动参数](MOTIONS.zh-CN.md)

## 编一段新动作

> 请用 Ajian Motion Skill 编排一个 4 秒的原地招呼。重心稍微移向右边，人物用右手挥两下，同时点一次头。单独保留场景文件。在相同节奏下分别用 7 个和 21 个关键姿势生成两份动作，告诉我实际执行的命令和两份动作的预览方式。

[Skill](../.agents/skills/ajian-motion/SKILL.md) · [JSON](FORMAT.zh-CN.md)

---

[Ajian Motion](../README.zh-CN.md)
