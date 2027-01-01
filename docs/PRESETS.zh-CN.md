[English](PRESETS.md) · [简体中文](PRESETS.zh-CN.md) · [日本語](PRESETS.ja.md)

# 全身动作生成与 200 条现成动画

试试冲上楼梯、急停折返或翻越围栏。可以直接使用完成的动作，也可以改参数生成自己的版本。

源码版运行 `python dev.py`，打开终端显示的网址。构建离线版时，运行 `python build_viewer.py` 并打开 `dist/index.html`。完整包打开 Start.html。首页有 48 个精选示例。点 **200 预设**，选择一次 Motions/JSON 目录，即可在本次会话中逐条预览。打开 **Motions/index.html** 可直接找文件。

动作库共 200 条不同的身体轨迹，每条有 JSON 和 BVH 两种格式。新增的 30 个首页示例已包含在内。建议先看 36 号楼梯、37 号冲刺折返、38 号翻越和 65 号连续跑酷。JSON 保留已有的道具轨迹，BVH 只含骨骼，单位为厘米。

## 复制给 Codex

```text
从 https://github.com/Ajian-Motion/ajian-motion 的 main 分支获取 Ajian Motion 6.5，或使用我本地的 6.5 目录。先读 AGENTS.md 和项目 Skill，在独立环境内按 requirements.txt 安装依赖。进入 motion.py 所在目录，运行 python motion.py --show stairFlow/ArmDownFree，然后用 --preset 换一个种子生成快速下楼的动作。用新文件名保存 JSON 和 BVH，检查 JSON 并告诉我怎么在本地播放器（python dev.py）或 Start.html 里载入。人物协议由我本人处理。
```

在 motion.py 所在目录用 Python 3.10 或 3.11 安装 requirements.txt 中的依赖。新控制器可在安装后离线生成，旧版关键姿势重建还需要 Node。用播放器的「打开动作」查看新生成的 JSON。

```sh
python motion.py --find stair
python motion.py --show stairFlow/ArmDownFree
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.json
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.bvh
python motion.py --check local/descent.json
python motion.py --example vault-dash --out local/vault.json
python motion.py --example push-door --out local/door.json
```

用 --show 查看预设。提箱、提桶、地面搬箱和地面取物仅提供生成功能，未加入 200 条现成动画。用 --describe 加 suitcase、bucket、crate 或 pickup 查看输入，再用 --generate 生成。weight 是箱重与体重的比值，fill 是 0 到 1 的装水比例，side 取 1 表示右手、-1 表示左手。负重由使用者指定，站位估计结合伸手和支撑约束决定动作。更换骨架后请核对接触位置。

## 动作预设指南

| # | 简体中文 | --example | --preset |
| ---: | --- | --- | --- |
| 36 | 楼梯 · 急停接跑 | `stairs-flow` | `stairFlow/ArmFlowFree` |
| 37 | 冲刺急停折返 | `sprint-return` | `reverse/ApprovedReverse` |
| 38 | 翻越接跑 | `vault-dash` | `flight/RailDash` |
| 39 | 压把开门 | `push-door` | `threshold/PressGate14` |
| 40 | 站立换重心 | `relaxed-shift` | `move/shift` |
| 41 | 快下楼梯 | `stairs-down` | `stairFlow/ArmDownFree` |
| 42 | 攀梯登顶 | `ladder-walk` | `climb/LadderWalk` |
| 43 | 行进中拿水果 | `fruit-pass` | `along/FruitGo14` |
| 44 | 不等高台阶 | `uneven-steps` | `terrain/SoftMixedSteps` |
| 45 | 起身接步 | `sit-walk` | `seating/SteadyLearn14` |
| 46 | 起伏山路 | `rolling-trail` | `terrain/SoftTrail` |
| 47 | 助跑起跳 | `spring-jump` | `jump/Spring` |
| 48 | 换手擦托盘 | `wipe-tray` | `laborFlow/RelayTray17` |
| 49 | 拉抽屉取物 | `drawer-reach` | `threshold/DrawSupport14` |
| 50 | 侧身让路再回线 | `give-way` | `passby/YieldRight14` |
| 51 | 步行变速 | `walk-pace` | `move/variable` |
| 52 | 原地转身 | `about-face` | `move/p180` |
| 53 | 跑动失衡后站稳 | `balance-step` | `regain/CatchFromRush14` |
| 54 | 低身通过再起身 | `duck-walk` | `balance/DuckWalk` |
| 55 | 探身观察后撤回 | `look-back-in` | `cover/SideWait` |
| 56 | 跨越沟隙 | `jump-gap` | `cross/Creek` |
| 57 | 坐上高凳 | `high-seat` | `stool/Bar` |
| 58 | 扫地 | `sweep` | `yard/Broom` |
| 59 | 移步耙地 | `rake` | `yard/GardenMove` |
| 60 | 双手擀面 | `rolling-pin` | `bench/Roll` |
| 61 | 扶锅搅拌 | `stir` | `hands/Pot` |
| 62 | 脚踩底座打气 | `hand-pump` | `bench/Pedal` |
| 63 | 横坡换边 | `bank-walk` | `terrain/SoftBankWalk` |
| 64 | 经过桌边顺手取物 | `table-pass` | `stridePick/Took14` |
| 65 | 翻越接楼梯 | `parkour-steps` | `chain/ChainTerrace` |
