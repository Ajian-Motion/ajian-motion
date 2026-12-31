[English](MOTIONS.md)　 · 　**简体中文**　 · 　[日本語](MOTIONS.ja.md)

# 动作目录

按编号在播放器中选择，按 ID 使用 `--example`。保留了原有编号。

| # | 动作 | ID | 来源 | s |
| --- | --- | --- | --- | ---: |
| 08 | 协调跑 | `run` | 程序生成 | 4.00 |
| 09 | 走路 | `walk` | 程序生成 | 4.00 |
| 10 | 冲刺 | `sprint` | 程序生成 | 5.40 |
| 12 | 回头招手 | `06-wave` | 已保存轨迹 | 5.23 |
| 13 | 低头看鞋 | `04-shoes` | 已保存轨迹 | 4.85 |
| 14 | 端稳托盘 | `tray-stop` | 已保存轨迹 | 3.87 |
| 16 | 小跑招手 | `run-hello` | 已保存轨迹 | 4.20 |
| 17 | 拿起低处的杯子 | `raise-cup` | 已保存轨迹 | 6.42 |
| 21 | 左迈递盒 | `offer-left` | 已保存轨迹 | 2.80 |
| 23 | 放下提箱 | `set-case` | 已保存轨迹 | 4.58 |
| 25 | 向前迈步 | `forward` | 已保存轨迹 | 4.83 |
| 26 | 向后退步 | `back` | 已保存轨迹 | 4.07 |
| 27 | 向左迈步 | `left` | 已保存轨迹 | 4.50 |
| 28 | 向右迈步 | `right` | 已保存轨迹 | 3.70 |
| 30 | 转身回看 | `open` | 已保存轨迹 | 7.00 |
| 31 | 转身站正 | `align` | 已保存轨迹 | 7.00 |
| 32 | 坐下 | `sit` | 已保存轨迹 | 2.90 |
| 35 | 手腕快速切菜 | `chop-wrist` | 已保存轨迹 | 5.87 |
| 36 | 跳跃 | `jump` | 物理求解 | 3.13 |
| 37 | 后空翻 | `backflip` | 物理求解 | 3.25 |
| 38 | 前空翻 | `front-flip` | 物理求解 | 3.25 |
| 39 | 侧空翻 | `side-flip` | 物理求解 | 3.27 |
| 40 | 转体跳 | `spin-jump` | 物理求解 | 3.13 |
| 41 | 后空翻转体一周 | `full-twist` | 物理求解 | 3.30 |
| 42 | 大字跳 | `star-jump` | 物理求解 | 3.10 |
| 43 | 大跳 | `leap` | 物理求解 | 3.10 |

36–41 号动作可使用 `--set` 和 `--seed`，42 和 43 号只能用 `--seed`。自己写的动作用 `--move` 载入。详见[物理动作](PHYSICS.zh-CN.md)。

## 转弯与连续变速

在 08、09、10 号里选方向。「导出 JSON」保存当前动作，「复制提示词」带上它的生成参数，方便交给 Codex 改动。动作沿用原编号。

| ID | 速度范围（米/秒） | 默认速度 | 默认时长 | 左右转预设 |
| --- | --- | --- | --- | --- |
| `walk` | 0.85–1.48 | 1.18 | 4 s | ±72° · 5 s |
| `run` | 1.92–4.05 | 3.42 | 4 s | ±98° · 4.9 s |
| `sprint` | 4.10–6.20 | 5.48 | 5.4 s | ±47° · 4.4 s |

`--seconds` 可设 1.5–9 秒。`--speed` 指定目标速度，冲刺会逐步加速到这个速度。`--turn` 按人物自己的朝向算，正值向右、负值向左，最大各 180°，省略即直行。`--seed` 用来复现同一变化，默认 244。如果转弯过急，可以延长时间或减小角度。

### 自己生成

```sh
python motion.py --example walk --speed 1.06 --seconds 5 --turn -72 --seed 8 --out local/walk-left.json
python motion.py --example run --speed 3.51 --seconds 4.9 --turn 98 --seed 582 --out local/run-right.bvh
python motion.py --example sprint --speed 5.8 --seconds 4.4 --turn -47 --seed 2511 --out local/sprint-left.json
```

用[示例路线](day1-route.json)连续完成起步、行走、奔跑、转弯、冲刺和停步。修改前先另存一份。

```sh
python motion.py --route docs/day1-route.json --out local/route.json
python motion.py --check local/route.json
```

`levels` 每对数字依次是速度和到达该速度后保持的秒数，加减速另计时间。停下用 0，移动可设每秒 0.8–6.2 米。`turns` 每对数字依次是**路程占比**和相对初始正前方的朝向角度。示例在走完全程的 51% 时转完。`lead` 选择先迈哪只脚，`sharpness` 范围是 0–1。加上变速时间后，全长应在 1.5–30 秒之间。

在播放器中打开生成的 JSON。文件包含 51 个关节的旋转、根节点位移和 `stride` 生成参数。播放器播放已生成的动作，改参数后请重新运行生成器。程序使用 `model/stride-v1.npz` 内的拟合曲线和网络权重，生成时无需读取示例动画。原有 `--scene` 里的走路事件仍按原节奏运行。

---

[Ajian Motion](../README.zh-CN.md)
