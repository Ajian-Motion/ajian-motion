[English](FORMAT.md)　 · 　**简体中文**　 · 　[日本語](FORMAT.ja.md)

# 输入与导出

## 完整轨迹

可参考 `examples/06-wave.json`。`duration` 是秒数，`poses` 包含首尾，帧间隔相等。每行共 207 个有限数值。前三项是以米为单位的骨盆位置，随后是 51 组相对于 `rig.json` 中静止姿势的局部旋转四元数，顺序为 XYZW。+Y 向上，+Z 向前，+X 指向人物自己的右方。稀疏关节 ID 索引的是父子关系表和静止姿势表，切勿直接当作列号。四元数要归一化，相邻帧符号要连续。

可选的 `props` 按物体名称索引。每项包含 `shape`、数值 `parameter` 和 `xyz_xyzw` 样本，按片段总时长独立采样。见 `examples/raise-cup.json`。简化道具轨迹不会自动计算手指接触或表情。35 号切菜保留整个 `kitchen` 块、七次接触时间和菜刀轨迹。播放器用匹配的时长和帧数还原切菜场景。

步态和路线的输出可包含 `stride` 生成参数。要修改路线，可将 `stride.route` 另存为配方。用「打开动作」载入完整输出，详见[转弯与连续变速](MOTIONS.zh-CN.md#转弯与连续变速)。

物理动作带有 `move`，记录动作名称和参数（或配方的名称）、重力和剩余的凭空而来的力。与 `poses` 并列的 `floor` 为每个姿势保存十二个数：先左脚后右脚，各为地面的推力（x、y、z，以体重为单位）和受力点（x、y、z，单位米）。编写动作请看[物理动作](PHYSICS.zh-CN.md#编写自己的动作)。

在[自己迈步的动作](STEPS.zh-CN.md)里，路程的指令保存在 `move.orders`。`move.chose` 记录每条指令开始的时间、身体选中的办法，以及试过的每种办法的代价。代价只有相互比较才有意义。`shoves` 列出外来的推力：`from` 是第一帧，`rows` 的每一行是一帧的推力（x、y、z，以体重为单位）和受力点（x、y、z，单位米）。

## 关键姿势

`--input` 支持 0.1 到 30 秒的定足动作。稠密输入通过 `--keys` 选择 7、13 或 21 个姿势。重采样到 41 个时间刻度后，关键姿势至少间隔两格。21 个姿势刚好每隔两格一个。自带 `grid` 时，应有 3 至 21 个严格递增的整数，首项为 0、末项为 40，每个刻度对应一个姿势，省略 `--keys`。归一化时间为刻度除以 40。

用 `--scene` 传入[定时事件](../.agents/skills/ajian-motion/references/controls.md)。移动脚步请使用步态控制器、带步行事件的场景或完整轨迹。播放器加载程序生成后的 JSON。

## 导出

BVH 仅含 51 关节，位移单位为厘米，旋转使用 ZXY 欧拉角和度数。表情、角色和道具模型不在 BVH 中。实验性的 `--vrm` 读取用户有权使用的兼容人形模型，搭配 `--out local/target.npz` 和 0 到 1 的 `--avoidance`。NPZ 提供 frames、seconds、hips_index、parents、names 供其他工具使用。内置播放器只预览阿笺，本版没有验证其他 VRM。

## 试一段定时招呼

在程序目录中将以下内容保存为 `local/hello.json`，每次使用新的输出路径。

```json
{
  "label": "Hello",
  "seconds": 4,
  "events": [
    {
      "kind": "shift",
      "at": 0.2,
      "duration": 3.45,
      "side": "right",
      "amount": 0.025
    },
    {
      "kind": "wave",
      "side": "right",
      "at": 0.55,
      "duration": 2.9,
      "cycles": 2,
      "size": 0.64
    },
    {
      "kind": "nod",
      "at": 1.1,
      "duration": 0.86,
      "cycles": 1,
      "amount": 8
    }
  ]
}
```

```sh
python motion.py --scene local/hello.json --keys 21 --out local/hello-21.json
```

## 指出位置并比划宽度

对话中的手势由你选择。需要用手辅助表达时才添加 `gesture` 事件，也可以只安排点头、转头或停顿。`form: auto` 只为这一次事件选择手势。

在[可编辑的场景](hands.json)中，人物先指向左侧，保持姿势，再用双手比划门的宽度。4.8 秒时再次提到宽度，双手保持放松。把最后一个 `feature` 改为 `height`，换个输出文件名再生成一次，就能看到新手势。

```sh
python motion.py --scene docs/hands.json --out local/hands.json
python motion.py --check local/hands.json
```

打开生成的动作，观察 1.0 秒时的食指方向和 3.6 秒时的双掌间距。`gesture` 事件必须指定 `at` 和 `duration`（含收回动作，至少 0.86 秒）。其余字段可选，默认值列在首位。

| 字段 | 取值 |
| --- | --- |
| `form` | `auto`、`point`、`extent`（宽度）、`palm`、`handle`（模拟抓握）、`path`、`landmark`（一手作为参照，另一手划过）、`beat`、`hold` |
| `purpose` | `inform`、`quiet`、`reason`、`ask`、`offer`、`contrast`、`correct`、`emphasize`、`repair`、`confirm`、`search` |
| `side` | 主导手，可选 `auto`、`left`、`right` |
| `locus` | 以说话者为准，可选 `unknown`、`left`、`right`、`center` |
| `visibility` | 听者能否看到目标，可选 `unknown`、`visible`、`hidden` |
| `knowledge` | 听者对特征的了解程度，可选 `unknown`、`new`、`shared`、`disputed` |
| `referent`、`feature` | 对象和特征，各 1–48 个字符。未知时省略或填 `-`。 |
| `range`、`emphasis` | 0–1，默认分别为 0.5 和 0。前者调节幅度，后者加强主导手的屈指动作。 |

指向动作要求目标为 `visible`，且已指定方向或先前已记录方向。自动模式下，`inform` 可省略已交代的特征，用 `new` 可再次展示。`quiet` 和 `confirm` 不发起新动作。`hold` 或 `search` 可以延长时间重叠或恰好首尾相接的相应手势。

手臂、挥手和手臂关节旋转事件优先占用对应的手。手势按开始时间分配空闲的手，同时开始的按输入顺序处理。无法分配时会发出警告并保留原动作。`extent` 和 `landmark` 都需要双手。规划器使用定时描述，不分析语音，也不处理碰撞或道具接触。可通过 `movement.gesture_pose.plan_scene(events)` 查看规划结果。站定场景先用 `--keys` 指定的关键姿势数量重建身体，再按输出帧率逐帧叠加手势。步行场景由步行控制器逐帧处理。

---

[Ajian Motion](../README.zh-CN.md)
