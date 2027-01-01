[English](CHECK.md)　 · 　**简体中文**　 · 　[日本語](CHECK.ja.md)

# 检查动作

`--check` 读取一段完成的 JSON 动作，对照地面和重力进行测量。发现问题的每一行都会给出该看的时间点，反馈时可以直接写出脚跟在第几秒滑动。AI 代理生成动作后也可以读取同样的结果。

```sh
python motion.py --check examples/walk.json
python motion.py --check local/hello-21.json --out local/hello-check.json
```

```text
walk.json | 4.00 s | 241 frames at 60 fps
slide    no heel or ball travels over 1.0 cm while down (16 plants, most 0.8 cm)
pop      every joint keeps to the path its neighbouring frames trace (most 0.2 cm off)
fingers  no digit turns over 120 degrees from rest (most 23)
fall     the mass centre drops at 0.2 g at most (free fall is 1 g)
load     the feet carry 1.5 body weights at most
grip     the feet need a friction of 0.2 at most
balance  the weight stays over the feet through 0.0 s of standing (5 cm outside at most)
physics  0.006 body weights and 0.006 of twist come from nowhere on average (most 0.04 at 0.35 s)
watch    nothing over the limits
```

## 各行测量的内容

| 行 | 测量内容 | 给出时间点的界限 |
| --- | --- | --- |
| slide | 脚跟或前脚掌的点在贴地期间（距双脚站立高度 4 mm 以内）沿地面移动的距离 | 1 cm |
| dip | 脚跟或前脚掌的点低于该高度的深度 | 1 cm |
| pop | 关节偏离由前两帧和后两帧确定的三次曲线的距离，且达到前后共四分之一秒内常见值的四倍 | 1 cm |
| fingers | 手指或拇指关节相对静止姿势的角度 | 120° |
| follow | 0.12–0.90 秒内掌部转动至少 20°，五个指根在世界空间中的转角中位数不超过掌部的 30%。接触物体时可能有意保持指向，需回看确认。 | 左右手分别提示 |
| fall | 质心向下的加速度，按十分之一秒读取。每段腾空另按其自身的帧拟合 | 1.3 g |
| load | 双脚承受的力，以体重为单位 | 5 |
| grip | 双脚所需的摩擦系数：水平力除以垂直力，仅在双脚承受 0.8 倍体重以上时计算 | 1.0 |
| balance | 压力中心到脚底各点的距离，仅在前后各 0.3 秒内接触不变时计算 | 5 cm 且持续 0.1 秒 |
| physics | 整个身体所需的力和力矩中，自身重量与地面都无法解释的部分，按二十分之一秒读取，并计入每个肢体的转动。前两个数是平均值，以体重为单位，最后括号里是最大值及其时刻。 | 无，仅用于比较动作 |
| shoves | 只出现在[被推过的动作](STEPS.zh-CN.md)里：外来推力有多大、持续多久、何时发生。推力由动作文件自己写明，其他各行把它当作已知条件。 | 无 |

界限是 `movement/check.py` 开头的常量。`--out` 会把测量结果写成 JSON，单位为米、秒、度和 g：各行的最大值，以及包含 `kind`、`at`、`value`、`text` 的 `found` 列表。

## 不包含的内容

- 只有地面算作支撑。坐在椅子上或靠在桌上的动作会被判为失去平衡。`props` 行会列出动作附带的物体。
- 平衡只在站立时判断，迈步和步态不做判断。
- 腿在自身落地或蹬地前后二十分之一秒内不判断跳变，因为那时轨迹确实会转折。
- 手停在物体上时可能显示为跳变。检查并不知道物体的存在。
- 猛烈起跳或重重落地时手臂会震动，指尖可能因此被标为跳变。这种震动是真实的。
- 质心按 `movement/body.py` 中的平均体重分布计入每个肢体。压力中心未计入转动动量，因此只有同一时刻重力和地面也无法解释的力与力矩合计达到 0.02 倍体重时，才会列出失衡。
- `physics` 行只考虑脚底和地面。坐在椅子上、手扶桌面或高度风格化的跑步都需要凭空而来的力，但动作本身可能没有问题。[物理动作](PHYSICS.zh-CN.md)的数值接近零。

---

[Ajian Motion](../README.zh-CN.md)
