[English](MODEL.md)　 · 　**简体中文**　 · 　[日本語](MODEL.ja.md)

# 6.3 合成轨迹重建模型

模型在稀疏关键姿势间补出上半身轨迹，求解器处理骨架和腿部约束。共 636,118 个参数。`runtime/sparse.js` 实现推理，命令行重建使用 Node.js。示例直接播放，走跑和已保存轨迹各有独立的路径。

本版权重由 `learning/synthetic.py` 生成的合成轨迹训练，未包含第三方动作库或内部实验权重。内部实验的训练输入不同，不能直接沿用其视觉评测结论。

记录中的种子为 6413，批量 96，训练 2,400 步。训练、验证、留出集分别为 12,288、768、1,024 例。[指标](metrics.json)中位置误差单位为臂长，速度为每刻度臂长。3、5、7 个姿势是训练时的评估，不代表用户对命令行 7、13、21 的偏好。

安装 Python、NumPy、PyTorch 后，在程序目录运行 `python learning/train.py local/trained`，使用新目录。支持 CPU 或兼容 CUDA 设备，浮点结果可能有差异。请在独立副本内替换 `model/synthetic.json`，然后运行 `python build_viewer.py` 和 `python tests/smoke.py`。训练不需要人物文件。程序和公开权重适用 [MIT](../NOTICE.md)。

## 动作专家

`moves.json` 包含五个小网络，用于[物理动作](../docs/PHYSICS.zh-CN.md)，每个内置动作一个，沿用「一类动作一个专家」的思路。专家读取动作参数和六个细小习惯，直接给出整段动作：起跳前、空中和落地后共 61 个时刻，每个时刻 54 个数。前三个数是质心的位置，其余是围绕质心的姿势。在空中，质心被放在精确的抛物线上，因此还没有求解，专家的答案就已经按重力下落。专家用约 7,800 个训练得到的权重混合 40 种动作形态。随后求解器让整段动作符合运动定律。

**为什么用质心。** 空翻时髋部绕着质心快速转动，姿势稍有误差，看起来就像受到很大的力。用同样的数据训练，再测试 72 组从未练过的后空翻：让专家给出髋部的路径时，凭空而来的力的中位数是 0.44 倍体重；给出质心的路径时只有 0.07。

**来源。** 专家只学习求解器自己找到的动作，起点是简短的手写配方和带重量的骨架。没有使用录制数据、本动作库的片段或其他模型。第一轮中，求解器只从写好的姿势出发，每个动作求解 240 组随机参数。后面两轮都从上一轮专家的答案出发，每轮为每个动作再求解 480 组新参数。发布的专家使用第三轮的数据训练。只有凭空而来的力低于 0.008 倍体重的动作才会用作训练数据。

**从未练过的参数。** 15% 的数据留作测试。下表是求解开始之前，每个动作 12 组测试的中位数：

| 动作 | 写好的姿势 | 最接近的已知动作 | 同样数据的二次拟合 | 专家 | 求解步数：从姿势开始与从专家开始 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 跳跃 | 0.86 | 0.09 | 0.04 | 0.05 | 32 · 15 |
| 后空翻 | 1.22 | 0.09 | 0.08 | 0.08 | 36 · 20 |
| 前空翻 | 1.09 | 0.09 | 0.06 | 0.05 | 47 · 29 |
| 侧空翻 | 1.76 | 0.06 | 0.04 | 0.04 | 41 · 14 |
| 转体跳 | 0.72 | 0.04 | 0.05 | 0.04 | 28 · 14 |

数值为凭空而来的力，以体重为单位。改用质心对每种方法都有帮助，所以普通的二次拟合也不错。专家最接近求解后的动作，在后空翻和前空翻中最明显：关节相差 4 至 5 厘米，二次拟合为 6 至 7 厘米。从最接近的已知动作出发，求解步数与专家相当，五个动作中有三个还更少，但它需要带上全部 2,400 条数据，体积是网络的十倍以上。无论从哪里开始，求解后都低于 0.01。

专家只在地球重力下练习过。换成其他重力时，猜测会粗糙一些：后空翻在火星上约剩 0.4 倍体重，在月球上约 2.3 倍。这仍不到手写姿势的一半，所以求解器同样从这里开始。

**复现。** 发布的文件就是用下面的命令生成的，在 Apple M5 Max 上用了 42 分钟。需要 PyTorch，以及 macOS 或 Linux 那样的终端。`--workers` 也是配方的一部分，因为每个进程各自抽取参数。换用其他版本的 Node 或 PyTorch，数值可能略有不同。

```sh
mkdir -p local/moves
python -m movement.body local/moves/body.json
for skill in jump backflip frontflip sideflip spin; do
  node learning/moves_teacher.js local/moves/body.json $skill 240 local/moves/1 --workers 12
done
python learning/moves_student.py local/moves/body.json local/moves/1 --out local/moves/1.json
for round in 2 3; do
  for skill in jump backflip frontflip sideflip spin; do
    node learning/moves_teacher.js local/moves/body.json $skill 480 local/moves/$round --model local/moves/$((round-1)).json --batch $((round-1)) --workers 12
  done
  python learning/moves_student.py local/moves/body.json local/moves/$round --out local/moves/$round.json --exam local/moves/exam-$round.json
done
node learning/moves_exam.js local/moves/body.json local/moves/exam-3.json local/moves/3.json
```

在独立副本中把 `local/moves/3.json` 复制到 `model/moves.json`，然后运行 `python build_viewer.py` 和测试。新增动作只需在 `runtime/moves.js` 中写一个配方和参数范围。没有专家也能立即使用，有了专家会更快。

## 稳定的步子

`gaits.json` 是供[迈步](../docs/STEPS.zh-CN.md)使用的一张表，不是网络。它有 124 kB，包含站立、0.6–2.2 m/s 的走路和 1.8–5 m/s 的跑步，速度每隔 0.05 m/s 一项。每一项都是可以一直走下去的一步：用多长时间，脚跟、前脚掌和脚趾何时着地、何时离地，以及八个姿势，每个 54 个数。下一步就是它的镜像。

**来源。** 全部由求解器自己找到，依据是带重量的骨架、运动定律、几项习惯，以及 `runtime/steps.js` 里费力的代价。没有使用录制数据、本库的动作或其他模型。这些代价经过人工调整，见[迈步目前的限制](../docs/STEPS.zh-CN.md#目前的限制)。

**这些速度怎么来的。** 在其中 17 种速度上，节奏由身体自己选定。其余速度沿用相邻两种的节奏，也经过求解，所以[实时操控的身体](../docs/LIVE.zh-CN.md)需要的每种速度都是现成的。直接使用表中的一项，凭空而来的力不到 0.006 倍体重。相邻两项的混合最多需要 0.016，再求解一次后不到 0.003。

**重新生成。** 在 Apple M5 Max 上约需十秒。

```sh
mkdir -p local/steps
python -m movement.body local/steps/body.json
node learning/gaits_teacher.js local/steps/body.json local/steps/gaits.json
```

在独立副本中把结果复制到 `model/gaits.json`，然后运行 `python build_viewer.py` 和测试。

## 反射

`reflexes.json` 是供[实时操控](../docs/LIVE.zh-CN.md)使用的一个网络，有 280 万个权重，每个占一字节。针对一种迈步方式，它听到 394 个数：身体正在怎么动、接到了什么指令或受到了什么推力、接下来的每一步计划什么时候落地。它回答这种方式的代价，以及整段动作：每个控制姿势 54 个数，外加节奏。它只需说出动作与一个粗略猜测的差别，在那个猜测里，原来的动作逐渐过渡到之后的动作。它总是把下一只落地的脚当作右脚，所以只需学习一侧。随后求解器再走几步，让答案符合运动定律。

**来源。** 网络只从求解器自己找到的反应中学习。在随机的一段段时间里，身体走、跑、转弯、停下，随时会被推，还没站稳时也会被推。它可以选择的每种迈步方式都解到了底。没有使用录制数据、本库的动作或其他模型。训练共三轮。从第二轮起，上一轮的网络为求解器提供起点，约一半的反应按那个网络会做的样子继续下去，这样它也学会了从自己的错误中接着走。发布的网络学习了最后两轮，共 31,373 个时刻的 94,684 种方式。在第二轮中，身体如果在 0.2 秒内被推两次，会忘记第一次推力剩下的部分。可能受此影响的练习都已事先去掉。

**从未练习过的时刻。** 每十段中留出一段不参与训练，共 9,379 种方式。下面是每个时刻最佳方式的典型误差（均方根）：

| | 粗略猜测 | 网络 |
| --- | ---: | ---: |
| 腿部关节 | 0.164 弧度 | 0.071 弧度 |
| 手臂关节 | 0.065 弧度 | 0.030 弧度 |
| 躯干关节 | 0.057 弧度 | 0.035 弧度 |
| 髋部朝向 | 0.064 弧度 | 0.033 弧度 |
| 髋部位置 | 0.27 米 | 0.05 米 |
| 节奏 | 18% | 9% |

在这些时刻里，它有 53% 与求解器选中同一种最佳方式。听起来不高，但在一半的时刻里，最好的两种方式代价相差不到 0.09。它选中的方式平均多花 0.11，一百次中有一次超过 1.6。最终的答案有多准，见[实时操控](../docs/LIVE.zh-CN.md#有多准)。

**重新生成。** 在 Apple M5 Max 上约需一个半小时，需要 PyTorch 和 macOS 或 Linux 那样的命令行。练习的数量取决于电脑在规定时间内能算多少，所以得到的网络水平相当，但不会完全相同。

```sh
teach() {
  mkdir -p local/reflexes/$1
  for worker in 1 2 3 4 5 6 7 8 9; do
    node learning/reflex_teacher.js local/reflexes/body.json local/reflexes/$1/$worker --seed $1$worker --minutes 30 ${2:+--reflexes} ${2:+local/reflexes/$2.json} &
  done
  wait
}
mkdir -p local/reflexes
python -m movement.body local/reflexes/body.json
teach 1
python learning/reflex_student.py local/reflexes/body.json local/reflexes/1 --out local/reflexes/1.json
teach 2 1
python learning/reflex_student.py local/reflexes/body.json local/reflexes/2 --out local/reflexes/2.json
teach 3 2
python learning/reflex_student.py local/reflexes/body.json local/reflexes/2 local/reflexes/3 --out local/reflexes/3.json
```

在独立副本中把 `local/reflexes/3.json` 复制到 `model/reflexes.json`，然后运行 `python build_viewer.py` 和测试。

---

[Ajian Motion](../README.zh-CN.md)
