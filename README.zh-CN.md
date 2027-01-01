[English](README.md)　 · 　**简体中文**　 · 　[日本語](README.ja.md)　 · 　[在 Patreon 上支持我](https://patreon.com/TYDevLab)

# Ajian Motion

作者 [@ycwdjb599-hub](https://github.com/ycwdjb599-hub)（TY）❤️

**从这里开始** · 复制下面的提示词，发给 Codex 或你常用的 AI 编程智能体。

```text
请帮我在本机用上 Ajian Motion。从下面的地址下载 Full Kit 完整包和 SHA256SUMS.txt。
https://github.com/Ajian-Motion/ajian-motion/releases/latest
核对 ZIP 的 SHA-256，一致后解压到新目录。
阅读 AGENTS.md 和 ajian-motion/.agents/skills/ajian-motion/SKILL.md。
在独立环境里安装依赖，人物文件只保留在本地，保持原样。
生成一段 4 秒的跑步动画，保存为 JSON。打开 Start.html，告诉我如何载入并播放。
人物协议由我本人阅读和确认。然后问我接下来想做什么动作。
```

**开源的程序化人体动画引擎。** 调步速、编排一次招手，或用几个关键姿势还原动作。可以在阿笺身上实时预览，再导出 JSON 或 BVH。

生成的动画可以通过重定向用在任何骨骼兼容的人形角色上，**包括你自己创作的角色**。

**[下载完整体验包 · v6.4.0](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.4.0/Ajian-Motion-6.4.0-Full-Kit.zip)**　 含阿笺 AC02、18 个动作和离线播放器

**Day 1 · 走路、奔跑与冲刺。** 在 08、09、10 号里选直行、左转或右转，点击「复制提示词」发给 Codex。改一下角度、速度或时长，就能生成自己的版本。

**[单独下载 9 段动作 · JSON 和 BVH](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.4.0/Ajian-Motion-6.4.0-Day1-Motions.zip)**　·　[查看移动参数](docs/MOTIONS.zh-CN.md)

**新增 · 实时操控。** 打开 **自己来操控**，用 WASD 让它走动，随时推它一下。每次反应只需约百分之一秒的计算。只用一个脚本，就能把它放进你自己的游戏，来一整群人也可以。[实时操控](docs/LIVE.zh-CN.md)

**新增 · 按物理规律求解的动作。** 打开 36–41 号，拖动滑块试试。跳跃、空翻、转体和大跳都由求解器算出，只靠重力、地面和肌肉就能完成，没有使用任何录制数据。[物理动作](docs/PHYSICS.zh-CN.md)

**新增 · 推它一下。** 打开 47 号，按住身体拖动，然后松开。它会比较几种迈步方式，用最省力的一种让自己站稳。[迈步](docs/STEPS.zh-CN.md)

首次打开默认显示英文。右上角可切换简体中文或日文，浏览器会记住选择。选择「仅看骨骼」可直接预览动作。

[快速开始](docs/START.zh-CN.md)　·　[Codex 提示词](docs/CODEX.zh-CN.md)　·　[动作目录](docs/MOTIONS.zh-CN.md)　·　[参与开发](CONTRIBUTING.zh-CN.md)

https://github.com/user-attachments/assets/8c3f7da9-b5dd-4124-b28f-92c16dbbc24f

*Ajian Motion · 15 秒 Blender 定制演示，动作编排和表情单独制作。*

> 引擎、示例动作和用项目自带内容生成的独立动作数据采用 [MIT 许可](LICENSE)。阿笺 AC02 适用[独立的非商业人物协议](licenses/AJIAN-CHARACTER.zh-CN.md)。源码包不含人物。

## 先看一段动作

完整解压后，用支持 WebGL 2 的桌面版 Chrome 或 Edge 打开 **Start.html**。选择中文，阅读并接受人物协议，点击**开始体验**。只看示例无需安装开发环境。

| 推荐动作 | 可以观察什么 |
| --- | --- |
| **08 · 协调跑** | 切到侧面，看手臂如何配合左右脚交替摆动。 |
| **12 · 回头招手** | 把镜头转到斜前方，观察头、肩和手怎样连起来。 |
| **17 · 拿起低处的杯子** | 调到 0.5 倍速，看杯子上提时双膝怎样回伸。 |
| **35 · 手腕快速切菜** | 切到「手部近景」看连续七刀，再按「全景」看全身。 |
| **自己来操控** | 跑起来，急转弯，趁它还在转的时候推它一下。 |
| **37 · 后空翻** | 拖动高度、转体或重力，看动作逐渐稳定，「凭空而来的力」随之减小。 |
| **47 · 走、转、停** | 按住身体拖动即可推它，看它把脚落在哪里。 |

## 交给自己的 Codex

用 Codex 打开解压后的目录，复制这句话。[内置 Skill](.agents/skills/ajian-motion/SKILL.md) 里写明了可以使用的动作控制方式。

> 请阅读 AGENTS.md 和 Ajian Motion Skill。新编一个 4 秒的招呼动作。重心稍微移向右边，接着用人物自己的右手挥两下，同时轻轻点一次头。双脚留在原地。把可编辑的场景和生成的动作 JSON 保存到新的本地目录，告诉我怎么预览。人物协议由我本人确认。

## 自己运行程序

使用 Python 3.10 或 3.11、NumPy 和 SciPy。关键姿势重建和物理动作还需要 Node.js，已在 Node 24 下测试。按[环境说明](docs/START.zh-CN.md)完成准备，在包含 `motion.py` 的目录运行以下命令。

```sh
python motion.py --list
python motion.py --example run --seconds 4 --speed 3.42 --turn 60 --out local/run.json
python motion.py --example 06-wave --out local/wave.bvh
python motion.py --example backflip --set height=0.6 --out local/backflip.json
python motion.py --check local/run.json
```

点击「打开动作」选择 `local/run.json`，BVH 可导入兼容的动画编辑器。再次运行时请换一个输出文件名。`--check` 会对照地面和重力测量完成的动作，并给出该看的时间点，详见[检查动作](docs/CHECK.zh-CN.md)。

**可选的对话手势**　需要指方向、比划宽度或强调某个词时，可以添加[定时手势](docs/FORMAT.zh-CN.md#指出位置并比划宽度)。省略 `gesture` 就保留原动作。可试跑[六秒示例](docs/hands.json)。

## 6.4 能做什么

- **生成动作**　走路、奔跑和冲刺都能转弯，一条路线里可以连续变速。也可以在时间线上组合转头、移重心、挥手等事件。
- **求解动作**　跳跃、空翻、大跳，以及你自己编写的动作，都按运动定律求解。详见[物理动作](docs/PHYSICS.zh-CN.md)。
- **实时操控**　在播放器或你自己的游戏里实时操控身体。详见[实时操控](docs/LIVE.zh-CN.md)。
- **自己迈步**　下指令让它走、跑、转弯、停下，或者推它一下。每一步落在哪里由身体自己选。详见[迈步](docs/STEPS.zh-CN.md)。
- **重建动作**　对双脚固定的自定义动作，可选 7、13 或 21 个关键姿势，默认 21。[6.3 的关键姿势重建模型](model/MODEL.zh-CN.md)使用合成轨迹训练。
- **复用轨迹**　另有 15 个保存好的完整动作。播放器按原轨迹播放，调整关键姿势数量只影响自定义重建。
- **导出骨骼**　输出 51 个关节。JSON 可保留道具轨迹，BVH 仅含身体动作。兼容 VRM 的迁移功能仍在实验中。

程序接收动作数据和定时事件。从视频提取动作、自动对口型和面部表演需另行制作。部分物品接触仍需微调。

## 下一步

我们会继续改善动作衔接、手指接触和全身协调。如果你发现某个动作不自然，欢迎按[贡献指南](CONTRIBUTING.zh-CN.md)提供一个能复现现象的小例子。

阿笺仅供个人非商业研究和测试，可分享非商业渲染视频和截图。请将人物、内嵌人物的网页和完整包保留在本地。不得修改、再分发或商用人物资产。

[动作格式](docs/FORMAT.zh-CN.md)　·　[更新记录](CHANGELOG.md)　·　[许可范围](NOTICE.md)
