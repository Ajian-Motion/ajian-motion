[English](START.md)　 · 　**简体中文**　 · 　[日本語](START.ja.md)

# 第一次使用阿笺

## 离线看动作

1. 完整解压体验包，用支持 WebGL 2 的桌面版 Chrome 或 Edge 打开 **Start.html**。弹窗右上角可选简体中文。请本人阅读人物协议，同意后再勾选。
2. 点击「开始体验」。点 12 看回头招手，点 35 看连续切七刀。35 可切换「手部近景」和「全景」。
3. 拖动旋转，滚轮缩放，拉动进度条定位。焦点在画面上时，按空格暂停或播放，英文逗号和句号逐帧查看。「导出 JSON」保存动作数据，「打开动作」载入生成完成的 JSON。
4. 只下载源码时，`index.html` 不含人物。预览阿笺需要从自己的完整体验包选择 `Ajian-Character/Ajian-AC02.ajian`。命令行生成和测试均可独立运行。

## 在本地生成

进入含 `motion.py` 的目录，完整版中是 `ajian-motion/`。使用 Python 3.10 或 3.11。首次装依赖可能需要联网。关键姿势重建还需要 Node.js，已使用 Node 24 测试。如果系统路径中找不到 Node，将 `AJIAN_NODE` 设置为可执行文件的绝对路径。无需安装 npm 包。

按系统选择一组命令创建独立环境。后续命令在同一个终端执行。

### Windows PowerShell

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe motion.py --list
.\.venv\Scripts\python.exe motion.py --example run --seconds 4 --speed 3.42 --out local/run.json
```

### macOS / Linux

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python motion.py --list
.venv/bin/python motion.py --example run --seconds 4 --speed 3.42 --out local/run.json
```

在播放器中打开 `local/run.json`。程序会保护已有文件，重试时请更换输出名。其余文档中出现的 `python` 可以直接替换为上面虚拟环境中的 Python 路径。

**常见问题**　如果画面空白，先确认是否已加载人物、是否支持 WebGL 2。动作导入需要完整轨迹，事件文件需先用程序转换。模型版本不匹配请使用同版完整包。35 号动作需要保留整个 JSON 才能同步手势和菜刀。

---

[Ajian Motion](../README.zh-CN.md)
