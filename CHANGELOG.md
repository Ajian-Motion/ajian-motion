# Unreleased · Physics moves, steps and live play

## English

- **Play it yourself** at the top of the viewer is a body you steer with the keyboard or a pad and shove at any moment. It works out a reaction in about a hundredth of a second. [Play it live](docs/LIVE.md)
- `python build_live.py` puts this body into one script for your own game, which also moves characters in three.js. A small example lets you run through a crowd.
- The solver is compiled to WebAssembly and gives the same answers 3.7 times as fast. `--quick` finds examples 44–49 and other journeys by reflex, in about a second.
- Eight new examples, 36–43: jump, backflip, front flip, side flip, spin jump, full twist, star jump and leap. A solver finds them under gravity, floor contact and human strength. No recording is involved.
- Five small experts, one for each skill, give the solver its first guess. They learned only from movements that the solver found by itself. [The model card](model/MODEL.md#move-experts)
- Drag a slider in the viewer and the move solves itself again while it plays. It shows the push of the floor, the mass centre and the force from nowhere that is left.
- `--set` changes a move, `--move` solves one you write yourself from a few poses. [Physics moves](docs/PHYSICS.md)
- `--check` has a new line that says how much of a clip neither gravity nor the floor can explain. Its mass centre now counts every limb. The older examples keep their verdicts.
- Routes that start from rest or speed up to a run have fewer jerks, drops and sliding feet. Over 20 routes with 24 seeds each, clips with a clear fault fell from 133 to 52. The bundled presets are unchanged.
- Six more examples, 44–49, that find their own steps: shoved from behind, from the side and while running, walk, turn and stop, run and stop, and an errand. For every order the solver compares several ways to step and takes the one that costs least. [Steps](docs/STEPS.md)
- Press on the body in the viewer, drag and let go to shove it. It reacts from that very moment. A list shows the ways it weighed. A journey opened from a file can be shoved as well.
- `--move` also solves a list of orders: stand, walk, run, turn and be shoved. `--check` takes a shove that the clip names as given and lists it.

## 简体中文

- 播放器最上面新增「自己来操控」：用键盘或圆盘让身体走动，随时推它。每次反应只需约百分之一秒的计算。[实时操控](docs/LIVE.zh-CN.md)
- `python build_live.py` 把这个身体做成一个脚本，可以放进你自己的游戏，也能带动 three.js 的角色。附带一个小例子，让你从人群里跑过去。
- 求解器编译成了 WebAssembly，答案相同，速度是原来的 3.7 倍。`--quick` 凭反射求解 44–49 号示例和其他路程，约一秒就能算好。
- 新增 36–43 号八个示例：跳跃、后空翻、前空翻、侧空翻、转体跳、后空翻转体一周、大字跳和大跳。它们由求解器在重力、地面接触和人体力量的限制下生成，没有使用录制数据。
- 五个小型专家网络，每个动作一个，为求解器给出第一个猜测。它们只学习求解器自己找到的动作。[模型说明](model/MODEL.zh-CN.md#动作专家)
- 在播放器里拖动滑块，动作会一边播放一边重新求解，画面上同时显示地面的推力、质心和剩余的凭空而来的力。
- `--set` 调整动作，`--move` 求解你自己用几个姿势编写的动作。[物理动作](docs/PHYSICS.zh-CN.md)
- `--check` 新增一行，说明一段动作中有多少力无法用重力和地面解释。质心现在计入每个肢体，原有示例的检查结论不变。
- 路线中从静止起跑或加速到奔跑时，突然抽动、身体下沉和滑步的情况减少。20 条路线各用 24 个种子测试，有明显问题的片段从 133 个降到 52 个。自带的预设保持不变。
- 又新增 44–49 号六个示例，它们自己决定怎么迈步：走路时背后被推、站立时侧面被推、跑步时侧面被推、走转停、跑步急停和跑一趟。每条指令，求解器都会比较几种迈步方式，选最省力的一种。[迈步](docs/STEPS.zh-CN.md)
- 在播放器里按住身体拖动再松开，就能推它。它从那一刻开始反应，列表会显示它权衡过的方式。从文件打开的路程也可以推。
- `--move` 也可以求解一串指令：站、走、跑、转弯和被推。`--check` 把动作文件写明的推力当作已知条件，并单独列出。

## 日本語

- ビューアのいちばん上に「自分で動かす」を追加しました。キーボードかパッドで体を動かし、いつでも押せます。1回の反応にかかる計算は約100分の1秒です。[リアルタイムで動かす](docs/LIVE.ja.md)
- `python build_live.py` で、この体を1つのスクリプトにまとめ、自分のゲームに入れられます。three.js のキャラクターも動かせます。人混みの中を走る小さな例も付いています。
- ソルバーを WebAssembly にコンパイルしました。答えは同じで、3.7倍の速さです。`--quick` を付けると、44〜49番やそのほかの道のりを反射で約1秒で求めます。
- 36〜43番の8本を追加しました。ジャンプ、バク宙、前宙、側宙、回転ジャンプ、バク宙1回ひねり、スタージャンプ、リープです。重力、床との接触、人の筋力の範囲でソルバーが動きを見つけます。収録データは使っていません。
- 技ごとに1つ、計5つの小さなエキスパートが、ソルバーに最初の予想を渡します。学習に使ったのは、ソルバーが自分で見つけた動きだけです。[モデルの説明](model/MODEL.ja.md#動きのエキスパート)
- ビューアでスライダーを動かすと、再生しながら動きを計算し直します。床が押す力、重心、残った「出どころのない力」も表示します。
- `--set` で動きを調整し、`--move` で自分の書いた数個のポーズから動きを計算できます。[物理モーション](docs/PHYSICS.ja.md)
- `--check` に、重力と床では説明できない力を示す行を追加しました。重心はすべての部位を含めて計算するようになりました。既存サンプルの判定は変わりません。
- 静止からの走り出しや走りへの加速で、動きのカクつき、体の沈み込み、足の滑りが減りました。20本の経路をそれぞれ24通りのシードで試し、はっきりした問題のあるクリップは133本から52本になりました。同梱のプリセットに変更はありません。
- 足の運びを自分で決める6本、44〜49番を追加しました。歩いていて背中を押される、立っていて横から押される、走っていて横から押される、歩いて曲がって止まる、走って止まる、おつかいです。指示ごとにいくつかの踏み出し方を比べ、いちばん楽なものを選びます。[足の運び](docs/STEPS.ja.md)
- ビューアで体をつかんでドラッグし、離すと押せます。まさにその瞬間から反応し、比べた踏み出し方を一覧で表示します。ファイルから開いた道のりでも押せます。
- `--move` で、立つ、歩く、走る、曲がる、押されるという指示の並びも計算できます。`--check` は、クリップに書かれた押す力を与えられたものとして扱い、一覧に表示します。

# Ajian Motion 6.4.0 · Day 1

## English

- Walk, run and sprint with turns, speed changes and new arm swing and foot contact. Choose a direction in 08–10 and copy the settings into a prompt. The other 15 entries and the existing scene controller keep their original motion.
- The kit also includes the motion checker, finger follow and timed hand gestures.
- [Movement controls](docs/MOTIONS.md) · `--speed` · `--turn` · `--seed` · `--route`

## 简体中文

- 更新走路、奔跑和冲刺的步态、摆臂及落脚，支持转弯和连续变速。08–10 号可切换方向并复制提示词。其余 15 个动作和原场景控制器保持原有表现。
- 完整体验包也包含动作检查、手指跟随和定时对话手势。
- [查看移动参数](docs/MOTIONS.zh-CN.md) · `--speed` · `--turn` · `--seed` · `--route`

## 日本語

- 歩行、ランニング、全力疾走の歩幅、腕振り、接地を調整しました。移動中の方向転換や加減速に対応し、08〜10番で方向の選択と指示のコピーができます。ほかの15本と既存のシーンの動きはそのままです。
- 動作チェック、指の追従、会話中の手ぶりもフルキットで使えます。
- [移動の設定](docs/MOTIONS.ja.md) · `--speed` · `--turn` · `--seed` · `--route`

# Ajian Motion 6.3.1

## English

- Browse 18 motions by thumbnail or search, switch between skeleton and character views, and step through each frame. Choose a landscape or plain background.
- The viewer opens in English and remembers your choice of English, Simplified Chinese or Japanese. It also remembers your license confirmation or skeleton-only choice in this browser.

## 简体中文

- 18 个示例支持缩略图浏览和搜索。可以切换骨骼和人物视图、逐帧查看动作，并选择山水或素色背景。
- 首次打开默认显示英文，可切换简体中文和日文。浏览器会记住你选择的语言，以及人物协议确认或仅看骨骼的选择。

## 日本語

- 18 種類の動きをサムネイルや検索で選べます。骨格とキャラクターの表示切り替え、コマ送り、山水画と無地の背景に対応しました。
- 初回は英語で表示され、簡体字中国語と日本語に切り替えられます。言語の選択、利用規約への同意または骨格のみの表示設定をブラウザに保存します。

# Ajian Motion 6.3.0

## English

- Three adjustable gait controllers and fifteen saved motion tracks. Example 35 includes seven wrist-led cuts with a hand close-up.
- Timed gestures and 7, 13 or 21 key poses for planted-foot reconstruction. Portable 51-joint JSON and BVH exports.
- English, Chinese and Japanese guides, player controls and Codex prompts. Ajian AC02 is available separately under the character terms in the full kit.

## 简体中文

- 三个步态控制器与十五条保存的动作轨迹。35 号为连续七刀的手腕切菜，支持手部近景。
- 支持定时手势和定足动作的 7、13、21 个关键姿势重建。可导出 51 关节 JSON 和 BVH。
- 播放器、使用说明、Codex 提示词支持中英日三语。完整版另带独立授权的阿笺 AC02。

## 日本語

- 3種類の歩行・走行制御と15本の保存済みモーション。35番では連続で7回切る動作を手元から確認できます。
- 時間指定のジェスチャーと、両足を固定した動きの補間（キーポーズ7、13、21個）に対応。51関節の JSON と BVH に書き出せます。
- ビューア、ガイド、Codex 用プロンプトは英語・中国語・日本語に対応。フルキットには独自の利用規約が適用される阿笺 AC02 が付属します。
