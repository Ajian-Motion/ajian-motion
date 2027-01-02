[English](PRESETS.md) · [简体中文](PRESETS.zh-CN.md) · [日本語](PRESETS.ja.md)

# 全身モーション生成と 500 本のアニメーション

階段ダッシュ、折り返し、跳び越しを試してください。用意されたモーションをそのまま使うことも、設定を変更して新しい動きを作ることもできます。

ソース版は index.html、フルキットは Start.html を開きます。厳選した 48 本を確認できます。**500 プリセット** で Motions/JSON を選ぶと、ページを閉じるまで全件をプレビューできます。**Motions/index.html** から直接ファイルを探せます。

異なる身体軌道が 500 本あり、それぞれ JSON と BVH で収録されています。トップ画面の全身動作 30 本はこの中に含まれます。36 番は階段、37 番は折り返し、38 番は跳び越し、65 番はパルクールです。JSON は小道具の軌道に対応し、BVH は身体のみで単位は cm です。

## GitHub 1,000スター記念モーション集

GitHubでの1,000スターをありがとうございます！前回公開した189本と新たに収録した311本を合わせた500本です。統合した旧版11本も元のIDでコマンドから呼び出せます。「NPCの日常」には、包装、読書、ハトの餌やり、洗濯干し、果物の収穫など180本を収録しました。

### おすすめ

- 薄紙で包み、箱のふたを閉めてリボンを留める · `shop/WrapGift`
- 広場でハトに餌をまく · `town/FeedPigeons`
- 本を支えてページをめくる · `daily/TurnPage`
- 洗濯ばさみでシャツを干して裾を整える · `house/HangShirt`
- 高い枝のリンゴをひねって摘み、かごに入れる · `garden/AppleReach`
- リングを圧着して用紙をノートに綴じる · `market/BindNotebook`
- カーテンを開けて外を眺める · `home/Curtains`
- 左手のドリブルで加速して曲がる · `basketball/LeftCorner`
- 加速、惰走、制動から再び座りこぎ · `ride/Journey`
- 泳ぎ出しから潜水、浮上、停止まで · `aquatic/Voyage`
- 両腕を振り上げて垂直跳び · `jump/ReachJump`

`--show` で設定を確認してください。`params` が空のモーションは `--preset` だけで再生成できます。ペダルの回転数を変えるには、`ride/SeatedPedal` に `--set rpm=76` を指定します。

```sh
python motion.py --find npc
python motion.py --show shop/WrapGift
python motion.py --preset shop/WrapGift --set tempo=1.12 --out local/gift.json
python motion.py --preset daily/TurnPage --out local/page.bvh
python motion.py --show ride/SeatedPedal
python motion.py --preset ride/SeatedPedal --set rpm=76 --out local/ride-76.json
```

公開設定に必要な推論用の重みを同梱しています。動作ファイルや学習用のデータがなくても生成できます。阿笺 AC02 には別の利用条件があります。

## Codex への指示

```text
https://github.com/Ajian-Motion/ajian-motion の main ブランチ、またはローカルの Ajian Motion 6.5 を使ってください。AGENTS.md と同梱の Skill を読み、独立環境に requirements.txt の依存関係を入れてください。motion.py のある場所で python motion.py --show stairFlow/ArmDownFree を実行し、--preset と新しいシードで階段を素早く下りる動作を生成してください。別名の JSON と BVH を保存し、JSON を検査して index.html または Start.html で開く方法を教えてください。キャラクター規約は自分で確認します。
```

motion.py のある場所で Python 3.10 または 3.11 と requirements.txt を使います。準備後はオフラインで生成できます。従来のキーポーズ補間には Node も必要です。JSON はビューアーで開いてください。

```sh
python motion.py --find stair
python motion.py --show stairFlow/ArmDownFree
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.json
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.bvh
python motion.py --check local/descent.json
python motion.py --example vault-dash --out local/vault.json
python motion.py --example push-door --out local/door.json
```

プリセットには --show を使います。ケース、バケツ、床の箱の持ち上げ、床からの拾い上げは生成専用です。--describe に suitcase、bucket、crate、pickup を指定して確認し、--generate で生成します。weight は体重比、fill は 0〜1、side は右手が 1、左手が -1 です。重さはユーザーが指定します。足の位置の推定と到達・支持の制約を組み合わせます。リグごとの接触位置を確認してください。

## プリセットガイド

| # | 日本語 | --example | --preset |
| ---: | --- | --- | --- |
| 36 | 階段 · 停止と再加速 | `stairs-flow` | `stairFlow/ArmFlowFree` |
| 37 | ダッシュから折り返し | `sprint-return` | `reverse/ApprovedReverse` |
| 38 | 飛び越えて走る | `vault-dash` | `flight/RailDash` |
| 39 | ドアを開けて通る | `push-door` | `threshold/PressGate14` |
| 40 | 立ったまま重心移動 | `relaxed-shift` | `move/shift` |
| 41 | 階段を駆け下りる | `stairs-down` | `stairFlow/ArmDownFree` |
| 42 | はしごを登る | `ladder-walk` | `climb/LadderWalk` |
| 43 | 歩きながら果物を取る | `fruit-pass` | `along/FruitGo14` |
| 44 | 段差のある階段 | `uneven-steps` | `terrain/SoftMixedSteps` |
| 45 | 立ち上がって歩く | `sit-walk` | `seating/SteadyLearn14` |
| 46 | 起伏のある道 | `rolling-trail` | `terrain/SoftTrail` |
| 47 | 助走ジャンプ | `spring-jump` | `jump/Spring` |
| 48 | トレーを拭く | `wipe-tray` | `laborFlow/RelayTray17` |
| 49 | 引き出しから器へ | `drawer-reach` | `threshold/DrawSupport14` |
| 50 | 道を譲って戻る | `give-way` | `passby/YieldRight14` |
| 51 | 歩行速度を変える | `walk-pace` | `move/variable` |
| 52 | その場で反転 | `about-face` | `move/p180` |
| 53 | バランスを取り戻す | `balance-step` | `regain/CatchFromRush14` |
| 54 | 身をかがめて通る | `duck-walk` | `balance/DuckWalk` |
| 55 | 身を乗り出して戻る | `look-back-in` | `cover/SideWait` |
| 56 | 溝を跳び越える | `jump-gap` | `cross/Creek` |
| 57 | 高い椅子に座る | `high-seat` | `stool/Bar` |
| 58 | ほうきで掃く | `sweep` | `yard/Broom` |
| 59 | 移動しながら熊手を引く | `rake` | `yard/GardenMove` |
| 60 | 生地を伸ばす | `rolling-pin` | `bench/Roll` |
| 61 | 鍋を押さえて混ぜる | `stir` | `hands/Pot` |
| 62 | 空気入れを使う | `hand-pump` | `bench/Pedal` |
| 63 | 斜面を横切る | `bank-walk` | `terrain/SoftBankWalk` |
| 64 | テーブルから取る | `table-pass` | `stridePick/Took14` |
| 65 | 跳び越しから階段へ | `parkour-steps` | `chain/ChainTerrace` |
