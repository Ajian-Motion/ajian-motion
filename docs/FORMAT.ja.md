[English](FORMAT.md)　 · 　[简体中文](FORMAT.zh-CN.md)　 · 　**日本語**

# 入出力形式

## モーション全体

`examples/06-wave.json` を参照してください。`duration` は秒数、`poses` は始点と終点を含む等間隔のフレームです。1行は有限の数値207個です。先頭の3個は骨盤位置（メートル）、続く51組は `rig.json` の基準姿勢に対するローカル回転（クォータニオン、XYZW 順）です。+Y は上、+Z は前、+X は本人の右です。関節 ID は連番ではなく、親と基準姿勢の表を参照します。列番号とは異なります。クォータニオンを正規化し、隣接するフレームで符号の連続性を保ちます。

任意の `props` は物の名前をキーにし、各項目に `shape`、数値の `parameter`、`xyz_xyzw` を持ちます。全区間にわたりポーズ数とは独立にサンプリングします。例は `examples/raise-cup.json` です。小道具の軌道から指の接触や表情は自動で決まりません。35番では `kitchen` 全体、7回の接触時刻と包丁の軌道を保持します。フレーム数と長さが一致する場合に調理シーンを再生します。

歩行や経路の出力には、生成条件を記録した `stride` が入る場合があります。経路を変更する場合は `stride.route` を別の JSON に保存してください。出力したモーション全体をビューアで読み込めます。[方向転換と速度の変化](MOTIONS.ja.md#方向転換と速度の変化)をご覧ください。

物理モーションには `move` が付き、技の名前と設定（またはレシピの名前）、重力、残った「出どころのない力」を記録します。`poses` と並ぶ `floor` はポーズごとに12個の数値を持ちます。左足、右足の順に、床が押す力（x、y、z、体重比）と力のかかる点（x、y、z、メートル）です。動きの書き方は[物理モーション](PHYSICS.ja.md#自分の動きを書く)をご覧ください。

## キーポーズ

`--input` には両足を固定した 0.1〜30 秒の動きを指定します。密な入力から `--keys` で 7、13、21 個を選べます。41目盛りに再サンプリングし、隣同士は2目盛り以上空けます。21個では等間隔になります。`grid` がある場合は 0 から 40 までの単調増加する整数を 3〜21 個指定し、両端を含めて各値に1ポーズずつ与えます。`--keys` は省略します。正規化時刻は目盛りの値を40で割ったものです。

`--scene` には[時間指定のイベント](../.agents/skills/ajian-motion/references/controls.md)を使います。足を動かす場合は歩行用の制御、歩行イベントを含むシーン、または完成した軌道を使ってください。ビューアには生成後の JSON を読み込みます。

## 書き出し

BVH は51関節のみで、移動量はセンチメートル、回転は ZXY 順のオイラー角（度）です。表情、モデル、小道具は含みません。実験的な `--vrm` では使用権のある対応ヒューマノイドモデルを指定し、`--out local/target.npz` と 0〜1 の `--avoidance` を使います。NPZ は外部ツール用で、frames、seconds、hips_index、parents、names を含みます。ビューアの対象は阿笺のみです。この版では他の VRM を検証していません。

## 時間指定で挨拶をつくる

以下をエンジンのディレクトリ内に `local/hello.json` として保存してください。出力先は毎回変えてください。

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

## 位置を指し、幅を示す

会話中の手ぶりは任意です。手で伝えたい箇所だけに `gesture` イベントを加えます。うなずきや視線の移動、間だけで表現することもできます。`form: auto` が手ぶりを選ぶのは、そのイベントだけです。

[編集できるシーン](hands.json)では、左を指したまま少し待ち、次に両手で門の幅を示します。4.8 秒で同じ幅に再び触れるときは手を下ろしたままです。最後の `feature` を `height` に変え、別の出力名で生成すると新しい動きが加わります。

```sh
python motion.py --scene docs/hands.json --out local/hands.json
python motion.py --check local/hands.json
```

生成したモーションを開き、1.0 秒で人差し指の向き、3.6 秒で手のひらの間隔を確認してください。`gesture` イベントには `at` と `duration`（手を戻す時間を含めて 0.86 秒以上）が必要です。ほかは省略可能で、先頭の値が既定値です。

| フィールド | 値 |
| --- | --- |
| `form` | `auto`、`point`、`extent`（幅）、`palm`、`handle`（つかむしぐさ）、`path`、`landmark`（片手を基準にもう片方を動かす）、`beat`、`hold` |
| `purpose` | `inform`、`quiet`、`reason`、`ask`、`offer`、`contrast`、`correct`、`emphasize`、`repair`、`confirm`、`search` |
| `side` | 主に動かす手。 `auto`、`left`、`right` |
| `locus` | 話し手から見た方向。 `unknown`、`left`、`right`、`center` |
| `visibility` | 聞き手から見えるかどうか。 `unknown`、`visible`、`hidden` |
| `knowledge` | 聞き手がその特徴を知っているかどうか。 `unknown`、`new`、`shared`、`disputed` |
| `referent`、`feature` | 対象と特徴。それぞれ 1〜48 文字。不明なら省略するか `-` を指定します。 |
| `range`、`emphasis` | 0〜1。既定値は順に 0.5 と 0。動きの幅と主に動かす手の指の曲げ方を調整します。 |

指差しには `visible` と、指定済みまたは記憶済みの方向が必要です。自動の `inform` は既知の特徴を省くことがあります。もう一度示すには `new` を指定します。`quiet` と `confirm` は新しい動きを起こしません。`hold` または `search` は、時間が重なるか、開始時刻が直前の終了時刻と一致する対応の手ぶりを延長します。

腕、手振り、腕の関節回転のイベントが先にその手を確保します。残りの手は開始時刻順に割り当て、同時なら入力順を使います。割り当てられないときは警告を出し、元の動きを保ちます。`extent` と `landmark` には両手が必要です。時間指定の指示を使い、音声解析、衝突判定、小道具との接触は扱いません。`movement.gesture_pose.plan_scene(events)` で選択結果を確認できます。両足を固定したシーンでは `--keys` で指定した数のキーポーズで身体の動きを補間し、出力の各フレームに手ぶりを加えます。歩行シーンは専用の制御でフレームごとに処理します。

---

[Ajian Motion](../README.ja.md)
