[English](CHECK.md)　 · 　[简体中文](CHECK.zh-CN.md)　 · 　**日本語**

# 動きを確認する

`--check` は完成した JSON クリップを読み込み、床と重力に照らして測定します。何かが見つかった行には確認すべき時刻が表示されるので、かかとが何秒で滑るかをそのまま報告できます。AI エージェントがモーションを生成した後に同じ結果を読むこともできます。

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

## 各行の測定内容

| 行 | 測定内容 | 時刻を表示するしきい値 |
| --- | --- | --- |
| slide | かかと、または足指の付け根の点が、接地中（両足が立つ高さから 4 mm 以内）に床に沿って動いた距離 | 1 cm |
| dip | かかと、または足指の付け根の点がその高さより沈んだ深さ | 1 cm |
| pop | 前の 2 フレームと後の 2 フレームを通る 3 次曲線から関節が外れた距離。前後あわせて 0.25 秒間の通常値の 4 倍以上の場合 | 1 cm |
| fingers | 指または親指の関節の、レストポーズからの角度 | 120° |
| follow | 0.12～0.90 秒で手のひらが 20° 以上回転し、5 本の指の付け根のワールド回転角の中央値がその 30% 以下の場合。物に手を添えている場合は意図した動きか確認します。 | 左右の手ごとに警告 |
| fall | 重心の下向き加速度。0.1 秒の区間で読み取ります。滞空ごとにそのフレームだけでも当てはめます | 1.3 g |
| load | 両足にかかる力（体重比） | 5 |
| grip | 両足に必要な摩擦係数。水平方向の力を垂直方向の力で割った値で、両足が体重の 0.8 倍以上を支えている間だけ計算します | 1.0 |
| balance | 圧力中心から足裏の点までの距離。前後 0.3 秒のあいだ接地が変わらないときだけ計算します | 5 cm が 0.1 秒 |
| physics | 体全体に必要な力とモーメントのうち、体の重さと床では説明できない分。0.05 秒の区間で読み取り、手足すべての回転も計算に含めます。最初の2つは体重を単位とした平均、最後のかっこ内は最大値とその時刻です。 | なし。クリップの比較に使います |
| shoves | [押されたクリップ](STEPS.ja.md)だけに表示します。外から押す力の大きさ、長さ、時刻です。クリップ自身に書かれている値で、ほかの行はこれを与えられたものとして扱います。 | なし |

しきい値は `movement/check.py` 冒頭の定数です。`--out` を指定すると、測定結果を JSON（メートル、秒、度、g）で書き出します。各行の最大値と、`kind`、`at`、`value`、`text` を持つ `found` のリストが入ります。

## 対象外

- 支えとして数えるのは床だけです。椅子に座る、机にもたれるクリップはバランスを外れたと判定されます。`props` 行にはクリップに含まれる物体が表示されます。
- バランスは立っている間だけ判定します。ステップや歩行・走行は判定しません。
- 脚は、その足の着地や蹴り出しの前後 0.05 秒はポップの判定から外します。軌道が実際に折れるためです。
- 手が物の上で止まるとポップとして表示されることがあります。このチェックは物体を認識しません。
- 強い踏み切りや着地では腕が揺れ、指先がポップと表示されることがあります。この揺れは実際に起こるものです。
- 重心は `movement/body.py` の平均的な重さの配分で、すべての部位を計算に含めます。圧力中心には回転の運動量を含めていません。そのため、同じ時刻に重力と床で説明できない力とモーメントが、合わせて体重の 0.02 倍以上あるときだけ、傾きを表示します。
- `physics` の行が考慮するのは足裏と床だけです。椅子に座る、机に手をつく、強くデフォルメした走りなどでは「出どころのない力」が必要になりますが、動きが正しい場合もあります。[物理モーション](PHYSICS.ja.md)ではほぼ 0 になります。

---

[Ajian Motion](../README.ja.md)
