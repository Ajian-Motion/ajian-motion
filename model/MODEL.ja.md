[English](MODEL.md)　 · 　[简体中文](MODEL.zh-CN.md)　 · 　**日本語**

# 6.3 合成軌道による補間モデル

少数のポーズから上半身の軌道を補間し、ソルバーが骨格と脚の制約を処理します。パラメーター数は636,118です。推論は `runtime/sparse.js` にあり、コマンドラインの補間には Node.js を使います。サンプルはそのまま再生され、歩行系の制御と保存済み軌道は別の経路を通ります。

配布する重みは `learning/synthetic.py` が生成する合成軌道で学習しました。第三者のモーションライブラリや内部実験の重みは含みません。内部実験とは学習入力が異なるので、見た目の評価も分けて扱います。

シードは6413、バッチサイズは96、学習は2,400ステップです。学習用12,288件、検証用768件、評価用1,024件です。[指標](metrics.json)の位置誤差は腕の長さを単位とし、速度は1目盛りあたりの腕の長さで表します。3、5、7ポーズの値は学習時の評価用です。CLI の7、13、21ポーズに対する好みを測ったものではありません。

Python、NumPy、PyTorch を用意し、新しい出力先で `python learning/train.py local/trained` を実行します。CPU または対応する CUDA デバイスが使えます。浮動小数点演算により結果に差が出る場合があります。別のコピーで `model/synthetic.json` を差し替え、`python build_viewer.py` と `python tests/smoke.py` を実行してください。学習にキャラクターは不要です。ソフトウェアと公開した重みには [MIT](../NOTICE.md) が適用されます。

## 動きのエキスパート

`moves.json` には、[物理モーション](../docs/PHYSICS.ja.md)用の小さなネットワークが5つ入っています。内蔵の技ごとに1つで、「種類ごとに専門のモデルを持つ」という考え方に沿っています。エキスパートは技の設定と6つの小さな癖を読み取り、動き全体を一度に答えます。踏み切り前、空中、着地後の61の時点について、それぞれ54個の数値です。初めの3つが重心の位置、残りがその周りの姿勢です。空中の重心は正確な放物線に乗せるので、計算を始める前から、答えは重力どおりに落ちます。学習した約7,800の重みで、40種類の動きの形を混ぜ合わせます。その後、ソルバーが動き全体を運動の法則に合わせます。

**重心で答える理由。** 宙返りでは腰が重心の周りを速く回るため、姿勢がわずかにずれるだけで、大きな力がかかっているように見えます。同じ教材で学習させ、練習していない72通りのバク宙で比べると、腰の軌道を答えさせた場合の「出どころのない力」は中央値で体重の 0.44 倍、重心の軌道なら 0.07 倍です。

**データの出典。** エキスパートが学んだのは、ソルバーが短いレシピと重さのある骨格から自分で見つけた動きだけです。収録データ、このライブラリのクリップ、ほかのモデルは使っていません。1回目はレシピのポーズだけを出発点に、技ごとに240通りの無作為な設定で動きを求めました。続く2回は、それぞれ前の回のエキスパートの答えから始め、技ごとに別の480通りで動きを求めました。公開したエキスパートは3回目のデータで学習しています。「出どころのない力」が体重の0.008倍未満の動きだけを教材にしました。

**練習していない設定での結果。** 教材の15%を評価用に残しました。計算を始める前の値を、技ごとに12件の中央値で示します。

| 技 | レシピのポーズ | 最も近い既知の動き | 同じ教材への二次式の当てはめ | エキスパート | ソルバーの反復回数（ポーズから、エキスパートから） |
| --- | ---: | ---: | ---: | ---: | ---: |
| ジャンプ | 0.86 | 0.09 | 0.04 | 0.05 | 32 · 15 |
| バク宙 | 1.22 | 0.09 | 0.08 | 0.08 | 36 · 20 |
| 前宙 | 1.09 | 0.09 | 0.06 | 0.05 | 47 · 29 |
| 側宙 | 1.76 | 0.06 | 0.04 | 0.04 | 41 · 14 |
| 回転ジャンプ | 0.72 | 0.04 | 0.05 | 0.04 | 28 · 14 |

数値は「出どころのない力」で、単位は体重です。重心で表す効果はどの方法にもあるため、普通の二次式でもよい結果になります。計算後の動きに最も近いのはエキスパートです。差が大きいのはバク宙と前宙で、関節のずれは4〜5cm、二次式では6〜7cmです。最も近い既知の動きから始めても反復回数はエキスパートと同じくらいで、5つの技のうち3つではさらに少なくなります。ただし2,400件の教材をすべて持つ必要があり、データ量は10倍以上になります。どこから始めても、計算後は 0.01 を下回ります。

エキスパートが練習したのは地球の重力だけです。ほかの重力では予想が粗くなり、バク宙では火星で体重の約0.4倍、月で約2.3倍が残ります。それでも書かれたポーズの半分より小さいので、ソルバーは同じようにここから始めます。

**再現方法。** 公開したファイルは次のコマンドで作りました。Apple M5 Max で42分かかりました。PyTorch と、macOS や Linux のようなシェルが必要です。プロセスごとに別々の設定を選ぶため、`--workers` の値も結果に影響します。Node や PyTorch の版が違うと、数値が少し変わることがあります。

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

別のコピーで `local/moves/3.json` を `model/moves.json` として置き、`python build_viewer.py` とテストを実行してください。新しい技は、`runtime/moves.js` にレシピと設定範囲を書くだけで追加できます。エキスパートがなくてもすぐに使え、あれば速くなります。

## 安定した一歩

`gaits.json` は[足の運び](../docs/STEPS.ja.md)に使う表で、ネットワークではありません。124 kB の中に、立ち姿、0.6〜2.2 m/s の歩き、1.8〜5 m/s の走りが、0.05 m/s きざみで入っています。どの項目も、いつまでも続けられる一歩です。かかる時間、かかと、足指の付け根、つま先が床に着く時刻と離れる時刻、そして54個の数からなるポーズが8つあります。次の一歩はその鏡像です。

**出どころ。** すべてソルバーが自分で見つけました。使ったのは、重さのある骨格、運動の法則、いくつかの癖、`runtime/steps.js` にある力の負担の重みです。収録データも、このライブラリのクリップも、ほかのモデルも使っていません。重みは調整してあります。[足の運びの現在の制限](../docs/STEPS.ja.md#現在の制限)をご覧ください。

**速さごとの求め方。** そのうち17通りの速さでは、タイミングを体が自分で選びました。残りは隣り合う2つのタイミングを引き継ぎ、同じように計算してあります。そのため、[リアルタイムで動かす体](../docs/LIVE.ja.md)は、どの速さもすぐに使えます。「出どころのない力」は、表の値をそのまま使っても体重の 0.006 倍未満、隣り合う2つを混ぜると最大 0.016 倍、もう一度計算すれば 0.003 倍未満です。

**再現の手順。** Apple M5 Max で約10秒かかります。

```sh
mkdir -p local/steps
python -m movement.body local/steps/body.json
node learning/gaits_teacher.js local/steps/body.json local/steps/gaits.json
```

別のコピーで結果を `model/gaits.json` として置き、`python build_viewer.py` とテストを実行してください。

## 反射

`reflexes.json` は[リアルタイムで動かす](../docs/LIVE.ja.md)ためのネットワークで、1バイトの重みが280万個あります。1つの踏み出し方について394個の数を聞きます。体がどう動いているか、どんな指示や力を受けたか、次の数歩がいつ床に着く予定かです。そして、その踏み出し方の負担と、動き全体を答えます。制御ポーズごとに54個の数と、ペースです。答えるのは、大まかな予想との差だけです。その予想では、それまでの動きが次の動きへ少しずつ移り変わります。次に着く足をいつも右足として見るので、片側だけを学べば済みます。そのあとソルバーが数ステップで、答えを運動の法則に合わせます。

**出どころ。** ネットワークは、ソルバーが自分で見つけた反応だけから学びました。ランダムな時間の中で、体は歩き、走り、曲がり、止まり、立て直している最中も含めていつでも押されました。選べた踏み出し方は、すべて最後まで解いてあります。収録データも、このライブラリのクリップも、ほかのモデルも使っていません。学習は3回に分けました。2回目からは、前の回のネットワークがソルバーの出発点を出し、約半分の反応はそのネットワークの答えのまま先へ進めました。自分の誤りから続けることも学ぶためです。公開したネットワークは、あとの2回、31,373の場面の94,684通りから学びました。2回目では、0.2秒以内に2度押された体が、最初に押された力の残りを忘れていました。その影響を受けた可能性のある練習は、前もってすべて除いてあります。

**練習していない場面で。** 10区間に1つを学習から外しました。9,379通りです。各場面で最もよい踏み出し方について、典型的な誤差（二乗平均平方根）は次のとおりです。

| | 大まかな予想 | ネットワーク |
| --- | ---: | ---: |
| 脚の関節 | 0.164 rad | 0.071 rad |
| 腕の関節 | 0.065 rad | 0.030 rad |
| 胴の関節 | 0.057 rad | 0.035 rad |
| 腰の向き | 0.064 rad | 0.033 rad |
| 腰の位置 | 0.27 m | 0.05 m |
| ペース | 18% | 9% |

これらの場面の53%で、ソルバーと同じ踏み出し方を最もよいと答えます。低く聞こえますが、場面の半分では、上位2つの負担の差は 0.09 未満です。ネットワークが選んだ踏み出し方の負担は平均で 0.11 大きく、100回に1回は 1.6 を超えます。できあがった答えの正確さは[リアルタイムで動かす](../docs/LIVE.ja.md#正確さ)をご覧ください。

**再現の手順。** Apple M5 Max で約1時間半かかります。PyTorch と、macOS や Linux のようなシェルが必要です。練習の数は、決めた時間にコンピューターがどれだけ計算できるかで変わります。そのため、同じ水準のネットワークにはなりますが、同一のものにはなりません。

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

別のコピーで `local/reflexes/3.json` を `model/reflexes.json` として置き、`python build_viewer.py` とテストを実行してください。

---

[Ajian Motion](../README.ja.md)
