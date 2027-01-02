[English](README.md)　 · 　[简体中文](README.zh-CN.md)　 · 　**日本語**　 · 　[Patreonで応援する](https://patreon.com/TYDevLab)

# Ajian Motion

**[500 本のモーションを 3D でプレビューし、BVH または JSON を個別にダウンロード](https://ajian-motion.github.io/ajian-motion/gallery/)**

[**コミュニティのモーション集**](https://github.com/Ajian-Motion/ajian-motion/discussions/categories/show-and-tell) · パック単位で共有、ダウンロード、投票ができます。利用前に投稿者のライセンスをご確認ください。

**6.5.1** · [フルキット](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Full-Kit.zip) · [モーション500本のみ](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Animations.zip) · [ソースとモーション集](https://github.com/Ajian-Motion/ajian-motion/releases/download/v6.5.1/Ajian-Motion-6.5.1-Source.zip)

フルキットのプレビュー用キャラクター Ajian AC02 には[専用の利用規約](licenses/AJIAN-CHARACTER.ja.md)が適用されます。ジェネレーターは同梱のパラメータでローカル動作します。元の学習データは不要で、配布物にも含まれません。

制作 [@ycwdjb599-hub](https://github.com/ycwdjb599-hub)（TY）❤️

**まずはここから** · 下のプロンプトをコピーして、Codex やお使いの AI コーディングエージェントに貼り付けてください。

```text
https://github.com/Ajian-Motion/ajian-motion の main ブランチ、またはローカルの Ajian Motion 6.5 を使ってください。AGENTS.md と同梱の Skill を読み、独立環境に requirements.txt の依存関係を入れてください。motion.py のある場所で python motion.py --show stairFlow/ArmDownFree を実行し、--preset と新しいシードで階段を素早く下りる動作を生成してください。別名の JSON と BVH を保存し、JSON を検査して index.html または Start.html で開く方法を教えてください。キャラクター規約は自分で確認します。
```

**人の動きをプログラムでつくる、オープンソースのアニメーションエンジン。** 歩く速さや手を振るタイミングを調整したり、少数のポーズから動きを補間したりできます。阿笺（Ajian）で再生し、JSON や BVH に書き出せます。

生成したモーションは、**自分で作ったキャラクター**を含め、互換性のある人型リグを持つキャラクターにリターゲットできます。

## GitHub 1,000スター記念モーション集

GitHubでの1,000スターをありがとうございます！前回公開した189本と新たに収録した311本を合わせた500本です。統合した旧版11本も元のIDでコマンドから呼び出せます。「NPCの日常」には、包装、読書、ハトの餌やり、洗濯干し、果物の収穫など180本を収録しました。

[今回追加した311本を見る](https://ajian-motion.github.io/ajian-motion/gallery/?set=new#basketball/LeftCorner)  ·  [NPCの日常動作180本を連続再生](https://ajian-motion.github.io/ajian-motion/gallery/?set=npc&play=tour#shop/WrapGift)

## 6.5 · 全身モーション生成と 500 本のアニメーション

階段ダッシュ、折り返し、跳び越しを試してください。用意されたモーションをそのまま使うことも、設定を変更して新しい動きを作ることもできます。

ソース版は index.html、フルキットは Start.html を開きます。厳選した 48 本を確認できます。**500 プリセット** で Motions/JSON を選ぶと、ページを閉じるまで全件をプレビューできます。**Motions/index.html** から直接ファイルを探せます。

異なる身体軌道が 500 本あり、それぞれ JSON と BVH で収録されています。トップ画面の全身動作 30 本はこの中に含まれます。36 番は階段、37 番は折り返し、38 番は跳び越し、65 番はパルクールです。JSON は小道具の軌道に対応し、BVH は身体のみで単位は cm です。

[6.5 · ZIP](https://github.com/Ajian-Motion/ajian-motion/archive/refs/heads/main.zip)  ·  [JSON + BVH](https://github.com/Ajian-Motion/ajian-motion/tree/main/Motions)  ·  [プリセットガイド](docs/PRESETS.ja.md)


初回は英語で表示されます。右上で簡体字中国語または日本語に切り替えると、選択した言語がブラウザに保存されます。「骨格のみ表示」でも動きを確認できます。

[使い方](docs/START.ja.md)　·　[Codex 用プロンプト](docs/CODEX.ja.md)　·　[モーション一覧](docs/MOTIONS.ja.md)　·　[開発に参加する](CONTRIBUTING.ja.md)

https://github.com/user-attachments/assets/8c3f7da9-b5dd-4124-b28f-92c16dbbc24f

*Ajian Motion · Blender で動きと表情を個別に演出した15秒のデモです。*

> エンジン、サンプルモーション、同梱データから生成したモーションデータ単体には [MIT ライセンス](LICENSE) が適用されます。阿笺 AC02 は[別途定める非商用の利用規約](licenses/AJIAN-CHARACTER.ja.md)に従います。ソースにはキャラクターは含まれません。

## まずは動きを見てみる

フルキットをすべて展開し、WebGL 2 に対応したパソコン版の Chrome または Edge で **Start.html** を開きます。日本語を選び、キャラクター利用規約に同意したら「再生を開始」を押します。サンプルの再生に開発環境は不要です。

| おすすめ | 注目するところ |
| --- | --- |
| **08 · ランニング** | 横から見ると、腕の振りと足運びの関係がよく分かります。 |
| **12 · 振り向いて手を振る** | 斜め前から、頭、肩、手の動きがどうつながるかを見てください。 |
| **17 · 低い所からカップを取る** | 0.5 倍速で、カップが上がるにつれて膝が伸びる様子を確認できます。 |
| **35 · 手首を使って素早く切る** | 「手元」で連続する7回の包丁さばきを、「全体」で姿勢を確認できます。 |

## Codex で新しい動きをつくる

展開したフォルダーを Codex で開き、次の文を貼り付けます。使える操作は[同梱の Skill](.agents/skills/ajian-motion/SKILL.md) にまとめてあります。

> AGENTS.md と Ajian Motion の Skill を読んで、4秒間の挨拶を新しく作ってください。少し右に重心を移してから、本人の右手を2回振りながら、軽く1回うなずきます。両足はその場に固定してください。編集可能なシーンと生成したモーションの JSON を新しいローカルフォルダーに保存し、再生方法を教えてください。利用規約は自分で確認します。

## コマンドで実行する

Python 3.10 または 3.11、NumPy、SciPy を使います。ポーズ補間には Node.js も必要です（Node 24 で確認）。[セットアップ](docs/START.ja.md)を済ませ、`motion.py` のあるディレクトリで実行してください。

```sh
python motion.py --list
python motion.py --example run --seconds 4 --speed 3.42 --turn 60 --out local/run.json
python motion.py --example 06-wave --out local/wave.bvh
python motion.py --check local/run.json
```

「モーションを開く」から `local/run.json` を選びます。BVH は対応するアニメーション編集ソフトに読み込めます。再実行時は別の出力名を指定してください。`--check` は完成したクリップを床と重力に照らして測定し、確認すべき時刻を表示します。詳しくは[動きを確認する](docs/CHECK.ja.md)をご覧ください。

**会話中の手ぶり**　指差し、幅の表現、言葉の強調に[時間指定の手ぶり](docs/FORMAT.ja.md#位置を指し幅を示す)を使えます。`gesture` を省くと元の動きが保たれます。[6秒の例](docs/hands.json)を試せます。

## 6.5 でできること

- **生成**　歩きながら、または走りながら向きを変えたり、1本の経路の中で速度を変えたりできます。振り向き、重心移動、手振りなども時間軸に沿って組み合わせられます。
- **補間**　両足を固定した独自のモーションには、7、13、21 個のキーポーズを選べます。初期値は 21 です。[6.3 のポーズ補間モデル](model/MODEL.ja.md)は合成した軌道で学習しています。
- **再利用**　保存済みのモーションがほかに15本あります。これらは元の軌道を再生するため、キーポーズ数の設定は影響しません。
- **書き出し**　51関節に対応しています。JSON には小道具の軌道も保存できます。BVH は身体の動きのみです。対応 VRM への転送は実験段階です。

入力にはモーションデータや時間指定のイベントを使います。動画からの抽出、リップシンク、表情の演出は別途作業が必要です。物をつかむ位置に微調整が必要な場合もあります。

## 今後の取り組み

動きのつなぎ、指と物の接触、全身の連動を改善していきます。不自然に見える箇所があれば、[参加ガイド](CONTRIBUTING.ja.md)に沿って再現できる小さな例をお寄せください。

阿笺は個人の非商用の研究やテストに使えます。非商用のレンダリング動画や静止画は公開できます。キャラクターの改変、再配布、商用利用は禁止です。モデルを含むビューアやフルキットの共有もお控えください。

[データ形式](docs/FORMAT.ja.md)　·　[変更履歴](CHANGELOG.md)　·　[ライセンス](NOTICE.md)
