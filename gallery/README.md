# Ajian Motion library

[Open the gallery](https://ajian-motion.github.io/ajian-motion/gallery/) · [Motion data](../Motions/README.md) · [MIT](../Motions/LICENSE)

Serve the repository root over HTTP and open `/gallery/`. The hosted library displays Ajian by default. The local source build uses the neutral 51-joint rig. Download BVH for the skeleton in centimetres, or JSON for the motion with available props. No sign-in or character package is required. Copying a link includes the selected motion, for example `#reverse/ApprovedReverse`.

Use `?set=npc&play=tour#shop/WrapGift` for the sequential NPC playlist or `?set=new` for all additions. The loop setting can be changed above the preview. The gallery reads local XYZ prop scale from JSON, including ribbons and bellows.

Run from the repository root with Python 3.10 or newer. The index builder uses the standard library and checks the SHA-256 digests in `Motions/index.csv`.

```sh
python gallery/catalogue.py
python gallery/catalogue.py --offline
python gallery/catalogue.py --site ajian-site.zip
```

The first command refreshes the index. The second prepares the ignored local preview cache so Chrome or Edge can open `gallery/index.html` by double-click. File mode copies the motion ID. The third writes a new ZIP for static hosting. Serve the contents at the same level, with `index.html` at the site root. The default ZIP omits all local caches and character assets. It requires HTTP.

## Official character preview

An official preview build starts with Ajian AC02. The **Skeleton** control switches views without interrupting playback. **Character terms** opens the separate character agreement. The two download buttons always serve the original motion files, which contain no character mesh.

The public checkout and default site build use the skeleton. A rights holder can supply a verified preview file with the optional `--character` flag for a local preview or an authorized site build. A character-enabled site delivers the licensed mesh, rig and face data to the browser. The site omits unrelated kitchen assets and hand corrections unused by these clips. On slower connections the skeleton animates until Ajian is ready. Keep those outputs private unless their distribution is separately authorized. Use HTTPS or localhost for the interactive character. The gallery never writes a license acceptance.

## 简体中文

在网站打开 `/gallery/`，点选动作即可播放，支持拖动旋转、变速、切换视角和单条下载。BVH 保留骨架，单位为厘米。JSON 保留已有的道具轨迹。网页链接可直接指向选中的动作。双击本地文件前可在仓库根目录执行上面的第二条命令。本地复制按钮复制动作 ID。第三条命令将站点打包，解压后通过 HTTP 提供服务。

正式角色预览版默认显示阿笺。选择「骨架」即可切换，时间轴保持不变。可在下载区打开人物使用协议。公开源码和默认站点包只带骨架。启用角色的站点会向浏览器传送模型数据，需使用 HTTPS 或本机地址。动作下载始终不含模型。网页不会记录代为同意。

## 日本語

サイトの `/gallery/` でモーションを選ぶと再生が始まります。ドラッグで回転し、再生速度や視点を変更できます。BVH はセンチメートル単位の骨格データ、JSON は利用可能な小道具の軌跡を含みます。ローカルで HTML を直接開くには、リポジトリのルートで上記の 2 番目のコマンドを実行してください。ローカルでコピーできるのはモーション ID です。3 番目のコマンドは静的サイト用の ZIP を作成します。展開して HTTP で配信できます。

公式のキャラクタープレビューでは、最初に阿笺を表示します。再生中でも「骨格」に切り替えられます。キャラクター利用規約はダウンロード欄から確認できます。公開ソースと通常の配布パッケージは骨格のみです。キャラクターを有効にするとモデルデータがブラウザーに送られます。HTTPS または localhost を使用してください。モーションのダウンロードにモデルは含まれません。
