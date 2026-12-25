# libumbreon API ガイド（CueMol2/3 統合の起点）

`libumbreon` は CueMol の production rendering バックエンドである **POV-Ray の代替**として
作られた、Embree 4 ベースのオフラインレンダラです。CueMol2/3 から **静的リンクして
組み込む**ことを想定しています。このドキュメントは、その統合実装のスタートポイントです。

> 関連: 実装プラン `docs/plans/ao-soft-shadow.md`、最小サンプル `examples/minimal_render.cpp`。

---

## 1. 概要 — 何をするライブラリか

- **入力**: コード上で `umbreon::Scene`（ジオメトリ・カメラ・ライト・マテリアル・フォグ）を組み立てる。
- **呼び出し**: `umbreon::render(scene, options)` を1回呼ぶ。
- **出力**: `umbreon::FrameResult`（linear HDR の RGBA フレームバッファ＋深度）。
- POV-Ray の SDL パーサも OSPRay も**不要**。依存は **Intel Embree 4 + oneTBB のみ**。
- CueMol は **POV ファイルを経由せず**、自前のシーン表現から直接 `umbreon::Scene` を構築する
  （`.pov`/`.inc` パーサは `umbreon_cli`／bench 専用で、ライブラリには含まれない）。

### レンダリングモデル

primary ray + **POV 忠実なローカルシェーディング**（per-geometry の POV finish）。single-bounce。

| 機能 | 対応 | 制御 |
|---|---|---|
| 直接光（distant light）+ 環境光 | あり | `Scene::lights`, `Scene::ambientColor` |
| Ambient Occlusion（メッシュ＋実プリミティブ） | あり（既定 OFF） | `RenderOptions::aoSamples` ほか |
| 影（ハード／ソフト＝エリアライト） | あり（既定 OFF） | `RenderOptions::shadows` ほか |
| 透過（front-to-back over ＋ group alpha 多重パス blend） | あり | `RenderOptions::transparency`, `Scene::groupBlend` |
| OpenGL 線形 fog（深度ベース post-process／透過時 alpha フェード） | あり | `Scene::fog` |
| Phong / Blinn / metallic ハイライト | あり | `Material` |
| 安価な反射（`reflection * background`） | あり | `Material::reflection` |
| 大域照明（GI / radiosity）、屈折、二次反射 | **なし**（設計上スコープ外） | — |

---

## 2. ビルドとリンク

### 依存

- C++17 コンパイラ
- **Intel Embree 4** + **oneTBB**（静的リンク）

取得方法:
- **Linux x64 / macOS x64・arm64 / Windows x64（推奨）**: `task build:static` が CueMol2 の
  **deplibs**（CueMol 本体と同一のプリビルド静的 Embree 4 + TBB）を取得して静的リンクする。
  CueMol との依存バージョン一致が保証される。
- **その他のプラットフォーム**: `brew install embree tbb`、または `task deps:build`（ソースから静的ビルド）。
  詳細はリポジトリ README の「Build」を参照。

`libumbreon` は **静的ライブラリ**なので、Embree/TBB のシンボルは最終リンク時に解決されます。
つまり **consumer（CueMol）側でも Embree 4 と TBB をリンクする必要があります**
（`umbreon::umbreon` ターゲットがこれらを PUBLIC 依存として伝播します）。

公開ヘッダ（`<umbreon/...>`）は **Embree/TBB のヘッダを一切 include しません**。
API を使うのに Embree のヘッダは不要で、必要なのはリンクだけです。

### consumer からの利用方法（2通り）

**(A) find_package（インストール済みパッケージを参照）** — 推奨

```sh
# 1) umbreon をビルドしてインストール
cmake -S . -B build
cmake --build build
cmake --install build --prefix /opt/umbreon     # 任意の prefix

# 2) CueMol 側 CMake
#    CMAKE_PREFIX_PATH に umbreon の prefix と Embree/TBB(Homebrew) を含める
find_package(umbreon REQUIRED)
target_link_libraries(cuemol_render PRIVATE umbreon::umbreon)
```

`find_package(umbreon)` は内部で `find_dependency(embree 4)` と `find_dependency(TBB)` を
呼ぶため、`CMAKE_PREFIX_PATH` に Embree/TBB（macOS では `/opt/homebrew`）も含めてください。

**(B) add_subdirectory（ソースを同梱）**

```cmake
add_subdirectory(third_party/umbreon)
target_link_libraries(cuemol_render PRIVATE umbreon::umbreon)
```

どちらの場合もリンクするターゲット名は **`umbreon::umbreon`** です。

### 公開ヘッダ

統合に必要なのは **1つ**です:

```cpp
#include <umbreon/umbreon.hpp>   // render() + Scene/RenderOptions/FrameResult を取り込む
```

これが推移的に `<umbreon/scene.hpp>`（ジオメトリ／カメラ／ライト／マテリアル型）と
`<umbreon/render/render_types.hpp>`（`RenderOptions`／`FrameResult`）を取り込みます。

画像後処理ヘルパ（`srgbEncode8` / `applyAssumedGamma` / `boxDownsample`）は別ヘッダ
`<umbreon/postprocess/image_ops.hpp>` に分離されています。**エッジ描画（NPR）は専用ヘッダを
include しません**: 公開APIは `<umbreon/render/render_types.hpp>` のオプション型
（`StrokeEdgeOptions` / `ObjectSpaceEdgeOptions` / `EdgeStyle`）を `RenderOptions` に設定して
`render()` を呼ぶだけです（詳細は 4.6 / 4.9）。

#### 公開API面（SSOT — Single Source of Truth）

libumbreon が **公開（install 対象）** とするヘッダは、以下の **11個だけ**です。これ以外の
`src/umbreon/` 配下のヘッダ（`render/embree_renderer.hpp`、`render/pipeline.hpp`、`shading/*`、
`postprocess/fog.hpp`、**`edges/*.hpp`（エッジ抽出・可視性・ラスタライズの実装）**、
`npr/hatch_ink.hpp`（ハッチングのインク数学） など）は
すべて **INTERNAL** であり、install されず、API/ABI 安定性の保証対象外です（予告なく変更されます。
downstream から直接 include しないでください）。

| 公開ヘッダ | 主な内容 |
| --- | --- |
| `<umbreon/umbreon.hpp>` | エントリポイント `render()`、`UMBREON_VERSION_*` |
| `<umbreon/scene.hpp>` | `Scene` / `Mesh` / `Material` / `Sphere` / `Cylinder` / `Camera` / `DistantLight` / `Fog` / `Vec3` 等 |
| `<umbreon/log.hpp>` | `LogLevel` / `LogSink` / `setLogSink()`（診断メッセージの受け取り先。未設定なら従来どおり stderr） |
| `<umbreon/render/render_types.hpp>` | 下記サブヘッダを取り込むアンブレラ（歴史的な単一 include を維持） |
| `<umbreon/render/edge_types.hpp>` | `EdgeClass` / `EdgeStyle` / `SilhouetteMode` / **`StrokeEdgeOptions`** / **`ObjectSpaceEdgeOptions`** |
| `<umbreon/render/hatch_types.hpp>` | `HatchOptions` / `HatchLayer` / `MarkStyle` / `ToneRecipe` / `GroupHatchStyle`（`--hatch` トーンハッチング） |
| `<umbreon/render/render_options.hpp>` | `RenderOptions` |
| `<umbreon/render/frame_result.hpp>` | `FrameResult` / `Pt1Timing` / `Pt1RayCounts` |
| `<umbreon/render/render_progress.hpp>` | `RenderPhase` / `RenderProgress`（進捗・キャンセルチャネル） |
| `<umbreon/postprocess/image_ops.hpp>` | `srgbEncode8` / `applyAssumedGamma` / `boxDownsample` |
| `<umbreon/npr/hatch_shade.hpp>` | `applyHatch`（プレーンポインタ引数のハッチ合成 image op）/ `applyHatchPreset` / `applyHatchLook` / `applyHatchStyle` / `hatchPresetTone` / spec テキスト（`applyHatchSpec` / `hatchStyleToSpec` / `applyHatch{Layer,Tone,Ink}Kv`） |

`render_types.hpp` は互換用アンブレラで、従来どおりこれ1つを include すれば全型が揃います。
新規コードは関心ごとのサブヘッダを直接 include しても構いません（どちらも install されます）。

> **エッジAPIの境界**: 2つのエッジ方式（ストローク / オブジェクト空間）の**公開API は
> オプション型のみ**で、いずれも `render_types.hpp` にあります。抽出・QI可視性・リボン生成などの
> 実装（`edges/screen/stroke_edges.hpp` / `edges/object/mesh_feature_edges.hpp` / `edges/object/object_space_edges.hpp`
> ほか）は INTERNAL に降格し、install されません。`render()` が内部でこれらを駆動します。

この一覧は次の **3箇所と一致**していなければなりません（ヘッダを追加・移動する際は3箇所すべてを更新）:

1. 本表
2. `CMakeLists.txt` の `install(FILES ...)`（public ヘッダのみを install）
3. 各ヘッダ先頭の可視性マーカー — 公開ヘッダは
   `// libumbreon PUBLIC API header (installed). ...`、
   内部ヘッダは `// libumbreon INTERNAL header -- not installed, ...` を先頭に持ちます。
   公開面の照合は `grep -rl 'libumbreon PUBLIC API header' src/umbreon` で行えます（11個返るのが正）。

バージョンは `UMBREON_VERSION_MAJOR` / `_MINOR` / `_PATCH` マクロで参照できます。

---

## 3. クイックスタート（最小例）

完全に動くサンプルは `examples/minimal_render.cpp`（`examples/CMakeLists.txt` で
`find_package(umbreon)` してビルド）。要点のみ抜粋:

```cpp
#include <umbreon/umbreon.hpp>

umbreon::Scene scene;

// 1) ジオメトリ: 三角形メッシュ。`index` を省略すると corner==vertex の自明
//    マッピング（= de-indexed: 三角形 i は頂点 [3i, 3i+1, 3i+2]）になる。§4.3
umbreon::Mesh& mesh = scene.mesh;
for (const umbreon::Vec3& c : corners) {            // 6 頂点 = 2 三角形 (quad)
  mesh.positions.push_back(c);
  mesh.normals.push_back({0, 0, 1});                // 頂点法線
  mesh.colors.push_back({0.2f, 0.4f, 0.8f, 1.0f});  // rgb + opacity(=alpha)
}                                                   // mesh.index は空のまま
mesh.material.ambient = 0.2f;                        // POV finish
mesh.material.diffuse = 0.8f;

// 2) カメラ（orthographic, -Z を向く）
scene.camera.position = {0, 0, 5};
scene.camera.direction = {0, 0, -1};
scene.camera.up = {0, 1, 0};
scene.camera.orthographic = true;
scene.camera.height = 2.5f;

// 3) ライト（distant）
umbreon::DistantLight light;
light.direction = {0, 0, -1};   // 光が進む向き（→ +Z 面を照らす）
scene.lights.push_back(light);

// 4) オプション
umbreon::RenderOptions opt;
opt.width = 256;  opt.height = 256;
opt.supersample = 2;        // アンチエイリアス
opt.aoSamples = 16;         // AO（0 = OFF）
opt.shadows = true;         // 影

// 5) レンダリング
umbreon::FrameResult frame = umbreon::render(scene, opt);

// 6) linear HDR float RGBA -> 8-bit sRGB バイト列（CueMol 側の画像パイプラインへ）
//    srgbEncode8 は <umbreon/postprocess/image_ops.hpp> で提供される。
std::vector<std::uint8_t> rgb = umbreon::srgbEncode8(frame, 3);
```

---

## 4. API リファレンス

### 4.1 エントリポイント

```cpp
FrameResult render(const Scene& scene, const RenderOptions& opt);
```

パイプライン（内部順序）:
`object-space エッジ生成（opt.objectSpaceEdges, 有効時のみ）` → `supersample（opt.width*ss × opt.height*ss で描画）`
→ `Embree primary-ray シェーディング (+AO +影)` → `OpenGL 線形 fog（scene.fog, 平面 eye-z）`
→ `stroke エッジ合成（opt.strokeEdges, 有効時のみ）` → `linear box-downsample` → `assumed_gamma（scene.assumedGamma）`。

- `opt.width` / `opt.height` は **最終出力**サイズ（supersample 前ではない）。
- 戻り値は **linear HDR** のフレームバッファ（後段で sRGB エンコードする）。
- **エッジ描画**は §4.9 を参照。2方式とも `RenderOptions` のフィールドを設定して `render()` を
  呼ぶだけで完結する（追加ヘッダ不要）。両方式の同時有効化は不可（後述の例外）。
- **スレッド**: 内部で TBB により行並列（既定で全コア）。スレッド数を絞りたい場合は
  呼び出し側で `tbb::global_control` を使う。
- **例外**: Embree のデバイス生成／シーン構築に失敗すると `std::runtime_error` を投げる。
  また `opt.strokeEdges.enable` と `opt.objectSpaceEdges.enable` を**同時に true** にすると
  `std::runtime_error`（mutually exclusive）を投げる。
- **状態**: `render()` は呼び出しごとに Embree デバイスを生成・破棄する（ステートレス）。
  そのため**同一プロセスから順に**何度でも呼べる。複数スレッドからの**同時**呼び出しは
  非対応（内部で TBB を使うため）。連続フレームは逐次呼び出すこと。
  （注: 1フレームあたりデバイス＋BVH を再構築するため、対話的に多数フレームを回す用途では
  将来 `Renderer` ハンドルの導入を検討。§7 参照。）

#### 非同期レンダリングと進捗（数分かかる描画向け）

`render()` はブロッキングだが、進捗の取得とキャンセルのために2つの追加インタフェイスがある
（`<umbreon/render/render_progress.hpp>`）。数分かかる描画で「どこまで進んだか」を表示したり、
視点変更・ダイアログ閉じで実行中の描画を中断したりできる。

```cpp
// (1) 低レベル: 進捗・キャンセルチャネルを渡す同期版。呼び出し側が自前スレッドで回す。
FrameResult render(const Scene&, const RenderOptions&, RenderProgress&);

// (2) 高レベル: ライブラリがワーカースレッドを所有する非同期ハンドル。
RenderTask renderAsync(Scene scene, RenderOptions opt);  // 即 return（scene/opt は値渡し）
```

`RenderProgress`（**全フィールド atomic・ロックフリー**。任意スレッドから安全に読める）:

- `float fraction()` — 0.0〜1.0 の全体進捗（フェーズ重み付け・単調非減少。時間見積りではなく
  「おおよその進み具合」）。`RenderPhase phase()` — `Setup`/`CoarseAo`/`Primary`/`GlobalIllum`/
  `Edges`/`Postprocess`/`Done`。`unitsDone()` / `unitsTotal()` — 現フェーズ内の進捗単位
  （行数など。GI フェーズでは推定コスト単位）。
- 重みは固定表ではなく、描画開始時にレンダラが宣言する `RenderPhasePlan`（`setPhasePlan()` /
  `phasePlan()`）で決まる。GI を有効にすると GI が描画時間の 7〜9 割を占めるため、その配分が
  実測コストに追従する。シェア 0 のフェーズは「この描画では走らない」を意味し、区間が潰れて
  バーが飛ばない。`phasePlan()` は合計 1 に正規化した値を返すので、フェーズ区切りを表示する
  UI はここから目盛りを作れる。
- `requestCancel()` / `cancelRequested()` — 協調的キャンセル。描画は行・パス境界でこれを見て
  早期終了し、**部分的な** `FrameResult` を `cancelled == true` で返す（`FrameResult::cancelled`）。

`RenderTask`（move-only。デストラクタが cancel + join するためスレッドリークしない）:

- `progress()` / `phase()` / `done()` / `cancel()` / `wait_for(ms)` / `wait()` /
  `get()`（完了まで join し `FrameResult` を返す。描画中に投げられた例外はここで再送出）。

進捗フックは atomic 加算のみでピクセル値に一切影響しないため、`renderAsync().get()` は
2引数 `render()` と**バイト同一**の結果を返す（決定論保証を維持）。CLI（`umbreon_cli`）は
このAPIでテキスト進捗バーを描画する（TTY 時のみ、stderr）。使用例は
`tests/test_render_async.cpp` と `src/bench/main.cpp` を参照。

### 4.2 `Scene` — 構築する対象

`render()` が参照するフィールド:

| フィールド | 型 | 意味 |
|---|---|---|
| `mesh` | `Mesh` | 三角形メッシュ（surface / density map surface 等）。§4.3 |
| `spheres` | `vector<Sphere>` | CueMol の ball / シルエット接合点。§4.3 |
| `cylinders` | `vector<Cylinder>` | stick / シルエットエッジ。§4.3 |
| `instanceOffsets` | `vector<Vec3>` | 全ジオメトリを各オフセットへ複製（空＝単一コピー） |
| `camera` | `Camera` | §4.5 |
| `lights` | `vector<DistantLight>` | §4.5 |
| `ambientColor` | `Vec3` | 環境光ラジアンス（既定 `{1,1,1}`）。ambient 項 = `material.ambient * pigment * ambientColor` |
| `background` | `Vec3` | 背景色（linear） |
| `fog` | `Fog` | POV fog（§4.5）。`fog.enabled` で有効化 |
| `assumedGamma` | `float` | POV `assumed_gamma`。出力 RGB を `pow(c, gamma)`（既定 1.0 = 無変換） |
| `groupBlend` | `vector<GroupBlend>` | section の group alpha。**同じ alpha の entry は 1 つの veil** としてまとめられ（許容 1e-4、最初に現れた entry が veil の alpha とパス順を決める）、`render()` が veil 毎の不透明パスを追加レンダリングして、最終（表示エンコード後の）フレームを blendpng と等価にブレンドする: `out = (1-Σaᵢ)·render(全 blend グループ除外) + Σaᵢ·render(veil i のみ表示)`（i は **veil** を走る）。パス数 = **異なる alpha の数** + 1。異なる alpha の総和が 1 を超えると背景係数は負になり（意図された値）、veil が**重なった**画素ではその負係数が背後を反転させる（暗いインクが周囲より明るくなる）。`render()` はこの場合に警告を 1 行出す |
| `clipCapMesh` | `Mesh` | slab の蓋（clip cap）を数える閉じた立体。描画はされず、一次光線の交点を数えるだけ。`triGroupId` で `groupClipCap` の group を指す。下記 |
| `groupClipCap` | `vector<ClipCapStyle>` | group ごとの蓋の塗り方（`mode` = `Off` / `Solid` / `Grid`、`color`、`material`、`grid`）と、球・棒の蓋（`prims` = `Off` / `Own` / `Solid`、`primColor`）、立体の蓋を球・棒の蓋の奥に置くか（`meshBehind`）、数え方（`winding`）。空 or 全て `Off` なら蓋無し（`clipCapEnabled()`） |
| `groupClipPlanes` | `vector<GroupClipPlane>` | group ごとの clip plane（`group`、`normal` = 残す側を向く法線、`point` = 面上の点。形と同じ座標）と、その断面の蓋（`cap` = `ClipCapStyle`）。1 group に 1 枚。空なら何もしない。下記 |

**group ごとの clip plane（`groupClipPlanes`）**: その group の形のうち、`dot(normal, x - point) < 0` の側にある部分を
**無いもの**として扱う。CueMol の「renderer ごとの clipping plane」に当たる。

- 一次光線だけでなく、透明の walk・影・AO・GI・反射・輪郭線の probe の**全部の光線**が、切った部分に当たらない。
  切った部分は見えず、影・遮蔽・間接光も落とさない。ほかの group は切られない。
- slab（`clipNear` / `clipFar`）との違い: slab は視点から隠すだけ（二次光線は切らない）。こちらは形を取り除く。
  両方を同時に使える。
- 球・棒（`spheres` / `cylinders`）は、切った後に内側の面を見せない（切り口は穴になる）。mesh は裏面が見える。
- 1 つの group に 2 枚、または長さ 0 の法線を渡すと、`render()` が `std::invalid_argument` を投げる。
- 仕組み: その group の形を含む Embree の geometry に filter を登録し、切る側の交点を断る。面が 1 枚も無い scene
  では登録せず、経路も出力も変わらない。面のある scene では、filter を登録した geometry の traversal が
  交点ごとに callback を呼ぶ分だけ遅くなる。
- 対応していないもの: 発光する形（emissive）を切った場合、切った部分も光源として sample される。object-space の
  輪郭線は切る前の形から作る（線そのものは面で切れる）。

**clip plane の蓋（`GroupClipPlane::cap`）**: 切り口を、面の上の平らな面で塞ぐ。既定は `Off`（切り口は開いたまま）。

- 塗り方は slab の蓋と同じ `ClipCapStyle`: 立体の蓋（`mode` = `Solid` / `Grid`、`color`、`material`、`grid`、数え方の
  `winding`）と、球・棒の蓋（`prims` = `Own` / `Solid`、`primColor`）、重なりの順の `meshBehind`。`grid` はこの面の上に置く。
  slab の蓋の `groupClipCap[group]` とは別の設定で、同じ group が両方を持てる。
- 立体は slab の蓋と同じ `clipCapMesh` を使う（group ごとの閉じた立体。**同じ立体を 2 回入れない**: 偶奇が潰れる）。
  面の点が立体の内側かは、slab の蓋と同じ数え方（面の点から奥の交点の偶奇、または巻き数）で決める。
- **slab の蓋との違い: この蓋は普通の形**。scene の中の面として、照明・影・AO・GI を受け、二次光線からも見える。
  蓋の手前に残った物の影が蓋に落ち、切り取った部分は影を落とさない。法線は `-normal`（切る側を向く）。
  slab の蓋のような「影無し・遮蔽無し」の特別扱いは無い。
- 重なりの順は slab の蓋と同じ: 立体の蓋、power distance が最小の球、最小の棒、`meshBehind` の立体の蓋。
- slab の蓋との組み合わせ: group の面が near 面の点を切っている所には、その group の slab の蓋を出さない
  （ほかの group の slab の蓋は残る）。
- 輪郭線: 蓋の pixel に `clipCut` は立たない（slab の蓋と違い、切り口の縁は普通の折れ・境界として線になり得る）。
  G-buffer の上では、蓋は球の種類（`objectId` の下位 2 bit = 1）の面として出る。
- veil（`groupBlend`）のパスで隠す group は、蓋も出さない。
- `instanceOffsets` の複製には蓋は付かない（面は全部の複製を切る）。
- 仕組み: 蓋を持つ面を 1 つの user geometry として scene に入れ、当たりを「球の表の末尾に足した entry」への当たり
  として報告する。shade や G-buffer の分岐は、蓋を平らな球・棒と同じ経路で扱う（`Grid` の正確な色だけ別に引く。
  二次光線が見る `Grid` の蓋の色は格子の平均）。

**slab の蓋（`clipCapMesh` / `groupClipCap`）**: view の near clip（`Scene::clipNear`）が閉じた立体を切ったとき、
切り口を near 面の上の平らな面で塞ぐ。

- 判定: 一次光線ごとに、`clipCapMesh` の交点を `clipNear` より奥で（far では止めずに）group 別に全部数え、
  奇数の group があればその pixel は蓋（複数なら group id の大きい方）。向き（巻き）は見ない。
  CueMol の画面（stencil の偶奇）と同じ判定。`winding` が true の group は、交点ごとに面の向き
  (`dot(Ng, rd)` の符号) で ±1 を足し、和が 0 でなければ中とする（巻き数。重なった閉じた部品の和集合を 1 つの
  立体として塞げる。面の向きがそろっている必要がある。CueMol の tube 系の蓋）。`clipCapMesh` は別の Embree scene に入り、shade されない。
- 塗り: near 面の上の、視点を向いた平面（法線 = `-camera.direction`）として shade する。色は `Solid` なら `color`、
  `Grid` なら `grid`（`origin` + i·`du` + j·`dv` の格子点の色 `colors[j*nu+i]`）を双線形補間。
- 蓋の点からの影・AO の光線は打たない（全て切り取られた手前側へ出るので、影無し・遮蔽無しとして扱う）。
  GI では蓋は gather せず、ambient の代わりに、遮るもの無しの半球の環境光（sky / ground）を閉じた式で足す。
- 蓋の pixel は `clipCut` 扱い（切り口に輪郭線を引かない）。veil のパスでは、隠す group の蓋も消える。
- **球・棒の蓋**（`ClipCapStyle::prims`）: その group の `spheres` / `cylinders` は、断面を式で求めて自分で蓋をする
  （`clipCapMesh` は要らない）。`Own` は球・棒それぞれの色、`Solid` は `primColor`。material は球・棒のもの。
  棒は両端が平らな閉じた円柱として扱う。`fromEdgeMacro` の球・棒、線から作った棒（`noEdge`）、object-space の
  輪郭線には蓋は無い。
  - 判定: render の初めに、near 面にかかる球・棒だけを集め、near 面の上の 2D の一様な格子に入れる。一次光線ごとに、
    near 面の点 P の cell の球・棒を調べる。
  - 重なり: 球は power distance `|P - c|² - r²`、棒は「軸からの距離² - r²」が一番小さいものが見える（重なった原子の
    断面は 2 球の根面で分かれる）。
  - 優先の順: 立体の蓋（`meshBehind` が false）、球、棒、立体の蓋（`meshBehind` が true）。CueMol の画面の depth の
    帯と同じ順。

> 補足: `Scene::ambientIntensity` と `Scene::aoDistance` は `render()` からは**直接読まれない**
> （CLI/ビルダ用のキャリア）。CueMol からは環境光は `ambientColor`、AO 半径は
> `RenderOptions::aoDistance` で指定する。

### 4.3 ジオメトリ

**`Mesh`**（任意 index 付き三角形メッシュ。`index` 空＝de-indexed: 三角形 i は頂点 `[3i, 3i+1, 3i+2]`）

| フィールド | 型 | 意味 |
|---|---|---|
| `positions` | `vector<Vec3>` | **頂点ごと**の位置（サイズ = `vertexCount()`） |
| `normals` | `vector<Vec3>` | 頂点ごとの法線（補間してシェーディング法線に使用） |
| `colors` | `vector<Vec4>` | 頂点ごとの `rgb + opacity`（w = 不透明度, 1 = 不透明）。linear |
| `index` | `vector<uint32_t>` | 三角形コーナー → 頂点（サイズ = `3 × 三角形数`）。**空＝自明マッピング**（corner c → vertex c = 旧来の三角形スープ） |
| `posClass` / `posClassCount` | `vector<int32_t>` / `int32_t` | 頂点 → 位置クラス id（**位置のみ**で溶接した ~1e-4 トポロジ。エッジ抽出が使う）。空＝抽出器が自前で溶接 |
| `material` | `Material` | 単一マテリアル時に使用 |
| `materials` / `triMaterialId` | `vector<Material>` / `vector<uint8_t>` | 三角形ごとに異なる finish を使う場合（空＝`material`） |
| `triGroupId` | `vector<uint16_t>` | 三角形ごとの透過グループ（CueMol section）。空＝全て group 0 |

アクセサ: `vertexCount()` / `cornerCount()`（= `index.size()`、空なら `positions.size()`）/ `triangleCount()`
（= `cornerCount()/3`）/ `cornerVertex(corner)`（コーナー → 頂点スロット。`index` を尊重する唯一の継ぎ目）/
`toDeindexed()`（index/posClass を捨てた三角形スープ複製。値はコピーで bit-exact）。consumer は頂点配列を
`positions[3i+k]` と直接仮定せず **必ず `cornerVertex()` 経由**で参照する。

> **`Mesh` のトポロジーと溶接**: `Mesh` は **任意 index 付き**。`index` が空なら de-indexed（三角形スープ）
> = 三角形 i の3頂点を `positions[3i], [3i+1], [3i+2]` に並べる退化ケースで、手組みメッシュや `toDeindexed()`
> がこれ。`.pov` を読む通常パスでは **load 時に 1 回だけ溶接して indexed mesh を構築する**
> （`mesh2_reader.cpp::buildIndexedBlock`、頂点 ~6 倍削減）。溶接基準はレンダリングとトポロジで異なる:
> - **描画用 `index`** … `(位置, 法線, 色)` の**ビット一致**で頂点を併合。ハードエッジや色境界は別頂点のまま
>   残るので**座標を一切動かさず描画は bit-identical** を維持する。
> - **`posClass`（トポロジ用）** … **位置のみ**で溶接した位置クラス（既定 ~1e-4）。ハードエッジでも両面が
>   同一クラスを共有しないと crease が border に誤判定されるため、法線・色の分割を無視する別基準が要る。
>
> POV mesh2 の `face_indices` は接続性を完全には符号化しない（CueMol はリボンを巻きごとの triangle strip で
> 出力し、巻き境界の頂点・法線が重複するため、隣接巻きとの接続は座標一致としてしか存在しない）。
> エッジ抽出（`--edges` / `--obj-edges`）は `posClass` で隣接を見て water-tight トポロジーを判定する
> （`posClass` 不在なら抽出器が同じ位置溶接を自前で再現する fallback）。溶接の単一定義は
> `edges/common/mesh_weld.hpp`、詳細・限界は `edges/object/mesh_feature_edges.cpp` の step 1 を参照。

**`Sphere`**: `center`, `radius`, `color`(rgb+opacity), `material`（既定 `Material::flatOutline()`）, `group`。

**`Cylinder`**: `p0`, `p1`, `radius`, `color`, `material`, `group`,
`opacity1`（p1 側の不透明度。`edge_line2` の透過グラデーション用。`< 0` で `color.w` 一定）,
`open`（**重要**: `true` = キャップ無しのシルエットエッジ。共有端点で連結し継ぎ目の
ビーズを防ぐ。`false` = フラットキャップの bond/wireframe）。

> 球・シリンダには 2 種ある。**実 CSG プリミティブ**（`fromEdgeMacro=false`: CueMol の VdW
> 原子球・bond シリンダ）と、**baked NPR outline 装飾**（`fromEdgeMacro=true`: シルエットエッジ
> シリンダ・継ぎ目ビーズ。既定で `Material::flatOutline()`）。
> **AO は実プリミティブにはメッシュ同様に適用され**（ポケット内の CPK 原子も周囲の SES と同じく
> 暗化する）、**outline 装飾には適用されない**（シルエットが誤って暗くならない）。区別は由来タグ
> `Scene::{Sphere,Cylinder}::fromEdgeMacro` を `BuiltScene` に伝播して行う（マテリアル推測ではない）。
> 影はどちらのプリミティブにも落ちない（メッシュのみ）。

### 4.4 `Material`（POV finish）

| フィールド | 既定 | 意味 |
|---|---|---|
| `ambient` | 0.2 | 環境光係数（AO は既定でこの項のみを減光。`aoDiffuseFactor>0` で直接 diffuse も減光） |
| `diffuse` | 0.8 | 拡散係数 |
| `specular` | 0.0 | Blinn ハイライト量 |
| `roughness` | 0.02 | Blinn の粗さ（小さいほど鋭い） |
| `brilliance` | 1.0 | 拡散の N·L 指数 |
| `phong` | 0.0 | Phong ハイライト量 |
| `phongSize` | 40.0 | Phong 指数 |
| `metallic` | false | ハイライトを pigment 色で着色（POV metallic） |
| `reflection` | 0.0 | `reflection * background` を加算（安価な反射） |
| `emission` | 0.0 | 自己発光 |

`Material::flatOutline()` は ambient 1 / diffuse 0 / specular 0 を返し、`ambientColor = {1,1,1}` の
下で「pigment 色そのまま」のフラット表示になる（シルエット線用）。

#### 4.4.1 Principled subset（`Material::model` / `Material::pbr`）

`Material::model = ShadingModel::Principled` を設定すると、shading は POV finish モデルの代わりに
GGX principled subset を評価する。UI 側は「金属的 / プラスチック的 / 陶器的」等のプリセットを
本フィールドへ写像する想定。

`ShadingModel` は 3 値:

| 値 | 用途 |
|---|---|
| `Pov`（既定） | POV finish モデル。**API としては非推奨** — umbreon_cli が `.pov` から POV-Ray 参照レンダーを bit-exact に再現するためのテスト経路であって、API 呼び出し側が選ぶルックではない。既定値はソース互換のため据置 |
| `Principled` | 物理材。本節の `Material::pbr` を読む |
| `Toon` | NPR 用の明示タグ。Pov と**同じ**非物理ローブで shading される（全ディスパッチが `model == Principled ? principled : pov` なので Toon は POV 側へ落ちる = **ピクセルは 1 つも動かない**）。効くのは `toonLike()` が値ヒューリスティックを介さず常に true を返す点 — フィールド値が物理的に見えても GI 免除と principled 変換除外が確実に効く |

新規の API シーンは `Principled`（物理材）か `Toon`（NPR）を明示的に指定する。`.pov` シーンは
NPR 意図を綴る手段がないため、Pov 側は `toonLike()` の値ヒューリスティックで拾う（bench の再現性用）。

| フィールド | 既定 | 意味 |
|---|---|---|
| `model` | `Pov` | シェーディングモデル選択（材ごとに混在可） |
| `pbr.metallic` | 0.0 | dielectric(0) ↔ metal(1)。metal は diffuse 0、F0 = pigment 色（色付き反射） |
| `pbr.roughness` | 0.5 | 知覚粗さ。GGX α = roughness²（Disney/glTF 規約）。ハイライトと traced 反射の両方を同じ幅で駆動 |
| `pbr.specular` | 0.5 | dielectric F0 スケール: F0 = 0.08 × specular（0.5 → 0.04） |
| `pbr.anisotropy` | 0.0 | 異方性（Disney aspect 写像）。**sphere/cylinder プリミティブのみ有効**（sphere は **world +Y(縦軸) pole**、cylinder は軸フレーム。mesh は per-vertex tangent 未対応のため等方） |
| `pbr.anisotropyRotation` | 0.0 | 接線フレーム回転（turn 単位、0.25 = 90°） |

共用・注意点:
- **baseColor = pigment**（頂点色 / プリミティブ色）、**emission = `Material::emission` 共用**
  （emissive NEE は model に依らず機能する）
- **`Material::diffuse` は principled の base weight を兼ねる**: diffuse ローブの albedo =
  `diffuse × (1 − metallic) × pigment`。物理的な albedo にしたい場合は `diffuse = 1.0` を設定
- Principled では POV の `specular/roughness/brilliance/phong/phongSize/metallic/reflection` と
  `RenderOptions::specularScale` は**読まれない**
- specular 間接の品質は integrator により段階的: pt2 = traced mirror/glossy 反射(実ジオメトリ)、
  それ以外(basic/AO/cache/pt1) = フェイク環境項 `F(N·V) × background`(POV の
  `reflection × background` と同型の劣化経路)。direct の GGX ハイライト(area light 対応・
  Fresnel)と diffuse 間接は全モード共通
- subset に**含まれない** principled パラメータ: transmission / subsurface / sheen / coat /
  specular tint / thin film / 独立 IOR / 独立 emission color（設計文書
  [principled_design.md](../principled_design.md) に理由を記録）

### 4.5 カメラ・ライト・フォグ

**`Camera`**: `position`, `direction`（視線・正規化）, `up`, `orthographic`(bool),
`height`（ortho 時の像面高さ・world 単位）, `fovy`（perspective 時の垂直画角・度）。
カメラ基底は `right = cross(direction, up)`、`trueUp = cross(right, direction)`。
ピクセル原点は**左上**（行 0 = 像面上端）。

**`DistantLight`**: `direction`（**光が進む向き**。例: 真上から照らすなら `{0,-1,0}`）,
`color`, `intensity`, `castsHighlight`（false = POV の `shadowless`/fill light = 拡散のみ、
ハイライト無し）, `angularRadius`（**ラジアン**。> 0 で遠方 area light: 光源が
この角半径の立体角を持ち、pt2（`giIntegrator == 2`）では直接光のソフトシャドウと
gather NEE(間接光の陰影)の両方が同一の光源モデルでサンプリングされる。0 = 厳密な
平行光。pt1/cache はこのフィールドを読まず、従来どおり `RenderOptions::lightRadius`
の全光源一律値を使う。ソフトシャドウの表示には `RenderOptions::shadows = true` と
`shadowSamples > 1` が必要。`shadows = false` のときは direct にも pt2 gather NEE にも
シャドウレイ自体が飛ばないため、`angularRadius` の値は効果を持たない）。

**`Fog`**: **OpenGL 線形 fog**（CueMol のインタラクティブ表示に一致）。`enabled`, `color`（= 背景色）,
`start` / `end`（平面 eye-z）。係数 `f = clamp((end - z)/(end - start), 0, 1)`（`f=1` で `start` 以近＝素色、
`f=0` で `end` 以遠＝fog 色）を平面 eye-z（`FrameResult::viewZ`）に対する post-process として適用する。
- **不透明背景**（`transparentBackground=false`）: RGB を `mix(color, objRGB, f)`、alpha 不変（GL 完全一致）。
- **透過背景**（`true`）: fog 色を焼き込まず**被覆を `alpha *= f` でフェード** → ストレート alpha 出力を
  任意背景へ "over" 合成でき、遠方は合成先の色へ正しく溶ける（`B=color` で不透明描画と厳密一致）。

POV リーダが CueMol の POV ground-fog ハック（`distance=slabDepth/3`）から `start=_distance`,
`end=start+1.5*distance` を復元して格納する。レガシー `distance`/`type`/`offset`/`alt`/`up` は互換のため
残置（`distance` のみ復元に使用、ground-fog 経路は廃止）。

### 4.6 `RenderOptions`

`render()` が honor する**全フィールド**（既定値は「全 secondary 効果 OFF」＝素の primary-ray 表示）:

| フィールド | 既定 | 意味 |
|---|---|---|
| `width` / `height` | 1024 / 768 | 最終出力サイズ（px） |
| `supersample` | 1 | `width*ss × height*ss` で描画し linear で box 平均（AA）。1 = OFF |
| `aoSamples` | 0 | メッシュ／実プリミティブヒットあたりの AO レイ数。**0 = AO OFF**（既定で bit-exact） |
| `aoDistance` | 1e20 | AO オクルーダ探索半径（ray tfar, world 単位）。シーン径の数分の1程度が目安 |
| `aoIntensity` | 1.0 | AO 強度: `aoFactor = 1 - aoIntensity*(1-rawAO)` |
| `aoFalloffPower` | 0.0 | 0 = binary（legacy）。> 0 で距離減衰 `(max(0,1-t/R))^power`（遠方遮蔽を緩和） |
| `aoMultiScale` | false | true で 3 段ネスト半径 `{0.08,0.30,1.0}*aoDistance`（接触影＋形状陰影を両立） |
| `aoBentNormal` | false | true で bent normal に沿った 2 色 sky/ground 方向性 ambient |
| `aoSkyColor` / `aoGroundColor` | `{1,1,1}` | bent normal 勾配の上/下半球の色（× `scene.ambientColor`） |
| `aoUseCameraUp` / `aoUp` | true / `{0,1,0}` | 勾配軸：カメラ up（view-stable）か明示世界軸 |
| `aoMultibounce` | false | true で albedo 別 GTAO cubic（淡色凹部の過暗化を抑制） |
| `aoLowDiscrepancy` | false | true で Hammersley + per-pixel Cranley-Patterson（同サンプル数で AO 分散↓） |
| `aoDiffuseFactor` | 0.0 | 0 = ambient のみ。> 0 で凹部の直接 diffuse も減光（粗い間接遮蔽近似） |
| `aoWriteAov` | false | true で AO/G-buffer AOV（albedo/normal/contact/shape/bent/avgHitDist）を `FrameResult` へ出力。色は不変 |
| `giWriteAov` | false | true で GI デバッグ AOV（giRecordViz/giOcclusion）を `FrameResult` へ出力。false（既定）では空のまま（npix*4 float 節約）。色は不変 |
| `shadows` | false | ライトからの影を落とす。false = OFF。direct pass に加え、**pt2（`giIntegrator == 2`）の GI gather 内 NEE シャドウレイもこのスイッチに従う**（false なら gather のシャドウレイを撃たない = 速いが遮蔽部の間接光は明るくなる）。pt1/cache の gather は凍結のため常時 shadow-correct（このスイッチの影響を受けない） |
| `shadowSamples` | 1 | ライトあたりの影レイ数（> 1 でソフト＝エリアライト） |
| `lightRadius` | 0.0 | ライトの角半径（度）。> 0 でソフト影（penumbra） |
| `specularScale` | 1.0 | 各マテリアルの specular 量に乗算 |
| `transparency` | true | front-to-back 透過 walk。false = 不透明のみ（最前面で停止） |
| `groupBlendMode` | 0 | group-alpha パスの合成方法（`Scene::groupBlend` が空でないときのみ参照）。0 = **layer weights**: 完成した表示エンコード済みフレームを大域的な重みで加算（blendpng の閉形式）。veil の alpha の和が 1 を超えると背景係数が負になり、veil が重なった画素で背後が反転する。1 = **per-pixel**: raw stage（supersample 解像度、box-downsample の前）で、その sample を覆う veil から重みを作る (`bg = Π(1-aᵢ)`、残り `1-Π(1-aᵢ)` を `aᵢ` 比で配分)。負係数が出ず、veil が 1 枚だけ覆う sample では 要求 alpha が厳密に再現される。合成域は layer weights と同じ表示エンコード域なので、**veil 1 枚の sample は layer weights と完全に一致**し、差が出るのは veil が 2 枚以上重なった sample のみ。詳細は `src/umbreon/blend/group_blend.hpp` |
| `transparentBackground` | false | 背景の被覆 0 → 出力 alpha = 累積被覆（POV `_transpbg`）。fog 有効時は fog 色を焼かず `alpha *= f` でフェード（§4.5） |
| `maxTransparentLayers` | 256 | 1レイあたり透過ヒット数の安全上限（通常は alpha 早期終了で停止） |
| `strokeEdges` | `enable=false` | 方式A: Freestyle 風ストロークエッジ（§4.9）。`StrokeEdgeOptions` |
| `objectSpaceEdges` | `enable=false` | 方式B: 解析的オブジェクト空間エッジ（§4.9）。`ObjectSpaceEdgeOptions`。`strokeEdges` と排他 |

> AO/影は既定 OFF なので、`RenderOptions` を既定構築すると現行の POV マッチ出力（bit-exact）に
> なる。AO/影を使う場合は該当フィールドを設定する。
>
> **AO の効きとエネルギー配分（重要）**: AO（`aoFactor`）は既定で ambient 項のみを減光する。
> CueMol の既定ライティングはエネルギーの大半を direct light に置く（material `ambient≈0.2`）ため、
> 既定設定（`aoFalloffPower=0` の binary だが `aoDiffuseFactor=0`・auto 大半径）では AO は AO OFF と
> 全体の数%しか変わらず、**陰影が弱く見える**。強い奥行きを出すには direct 項を AO で減光する
> `aoDiffuseFactor` を上げるのが本命レバー（`_amb_frac` 等の ambient 配分引き上げは GI 専用で、
> AO モードでは暗くなるだけ）。
>
> **奥行き重視プリセット（GTAO 相当の立体感）**: 分子表面で OpenGL GTAO と同等の奥行きが出る
> 実測レシピ — `aoSamples≥128, aoMultiScale=true, aoBentNormal=true, aoFalloffPower=0`(binary),
> `aoDiffuseFactor=1.0`, `aoDistance≈シーン径の 0.5〜0.85 倍`（このスケールのシーンでは
> **大半径ほど強い**。短半径は近傍に occluder が無く効かない）。`aoIntensity>1` は過暗化。
> `aoMultibounce=true` は淡色凹部の黒潰れを抑えたいときに併用。
> 経緯と計測値は `docs/plans/ao-quality.md`（追補）、CLI 例は `docs/umbreon_cli.md`（奥行き節）を参照。

### 4.7 `FrameResult`

| フィールド | 型 | 意味 |
|---|---|---|
| `width` / `height` | `int` | 出力サイズ |
| `color` | `vector<float>` | `width*height*4` の **linear HDR RGBA**、**左上原点** |
| `depth` | `vector<float>` | `width*height`、カメラからのレイ距離（背景は 0） |
| `viewZ` | `vector<float>` | 平面 eye-z（背景は 0）。**stroke edges 有効時 or fog 有効時のみ充填**（線形 fog が参照）。それ以外は空 |
| `albedo` / `normal` | `vector<float>` | first-hit AOV（OIDN guide / cache 空間キー）。**`aoWriteAov` 有効時に主経路で充填**（normal は stroke edges 有効時も）。それ以外は空 |
| `contactAo` / `shapeAo` | `vector<float>` | AO の接触/形状成分（未ブレンド）。**`aoWriteAov` 有効時のみ充填** |
| `bentNormal` | `vector<float>` | `width*height*3` 平均非遮蔽方向。**`aoWriteAov` 有効時のみ充填** |
| `avgHitDist` | `vector<float>` | 平均オクルーダ距離（world）。暗さ要因の切り分け用。**`aoWriteAov` 有効時のみ充填** |
| `position` / `indirect` | `vector<float>` | `width*height*3` world 空間 first-hit 位置 / 合成済み間接照度。**`gi` 有効時のみ充填**。それ以外は空 |
| `giRecordViz` | `vector<float>` | `width*height*3` cache レコード半径のデバッグヒートマップ（cache integrator のみ書き込み）。**`gi` かつ `giWriteAov` 有効時のみ充填** |
| `giOcclusion` | `vector<float>` | `width*height` gather 遮蔽率（AO 的）。**`gi` かつ `giWriteAov` 有効時のみ充填** |
| `hatchTone` / `hatchMask` | `vector<float>` | `width*height` トーンハッチング用 first-hit 陰影トーン（1=紙白側）/ ヒット被覆率（1=サーフェス、0=背景）。**`hatch.enable` 有効時のみ充填**、downsample 対象 |
| `hatchGroup` | `vector<uint16_t>` | first-hit セクション id（0xFFFF=背景）。**`hatch.enable` かつ `Scene::groupHatchStyle` 非空のときのみ充填**。hi-res のまま（downsample されない） |
| `renderSeconds` | `double` | レンダ時間 |
| `effectiveTriangles` | `size_t` | 実効三角形数（instance 込み） |
| `denoiserUsed` | `int` | 実際に走った**最終カラー**デノイザ（0=None, 1=AtrousBilateral, 2=OIDN）。2 は OIDN が実処理したときのみ。1 は明示 a-trous **および全 OIDN フォールバック**（非搭載ビルド／OIDN ランタイムエラー）を含む |
| `pt1DenoiserUsed` | `int` | pt1 の間接照度(E)デノイズ（`pt1Denoise`）について同上（0=未実行）。**CueMol の GI 経路（`giDenoise`）が見るべきはこちら** |

### 4.8 ポストプロセスユーティリティ

ヘッダ: `<umbreon/postprocess/image_ops.hpp>`（`namespace umbreon`）。

```cpp
// linear RGBA -> 8-bit sRGB バイト列。channels は 3(RGB) か 4(RGBA; alpha は linear 格納)。
std::vector<std::uint8_t> srgbEncode8(const FrameResult& frame, int channels);

// RGB を pow(c, g) する（in-place, POV assumed_gamma; g==1 は no-op, alpha 不変）。
void applyAssumedGamma(FrameResult& frame, float g);

// linear 画像を w×h から (w/ss)×(h/ss) へ box 平均。
std::vector<float> boxDownsample(const std::vector<float>& src, int w, int h,
                                 int channels, int ss);
```

> `render()` は linear HDR を返す。表示・保存用には `srgbEncode8()` で 8-bit sRGB に変換し、
> その**バイト列を CueMol 側の画像保存に渡す**（PNG/PPM 書き出しはライブラリには含まれない）。

---

### 4.9 エッジ描画（NPR）— 2方式とも `RenderOptions` 駆動

libumbreon はシルエット/輪郭線（NPR エッジ）を2方式で描ける。**どちらも公開APIは
`render_types.hpp` のオプション型のみ**で、`RenderOptions` のフィールドに設定して `render()` を
呼ぶだけ。専用ヘッダの include は不要（抽出・可視性・ラスタライズの実装は INTERNAL）。

| 方式 | オプション | 手法 | 既定 |
| --- | --- | --- | --- |
| **A: ストロークエッジ** | `RenderOptions::strokeEdges`（`StrokeEdgeOptions`） | Freestyle 風。特徴エッジを抽出→チェーン化→QI可視判定（ライブBVHへレイキャスト）→可変幅リボンを linear 合成 | `enable=false` |
| **B: オブジェクト空間エッジ** | `RenderOptions::objectSpaceEdges`（`ObjectSpaceEdgeOptions`） | 球/円柱/メッシュの輪郭を形から求め、線（管）として場面に足す（球の輪・端面の縁は 3 次 Bézier の円弧、直線は open 円柱）。遮蔽はレイトレースが処理 | `enable=false` |

```cpp
umbreon::RenderOptions opts;

// 方式A:
opts.strokeEdges.enable      = true;
opts.strokeEdges.silhouette  = true;   // EdgeStyle 系で per-class の色/幅も設定可

// — または — 方式B:
opts.objectSpaceEdges.enable = true;
opts.objectSpaceEdges.width  = 0.03f;
opts.objectSpaceEdges.color[0] = opts.objectSpaceEdges.color[1] =
    opts.objectSpaceEdges.color[2] = 0.0f;

auto fr = umbreon::render(scene, opts);   // どちらも render() だけで完結
```

- **方式B の線**: 線は指定色そのままで描き、照明・影・AO・GI の影響を受けず、影も
  落とさない。mesh の輪郭は辺の両側の面の法線で決める（辺の上に線を置く）。面積 0 の
  三角形は輪郭・折れ目・外周の判定に使わない。`Mesh::triEdgeMode` で三角形ごとに線を
  抑止できる（`kTriNoEdge`: その三角形の辺に線を出さない、`kTriNoBorder`: 外周の線だけ
  出さない。CueMol の `MeshFace::nmode` の `MFMOD_MESHXX` / `MFMOD_NORGLN` に当たり、
  リボンの矢じりの付け根の段差などに付く）。球・円柱の線は、同じセクションの立体の
  内側に入る部分を切り落とす（球より細い bond も切る。線描画由来の円柱
  `Cylinder::noEdge` は切らない。立体の AABB の Embree 木への点の問い合わせで近くの立体だけを
  調べ、輪郭ごとに並列で処理する）。view clip は線の中心で判定する（中心が [clipNear,
  clipFar] の内なら太さ全体を描き、外なら消す）。near clip で開いた物体の内側（切り口）
  に接する線は描かない（線の両脇の視線のどちらかが、最初の面が裏面で手前の面を clip が
  消した所を見ていたら線全体を消す。screen 方式の切り口の扱いと同じ）。
- **スタイリング（方式B）**: セクション単位の線色・半径（`width`）・持ち上げ量（`raise`）・
  描く種類（silhouette / crease / border）と `SilhouetteMode` は `Scene::groupObjectEdgeStyle`
  （`ObjectEdgeStyle`）で指定し、無い場合は `ObjectSpaceEdgeOptions` の値を使う。
  `Outline` では、線の中心から視線方向に延ばした光線が同じセクションの面に当たる所の線を
  消す（別のセクションの面は通り抜ける。`outlineFarVz` より奥の面は背景とみなす）。
- **排他**: 両方式とも同じ輪郭を描くため、`strokeEdges.enable` と `objectSpaceEdges.enable` を
  **同時に true** にすると二重描画になる。これを防ぐため `render()` は両方 true のとき
  `std::runtime_error` を投げる（最大でも片方）。
- **スタイリング（方式A）**: `EdgeClass`（Silhouette / Disconnected / Object / Material / Crease）
  ごとに `EdgeClassStyle`（色・不透明度・幅）を束ねた `EdgeStyle` を `strokeEdges.defaultStyle`、
  CueMol セクション（透過グループ）単位の上書きは `Scene::groupEdgeStyle` で指定する。
  `EdgeStyle::silhouetteMode`（`SilhouetteMode`）はセクション単位のシルエット抽出モード:
  `Full`（既定）は同一セクション内の自己遮蔽も depth-gap 線として描く。`Outline` は
  セクションの union の外形線のみ描く（同一セクションのオブジェクトが背後にある境界は
  線を引かない）。外形線は背後に何があっても途切れない: 背景との境界に加え、Outline
  セクションが手前側となる他セクションとの境界もシルエット（`sil` スロット）として
  描かれるため、背後にメッシュ等の別セクションがあっても外形線は完全に描画される。
  Outline セクションが奥側の場合は従来通り手前セクションの Object 境界線が適用され、
  隠線は描かれない。モードの異なるセクションは 1 フレーム内で共存できる。
- **接触輪郭線（方式A）**: 深度が連続する**セクション間**の接触・交差境界（stick が別
  セクションの ribbon に刺さる交差輪郭など）は既定では描かれないが、
  `strokeEdges.contact = true`（CLI: `--stroke-contact on`）で描画できる（Full / Outline
  両モードに適用。同一セクション内の接触は常に描かない）。接触部では「手前側」が数値
  ノイズで不定なため、スタイルの帰属は決定的な規則で決まる: 片側だけ Outline mode なら
  その セクション（`sil` スロット・Silhouette class）、それ以外は group id の小さい側
  （`obj` スロット。両側 Outline なら `sil`）。既定 off では出力は従来と完全一致する。
- **段差の判定（方式A）**: 同一オブジェクト内の奥行きの段差（DepthGap）をどう線にするかは
  `strokeEdges.screenDepthStep`（CLI: `--stroke-depth-step <jump|legacy>`）で選ぶ。既定の
  `Jump` は画素の組ごとに独立に判定する。段差が `max(screenDepthJump, screenDepthJumpPx ×
  画素の大きさ)`（既定 0.5 と 12 px、CLI: `--stroke-depth-jump`）を超え、両側の面をそれぞれ
  延長した奥行きが反対側と同じだけ外れ、平行に並ぶ 3 組の中で最大のときに線にする。chain 単位の
  多数決が無いので、回転アニメーションで長い線がまるごと点滅しない。`Legacy` は従来の
  勾配適応の判定（弱い段差は chain の多数決で残す）。詳細は `docs/edges_screen_vector.md`。
- **リボンの配置（方式A）**: `StrokeAlign`（`strokeEdges.align`、既定 `Outside`、CLI:
  `--stroke-align <outside|center>`）は太い線を輪郭のどちら側に置くかを決める。
  `Center` はストローク幅を輪郭の両側に均等に割り振る（従来通り、手前オブジェクトの
  半分がインクで覆われる）。`Outside` は全ての遮蔽輪郭（Silhouette / ObjectId /
  DepthGap）で幅を輪郭の**外側（背景・被遮蔽側）**にだけ置くため、線を太くしても
  オブジェクトが痩せない。Crease（面の折れ、被遮蔽側が無い）と `contact` で有効になる
  深度連続な接触輪郭（外側が未定義）は `Outside` 時も常に中央揃えのまま。
  セクション単位の上書きは `EdgeStyle::align`（CLI: `--edge ID=sil:align=...` など）で
  行う。center/outside は同一の折れ線トポロジー（junction 縫合・再配線・ノッチ橋渡し・
  描画スパン結合）を共有し、リボンのオフセットのみが異なる。
  `strokeEdges.debugNodeDots = true`（CLI: `--stroke-node-dots on`）は抽出された
  折れ線のノードをそのまま可視化するデバッグモードで、端点（赤）と中間点（緑）を
  スタイル付けせず点間の細線として描き、チェーンごとに色を変えて切れ目を確認できる。
- **非破壊**: 方式B は内部でエッジ円柱を `Scene` に追加するが、`render()` は `const Scene&` を
  受け取り、追加は**内部の一時コピー**に対して行う。呼び出し側の `Scene` は変更されない。

---

## 5. 規約

- **ピクセル原点**: 左上（`color`/`depth` とも row 0 = 画像上端）。
- **色空間**: シーンの色・出力 `color` はすべて **linear**。最終表示時に sRGB エンコード。
- **gamma**: `Scene::assumedGamma` が出力 RGB に `pow(c, gamma)`（POV `assumed_gamma`）。
- **不透明度**: 色の w チャネル（1 = 不透明, 0 = 完全透過）。
- **ライト向き**: `DistantLight::direction` は「光が進む向き」（surface→light ではない）。
- **カメラ**: `right = cross(direction, up)`、`trueUp = cross(right, direction)`。
- **単位**: world 単位は入力ジオメトリのものをそのまま使う（umbreon は単位を仮定しない）。
  `aoDistance` / `lightRadius`（度）/ `camera.height` も同じ world 単位／度。

---

## 6. パフォーマンスとエラー処理

- **並列化**: TBB による行並列。`supersample` は描画コストを `ss²` 倍、`aoSamples` は
  メッシュヒットあたり `aoSamples` 本、`shadowSamples` はライト×影サンプル分の二次レイを足す。
  視覚用途の目安は AO ≥ 16、ソフト影 ≥ 8。supersample × AO はレイ数が乗算される点に注意。
- **決定論**: AO/影の乱数は `(pixel, sample)` のみからシードされ、**TBB スレッド数に依存しない**
  （同一入力は bit-identical）。
- **自己交差**: 二次レイは幾何法線方向へ、プライマリ光線長 `tfar` でスケールした適応 eps で
  オフセットする（遠景カメラでも shadow acne が出ない）。
- **OIDN メモリ**: OIDN デノイザ（`denoiser=2` / `pt1Denoise`）は `oidnMaxMemoryMB`（既定 1024）
  でスクラッチを内蔵タイル分割し、**単一確保サイズを解像度非依存に約 1GiB 以下**へ抑える。
  Electron の PartitionAlloc は単一確保 ~2GiB 超で abort（SIGTRAP）するため必須で、既定
  cap なしでは 13MP で単一 2.5GiB を確保して落ちる（実測）。`< 0` で OIDN 既定（cap なし）。
  値を変えるとタイル境界が変わり大画像では出力ビットが変わる（小画像は不発動）。
- **例外安全**: 失敗時は `std::runtime_error`。CueMol 側で try/catch すること。OIDN の
  ランタイム失敗時は例外ではなく内蔵 a-trous へフォールバックし、`FrameResult::denoiserUsed`
  に実績（1）が残る。

---

## 7. CueMol 統合の指針

- CueMol の内部シーンから **`umbreon::Scene` を直接構築**する（`.pov` を経由しない）。
  - 分子サーフェス／density map surface → `Scene::mesh`（頂点法線 + rgb+opacity 付き三角形メッシュ。
    `index` 省略で de-indexed スープも可）。
  - ball-and-stick / VdW → `Scene::spheres` / `Scene::cylinders`。
  - シルエットエッジ → `Cylinder{open=true}`（連結される）。bond/wireframe → `Cylinder{open=false}`。
  - section ごとの透過 → `triGroupId` / `Sphere::group` / `Cylinder::group` ＋ `groupBlend`（group alpha は blendpng 等価の多重パス blend として実現。パス数 = **異なる alpha の数** + 1 で、同じ alpha の section は 1 veil にまとまる）。
  - group id は **section の identity** であって grouping ではない。透過 veil は alpha で、edge group は
    `edgeGroupOfGroup` で、同じ id 集合を**独立に**分割する（同一 veil の 2 section を別 edge group にでき、
    1 つの edge group が別 veil の section をまたぐこともできる）。
- 画像は `render()` → `srgbEncode8()` → CueMol の画像バッファ／保存へ。
- カメラ・ライトは CueMol のビュー設定から `Camera` / `DistantLight` に変換する
  （POV-Ray 出力と一致させたい場合の換算は `docs/`／既存の POV パスを参照）。
- スレッド制御が必要なら `tbb::global_control` を呼び出し側で設定。
- **OIDN デノイズ**: `oidnMaxMemoryMB`（既定 1024）が単一確保を抑えるので、Electron の
  PartitionAlloc クラッシュ回避のために CueMol 側が持つ `OIDN_MAX_RENDER_AREA` 相当の
  解像度キャップは撤去できる（Electron 実機で大判レンダの動作確認後）。フォールバック発生は
  `FrameResult::pt1DenoiserUsed`（GI 経路）で検知できる。

---

## 8. 既知の制限・今後

- **GI/二次反射なし**（single-bounce）。反射は `reflection * background` の近似のみ。
  立体感向上の AO 品質拡張（multi-scale / 距離減衰 / bent normal / multibounce /
  low-discrepancy / diffuse 減衰）は `aoFalloffPower` ほかで利用可（既定 OFF で bit-exact）。
  これらの設計は `docs/plans/ao-quality.md`、後段の diffuse GI cache は
  `docs/plans/surface-irradiance-cache.md` を参照。
- `albedo` / `normal` ほか AO AOV は `aoWriteAov` 有効時に `render()` で充填される
  （OIDN guide / surface irradiance cache の入力を兼ねる）。
- `render()` はフレームごとに Embree デバイス＋BVH を再構築する。対話的に多数フレームを
  回す用途では、デバイス／シーンを保持する `Renderer` ハンドル API の追加を将来検討
  （現状は静止画・バッチ用途を想定）。数分かかる単発描画の進捗表示・中断は
  `renderAsync` / `RenderProgress`（§4.1）で対応済み。
- 進捗の途中経過**画像**プレビュー（描画中のフレームバッファのスナップショット）は未対応。
  進捗は割合・フェーズのみ。将来拡張候補。
- 法線反転などの入力前処理はライブラリでは行わない（CueMol 側でメッシュ構築時に対応）。
