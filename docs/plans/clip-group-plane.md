# group ごとの clip plane と、その断面の蓋

Status: **umbreon 側は実装済み（段階 0〜4）、cuemol2 側（段階 5）が未着手**。実装した仕様は
`docs/api/libumbreon.md` の「group ごとの clip plane」「clip plane の蓋」と `scene.hpp` の注釈。以下の §2 は設計時の
記録で、**実装で変えた点**は次のとおり:

- **蓋に新しい `GeomKind` は足さなかった** (§2.3 の `GeomKind::PlaneCap` と「`GeomKind` で分ける所」の表)。蓋の
  user geometry の当たりを、球の表 (`sphereColor` / `sphereMat` / `sphereGroup` ...) の末尾に足した entry への
  当たりとして報告する (record の kind は `Sphere`、primID は callback が entry の番号を入れる)。shade・GI の
  gather・G-buffer・`surfaceGroupOf` などの分岐は、蓋を平らな球として既存の経路で扱うので、分岐の足し忘れで
  範囲外を読む余地が無い。irradiance cache のときの ambient の gate も、球と同じ既存の条件がそのまま効く。
  別に引くのは `Grid` の蓋の正確な色だけ (`planeCapColor`、`shadeHit` の 1 か所)。二次光線が見る `Grid` の蓋の色は
  格子の平均。
- 蓋の数える用の scene は、slab の `capScene` とは別に `ClipContext` が持つ (`capSolidScene`。面の蓋が on の group の
  三角形だけ)。`clipCapMesh` は共有する。
- 球・棒は、切った後の内側の面を見せない (試作で、Embree が奥の交点を返すと分かったため、filter で裏面も断る)。
- 面の蓋に `clipCut` は立てない (§2.5 のとおり)。

transparency group (CueMol の section = renderer) ごとに、向きの自由な clip plane を 1 枚
持てるようにする。面の切る側にあるその group の形は、**どの光線に対しても無いもの**として扱い、切り口は面の上の
蓋で塞ぐ。CueMol の「renderer ごとの clipping plane」(画面は実装済み) を ray trace の絵にも出すためのもの。

CueMol 側の仕様: cuemol2 の `docs/architecture/renderer-clip-plane.md`、残りの計画は
`docs/plans/261225-renderer-clip-plane-plan.md` §2。

今ある slab (`Scene::clipNear` / `clipFar`) と slab の蓋 (`clipCapMesh` / `groupClipCap`) は**変えない**。
group の面を持たない scene の出力は、今と byte 単位で同じに保つ。

---

## 1. 今の状態 (調べたこと、main の e2f1d73)

### 切る仕組み

- `clipNear` / `clipFar` は scene 全体の、視線に垂直な面。**一次光線の t の範囲を詰める**だけで切る
  (`clipRangeT`、`shading/transparency.hpp:132`)。影・AO・GI の光線は切らない。
- 光線はすべて 1 本ずつ (`rtcIntersect1` / `rtcOccluded1`)。packet / stream / instancing は無い。
- 二次光線は 3 つの wrapper を通る。どれも `RTCScene` しか受け取らず、group や面を知る手段が無い。
  - `occluded()` (`shading/secondary_rays.hpp:113`): any-hit、bool だけを返す。影、legacy の AO、pt1 / pt2 の NEE、
    screen edge の fold probe。
  - `intersectNearest()` (`ao/ambient_occlusion.hpp:73`): 距離だけを返す。quality AO。
  - `intersectFull()` (`experimental/irradiance_cache/irradiance_cache.hpp:282`): `RTCRayHit` を返す。irradiance
    cache、pt1 / pt2 の gather、pt2 の反射、粗い格子の G-buffer。
- Embree の filter は、今の production の光線では使っていない。`excludeFaceFilter` (`render/embree_renderer.cpp:76`)
  は argument filter として書かれているが、呼ぶ経路が無く未検証。scene の flag は `ROBUST` だけで、argument filter に
  要る `RTC_SCENE_FLAG_FILTER_FUNCTION_IN_ARGUMENTS` は立っていない。
- veil (group blend) のパスは、隠す group を hit ごとに飛ばすのではなく、形の一覧から取り除いて BVH を作り直す
  (`applyHideGroups`、`blend/group_blend.cpp:53`)。

### hit から group を引く

`built.records[geomID].kind` で種類を分け、primID の表を引く (`render/scene_build.hpp`)。

| kind | Embree の型 | group |
|---|---|---|
| Mesh | TRIANGLE | `mesh.groupForTri(primID)` |
| Sphere | SPHERE_POINT | `sphereGroup[primID]` |
| Cylinder (`open`) | ROUND_LINEAR_CURVE | `cylGroup[primID]` |
| CylinderCapped | CONE_LINEAR_CURVE | `cylCapGroup[primID]` |
| EdgeLine / EdgeArc | ROUND_LINEAR_CURVE / ROUND_BEZIER_CURVE | `edgeLineGroup` / `edgeArcGroup` |

形は全部 Embree の組み込みの型 (user geometry は object-space edge の `ClipSolids` の中だけ) なので、hit の位置は
どの種類でも `org + dir * tfar` で求まる。

### slab の蓋

- 数える用の閉じた立体を別の Embree scene (`capScene`) に入れ、一次光線ごとに `clipNear` より奥の交点を group 別に
  数える (`clipCapGroups`、`shading/clip_cap.hpp:37`)。球・棒は near 面の上の 2D の格子に入れて式で判定する
  (`buildClipCapPrims`、`clipCapPrimAt`)。
- 蓋は形として存在しない。`integratePixel` / `probeGBuffer` が、光線を打つ前に蓋を調べて、あればそこで返す
  (`transparency.hpp:680`、`458`)。
- **「蓋は near 面にあり、視点を向き、その手前には何も無い」という前提**に依る所が多い: 蓋を先に調べて即座に返す
  こと、法線が `-camDir`、蓋の点から二次光線を打たないこと (`shadeClipCap` の `shadowsOn=false`、GI は閉じた式)、
  `firstGeomID` が背景のままで GI の gather の対象にならないこと、`clipCut` の判定が `clipNear` を見ること、など。
  傾いた面の蓋では、手前に別の group や透明な層が来るので、この作りは流用できない。

## 2. 方針

### 2.1 API (`scene.hpp`、public)

```cpp
// Clip plane of a transparency group: the half space
// dot(normal, x - point) < 0 of the group's geometry does not exist.
struct GroupClipPlane {
  uint16_t group = 0;
  Vec3 normal{0.0f, 0.0f, 1.0f};  // unit, into the kept side (world)
  Vec3 point;                     // on the plane (world)
  ClipCapStyle cap;               // how the cut is capped (Off: left open)
};
std::vector<GroupClipPlane> groupClipPlanes;  // Scene member
```

- 座標は scene の形と同じ (world)。CueMol は eye 座標で形を渡すので、面も eye 座標で渡す。
- **1 つの group に 1 枚**。同じ group の entry が複数あれば `render()` が例外で断る (複数枚は将来の拡張で、配列の
  形だけ用意しておく)。
- 蓋の塗り方は面の entry が持つ (`cap`)。今の `groupClipCap[group]` (slab の蓋) とは別物で、同じ group が slab の蓋と
  面の蓋を別々の格子で持てる。`ClipCapStyle` の型はそのまま使う: `mode` (Off / Solid / Grid)、`color`、`material`、
  `grid` (面の上の格子)、`prims` (球・棒の蓋)、`winding`。`meshBehind` は §2.3 の順のために使う。
- 蓋の数える用の立体は、今の `clipCapMesh` を共有する (group が同じなら立体も同じ)。
- 空 (既定) なら、この機能のコードは何も通らない。

### 2.2 切る: geometry に filter を登録する

面を持つ group の形を含む geometry に、Embree の **geometry の filter** (`rtcSetGeometryIntersectFilterFunction` /
`rtcSetGeometryOccludedFilterFunction`) を登録する。filter は、hit の位置 `P = org + dir * tfar` と hit の group を
引き、その group の面で `dot(n, P - p) < 0` なら hit を断る (`valid[0] = 0`)。

- geometry に登録するので、**wrapper の署名も呼び出し側も変えずに**、一次光線・透明の walk・影・AO・GI・反射・
  fold probe の全部に効く。argument filter (`RTCIntersectArguments`) にしない理由: 3 つの wrapper と直接の呼び出しの
  全部に引数を足す必要があり、scene の flag も要る。
- filter は状態を持たない (断るかどうかを hit だけで決める)。BVH が `BUILD_QUALITY_HIGH` (spatial split) のとき
  filter が同じ hit に複数回呼ばれ得るが、数えないので問題にならない。
- **filter と蓋の callback が読むデータは、専用の `ClipContext` に持つ** (§2.7)。`rtcSetGeometryUserData` に渡すのは
  `ClipContext` へのポインタで、`BuiltScene` へのポインタは渡さない。
- **登録するのは、面を持つ group の形を含む geometry だけ**。面が 1 枚も無い scene では登録せず、今と同じ経路を通る
  (速さと出力を変えない)。
- 対象の種類: Mesh、Sphere、Cylinder、CylinderCapped、EdgeLine、EdgeArc (object-space の輪郭線も、その group の面で
  切る。§2.5)。
- **Mesh と `instanceOffsets`**: 複製された三角形の primID は元の枚数を超える。`groupForTri` はそのまま引くと範囲外を
  読む (今もある不具合)。filter では primID を元の枚数 (`ClipContext::baseTriCount`) で割った余りで引く。
  `groupForTri` / `materialForTri` の呼び出し側の修正は、この plan の最初の commit で別に入れる (§4 の段階 0)。
- **球・棒の内側の面**: 手前の交点を断った後、Embree が同じ球・棒の奥の交点を返すかどうかは未確認 (§3)。
  - 返す場合: 切った球の内側の面が見える。蓋が on なら蓋が先に当たるので見えない。蓋が off のときは内側が見える
    (CueMol の画面は内側を描かないので、見え方が違う)。この場合は filter で「その球・棒の、裏面の hit」も断って
    画面に合わせる (`dot(Ng, dir) > 0` を断る。球・棒は閉じた凸の形なので、裏面が見えるのは切ったときだけ)。
  - 返さない場合: 画面と同じ見え方になる。追加の処理は要らない。

### 2.3 蓋: 面の上の板を、形として scene に入れる

蓋を持つ面 (`cap.mode != Off` か `cap.prims != Off`) の全部を、**1 つの user geometry** にまとめて main の scene に
足す (`GeomKind::PlaneCap`、`rtcSetGeometryUserPrimitiveCount(g, 蓋を持つ面の枚数)`)。primID は geometry ごとに 0 から
振られるので、面ごとに geometry を分けると primID が常に 0 になる。1 つにまとめれば、primID がそのまま
「蓋を持つ面の番号」(`ClipContext::caps` の添字) になる。

- **bounds**: 面の上の、その group の立体 (`clipCapMesh` のその group の三角形と、その group の球・棒) の箱の断面を
  覆う四角の箱。
- **intersect / occluded**: 光線と面の交点 `P` (t が `[tnear, tfar]` の中) を求め、`P` が立体の内側なら hit とする。
  - 立体の内側: `capScene` に、`P` から光線の向きへ光線を打って、その group の交点を数える (今の `clipCapGroups` の
    数え方: 偶奇、`winding` なら巻き数)。数える向きは任意でよい (閉じた立体の内外は向きに依らない) ので、光線の
    向きをそのまま使う。
  - 球・棒の内側: その group の球・棒のうち面に掛かるものを、面の上の 2D の格子に入れておき (今の
    `buildClipCapPrims` と同じ作り。原点と軸を面のものにする)、`P` の cell の候補で `|P - c|^2 - r^2 < 0` などを見る。
  - hit の幾何法線 (`Ng`) は `-normal` (切る側を向く)。`hit.u` / `hit.v` には、当たった球・棒の番号 (無ければ立体の
    蓋) を運ぶための値を入れる (shade で引き直してもよい)。
  - **shade の法線は `faceForward(-normal, rd)`** を通す。蓋は残す側 (立体の内側) からも見える: 透明な表面や、
    部分表示で開いた表面の内側から蓋を見るとき、二次光線が残す側から蓋に当たるとき。`-normal` に固定すると
    `dot(N, V) < 0` になり、二次光線の原点を押し出す向きも逆になる。ほかの種類と同じ扱いにする。
- **重なりの順** (同じ面の上で、同じ点に複数の蓋があるとき): slab の蓋と同じ: 立体 (`meshBehind` が false) ->
  power distance が最小の球 -> 最小の棒 -> 立体 (`meshBehind`)。1 つの user geometry の中で決めるので、depth の
  ずらしは要らない。
- **shade**: `shadeHit` (`shading/hit_shader.hpp`) に `PlaneCap` の分岐を足す (ほかに分岐が要る所は下の
  「`GeomKind` で分ける所」)。色は `cap.mode` が Solid なら
  `cap.color`、Grid なら `clipCapGridColor(cap.grid, P)`、球・棒の蓋は `prims` が Own ならその球・棒の色、Solid なら
  `primColor`。material は `cap.material` (球・棒の蓋はその球・棒の material)。それ以外は普通の mesh の hit と
  同じ扱いにする: **影・AO・GI の光線を打つ**、反射も打つ、`giEligible` も立つ。
  - これで、蓋の手前に残った物の影と遮蔽が蓋に落ち、切り取った部分は (§2.2 で無いものなので) 落とさない。
  - 二次光線が切り口に入ると蓋に当たる。殻の内側は見えず、GI の色のにじみは蓋の色になる (gather の光線が
    当たった点の色は `shadeHit` ではなく `pt1EvalVertex` が出す。下の表)。
  - **GI の ambient の gate**: mesh の分岐は `c.opt.gi` で `ambLight` を 0 にして gather の結果に置き換える。
    irradiance cache (`giIntegrator == 0`) は蓋に record を置かない (§2.8) ので、同じ gate だと蓋は ambient も GI も
    0 で真っ黒になる。球・棒の分岐 (`hit_shader.hpp` の CSG primitive) と同じく、`c.opt.gi && c.opt.giIntegrator >= 1`
    で gate する (cache のときは ambient のまま)。
- **自分の面で切らない**: 蓋の user geometry には §2.2 の filter を登録しない。
- **G-buffer**: `objectId = (group << 2) | Mesh の kind`、`materialId = 0`、`firstGeomID` は蓋の geomID
  (背景の番号にしない。adaptive AA の比較と GI の gather が普通の面として扱う)。
- **透明**: 蓋は不透明 (opacity 1)。group alpha (veil) は §2.6。
- **ray mask**: 既定 (全部の光線に見える)。

**`GeomKind` で分ける所** (`PlaneCap` を main の scene に入れると、次の全部に hit が返る。今はどれも「Mesh で
なければ Sphere / CylinderCapped、残りは全部 Cylinder」として primID の表を引くので、分岐を足さないと空か短い
`cyl*` の配列を範囲外で読んで落ちる):

| 場所 | 通る光線 | 足すもの |
|---|---|---|
| `shadeHit` (`shading/hit_shader.hpp`) | 一次光線、透明の walk | 上の shade |
| `pt1EvalVertex` (`integrator/pt1/pt1_gather.hpp`) | GI の gather、pt2 の反射が当たった点 | 蓋の色・法線・`diffuseWeight` を返す |
| `tracePt1GBuffer` (`integrator/pt1/pt1_gbuffer.hpp`) | reduced GI (supersample の既定)、coarse AO の G-buffer | 蓋の位置・法線・group |
| `probeGBuffer` (`shading/transparency.hpp`) | adaptive AA と stroke edge の G-buffer probe | `shadeHit` と同じ値 (2 つは一致させる決まり) |
| `surfaceGroupOf` (`shading/transparency.hpp`) | object-space の輪郭線の Outline の判定 | 蓋の group を返す (今は `default: return 0`) |

実装の初めに、`GeomKind::` と `records[` を全部 grep して、漏れが無いことを確かめる (上の表は調査時点のもの)。
蓋の色・法線・material を返す関数を 1 つ (`planeCapSurface(ctx, primID, P, rd)`) 作り、どの場所もそれを呼ぶ。

user geometry の intersect の中から別の scene (`capScene`) に `rtcIntersect1` を呼ぶことになる。Embree では user
geometry から別の scene を引くのは instancing の実装として認められた使い方だが、この repo では初めてなので、
先に試作で確かめる (§3)。

### 2.4 slab との組み合わせ

- slab は今のまま、一次光線の範囲だけを詰める。面の蓋 (user geometry) は main の scene にあるので、slab の範囲の外の
  蓋は一次光線からは見えない (切られる)。
- **slab の蓋の数え方**: slab の蓋は「near 面の点が、切る前の立体の内側か」を数える (`capScene` は切らない)。
  その点が group の面の切る側にあるときは、その group の蓋を出さない。CueMol の画面と同じ (slab の蓋の塗るパスは
  面で切る)。
  - **落とすのは候補を選ぶ loop の中**。`clipCapGroups` は group id が最大の 1 つ、`clipCapPrimAt` は power distance が
    最小の 1 つしか返さない。`clipCapFind` の結果を後から落とすと、2 つの group が near 面の上で重なっていて、
    勝った側だけが面で切られているとき、下にある切られていない group の蓋まで消える。`clipCapGroups` の集計後の
    loop と `clipCapPrimAt` の候補の loop で、その group の面を見て候補から外す (near 面の点 `P` は両方で分かる)。
- `clipCut` (切り口に輪郭線を引かない印): slab の蓋は今のまま。面の蓋の pixel には立てない (§2.5)。

### 2.5 輪郭線

- **screen の stroke edge**: G-buffer から作るので、切った後の絵から線が出る。**面の蓋の pixel に `clipCut` は
  立てない**。蓋は普通の面として扱い、線は既存の判定 (objectId・法線・depth の段差) のままにする。
  - slab の蓋が使う `clipCut` をそのまま流用できない理由: `classifyPair` の veto
    (`edges/screen/screen_edge_classify.cpp:318`) は、隣り合う 2 pixel のどちらかに `clipCut` が立っていれば、前後
    関係も group も見ずに線を消す。slab の蓋は必ず最前面なので困らないが、面の蓋は奥にあり得る: 蓋で塞いだ
    ポケットの手前に、切っていない物 (リガンド、手前の helix) があると、その物の輪郭線のうち蓋に重なる区間が
    全部消える。
  - 立てないと、蓋の縁 (蓋と自分の本体の接する線) には、法線の折れとして crease の線が出得る。object を
    書き換えて切った場合 (CueMol の `cut_surface`) も切り口は折れとして線が出るので、形として切る方針に合う。
    CueMol の画面 (蓋の縁に線が無い) とは違う絵になる。
  - 縁の線を消したい、となった場合 (§5): veto を「蓋の pixel が手前側 (または 蓋 | 背景) のとき」と「depth が
    連続している、蓋と自分の本体の接する線」に限り、蓋より明確に手前の pixel が持ち主の線は消さない形にする。
    専用の印 (面の蓋の pixel の buffer) と depth の比較が要るので、絵を見て要ると分かってから入れる。
- **object-space の輪郭線**: 線 (EdgeLine / EdgeArc、edge macro の球・棒) は切る前の形から作られる。その group の面の
  切る側にある線は、§2.2 の filter で hit ごとに落ちる (tube の表面の点で判定するので、面をまたぐ線は面で切れる)。
  slab の「線の中心で判定する」(`edgeCenterClipped`) とは違う切れ方になるが、形として切る方針に合う。
  `ClipSolids` (線を立体で切り落とす処理) は切る前の立体を使うので、切り口の近くで線が余分に落ちる・残ることが
  あり得る。初めは対応しない (§5)。

### 2.6 veil (group blend)

veil のパスは `applyHideGroups` が形の一覧を書き換えて BVH を作り直す。`groupClipPlanes` は scene の copy に
そのまま乗るので、パスごとに filter と蓋が作られる。隠す group の面の蓋は、`cap.mode` と `cap.prims` を Off にして
消す (`groupClipCap` と同じ扱い、`group_blend.cpp:94`)。per-pixel の合成 (`veilCovers`) は ray の距離を比べるので、
蓋が普通の hit になれば追加の処理は要らない見込み (確かめる)。

### 2.7 callback のデータの持ち主 (`ClipContext`)

filter と `PlaneCap` の callback は、**`render()` が返った後にも呼ばれる**。`EmbreeRenderer` は `render()` の後も
`scene_` を持ち続け、stroke edge の fold probe (`render/pipeline.cpp` の `applyStrokeEdges` ->
`renderer.occluded(...)`) がその scene に光線を打つ。一方 `BuiltScene built` は `render()` の local で、その時点では
破棄されている。また `buildEmbreeScene` は local の `BuiltScene out` を値で返し、呼び出し側が move 代入で受けるので、
build の途中で `&out` を user data に渡すと、戻った時点でもう無効になる。

- callback が読むものは、heap に置いた **`ClipContext`** (`render/clip_context.hpp`、internal) にまとめ、
  `EmbreeRenderer` が `unique_ptr` で持つ。`releaseEmbree()` で `scene_` / `capScene_` を解放した**後**に捨てる
  (scene が生きている間は必ず生きている)。`groupClipPlanes` が空なら作らない。
- 中身 (全部 `ClipContext` が自分で持つ。`Scene` や `BuiltScene` を指さない):
  - 面の配列と、group id から面を引く表。
  - hit から group を引く表の copy: mesh の `triGroupId` と `baseTriCount`、`sphereGroup`、`cylGroup`、
    `cylCapGroup`、`edgeLineGroup`、`edgeArcGroup` (どれも primitive あたり `uint16_t` 1 つ)。geomID から種類を引く
    `records` の kind の copy。
  - 蓋: 蓋を持つ面ごとの塗り方 (`ClipCapStyle` の copy)、面の上の軸と箱、球・棒の 2D の格子、`capScene` の handle
    (借り物)、`capTriGroup`。
- `BuiltScene` を `EmbreeRenderer` の member にして丸ごと延命する案は採らない: 色・material・軸などの大きな表まで
  輪郭線のパスの間ずっと持つことになり、callback が要るのは上の小さな表だけ。持ち主を 1 つに分けておけば、
  「callback が読むもの = `ClipContext`」で寿命の規則が単純になる。
- **作る順**: `capScene` と蓋の表 (球・棒の格子) は、main の scene の commit より前に要る (`PlaneCap` の bounds と
  callback が使う)。今は `buildClipCapScene` が `buildEmbreeScene` の後に呼ばれているので、面があるときは
  「`capScene` を作る -> `ClipContext` を作る -> main の scene を build (filter と `PlaneCap` を登録) -> build の後で
  group の表を `ClipContext` に copy」の順にする。group の表は trace の前に入っていればよい (commit では読まれない)。

### 2.8 初めは対応しないもの (文書に書く)

- **emissive の NEE**: 発光する形は scene の一覧から直接 sample する (`pt2_emissive.hpp:120`)。切り取った部分も
  光源として数えられ、可視性の光線だけが filter で切られる (暗くなる側に偏る)。発光する group に面を付ける用途が
  出たら対応する。
- **粗い格子の G-buffer** (`tracePt1GBuffer`、coarse AO、pt1 / pt2 の reduced gather): 蓋は形なので当たるが、
  slab の範囲を知らない既存の制限はそのまま。
- **irradiance cache**: record を mesh の hit にだけ置く。蓋の上には置かれないので、蓋の GI は補間ではなく
  蓋の GI は足されず、ambient のままになる (§2.3 の gate)。絵を見て決める (§5)。
- `Mesh::bounds()` は切り取った部分も含む (GI の長さの尺度にだけ効く)。

## 3. 先に試作で確かめること

本実装の前に、`tests/` に小さなテストを書いて確かめる。どちらかが期待と違えば §2 を見直す。

1. **geometry の filter で断った後の挙動**: SPHERE_POINT、ROUND_LINEAR_CURVE、CONE_LINEAR_CURVE のそれぞれで、
   手前の交点を断ったとき、(a) 同じ primitive の奥の交点が返るか、(b) その奥にある別の geometry の hit が正しく
   返るか (`rtcIntersect1` と `rtcOccluded1` の両方)。(a) の結果で §2.2 の「裏面も断る」が要るかが決まる。
2. **user geometry から別の scene を引く**: user geometry の intersect / occluded の callback の中で `capScene` に
   `rtcIntersect1` を呼び、結果が正しいこと、複数 thread で動かしても壊れないこと。
3. **filter の費用**: 面を持つ group が大きな mesh のとき、filter を登録した geometry の traversal がどれだけ
   遅くなるか (面が無い scene は登録しないので影響しない)。目安として、1 枚の面を持つ 100 万三角形の mesh で
   render の時間を比べる。

## 4. 段階

段階ごとに PR を分け、1 つマージしてから次に進む。

0. **下準備**: `instanceOffsets` があるときの `groupForTri` / `materialForTri` の範囲外の読み (今の不具合) を直す。
   §3 の試作のテスト。
1. **切る**: `GroupClipPlane` の API (蓋無し)、`ClipContext` (§2.7) と作る順、geometry の filter。面で切った絵が、
   全部の光線の種類で正しいこと。API 文書 (`docs/api/libumbreon.md`)。
2. **蓋 (立体)**: `GeomKind::PlaneCap` の user geometry、`capScene` を使った内外の判定、`GeomKind` で分ける所の
   全部 (§2.3 の表。Solid / Grid)、G-buffer、slab の蓋を候補の loop の中で面で落とすこと (§2.4)。
3. **蓋 (球・棒)**: 面の上の 2D の格子、power distance の順、`prims` (Own / Solid)。
4. **veil と輪郭線**: §2.6、§2.5 の確認と手当て。
5. **cuemol2 側** (cuemol2 の repo): `UmbreonDisplayContext` が `DisplayContext::setClipPlanes` を受けて
   `groupClipPlanes` に入れる。umbreon の install を更新する (`task install_umbreon`)。
   - **renderer の書き出しの条件**: 今の蓋の書き出しは、どの renderer も `pdc->hasClipCapSolid()` に加えて scene の
     `clip_cap` (`Slab caps`) が on であることを見ている (`DirectSurfRenderer` / `MolSurfRenderer` の `isClipCapOn()`、
     `MapSurfRenderer::isClipCapSolid()`、`TubeGpuSupport::tubeGpuIsCapOn()`、`AtomClipCap::exportCap`、`NARenderer`)。
     面の蓋は `Slab caps` が off でも出す仕様なので、書き出しの条件にも画面と同じ「面の蓋が on」
     (`isPlaneCapDraw` 相当、`tubeGpuIsPlaneCapOn()`、`AtomClipCap::isPlaneOn`) を通す。
   - `hasClipCapSolid()` は、slab で切っていなくても、renderer が面を持つなら true。
   - **数える用の立体は 1 section に 1 回だけ渡す**。`clipCapMesh` は slab の蓋と面の蓋で共有する (§2.1)。同じ
     renderer で両方が on のとき、`drawClipCapSolid` / `setClipCapSection` が同じ group の三角形を 2 回足すと、偶奇が
     必ず偶数に潰れて両方の蓋が消える。立体を渡すのは 1 回にし、塗り方だけを slab 用 (`groupClipCap[group]`) と
     面用 (`groupClipPlanes` の `cap`) にそれぞれ設定する (`setClipCapColor` / `setClipCapGrid` / `setClipCapPrims` の
     行き先を、renderer が DC に伝える「今は面の蓋」の印で切り替える)。
   - 面の蓋の格子は、画面と同じく面の上の格子を渡す。

## 5. 決めること (絵を見てから)

1. 面の蓋の縁の screen の輪郭線 (初めは普通の crease として出る。消すなら限定した veto を足す、§2.5)。
2. object-space の輪郭線と `ClipSolids` の切り口の近くの扱い (§2.5)。
3. irradiance cache の record を蓋にも置くか (§2.8)。
4. 蓋が off の面で、球・棒の内側の面を見せるか (§2.2。初めは CueMol の画面に合わせて見せない)。

## 6. テスト (最小)

`tests/test_clip_planes.cpp` に足す (今の slab のテストと同じ作り: 5x5 の画像、正射影、閉じた式の値と比べる)。

- **切る**: 単位球を面 (視線に垂直でない向き) で切り、切る側の pixel が背景、残す側が球であること。面を持たない
  別の group の球は切られないこと。
- **二次光線**: 切り取った部分が、後ろの板に影を落とさないこと (面が無いときは落とす)。
- **蓋**: 立方体を面で切り、蓋の pixel の色 (Solid、Grid の補間)、法線 (`-normal`)、viewZ が面のものであること。
  蓋の手前の別の group の物が、蓋に影を落とすこと。
- **数え方**: 重なった 2 つの立方体で、偶奇と巻き数の違い (slab の蓋のテストと同じ scene を面で)。
- **球・棒の蓋**: 重なった 2 つの球の蓋が power distance で分かれること。
- **slab との組み合わせ**: slab の蓋が、group の面の切る側には出ないこと。near 面の上で重なった 2 つの group の
  うち、id の大きい方だけが面で切られているとき、もう一方の slab の蓋が残ること。
- **`render()` の後の callback**: 面と蓋のある scene で stroke edge を on にして render し、fold probe が
  落ちないこと (`ClipContext` の寿命)。
- **GI**: 面の蓋のある scene を pt1 と irradiance cache (`giIntegrator == 0`) で render し、落ちないこと、cache の
  とき蓋が黒くならないこと。
- **輪郭線**: 蓋の手前にある別の group の物の輪郭線が、蓋に重なる区間でも残ること。
- **既定**: `groupClipPlanes` が空のとき、既存のテストの出力が変わらないこと (既存のテストがそのまま通ること)。

`probeGBuffer` と `integratePixel` の一致 (`tests/test_adaptive_aa.cpp`) は、面と蓋のある scene を 1 つ足して
確かめる。
