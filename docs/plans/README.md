# Plans

設計合意ドキュメント置き場（実装状況は各項目に付記）。

- [ao-soft-shadow.md](ao-soft-shadow.md) — Ambient Occlusion + ハード影 + ソフト影（エリアライト）の実装プラン。
  OSPRay `scivis`/`ao` を C++17 へ移植、`rtcOccluded1` ベース、single-bounce。既定 OFF で現行出力と bit-exact。
  **実装完了**（branch `ao_impl_0620`、AO=`8b8de83` / ハード影=`5b879f5` / ソフト影=`c9d0f2f`）。
- [ao-quality.md](ao-quality.md) — AO 立体感向上の実装プラン。距離減衰+マルチスケール ambient obscurance、
  bent normal+半球グラデーション ambient、albedo-aware multibounce 補正、低食い違いサンプリング、任意 diffuse 減衰
  レバー。単一レイセット共有でレイ増ゼロ、二重ゲートで既定 OFF/bit-exact。将来の surface irradiance cache + OIDN
  へ再利用できる first-hit/AOV・contact/shape 分離・bent normal infra も整備。**提案・未着手**。
- [surface-irradiance-cache.md](surface-irradiance-cache.md) — Adaptive Surface Irradiance Cache(one-bounce
  diffuse GI)+ ray-traced contact/shape AO + denoiser(自前 edge-aware à-trous 既定 / OIDN を optional backend）の
  実装プラン。Ward–Heckbert/Křivánek の irradiance caching を「決定的 placement → 並列 fill → read-only 補間」の
  3分割でスレッド数非依存・bit-exact 化(lazy 挿入を排除)。ao-quality.md を土台に積む。master gate `--gi` 既定 OFF。
  OIDN は CMake option で optional 依存。**提案・未着手**。
- [edge-extraction-embree.md](edge-extraction-embree.md) — silhouette/crease エッジ抽出を CueMol(CGAL) から
  umbreon(Embree) へ移管する実装プラン。production は直接 `umbreon::Scene` 渡し、umbreon が検出＋可視性＋
  クリッピングを所有。fp32/fp64 精度エスカレーションと PoC ファースト方針を含む。
- [edge-analytic-silhouette.md](edge-analytic-silhouette.md) — `--edges`（stroke パス）で sphere/cylinder の
  解析 n·v シルエットも輪郭化し、ball-and-stick を mesh と同じ chain/QI/ribbon で描く。共有コア
  `render/analytic_silhouette` へ obj-edges の emitter を移設（byte-identical）、リング circumscription で
  自己遮蔽=破線を回避。解析シルエットは常に遮蔽境界として使い `--stroke-analytic` は描画のみゲート（off でも
  ribbon 隠線は正しい）。**実装完了**。
- [mesh-indexed-refactor.md](mesh-indexed-refactor.md) — `Mesh` を三角形スープ → indexed 化する refactoring。
  load 時に 1 回溶接して属性分割つき indexed mesh を作り Embree 直結（ribbon1 で頂点 157200→約27000）。
  描画用(位置+法線+色)とトポロジー用(位置のみ)の二系統併合が要点。**提案・未着手**。cusp バグとは無関係。
- [fog-opengl-linear.md](fog-opengl-linear.md) — fog を POV 指数近似 → CueMol の OpenGL 線形 fog
  （`fog_inc.glsl`）相当へ置換し、画面表示と一致させる。POV `distance` と `_distance` から `fogStart/fogEnd`
  を復元。透過背景時は fog 色を焼き込まず alpha フェード（後段の背景差し替えが破綻しない）。**提案・未着手**。
- [known-issues-render-perf-and-leaks.md](known-issues-render-perf-and-leaks.md) — GI レンダー後の
  速度低下報告の調査で見つかった問題点の記録（プランではない。速度低下自体は Electron renderer の
  darwinbg 固着と特定済み・cuemol2 側文書参照）: 例外時の RTCDevice/BVH リーク、GI と shadow 設定の
  不整合、デバッグ AOV の常時確保、OIDN の TBB affinity、エッジパスのキャンセル欠如、angularRadius の
  優先規則。6件すべて対応済み（各節にステータス付記）。
- [fix-known-issues-render-perf-and-leaks.md](fix-known-issues-render-perf-and-leaks.md) — 上記6件の
  修正プラン。リーク修正の所有権移譲前倒し、OIDN `setAffinity=false`、`giWriteAov` ゲート、エッジパスの
  キャンセル配線、pt2 gather NEE の shadows ゲート（pt1/cache は凍結維持）、angularRadius の文書化。
  **実装完了**（branch `fix/known-issues-render-perf-and-leaks`）。
- [npr-tone-hatching.md](npr-tone-hatching.md) — `--hatch` で陰影を線の密度（クロスハッチ／網点／
  スティップル）で表す NPR モード。手続き的 Tonal Art Map（`firstLevel` のビット演算で線の出現レベルを
  決め、一度現れた線は消えない・動かない）、トーン生成は hit_shader・インク消費は gamma 後の
  `applyHatch`（hi-res でトーン生成 → downsample → 最終解像度で二値化）。格子/マーク形状/摂動の 3 層
  分離、Lp 面積補正つき網点 + 被覆半径起動の 50% 反転、コントラスト保証、名前付きプリセット 6 種、
  セクション別スタイル（`--hatch-style ID=spec`）。既定 OFF で byte-identical。
  **Phase 1-3 実装完了**（branch `feat/npr-tone-hatching`）。
- [npr-hatch-mark-geometry.md](npr-hatch-mark-geometry.md) — `--hatch` のマーク形状と shading の分離。
  Dot の径 knob `dotScale`（tone 空間ゲイン）、双対格子 50% 反転を**被覆→半径テーブル**に置換
  （K=0 網点が全域で `被覆 = 1 - tone`）、確率的 `LayerKind::Stipple`、Line の auto fade（連続応答）と
  幅クランプ緩和、`ToneRecipe::strength / curve`、preset 別 tone recipe（`applyHatchStyle`）、
  ホスト向け spec テキスト（`applyHatchSpec` / `hatchStyleToSpec`）。**実装完了**（0.2.0）。
- [edge-veil-ink-coverage.md](edge-veil-ink-coverage.md) — 半透明 veil に `--edges` を付けると per-pixel
  group blend で外周の輪郭線が消える問題の修正。veil のパスで veil が持ち主の run のインク被覆
  （`inkCover`）を記録し、`blendPerPixel` の被覆判定に加えて輪郭線を veil と同じ alpha で残す。
  **実装完了**（branch `fix/edge-veil-ink-coverage`）。
- [edge-object-space-completion.md](edge-object-space-completion.md) — 3D 空間の edge（`--obj-edges`、
  輪郭を円柱として場面に足す方式）を CueMol から使える形に仕上げる。CueMol での切り替えと GL 基準の太さ、
  セクションごとのスタイル表、背景との境だけに出す silhouette モード（intersection filter）、球・円柱の
  切り落としの BVH 化、つなぎ目の球、影・AO・GI からの除外、veil の per-pixel 合成。**段階 1（不透明な
  シーン）・段階 2（veil）・段階 3（切り落としの BVH）実装済み**。CueMol の既定の方式は screen のまま。
- [edge-screen-depth-jump-report.md](edge-screen-depth-jump-report.md) — screen-space edge の回転時の
  点滅対策として試した奥行き段差判定（絶対しきい値・外挿判定・法線の違いによる可変しきい値）の検証
  レポート。回転テスト・回帰コーパス・計測の結果と評価。**abs_jmp_ex v2 を `ScreenDepthStep::Jump`
  として実装・既定化済み**（従来の判定は `Legacy`）。
- [edge-screen-depth-profile-experiment.md](edge-screen-depth-profile-experiment.md) — 回転中に
  1 フレームだけ出入りする短い線の原因を、判定段階のログと深度断面で切り分ける実験計画。**段①
  （判定段階のログ）実施済み**: 2 件とも原因が判明し、深度断面（§3〜4）は保留。
- [clip-group-plane.md](clip-group-plane.md) — transparency group (CueMol の renderer) ごとの、向きの自由な
  clip plane と断面の蓋。面の切る側の形を geometry の filter で全部の光線から消し、蓋は面の上の板を user geometry
  として scene に入れて普通の面として shade する (手前の物の影・AO・GI が落ちる)。slab (`clipNear` / `clipFar`) と
  slab の蓋は変えない。試作で確かめる点、段階、cuemol2 側の受け渡し。**umbreon 側は実装済み**（branch `feat/clip-group-plane`）、cuemol2 側が未着手。
