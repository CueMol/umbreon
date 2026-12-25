// libumbreon PUBLIC API header (installed). Part of the supported public
// API surface; keep in sync with install(FILES) in CMakeLists.txt.
// Core scene data structures shared across the prototype.
// Pure C++17, no rendering-library dependency.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "render/render_types.hpp"

namespace umbreon {

// --------------------------------------------------------------------------
// Minimal vector math
// --------------------------------------------------------------------------
struct Vec3 {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  Vec3() = default;
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(float s, Vec3 a) { return a * s; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(Vec3 a) {
  float l = length(a);
  return l > 0.0f ? a * (1.0f / l) : a;
}

// Length-flooring normalize: divides by sqrt(max(dot, tiny)) so a zero or
// degenerate input yields a finite (zero) vector instead of NaN/Inf. Mirrors
// OSPRay's rkcommon safe_normalize. Intended for secondary-ray / sampling-frame
// geometry; the plain normalize() above stays on the primary-ray path.
inline Vec3 safeNormalize(Vec3 a) {
  // 0x1.0p-126f is the smallest normal float (rkcommon flt_min); flooring dot
  // here guarantees a finite reciprocal square root for any finite input.
  float s = 1.0f / std::sqrt(std::fmax(dot(a, a), 0x1.0p-126f));
  return a * s;
}

// As above but returns `fallback` (assumed already unit) when `a` is shorter
// than ~1e-9, so a degenerate input gets a usable direction rather than zero.
inline Vec3 safeNormalize(Vec3 a, Vec3 fallback) {
  float d = dot(a, a);
  if (d < 1.0e-18f) return fallback;  // length < 1e-9
  return a * (1.0f / std::sqrt(d));
}

// Orthonormal basis around a unit normal n (n becomes the local +z axis). For
// hemisphere sampling at a surface a local sample (sx, sy, sz) maps to the world
// direction sx*t + sy*b + sz*n. Built with the larger-component branch (Duff et
// al. / OSPRay rkcommon frame()) so the seed axis is never near-parallel to n;
// safeNormalize guards the exactly-degenerate case (yields a finite, non-NaN
// frame). Assumes n is approximately unit length.
struct Frame {
  Vec3 t, b, n;
};

inline Frame frameFromNormal(Vec3 n) {
  const Vec3 seed0{0.0f, n.z, -n.y};
  const Vec3 seed1{-n.z, 0.0f, n.x};
  const Vec3 t = safeNormalize(std::fabs(n.x) < std::fabs(n.y) ? seed0 : seed1,
                               Vec3{1.0f, 0.0f, 0.0f});
  const Vec3 b = cross(n, t);
  return {t, b, n};
}

inline float radians(float deg) { return deg * 0.01745329252f; }
inline float degrees(float rad) { return rad * 57.2957795131f; }

// RGB color plus opacity (alpha). Linear color space.
struct Vec4 {
  float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
  Vec4() = default;
  Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
};

// Axis-aligned bounding box.
struct Aabb {
  Vec3 lo{1e30f, 1e30f, 1e30f};
  Vec3 hi{-1e30f, -1e30f, -1e30f};
  void extend(Vec3 p) {
    lo = {std::fmin(lo.x, p.x), std::fmin(lo.y, p.y), std::fmin(lo.z, p.z)};
    hi = {std::fmax(hi.x, p.x), std::fmax(hi.y, p.y), std::fmax(hi.z, p.z)};
  }
  bool valid() const { return lo.x <= hi.x; }
  Vec3 center() const { return (lo + hi) * 0.5f; }
  Vec3 extent() const { return hi - lo; }
  float diagonal() const { return length(extent()); }
};

// --------------------------------------------------------------------------
// Geometry / material
// --------------------------------------------------------------------------

// Shading model selector for a Material.
//
//   Pov         The POV finish model (unnormalized Blinn + additive Phong +
//               brilliance, no Fresnel). DEPRECATED as an API choice: it
//               exists so umbreon_cli can reproduce a POV-Ray reference
//               render from a .pov scene, which is a test concern, not a
//               look an API caller should ask for. Still the struct default
//               for source compatibility. New API scenes author Principled
//               for physical materials and Toon for NPR.
//   Principled  The GGX principled subset in Material::Pbr.
//   Toon        NPR escape hatch. Shades through the SAME non-physical lobes
//               as Pov -- a toon look is BUILT on them (see toonLike()), so
//               there is nothing to port -- but says so EXPLICITLY instead of
//               being sniffed out of the field values. Tagging is what an API
//               caller does; the Pov field heuristic stays for .pov scenes,
//               which have no way to spell the intent.
//
// The selector switches which fields the shaders read; the field sets coexist
// so a scene can mix models per material. Every shader dispatch is
// `model == Principled ? principled : pov`, so Toon and Pov shade identically
// -- the split is about intent (and the policies keyed off it), not pixels.
enum class ShadingModel : uint8_t { Pov = 0, Principled = 1, Toon = 2 };

// Material derived from a POV-Ray "finish" block. A single material per mesh.
struct Material {
  float ambient = 0.2f;     // POV finish ambient
  float diffuse = 0.8f;     // POV finish diffuse
  float specular = 0.0f;    // POV finish specular (POV default is 0)
  float roughness = 0.02f;  // POV finish roughness (smaller = sharper highlight)
  float brilliance = 1.0f;  // POV finish brilliance (diffuse exponent)
  float phong = 0.0f;       // POV finish phong amount
  float phongSize = 40.0f;  // POV finish phong_size exponent
  bool metallic = false;    // POV finish metallic (tint highlight by pigment)
  float reflection = 0.0f;  // POV finish reflection amount
  float emission = 0.0f;    // POV finish emission
                            // (shared by BOTH shading models; the emissive-NEE
                            // light lists read it regardless of `model`)

  ShadingModel model = ShadingModel::Pov;
  // Principled subset (read only when model == Principled). baseColor is the
  // pigment (vertex colors / primitive color); emission is Material::emission
  // above; `diffuse` doubles as the principled base weight: the diffuse lobe
  // albedo is diffuse * (1 - metallic) * pigment (keeps the GI composite's
  // energy continuous with the POV model). The POV highlight fields
  // (specular/roughness/brilliance/phong/phongSize/metallic/reflection) and
  // RenderOptions::specularScale are IGNORED under Principled.
  struct Pbr {
    float metallic = 0.0f;   // dielectric (0) <-> metal (1); metal F0 = pigment
    float roughness = 0.5f;  // perceptual; GGX alpha = roughness^2 (Disney/glTF)
    float specular = 0.5f;   // dielectric F0 scale: F0 = 0.08 * specular
    // Anisotropic highlight/reflection stretch (Disney aspect mapping).
    // Effective on sphere/cylinder primitives only (v1): spheres use a
    // world +Y (vertical) pole frame -- CueMol scenes are in camera
    // coordinates, so the up axis keeps the pole singularities at the
    // sphere's top/bottom rim instead of facing the camera -- cylinders
    // their axis; mesh surfaces shade isotropically until a per-vertex
    // tangent attribute exists.
    float anisotropy = 0.0f;
    float anisotropyRotation = 0.0f;  // in turns: 0.25 = 90 degrees
  } pbr;

  // Model-aware diffuse-lobe weight: the kd every diffuse consumer reads
  // (GI composite reflectance, pt1 gather albedo, OIDN reflectance guide,
  // cache one-bounce). Pov/Toon return `diffuse` unchanged (bitwise-neutral);
  // Principled folds in the metal cut, diffuse * (1 - pbr.metallic).
  float diffuseWeight() const {
    return model == ShadingModel::Principled ? diffuse * (1.0f - pbr.metallic)
                                             : diffuse;
  }

  // Toon/NPR finishes: looks that DEPEND on the model being non-physical --
  // an overdriven highlight amount (specular/phong > 1 saturates the channel
  // into a hard-edged flat pip; a physical lobe is bounded by Fresnel <= 1),
  // a flat N.L-independent diffuse (brilliance == 0; Lambert cannot be flat),
  // or an unlit ambient-only flat color (diffuse 0, no highlight, no mirror:
  // the "nolighting" finish, whose flat pigment IS the intended final color).
  // These are (a) excluded from the bench POV->principled conversion and
  // (b) exempt from the GI ambient-replacement (Route A): the look is
  // self-contained, so the gather neither re-lights it nor replaces its
  // ambient -- a toon material renders the same under every integrator/mode.
  //
  // ShadingModel::Toon states that intent outright and always qualifies. The
  // field heuristic below runs only for Pov, where the intent has to be
  // inferred because a .pov finish has no way to declare "this is NPR".
  bool toonLike() const {
    if (model == ShadingModel::Toon) return true;
    if (model != ShadingModel::Pov) return false;
    if (specular > 1.0f || phong > 1.0f || brilliance == 0.0f) return true;
    return diffuse <= 0.0f && specular <= 0.0f && phong <= 0.0f &&
           reflection <= 0.0f;  // unlit flat color (nolighting)
  }

  // FLAT outline preset: ambient 1, diffuse 0, specular 0. With ambientColor
  // (1,1,1) this yields out = pigment color exactly (raw flat color).
  static Material flatOutline() {
    Material m;
    m.ambient = 1.0f;
    m.diffuse = 0.0f;
    m.specular = 0.0f;
    m.roughness = 0.02f;
    m.brilliance = 1.0f;
    m.phong = 0.0f;
    m.phongSize = 40.0f;
    m.metallic = false;
    m.reflection = 0.0f;
    m.emission = 0.0f;
    return m;
  }
};

// Indexed triangle mesh. Vertices carry their own position, normal and color;
// triangle corners reference vertices through `index` (3 indices per triangle).
// A vertex is shared only when its position, normal AND color bit-match, so a
// per-face-corner POV "texture_list" index or a hard-edge normal split keeps its
// own vertex -- the rendered image is unchanged from the legacy triangle soup.
//
// `index` is OPTIONAL: when empty the mesh is de-indexed (triangle soup), i.e.
// corner c uses vertex c and triangle i uses vertices [3i, 3i+1, 3i+2]. All the
// hand-built meshes (tests, examples) rely on this fallback and need no index.
struct Mesh {
  std::vector<Vec3> positions;  // per vertex
  std::vector<Vec3> normals;    // per vertex
  std::vector<Vec4> colors;     // per vertex (rgb + opacity)

  // Triangle corner -> vertex. size == 3 * triangleCount, or EMPTY for the
  // trivial de-indexed mapping (corner c -> vertex c).
  std::vector<uint32_t> index;

  // Vertex -> position-class id: vertices welded by POSITION ALONE (the ~1e-4
  // topological weld used for feature-edge extraction, which must ignore the
  // normal/color splits that keep render vertices apart). size == vertexCount(),
  // or EMPTY when no class map was built (extractor then welds on its own).
  std::vector<int32_t> posClass;
  int32_t posClassCount = 0;

  Material material;

  // Per-triangle material: when a file has multiple mesh2 blocks with distinct
  // finishes, each block's material is appended to `materials` and every
  // triangle in that block gets the corresponding index in `triMaterialId`.
  // Empty vectors mean all triangles use `material` (single-material legacy).
  std::vector<Material> materials;
  std::vector<uint8_t> triMaterialId;

  // Per-triangle transparency group (= the CueMol section, e.g. "_34_35").
  // Empty means all triangles are group 0. This is DISTINCT from triMaterialId:
  // one section may hold several mesh2 blocks (distinct materials) that share a
  // single group, and the renderer composites only the frontmost surface PER
  // GROUP (single-layer transparency).
  std::vector<uint16_t> triGroupId;

  // Per-triangle edge mode for the object-space edges (CueMol's MeshFace
  // nmode). kTriEdgeNormal: an ordinary face. kTriNoBorder: its open edges
  // draw no border line (MFMOD_NORGLN). kTriNoEdge: no edge line at all on
  // its edges (MFMOD_MESHXX, e.g. the inner part of a ribbon arrowhead step).
  // Empty (or shorter than the triangle count) means kTriEdgeNormal.
  static constexpr uint8_t kTriEdgeNormal = 0;
  static constexpr uint8_t kTriNoBorder = 1;
  static constexpr uint8_t kTriNoEdge = 2;
  std::vector<uint8_t> triEdgeMode;

  std::size_t vertexCount() const { return positions.size(); }
  std::size_t cornerCount() const {
    return index.empty() ? positions.size() : index.size();
  }
  std::size_t triangleCount() const { return cornerCount() / 3; }

  // Triangle corner -> vertex slot. The single seam every consumer routes
  // through; honors the optional `index` (trivial corner==vertex when empty).
  uint32_t cornerVertex(std::size_t corner) const {
    return index.empty() ? static_cast<uint32_t>(corner) : index[corner];
  }

  // triIdx may be an Embree primID of the built scene: with
  // Scene::instanceOffsets the triangles are baked once per offset, copy c of
  // triangle t getting primID c * triangleCount() + t. The per-triangle
  // tables hold one entry per source triangle, so the index wraps.
  const Material& materialForTri(std::size_t triIdx) const {
    if (triMaterialId.empty()) return material;
    return materials[triMaterialId[triIdx % triMaterialId.size()]];
  }

  uint16_t groupForTri(std::size_t triIdx) const {
    return triGroupId.empty() ? 0 : triGroupId[triIdx % triGroupId.size()];
  }

  uint8_t edgeModeForTri(std::size_t triIdx) const {
    return triIdx < triEdgeMode.size() ? triEdgeMode[triIdx] : kTriEdgeNormal;
  }

  Aabb bounds() const {
    Aabb b;
    for (const Vec3& p : positions) b.extend(p);
    return b;
  }

  // Expand to a de-indexed (triangle-soup) copy: every corner gets its own
  // vertex and `index`/`posClass` are dropped, so the feature-edge extractor
  // falls back to its own positional weld. Per-triangle material/group are kept.
  // Used by the regression test to compare the indexed path against the legacy
  // soup path within a single process. Bit-exact: corner values are copied, not
  // recomputed.
  Mesh toDeindexed() const {
    if (index.empty()) return *this;
    Mesh m;
    const std::size_t nCorner = index.size();
    m.positions.reserve(nCorner);
    m.normals.reserve(nCorner);
    m.colors.reserve(nCorner);
    const bool haveNrm = normals.size() == positions.size();
    const bool haveCol = colors.size() == positions.size();
    for (std::size_t c = 0; c < nCorner; ++c) {
      const uint32_t v = index[c];
      m.positions.push_back(positions[v]);
      if (haveNrm) m.normals.push_back(normals[v]);
      if (haveCol) m.colors.push_back(colors[v]);
    }
    m.material = material;
    m.materials = materials;
    m.triMaterialId = triMaterialId;
    m.triGroupId = triGroupId;
    m.triEdgeMode = triEdgeMode;
    return m;
  }
};

// A shaded sphere (CueMol "ball" / silhouette joint). Color carries rgb+opacity.
struct Sphere {
  Vec3 center;
  float radius = 1.0f;
  Vec4 color{0.0f, 0.0f, 0.0f, 1.0f};
  Material material = Material::flatOutline();
  uint16_t group = 0;  // transparency group (CueMol section); 0 = default
  // Origin tag for baked POV silhouette JOINT dots: the small black spheres
  // CueMol emits at edge-line vertices (writePoint, "<sec>_sl_tex" texture) to
  // round the outline polyline joints. Mirrors Cylinder::fromEdgeMacro so the
  // edge passes can drop them alongside the baked edge_line cylinders (otherwise
  // they survive as black speckles). Set in mesh2_reader; false for atom balls.
  bool fromEdgeMacro = false;
};

// A shaded cylinder/capsule (CueMol "stick" / silhouette edge), rendered as a
// rounded linear curve segment between p0 and p1.
struct Cylinder {
  Vec3 p0, p1;
  float radius = 1.0f;
  Vec4 color{0.0f, 0.0f, 0.0f, 1.0f};  // rgb + opacity at p0 (color.w)
  Material material = Material::flatOutline();
  uint16_t group = 0;  // transparency group (CueMol section); 0 = default
  // Opacity at p1 for an edge_line2 gradient (POV "gradient z" transmit fade).
  // < 0 means uniform opacity (use color.w along the whole segment).
  float opacity1 = -1.0f;
  // POV cap semantics. POV silhouette edges are emitted with the `open` keyword
  // (capless), and the renderer stitches them into ROUND_LINEAR_CURVE chains so
  // joints share a single swept-sphere (no double-cap seam). POV stick bonds and
  // density-mesh wireframes are emitted as plain (CLOSED) cylinders with FLAT
  // disk caps at the exact endpoints; the renderer draws those as independent
  // CONE_LINEAR_CURVE segments so a cap occupies zero axial thickness and stays
  // hidden inside the overlap of consecutive bonds (no protruding round cap).
  // true => `open` (round/chained edge); false => capped (flat-disk bond).
  bool open = false;
  // Origin tag: true only for cylinders produced by the POV edge_line/edge_line2
  // macros (baked-in POV silhouette outlines). Set exclusively in
  // mesh2_reader parseEdgeLine; raw cylinder{} bonds (including a user's open
  // black bond) keep it false. The screen-space edge pass uses this to drop the
  // baked POV outlines so they do not double-draw against the generated edges,
  // applied per section and only when --edges is on (graceful degradation).
  bool fromEdgeMacro = false;
  // A cylinder converted from a LINE primitive (a wireframe bond, a distance
  // line): drawn like any cylinder, but never a source of object-space edges
  // and never a union-boundary clip solid -- a line has no outline of its own.
  bool noEdge = false;
  // Object-space edge line produced by generateObjectSpaceEdges (not a scene
  // primitive): 0 = none, else an ObjectEdgeKind. An edge line is drawn in its
  // exact color (no lighting, AO or GI), casts no shadow and is invisible to
  // secondary rays.
  std::uint8_t objEdge = 0;
};

// Object-space edge line kinds (Cylinder::objEdge / EdgeArc::kind). Outline
// lines are dropped per pixel where a surface lies behind them (the CueMol GL
// "silhouette" edge type, ObjectEdgeStyle::mode == Outline).
enum ObjectEdgeKind : std::uint8_t {
  kObjEdgeNone = 0,
  kObjEdgeFull = 1,
  kObjEdgeOutline = 2,
};

// One cubic Bezier arc of an object-space edge line (a sphere horizon ring or a
// cylinder cap rim, at most 45 degrees per arc), drawn as an Embree round
// Bezier curve: a tube swept along the curve, so tangent-continuous arcs join
// without overlap. Produced only by generateObjectSpaceEdges.
struct EdgeArc {
  Vec3 cp[4];
  float radius = 0.03f;
  Vec4 color{0.0f, 0.0f, 0.0f, 1.0f};
  uint16_t group = 0;
  std::uint8_t kind = kObjEdgeFull;
};

// One group-alpha blend entry: CueMol "postprocess" transparency for a whole
// section (transparency group). Entries that share an `alpha` are ONE VEIL:
// render() buckets the list by alpha (within 1e-4, first appearance naming the
// veil's alpha and its pass order), spends one extra full-pipeline pass per
// VEIL showing all of that veil's groups, and blends the FINAL display-encoded
// framebuffers -- the closed form of CueMol's blendpng lerp chain (solvebeta):
//   out = (1 - sum_i a_i) * render(scene minus every listed group)
//       + sum_i a_i * render(scene with veil i kept, other veils hidden)
// with i over veils, so pass count = distinct alphas + 1. A caller therefore
// declares WHAT is translucent and HOW translucent, per section; how many
// passes that costs, and what a layer is, is render()'s decision. (The group id
// is a section identity, not a grouping: `edgeGroupOfGroup` partitions the same
// ids independently for the edge pass, and groupHatchStyle keys off them too.)
// The veil's geometry renders OPAQUE (colors untouched) inside its own pass;
// fragment alpha (per-vertex color.w / POV native transmit) is orthogonal and
// still composites front-to-back "over" within each pass.
// sum_i a_i is NOT capped at 1: two DISTINCT alphas may each be nearly opaque.
// The background coefficient then goes negative, which is what keeps the pass
// weights summing to exactly 1 -- the property that leaves geometry outside
// every blend group (it appears identically in all passes) unchanged. blendpng
// behaves the same way; only the final pixel is clamped to the output range.
// Where such veils OVERLAP, that negative coefficient inverts whatever lies
// behind them (dark ink reads brighter than its lit surroundings); render()
// warns when it happens.
struct GroupBlend {
  uint16_t group = 0;  // transparency group (CueMol section) id
  float alpha = 1.0f;  // blend weight (CueMol group alpha; blendpng beta)
};

// Slab cap: how a transparency group (CueMol section) paints the cut face of
// its closed solid where the near clip plane slices it (Scene::groupClipCap).
//   Off    no cap (the default): the cut shows the inside of the surface.
//   Solid  one color (ClipCapStyle::color).
//   Grid   colors looked up in ClipCapStyle::grid (bilinear), so the cap is
//          colored like the surface around it.
enum class ClipCapMode : uint8_t { Off = 0, Solid = 1, Grid = 2 };

// Regular grid of colors on the near clip plane: the color of grid point
// (i, j) is colors[j * nu + i] at origin + i * du + j * dv. A cap point is
// projected onto (du, dv) and interpolated bilinearly; points outside the
// grid take the nearest edge value.
struct ClipCapGrid {
  Vec3 origin;
  Vec3 du{1.0f, 0.0f, 0.0f};
  Vec3 dv{0.0f, 1.0f, 0.0f};
  int nu = 0;
  int nv = 0;
  std::vector<Vec4> colors;
};

// (GroupClipPlane, which uses ClipCapStyle, is declared after it below.)

// Slab cap of the spheres and cylinders of a transparency group (CueMol atoms
// and bonds), apart from the cap of its closed solid (ClipCapStyle::mode):
//   Off    no cap (the default).
//   Own    each sphere / cylinder caps its section in its own color and
//          material.
//   Solid  one color (ClipCapStyle::primColor), in the primitive's material.
// The section of a sphere or a cylinder is known in closed form, so these
// caps need no solid in clipCapMesh. A cylinder caps as a closed cylinder
// with flat ends; an edge-macro primitive (fromEdgeMacro) or a line
// (Cylinder::noEdge) has no cap.
enum class ClipCapPrimMode : uint8_t { Off = 0, Own = 1, Solid = 2 };

struct ClipCapStyle {
  ClipCapMode mode = ClipCapMode::Off;
  Vec4 color{1.0f, 1.0f, 1.0f, 1.0f};  // Solid: rgb (alpha is ignored)
  Material material;                   // finish of the cap face
  ClipCapGrid grid;                    // Grid: the colors
  // Caps of the group's spheres and cylinders
  ClipCapPrimMode prims = ClipCapPrimMode::Off;
  Vec4 primColor{1.0f, 1.0f, 1.0f, 1.0f};  // prims == Solid: rgb
  // The cap of the group's solid lies behind every sphere and cylinder cap
  // (CueMol's ring plates, whose edges the atoms and bonds cover); false puts
  // it in front of them (a surface, whose cut hides the atoms inside).
  bool meshBehind = false;
  // How the crossings of the group's solid are counted. false: parity (a
  // point is inside after an odd number; the faces may run either way, but
  // closed parts must not overlap). true: winding (a crossing adds +1 or -1
  // by the side of the face it enters; a point is inside where the sum is
  // not 0), so overlapping closed parts with consistently oriented faces
  // make one solid, their union (CueMol's tubes and cartoons).
  bool winding = false;
};

// Clip plane of a transparency group (CueMol: the clip plane of a renderer).
// The part of the group's geometry in the half space
// dot(normal, x - point) < 0 does not exist: no ray of any kind hits it, so
// it is neither seen nor casts shadows, occlusion or indirect light. Other
// groups are not cut. Unlike the slab (Scene::clipNear / clipFar), which
// only hides geometry from the camera, this removes it from the scene.
struct GroupClipPlane {
  uint16_t group = 0;
  Vec3 normal{0.0f, 0.0f, 1.0f};  // into the kept side (any length > 0)
  Vec3 point;                     // a point on the plane
  // Cap of the cut: the section of the group's closed solid
  // (Scene::clipCapMesh, shared with the slab cap) and of its spheres and
  // cylinders by the plane, as a flat face on the plane. Off by default (the
  // cut stays open). mode / color / material / grid / winding / prims /
  // primColor / meshBehind read as for the slab cap, with cap.grid laid out
  // on this plane. Unlike the slab cap, this cap is ordinary geometry: it is
  // lit, shadowed and seen by secondary rays like any surface, so what stays
  // in front of it shades it. This style is separate from
  // Scene::groupClipCap[group], the slab cap of the same group.
  ClipCapStyle cap;
};

// --------------------------------------------------------------------------
// Scene description (parser/builder output, renderer input)
// --------------------------------------------------------------------------

struct Camera {
  Vec3 position{0.0f, 0.0f, 1.0f};
  Vec3 direction{0.0f, 0.0f, -1.0f};  // normalized view direction
  Vec3 up{0.0f, 1.0f, 0.0f};
  float fovy = 40.0f;          // perspective: vertical field of view, degrees
  bool orthographic = false;   // true => orthographic projection
  float height = 1.0f;         // orthographic: image-plane height, world units
};

// Directional light (POV light_source approximated as a distant light).
struct DistantLight {
  Vec3 direction{0.0f, -0.3f, -1.0f};  // direction the light travels
  Vec3 color{1.0f, 1.0f, 1.0f};
  float intensity = 1.0f;
  // POV-Ray: a `shadowless` light is a FILL_LIGHT_SOURCE, which contributes
  // diffuse only -- it produces no specular/phong highlight (trace.cpp gates
  // highlights on Light_Type != FILL_LIGHT_SOURCE). false reproduces that.
  bool castsHighlight = true;
  // Angular half-radius (radians) of the source's solid angle: > 0 models a
  // distant AREA light (a POV area_light far away -- CueMol's SpecLighting
  // square subtends atan(spread/40), independent of its distance). 0 = exact
  // directional light. Consumed by the pt2 integrator for per-light soft
  // shadows; pt1/cache keep the global RenderOptions::lightRadius behavior.
  float angularRadius = 0.0f;
};

// OpenGL linear fog (applied as a depth-based post-process), matching CueMol's
// interactive display. The fog factor is f = clamp((end - z)/(end - start), 0,1)
// over the PLANE eye-z `z`: f=1 at/before `start` (near, unfogged), f=0 at/after
// `end` (far). For an opaque background the visible RGB is mixed toward `color`
// by (1-f); for a transparent background the coverage (alpha) is faded by f
// instead, so no fog color is baked and a different backdrop can be composited
// later. The POV reader restores start/end from CueMol's POV ground-fog hack.
struct Fog {
  bool enabled = false;
  Vec3 color{0.0f, 0.0f, 0.0f};  // fog color (linear) = background color
  float start = 0.0f;            // plane eye-z where fogging begins (unfogged)
  float end = 0.0f;              // plane eye-z where fully the fog color

  // Legacy POV fog fields: still parsed for compatibility. `distance` feeds the
  // start/end restoration in the POV reader; type/offset/alt/up (the POV
  // ground-fog hack that approximated the linear GL fog) are no longer used by
  // the renderer.
  float distance = 1.0e30f;      // POV `distance` = slabDepth / 3
  int type = 1;
  float offset = 0.0f;
  float alt = 0.0f;
  Vec3 up{0.0f, 1.0f, 0.0f};
};

struct Scene {
  Mesh mesh;                          // base geometry (single copy)
  std::vector<Sphere> spheres;        // CueMol balls / silhouette joints
  std::vector<Cylinder> cylinders;    // CueMol sticks / silhouette edges
  std::vector<EdgeArc> edgeArcs;      // object-space edge arcs (generated)
  std::vector<Vec3> instanceOffsets;  // translation per grid instance
  Camera camera;
  std::vector<DistantLight> lights;
  float ambientIntensity = 0.25f;     // constant fill light
  Vec3 ambientColor{1.0f, 1.0f, 1.0f};
  Vec3 background{0.0f, 0.0f, 0.0f};
  Fog fog;                            // optional POV fog (post-process)
  float aoDistance = 1.0e20f;         // AO ray max distance (scene-scaled)
  float assumedGamma = 1.0f;         // POV assumed_gamma (from global_settings)

  // View-space clipping planes (the CueMol slab). When set, primary camera
  // rays are clamped to linear view-z in [clipNear, clipFar] -- the same axis
  // and units as the viewZ AOV (distance along the camera forward axis from
  // the camera position) -- so geometry outside the range is not drawn. Pass
  // UNCLIPPED geometry and set these two values; umbreon does the clipping.
  // The stroke edge pass (strokeEdges.enable) then suppresses silhouette
  // lines along boundaries the planes cut: a clipped cross-section is a
  // viewing artifact, not a real silhouette. Secondary rays (shadows, AO, GI)
  // are NOT clipped -- like the interactive GL view, the slab is a display
  // device, not scene geometry. Infinite defaults keep clipping off.
  float clipNear = -std::numeric_limits<float>::infinity();
  float clipFar = std::numeric_limits<float>::infinity();
  bool clipEnabled() const {
    return clipNear > -std::numeric_limits<float>::infinity() ||
           clipFar < std::numeric_limits<float>::infinity();
  }

  // Slab cap (needs clipNear). clipCapMesh holds, per transparency group
  // (triGroupId), the CLOSED solid whose cut by the near plane is capped. It
  // is never drawn: a primary ray counts its crossings of each group's solid
  // behind the near plane, and an odd count (a winding sum not 0 for a group
  // with ClipCapStyle::winding) means the ray starts inside that solid, so
  // the pixel shows the cap -- a plane at clipNear facing the
  // camera, painted per groupClipCap[group]. Normals and colors of
  // clipCapMesh are not read; only positions, index and triGroupId. The
  // solid may differ from what the group draws (a surface shown only in
  // part still caps its whole solid). When the solids of several groups
  // overlap, the highest group id wins.
  // The cap is lit by the lights and the ambient term only: its shadow and
  // AO rays would all leave toward the camera side, where the geometry the
  // near plane removed is ignored, so they are not traced. The cap casts no
  // shadow and is not seen by secondary rays. A cap pixel is marked as a
  // clip cut (no stroke edge line along the cut).
  // The spheres and cylinders of a group with ClipCapStyle::prims cap their
  // own sections. Where caps overlap, the pixel shows, in this order: the cap
  // of a solid (meshBehind false), then the sphere with the least power
  // distance |P - c|^2 - r^2 at the cap point P, then the cylinder with the
  // least (distance from the axis)^2 - r^2, then the cap of a solid with
  // meshBehind -- the same order as CueMol's screen, so a cut of overlapping
  // atoms splits along their radical planes.
  Mesh clipCapMesh;
  std::vector<ClipCapStyle> groupClipCap;
  bool clipCapEnabled() const {
    if (!(clipNear > -std::numeric_limits<float>::infinity())) return false;
    const bool mesh = clipCapMesh.triangleCount() > 0;
    const bool prims = !spheres.empty() || !cylinders.empty();
    for (const ClipCapStyle& s : groupClipCap) {
      if (mesh && s.mode != ClipCapMode::Off) return true;
      if (prims && s.prims != ClipCapPrimMode::Off) return true;
    }
    return false;
  }

  // Clip planes of transparency groups (see GroupClipPlane), in the
  // coordinates of the geometry. At most one per group: render() throws
  // std::invalid_argument for a group given twice or a zero normal. Empty
  // (the default) leaves every code path and the output as without them.
  std::vector<GroupClipPlane> groupClipPlanes;

  // Group-alpha (section) transparency realized as a blendpng-equivalent
  // multi-pass post-blend (see GroupBlend above): one pass per DISTINCT alpha
  // plus one for the background. Empty (default) => a single render pass and no
  // blending; every transparent surface then composites front-to-back "over"
  // (fragment alpha).
  std::vector<GroupBlend> groupBlend;

  // Per-section stroke edge style, indexed by EDGE GROUP id: the primitive
  // group (objectId >> 2) itself when edgeGroupOfGroup is empty, else the
  // group's entry there. Sized to the number of edge groups and pre-filled
  // with StrokeEdgeOptions::defaultStyle when --edges is on, then overridden
  // per --edge ID=spec. Empty (the default) means the stroke pass falls back
  // to the global StrokeEdgeOptions::defaultStyle. Only consulted when
  // RenderOptions::strokeEdges.enable is set.
  std::vector<EdgeStyle> groupEdgeStyle;

  // EDGE GROUP of each primitive group (index = group id, objectId >> 2;
  // value = edge group id). The screen-space edge pass treats every
  // primitive of one edge group as ONE section: no line at a depth-continuous
  // contact inside the group, a contact line between groups (under
  // strokeEdges.contact), same-group depth steps as self-occlusion (DepthGap,
  // Full/Outline mode), cross-group steps as ObjectId borders, and one style
  // (groupEdgeStyle[edge group]) for the whole group. Empty (the default) =
  // identity: every primitive group is its own edge group. A group past the
  // end of the table maps to itself.
  //
  // This partition is INDEPENDENT of the transparency veils: a group id is a
  // section identity, the edge pass groups those ids through this table, and
  // groupBlend groups them by alpha. Any combination is expressible -- two
  // sections of one veil can sit in different edge groups, and one edge group
  // can span sections of different veils.
  std::vector<std::uint16_t> edgeGroupOfGroup;

  // Per-section object-space edge style, indexed by the primitive group id
  // itself (not edgeGroupFor). Empty (the default) = every section uses the
  // global ObjectSpaceEdgeOptions; a group past the end also uses it. Only
  // consulted when RenderOptions::objectSpaceEdges.enable is set.
  std::vector<ObjectEdgeStyle> groupObjectEdgeStyle;

  std::uint16_t edgeGroupFor(std::uint16_t group) const {
    return group < edgeGroupOfGroup.size() ? edgeGroupOfGroup[group] : group;
  }

  // Per-section tone-hatching style override (--hatch-style ID=spec), indexed
  // by group id like groupEdgeStyle. Empty (the default) means every section
  // uses the global HatchOptions. Declared with the Phase-1 data model; only
  // consulted once the per-section hatch phase lands (Phase 3 of
  // docs/plans/npr-tone-hatching.md).
  std::vector<GroupHatchStyle> groupHatchStyle;

  std::size_t instanceCount() const { return instanceOffsets.size(); }
  std::size_t effectiveTriangles() const {
    return mesh.triangleCount() * (instanceOffsets.empty() ? 1 : instanceOffsets.size());
  }
};

}  // namespace umbreon
