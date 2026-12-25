// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Embree scene construction for the umbreon renderer: turns a umbreon::Scene
// (mesh, spheres, cylinders) into a committed RTCScene plus the primID-indexed
// side tables the shader reads back. This is cold, run-once-per-frame work, so
// it lives in its own translation unit (scene_build.cpp); the hot per-hit
// shading path is in shading.hpp instead.
#pragma once

#include "../log.hpp"
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <functional>
#include <array>
#include <vector>

#include <embree4/rtcore.h>

#include "render/ray_masks.hpp"
#include "scene.hpp"

namespace umbreon {
namespace detail {

// Map an Embree error code to a short string. Embree 4 has no last-message
// query, so the synchronous post-commit check reports the code via this; the
// async callback additionally prints the detailed message Embree supplies.
inline const char* rtcErrorString(RTCError code) {
  switch (code) {
    case RTC_ERROR_NONE: return "no error";
    case RTC_ERROR_UNKNOWN: return "unknown error";
    case RTC_ERROR_INVALID_ARGUMENT: return "invalid argument";
    case RTC_ERROR_INVALID_OPERATION: return "invalid operation";
    case RTC_ERROR_OUT_OF_MEMORY: return "out of memory";
    case RTC_ERROR_UNSUPPORTED_CPU: return "unsupported CPU";
    case RTC_ERROR_CANCELLED: return "cancelled";
    default: return "unrecognized error code";
  }
}

// Device error callback: log async Embree errors (with Embree's own message) to
// stderr so a malformed buffer / unsupported flag / OOM is diagnosable instead
// of corrupting the image silently.
inline void embreeErrorCallback(void* /*userPtr*/, RTCError code,
                                const char* str) {
  umbreon::logMessage(umbreon::LogLevel::Warning, "embree error %d (%s): %s", static_cast<int>(code),
               rtcErrorString(code), (str != nullptr) ? str : "");
}

// Per-geometry kind, recorded against the geomID so the shader knows how to
// color a hit (smooth-shaded mesh vs flat-colored outline primitive).
// Cylinder = POV `open` silhouette edges (ROUND_LINEAR_CURVE, chained, indexed
// by the cyl* side-tables). CylinderCapped = POV capped bonds/wireframes
// (CONE_LINEAR_CURVE, one segment per primID, indexed by the cylCap* tables).
// The two need distinct kinds because Embree restarts primID at 0 per geometry.
// EdgeLine / EdgeArc = object-space edge lines (generateObjectSpaceEdges):
// chained ROUND_LINEAR_CURVE and round cubic Bezier arcs, indexed by the
// edgeLine* / edgeArc* tables. Both carry kEdgeGeomMask.
enum class GeomKind { Mesh, Sphere, Cylinder, CylinderCapped, EdgeLine, EdgeArc };

// True for the object-space edge line kinds.
inline bool isEdgeKind(GeomKind k) {
  return k == GeomKind::EdgeLine || k == GeomKind::EdgeArc;
}

struct GeomRecord {
  GeomKind kind = GeomKind::Mesh;
  RTCGeometry geom = nullptr;  // borrowed handle, for rtcInterpolate on mesh
};

// A committed Embree scene plus the primID-indexed side tables the shader reads
// for the flat outline primitives (spheres and the two cylinder kinds). The
// caller owns `scene` and must rtcReleaseScene() it after rendering.
struct BuiltScene {
  RTCScene scene = nullptr;
  std::vector<GeomRecord> records;  // indexed by geomID

  // Spheres (CueMol balls / silhouette joints), indexed by primID.
  std::vector<Vec4> sphereColor;
  std::vector<Material> sphereMat;
  std::vector<uint16_t> sphereGroup;  // transparency group (section)

  // `open` silhouette edges (ROUND_LINEAR_CURVE), indexed by primID per segment.
  std::vector<Vec4> cylColor;
  std::vector<Material> cylMat;
  std::vector<uint16_t> cylGroup;
  std::vector<float> cylOpacity1;  // p1 opacity (< 0 = uniform)

  // Capped bonds (CONE_LINEAR_CURVE), indexed by primID per segment.
  std::vector<Vec4> cylCapColor;
  std::vector<Material> cylCapMat;
  std::vector<uint16_t> cylCapGroup;
  std::vector<float> cylCapOpacity1;

  // Object-space edge lines (GeomKind::EdgeLine), indexed by primID; and
  // edge arcs (GeomKind::EdgeArc). Kind = Cylinder::objEdge / EdgeArc::kind.
  std::vector<Vec4> edgeLineColor;
  std::vector<uint16_t> edgeLineGroup;
  std::vector<uint8_t> edgeLineKind;
  // Center line of each edge-line segment (its two ends) and of each edge
  // arc (its 4 Bezier control points), in primID order: the silhouette-mode
  // test (outlineEdgeHidden) probes from the center point under a hit.
  std::vector<Vec3> edgeLineA, edgeLineB;
  std::vector<std::array<Vec3, 4>> edgeArcCP;
  std::vector<Vec4> edgeArcColor;
  std::vector<uint16_t> edgeArcGroup;
  std::vector<uint8_t> edgeArcKind;

  // Origin tag carried from Scene::{Sphere,Cylinder}::fromEdgeMacro through the
  // build: 1 = baked NPR outline decoration (silhouette edge cylinder / joint
  // dot), 0 = a REAL CSG primitive (CueMol VdW atom ball / chemical bond). The
  // shader reads these to AO-darken only the real primitives and leave the
  // outline geometry flat (see hit_shader.hpp). Always populated (independent of
  // the edge tables) and indexed by primID exactly like the tables above.
  std::vector<uint8_t> sphereFromEdge;
  std::vector<uint8_t> cylFromEdge;
  std::vector<uint8_t> cylCapFromEdge;

  // Unit p0->p1 axis per cylinder segment (primID order, same push sites as
  // the tables above): the anisotropy tangent frame of the principled model.
  // Built ONLY when an anisotropic principled cylinder exists in the scene
  // (empty otherwise -- POV scenes allocate nothing). Spheres need no table
  // (their world-z pole frame derives from the hit normal alone).
  std::vector<Vec3> cylAxis;
  std::vector<Vec3> cylCapAxis;

  // --- screen-space edges: per-primitive global material index side-tables ---
  // Phase-1 (doc 3.3 option b): a RAW per-primitive index per kind (no Material
  // dedup). The global materialId is offset by the running per-kind count so
  // the four kinds occupy disjoint id ranges:
  //   mesh tri  : triMaterialId[primID]                              (uint8)
  //   sphere    : meshMatCount + sphereMatIndex[primID]
  //   cyl       : meshMatCount + sphereMatCount + cylMatIndex[primID]
  //   cylCapped : meshMatCount + sphereMatCount + cylMatCount + cylCapMatIndex
  // Built only when edges are enabled (the gate is in EmbreeRenderer::render).
  std::vector<uint32_t> sphereMatIndex;
  std::vector<uint32_t> cylMatIndex;
  std::vector<uint32_t> cylCapMatIndex;
  uint32_t meshMatCount = 0;    // mesh material slots (<= 256; triMaterialId is uint8)
  uint32_t sphereMatCount = 0;  // sphere material slots (raw == sphere count)
  uint32_t cylMatCount = 0;     // cyl material slots    (raw == open-cyl count)
  uint32_t cylCapMatCount = 0;  // cylCap material slots (raw == capped-cyl count)

  // Slab cap (Scene::clipCapMesh): a separate committed scene holding only
  // the triangles of the groups that draw a cap, counted by primary rays and
  // never shaded. Null when no cap is drawn. Owned like `scene`.
  RTCScene capScene = nullptr;
  std::vector<uint16_t> capTriGroup;  // capScene primID -> group

  // Slab cap of the spheres and cylinders (ClipCapStyle::prims): the capped
  // ones that reach the near plane, binned on the plane in a uniform 2D grid
  // (coordinates along `right` / `up` from `origin`). Empty when none.
  struct CapPrim {
    Vec3 a, b;        // sphere: a = center; cylinder: the axis a -> b
    float radius = 0.0f;
    bool isCyl = false;
    uint16_t group = 0;
    Vec3 color;       // the cap color (own or the group's primColor)
    Material material;
  };
  struct CapPrimIndex {
    Vec3 origin, right, up;
    float u0 = 0.0f, v0 = 0.0f, cell = 1.0f;
    int nu = 0, nv = 0;
    std::vector<uint32_t> cellStart;  // nu * nv + 1 offsets into cellItems
    std::vector<uint32_t> cellItems;  // indices into prims
    std::vector<CapPrim> prims;
  };
  CapPrimIndex capPrims;

  // Caps of the group clip planes (ClipContext::caps). A cap is a user
  // geometry in `scene`, but its hits are reported as Sphere hits (its
  // record has GeomKind::Sphere) with a primID at or beyond planeCapEntry0:
  // one entry per cap face is appended to the sphere side tables (color,
  // material, group, ...), so every place that shades or classifies a hit
  // by kind handles a cap as a flat primitive without knowing about it. The
  // normal comes from the hit's Ng, as for a sphere. Only the exact color of
  // a Grid cap is looked up apart (planeCapColor). 0xFFFFFFFF: no caps.
  uint32_t planeCapEntry0 = 0xFFFFFFFFu;
  // Borrowed: the context of Scene::groupClipPlanes (null without planes).
  const struct ClipContext* clip = nullptr;
};

// The sphere or cylinder cap at P (on the plane of `ix`), or -1: the sphere
// with the least power distance |P - c|^2 - r^2 among those containing P,
// else the cylinder with the least (distance from the axis)^2 - r^2 among
// those containing P between its flat ends. `skip(group)` leaves the
// primitives of a group out (the slab cap of a group whose clip plane cuts P).
template <class Skip>
inline int clipCapPrimAt(const BuiltScene::CapPrimIndex& ix, const Vec3& P,
                         Skip skip) {
  if (ix.prims.empty()) return -1;
  const float u = dot(P - ix.origin, ix.right);
  const float v = dot(P - ix.origin, ix.up);
  const int i = int(std::floor((u - ix.u0) / ix.cell));
  const int j = int(std::floor((v - ix.v0) / ix.cell));
  if (i < 0 || j < 0 || i >= ix.nu || j >= ix.nv) return -1;
  const std::size_t c = std::size_t(j) * std::size_t(ix.nu) + std::size_t(i);
  int bestSph = -1, bestCyl = -1;
  float pSph = 0.0f, pCyl = 0.0f;
  for (uint32_t k = ix.cellStart[c]; k < ix.cellStart[c + 1]; ++k) {
    const uint32_t id = ix.cellItems[k];
    const BuiltScene::CapPrim& cp = ix.prims[id];
    if (skip(cp.group)) continue;
    const float r2 = cp.radius * cp.radius;
    if (!cp.isCyl) {
      const Vec3 d = P - cp.a;
      const float p = dot(d, d) - r2;
      if (p < 0.0f && (bestSph < 0 || p < pSph)) {
        bestSph = int(id);
        pSph = p;
      }
      continue;
    }
    const Vec3 ax = cp.b - cp.a;
    const float l2 = dot(ax, ax);
    const float t = l2 > 0.0f ? dot(P - cp.a, ax) / l2 : 0.0f;
    if (t < 0.0f || t > 1.0f) continue;
    const Vec3 q = P - (cp.a + ax * t);
    const float p = dot(q, q) - r2;
    if (p < 0.0f && (bestCyl < 0 || p < pCyl)) {
      bestCyl = int(id);
      pCyl = p;
    }
  }
  return bestSph >= 0 ? bestSph : bestCyl;
}
inline int clipCapPrimAt(const BuiltScene::CapPrimIndex& ix, const Vec3& P) {
  return clipCapPrimAt(ix, P, [](uint16_t) { return false; });
}

// Fill `ix` with the spheres and cylinders whose section by the plane
// through `origin` with unit normal `dir` is not empty, binned on the plane
// along `right` / `up`. `style(group)` gives the cap style of a primitive's
// group, or null when its group does not cap its primitives.
void buildCapPrimIndex(
    const Scene& scene, const Vec3& origin, const Vec3& dir, const Vec3& right,
    const Vec3& up, const std::function<const ClipCapStyle*(uint16_t)>& style,
    BuiltScene::CapPrimIndex& ix);

// A committed scene of the triangles of `m` whose group passes `capped`,
// positions only, for counting crossings; null when there are none. `grp`
// receives the group of each triangle (primID order). Throws
// std::runtime_error on an Embree error.
RTCScene buildCountScene(RTCDevice device, const Mesh& m,
                         const std::function<bool(uint16_t)>& capped,
                         std::vector<uint16_t>& grp);

// Build and commit every Embree geometry for `scene` on `device`, returning the
// committed RTCScene and its side tables. Throws std::runtime_error (after
// releasing the partial scene) if the Embree build reports an error.
// `buildEdgeTables` (= RenderOptions::strokeEdges.enable) additionally fills the
// per-primitive global material-index side-tables used by the edge G-buffer
// capture; when false those tables stay empty (no extra allocation, byte-identical).
// `clip` (the context of Scene::groupClipPlanes, or null) receives the clip
// filters of the geometries that hold clipped primitives; it must outlive the
// returned scene.
struct ClipContext;
BuiltScene buildEmbreeScene(RTCDevice device, const Scene& scene,
                            bool buildEdgeTables = false,
                            bool forceAxisTables = false,
                            ClipContext* clip = nullptr);

// Build BuiltScene::capScene / capTriGroup from Scene::clipCapMesh (the
// triangles of the groups whose cap is not Off), and BuiltScene::capPrims
// from the spheres and cylinders of the groups that cap them. No-op unless
// Scene::clipCapEnabled(). Throws std::runtime_error on an Embree error,
// leaving capScene null.
void buildClipCapScene(RTCDevice device, const Scene& scene, BuiltScene& out);

}  // namespace detail
}  // namespace umbreon
