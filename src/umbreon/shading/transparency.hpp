// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Front-to-back transparency integration for one primary ray. Walks the hits
// along the ray, compositing every transparent fragment with "over" (fragment
// alpha = intrinsic per-color opacity, POV native transmit) over the nearest
// opaque surface / background. Returns the pixel's linear HDR RGBA and near
// depth. Group alpha (CueMol section transparency) is NOT handled here: it is
// realized as a blendpng-equivalent multi-pass post-blend in render() (see
// Scene::groupBlend), so each pass sees only opaque + fragment-alpha surfaces.
//
// Hot per-pixel path, so it is `inline` here and calls shadeHit() (hit_shader.hpp)
// inline; the renderer's TBB loop inlines the whole thing per pixel.
#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <embree4/rtcore.h>

#include "edges/common/outline_depth.hpp"
#include "render/ray_masks.hpp"
#include "shading/clip_cap.hpp"
#include "shading/hit_shader.hpp"
#include "scene.hpp"

namespace umbreon {
namespace detail {

// One integrated pixel: linear HDR RGBA plus the near-hit depth (0 if the ray
// escaped to the background). The trailing fields are the screen-space edge
// G-buffer for the FIRST (nearest) hit; they keep their sentinel initials when
// the ray escapes (no write at the no-hit break) and are only consumed when
// RenderOptions::edges is enabled.
struct PixelResult {
  float r = 0.0f;
  float g = 0.0f;
  float b = 0.0f;
  float a = 0.0f;
  float depth = 0.0f;
  uint32_t objectId = 0xFFFFFFFFu;    // background sentinel
  uint32_t materialId = 0xFFFFFFFFu;  // background sentinel
  Vec3 worldNormal{0.0f, 0.0f, 0.0f};
  float viewZ = 0.0f;                 // linear view-z (0 == background sentinel)
  // First-hit AO / G-buffer AOVs (only meaningful with RenderOptions::aoWriteAov;
  // keep their open/neutral defaults when the ray escapes). Color is unaffected.
  Vec3 albedo{0.0f, 0.0f, 0.0f};
  Vec3 bentNormal{0.0f, 0.0f, 0.0f};
  float contactAo = 1.0f;
  float shapeAo = 1.0f;
  float avgHitDist = 0.0f;
  // First-hit surface-irradiance-cache seed (only meaningful with
  // RenderOptions::gi; kept at the background sentinels when the ray escapes).
  // Color is unaffected. worldPos = org + rd*nearDepth; firstGroup/firstGeomID
  // tag the record's component/geometry so leaks across sections are rejectable.
  Vec3 worldPos{0.0f, 0.0f, 0.0f};
  int firstGroup = -1;                  // CueMol section; -1 = background
  uint32_t firstGeomID = 0xFFFFFFFFu;   // Embree geomID; sentinel = background
  Vec3 giReflectance{0.0f, 0.0f, 0.0f}; // mat.diffuse * pigment (GI composite)
  uint8_t giEligible = 0;               // 1 = pt1 gather-eligible first hit
  // First-hit fragment opacity (surface alpha) for the edge G-buffer; keeps
  // its opaque default when the ray escapes. Only consumed when strokeEdges
  // is enabled.
  float firstOpacity = 1.0f;
  // Coarse-AO debug: 1 = the FIRST hit's bilateral lookup was rejected and
  // gathered inline. Only meaningful with RenderOptions::aoResDebug.
  uint8_t aoPatched = 0;
  // First-hit Material::reflection under pt2 traced reflection (see
  // HitShade::reflectivity); 0 otherwise / on escape.
  float reflectivity = 0.0f;
  // First-hit GGX lobe alpha of the traced reflection (see
  // HitShade::reflAlpha); 0 = mirror / no glossy pass.
  float reflAlpha = 0.0f;
  // First-hit Fresnel F0 of the traced reflection (see HitShade::reflF0);
  // the (1,1,1) default is the bitwise-neutral POV value.
  Vec3 reflF0{1.0f, 1.0f, 1.0f};
  // First-hit anisotropy frame of the traced glossy lobe (see
  // HitShade::reflTangent / reflAspect); zero tangent / aspect 1 = isotropic.
  Vec3 reflTangent{0.0f, 0.0f, 0.0f};
  float reflAspect = 1.0f;
  // Clip-cut G-buffer (captured only when the scene clip planes are set AND
  // the stroke edge pass is on; all-zero otherwise). clipCut = 1 marks a
  // first hit on the INTERIOR (backface) of a surface whose front the near
  // plane clipped away -- the visual signature of a slab cut, confirmed by
  // an any-hit ray over [0, clipNear). For BACKGROUND pixels clipNearVz /
  // clipFarVz record the view-z of what the clip planes removed along the
  // ray (0 = nothing removed): the edge pass tests depth continuity against
  // these to tell a clip-cut boundary from a real silhouette.
  uint8_t clipCut = 0;
  float clipNearVz = 0.0f;
  float clipFarVz = 0.0f;
  // First-hit NPR hatch tone + hit flag (only meaningful with
  // RenderOptions::hatch.enable; the neutral defaults on escape keep the
  // background un-inked). Color is unaffected.
  float hatchTone = 1.0f;
  uint8_t hatchHit = 0;
  // First-hit hatch surface parameterization (HatchUvSource::Analytic);
  // hatchUvValid 0 = this pixel has none, so the ink falls back to screen.
  float hatchUv[2] = {0.0f, 0.0f};
  uint8_t hatchUvValid = 0;
};

// First-hit edge G-buffer of one primary ray, WITHOUT shading: what the
// adaptive-AA Phase-0 probe writes for every hi-res subpixel when the stroke
// edge pass is on. Field-for-field the values integratePixel captures at its
// first hit (the G-buffer is first-hit-only, so a single rtcIntersect1 suffices
// -- no transparency walk, no AO/shadow rays). Miss keeps the sentinels.
struct GBufProbe {
  Vec3 normal{0.0f, 0.0f, 0.0f};
  float viewZ = 0.0f;
  uint32_t objectId = 0xFFFFFFFFu;
  uint32_t materialId = 0xFFFFFFFFu;
  float surfAlpha = 1.0f;
  // Clip-cut captures, mirroring PixelResult (see there for semantics).
  uint8_t clipCut = 0;
  float clipNearVz = 0.0f;
  float clipFarVz = 0.0f;
};

// ---- view-clip helpers (Scene::clipNear/clipFar via ShadeContext) ----------

// Per-ray t range of the view-z clip interval: t = vz / dot(rd, camDir)
// (ortho: exactly vz). Returns {0, +inf} when clipping is off.
struct ClipT {
  float tnear = 0.0f;
  float tfar = std::numeric_limits<float>::infinity();
  bool on = false;
};
inline ClipT clipRangeT(const ShadeContext& sc, const Vec3& rd,
                        const Vec3& camDir) {
  ClipT c;
  const float inf = std::numeric_limits<float>::infinity();
  if (sc.clipNearZ <= -inf && sc.clipFarZ >= inf) return c;
  const float cosr = dot(rd, camDir);
  if (cosr <= 1.0e-6f) return c;  // degenerate/backward ray: leave unclipped
  c.on = true;
  if (sc.clipNearZ > 0.0f) c.tnear = sc.clipNearZ / cosr;
  if (sc.clipFarZ < inf) c.tfar = sc.clipFarZ / cosr;
  return c;
}

// True when the hit is a BACKFACE: the geometric normal points along the ray
// (mesh winding / analytic outward normals both satisfy this from inside).
inline bool backfaceHit(const RTCRayHit& rh, const Vec3& rd) {
  return rh.hit.Ng_x * rd.x + rh.hit.Ng_y * rd.y + rh.hit.Ng_z * rd.z > 0.0f;
}

// Any-hit over (eps, tMax): true when a clipped-away surface exists in front
// of the near plane along this ray -- confirms a backface first hit is a
// clip-cut interior rather than a legitimately visible open-mesh backface.
inline bool clipConfirmFront(RTCScene scene, const Vec3& org, const Vec3& rd,
                             float tMax, unsigned int mask = 0xFFFFFFFFu) {
  RTCRay r{};
  r.org_x = org.x;
  r.org_y = org.y;
  r.org_z = org.z;
  r.dir_x = rd.x;
  r.dir_y = rd.y;
  r.dir_z = rd.z;
  r.tnear = std::max(1.0e-4f, 1.0e-4f * tMax);
  r.tfar = tMax * (1.0f - 1.0e-4f);
  if (r.tnear >= r.tfar) return false;
  r.mask = mask;
  r.flags = 0;
  r.time = 0.0f;
  RTCOccludedArguments oargs;
  rtcInitOccludedArguments(&oargs);
  rtcOccluded1(scene, &r, &oargs);
  return r.tfar < 0.0f;  // any occluder found
}

// First hit in [t0, t1): its linear view-z, or 0 when none. For background
// pixels under clipping this reports what the clip planes removed along the
// ray (the edge pass's depth-continuity reference).
inline float clipProbeRange(RTCScene scene, const Vec3& org, const Vec3& rd,
                            const Vec3& camDir, float t0, float t1) {
  if (t0 >= t1) return 0.0f;
  RTCRayHit rh;
  rh.ray.org_x = org.x;
  rh.ray.org_y = org.y;
  rh.ray.org_z = org.z;
  rh.ray.dir_x = rd.x;
  rh.ray.dir_y = rd.y;
  rh.ray.dir_z = rd.z;
  rh.ray.tnear = t0;
  rh.ray.tfar = t1;
  rh.ray.mask = 0xFFFFFFFFu;
  rh.ray.flags = 0;
  rh.ray.time = 0.0f;
  rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  RTCIntersectArguments iargs;
  rtcInitIntersectArguments(&iargs);
  rtcIntersect1(scene, &rh, &iargs);
  if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID) return 0.0f;
  return rh.ray.tfar * dot(rd, camDir);
}

// The point on an edge line's center under a hit on its tube: Embree's curve
// parameter u along the segment (EdgeLine) or the Bezier arc (EdgeArc).
inline Vec3 edgeCenterAt(const ShadeContext& sc, GeomKind kind,
                         unsigned int pid, float u) {
  if (kind == GeomKind::EdgeArc) {
    const std::array<Vec3, 4>& q = sc.built.edgeArcCP[pid];
    const float v = 1.0f - u;
    return q[0] * (v * v * v) + q[1] * (3.0f * v * v * u) +
           q[2] * (3.0f * v * u * u) + q[3] * (u * u * u);
  }
  const Vec3& a = sc.built.edgeLineA[pid];
  const Vec3& b = sc.built.edgeLineB[pid];
  return a + (b - a) * u;
}

// Tangent (not normalized) of an edge line's centerline at parameter u.
inline Vec3 edgeTangentAt(const ShadeContext& sc, GeomKind kind,
                          unsigned int pid, float u) {
  if (kind == GeomKind::EdgeArc) {
    const std::array<Vec3, 4>& q = sc.built.edgeArcCP[pid];
    const float v = 1.0f - u;
    return (q[1] - q[0]) * (3.0f * v * v) + (q[2] - q[1]) * (6.0f * v * u) +
           (q[3] - q[2]) * (3.0f * u * u);
  }
  return sc.built.edgeLineB[pid] - sc.built.edgeLineA[pid];
}

// Section (transparency group) of a non-edge surface hit.
inline uint16_t surfaceGroupOf(const ShadeContext& sc, const RTCRayHit& rh) {
  const GeomRecord& rec = sc.built.records[rh.hit.geomID];
  const unsigned int pid = rh.hit.primID;
  switch (rec.kind) {
    case GeomKind::Mesh: return sc.mesh.groupForTri(pid);
    case GeomKind::Sphere: return sc.built.sphereGroup[pid];
    case GeomKind::CylinderCapped: return sc.built.cylCapGroup[pid];
    case GeomKind::Cylinder: return sc.built.cylGroup[pid];
    default: return 0;
  }
}

// Outline-mode edge line test for a primary hit: true when `rh` hit an
// Outline object-space edge line (Cylinder::objEdge / EdgeArc::kind ==
// kObjEdgeOutline) that has a surface behind it along the same ray, inside the
// clip range [.., tfar] and at or before the outline far depth
// (outlineFarSideHidden). Such a line is treated as absent and the ray goes on.
// The probe ignores every edge line (kNoEdgeRayMask).
inline bool outlineEdgeHidden(const ShadeContext& sc, const RTCRayHit& rh,
                              const Vec3& org, const Vec3& rd,
                              const Vec3& camDir, float tfar) {
  const GeomRecord& rec = sc.built.records[rh.hit.geomID];
  if (!isEdgeKind(rec.kind)) return false;
  const uint8_t kind = rec.kind == GeomKind::EdgeArc
                           ? sc.built.edgeArcKind[rh.hit.primID]
                           : sc.built.edgeLineKind[rh.hit.primID];
  if (kind != kObjEdgeOutline) return false;
  // Decide per point of the line's center (the contour point), not per pixel
  // of its width, as POV-Ray does: the probe runs from the center point under
  // the hit (Embree's curve parameter u) along the view ray. A pixel ray
  // through the line's side would otherwise see a surface behind where the
  // background shows through a gap narrower than the line, and thin the line
  // to a sliver there.
  const Vec3 C = edgeCenterAt(sc, rec.kind, rh.hit.primID, rh.hit.u);
  const float tC = dot(C - org, rd);
  if (tC >= tfar) return false;
  // Only a surface of the line's own section counts as behind it: the
  // silhouette of one renderer is its outline against everything that is not
  // itself, so another section behind (a ball-and-stick behind a tube) keeps
  // it, as in POV-Ray (per-section visibility) and the screen-space pass
  // (same-section self-occlusion only). Other sections are passed through.
  const uint16_t lineGroup = rec.kind == GeomKind::EdgeArc
                                 ? sc.built.edgeArcGroup[rh.hit.primID]
                                 : sc.built.edgeLineGroup[rh.hit.primID];
  RTCRayHit ph;
  ph.ray.org_x = C.x;
  ph.ray.org_y = C.y;
  ph.ray.org_z = C.z;
  ph.ray.dir_x = rd.x;
  ph.ray.dir_y = rd.y;
  ph.ray.dir_z = rd.z;
  ph.ray.tnear = 0.0f;
  ph.ray.tfar = tfar - tC;
  ph.ray.mask = kNoEdgeRayMask;
  ph.ray.flags = 0;
  ph.ray.time = 0.0f;
  RTCIntersectArguments iargs;
  rtcInitIntersectArguments(&iargs);
  for (int k = 0; k < 32; ++k) {
    ph.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    ph.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
    rtcIntersect1(sc.built.scene, &ph, &iargs);
    if (ph.hit.geomID == RTC_INVALID_GEOMETRY_ID ||
        ph.hit.geomID >= sc.built.records.size())
      return false;
    if (surfaceGroupOf(sc, ph) == lineGroup)
      return outlineFarSideHidden((tC + ph.ray.tfar) * dot(rd, camDir),
                                  sc.opt.objectSpaceEdges.outlineFarVz);
    ph.ray.tnear =
        std::nextafter(ph.ray.tfar, std::numeric_limits<float>::infinity());
    ph.ray.tfar = tfar - tC;
  }
  return false;
}

// Nearest primary hit in [rh.ray.tnear, rh.ray.tfar], skipping hidden outline
// edge lines (outlineEdgeHidden). `rh` must be initialized as for
// rtcIntersect1; on return it holds the accepted hit or a miss.
//
// The view clip planes cut an edge line by its center, not by its tube: a line
// whose center lies inside [clipNear, clipFar] is drawn at its full width
// even where its tube crosses a plane, and one whose center lies outside is
// dropped whole. Cutting the tube itself would leave slivers of a line that
// runs along the near plane (a ring of a sphere just behind it), and a line
// just in front of it would show the back half of its tube. So a primary walk
// that starts at the near plane also looks for edge tubes in front of it, and
// edge hits are filtered by their center's view-z.
inline bool edgeCenterClipped(const ShadeContext& sc, const RTCRayHit& rh,
                              const Vec3& org, const Vec3& camDir) {
  const GeomRecord& rec = sc.built.records[rh.hit.geomID];
  if (!isEdgeKind(rec.kind)) return false;
  if (sc.clipNearZ <= -std::numeric_limits<float>::infinity() &&
      sc.clipFarZ >= std::numeric_limits<float>::infinity())
    return false;
  const Vec3 C = edgeCenterAt(sc, rec.kind, rh.hit.primID, rh.hit.u);
  const float vz = dot(C - org, camDir);
  return vz < sc.clipNearZ || vz > sc.clipFarZ;
}

// A ray (org, rd) looks into a clip cut: its first surface behind the near
// plane is a backface and the near plane removed a surface in front of it --
// it sees the inside of a cut object (the far wall of a sliced surface, the
// inside of a cut ribbon). The same backface + removed-front test as the
// screen-space clip-cut G-buffer flag.
inline bool rayLooksIntoCut(const ShadeContext& sc, const Vec3& org,
                            const Vec3& rd, const ClipT& clip) {
  RTCRayHit ph;
  ph.ray.org_x = org.x;
  ph.ray.org_y = org.y;
  ph.ray.org_z = org.z;
  ph.ray.dir_x = rd.x;
  ph.ray.dir_y = rd.y;
  ph.ray.dir_z = rd.z;
  ph.ray.tnear = clip.tnear;
  ph.ray.tfar = clip.tfar;
  ph.ray.mask = kNoEdgeRayMask;
  ph.ray.flags = 0;
  ph.ray.time = 0.0f;
  ph.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  ph.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  RTCIntersectArguments iargs;
  rtcInitIntersectArguments(&iargs);
  rtcIntersect1(sc.built.scene, &ph, &iargs);
  if (ph.hit.geomID == RTC_INVALID_GEOMETRY_ID || !backfaceHit(ph, rd))
    return false;
  return clipConfirmFront(sc.built.scene, org, rd, clip.tnear, kNoEdgeRayMask);
}

// An edge line next to a clip cut: a view ray on either side of its
// centerline (half a radius off, across the line on screen) looks into a cut.
// The screen-space pass draws no line on a crack that touches a cut-interior
// pixel (a fold of the far wall seen through the opening, the outline of a
// cavity seen against it), so the line is dropped as a whole; a per-pixel
// test would keep the half lying over a surface. The side rays stay close to
// the line, as the screen-space test looks only at the pixels next to the
// crack: for a contour (raised a quarter radius off the surface) the inner ray
// is just inside the surface's outline and the outer one beyond it, so the
// outline of a surface the plane cuts only farther in is kept. The rays are
// shifted parallel to rd, off-axis only across the line, so their near/far
// clip distances stay those of the primary ray.
inline bool edgeNextToCut(const ShadeContext& sc, const RTCRayHit& rh,
                          const Vec3& org, const Vec3& rd,
                          const Vec3& camDir) {
  const GeomRecord& rec = sc.built.records[rh.hit.geomID];
  if (!isEdgeKind(rec.kind)) return false;
  const ClipT clip = clipRangeT(sc, rd, camDir);
  if (!clip.on || clip.tnear <= 0.0f) return false;
  const Vec3 C = edgeCenterAt(sc, rec.kind, rh.hit.primID, rh.hit.u);
  const Vec3 P = org + rd * rh.ray.tfar;
  const float r = length(P - C);
  const float tC = dot(C - org, rd);
  const Vec3 base = C - rd * tC;  // origin of the ray parallel to rd via C
  Vec3 side = cross(edgeTangentAt(sc, rec.kind, rh.hit.primID, rh.hit.u), rd);
  side = side - camDir * dot(side, camDir);
  const float sl = length(side);
  if (sl <= 0.0f || r <= 0.0f) return rayLooksIntoCut(sc, base, rd, clip);
  side = side * (0.5f * r / sl);
  return rayLooksIntoCut(sc, base + side, rd, clip) ||
         rayLooksIntoCut(sc, base - side, rd, clip);
}

inline void intersectPrimary(const ShadeContext& sc, RTCRayHit& rh,
                             const Vec3& org, const Vec3& rd,
                             const Vec3& camDir) {
  const float tnear0 = rh.ray.tnear;
  const float tfar = rh.ray.tfar;
  RTCIntersectArguments iargs;
  rtcInitIntersectArguments(&iargs);
  auto edgeDropped = [&](const RTCRayHit& r) {
    return edgeCenterClipped(sc, r, org, camDir) ||
           outlineEdgeHidden(sc, r, org, rd, camDir, tfar) ||
           edgeNextToCut(sc, r, org, rd, camDir);
  };
  auto skipTo = [&](RTCRayHit& r, float t, float tEnd) {
    r.ray.tnear = std::nextafter(t, std::numeric_limits<float>::infinity());
    r.ray.tfar = tEnd;
    r.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    r.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  };
  rtcIntersect1(sc.built.scene, &rh, &iargs);
  // Bounded: each skip advances past one edge line.
  for (int k = 0; k < 16; ++k) {
    if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID ||
        rh.hit.geomID >= sc.built.records.size())
      break;
    if (!edgeDropped(rh)) break;
    skipTo(rh, rh.ray.tfar, tfar);
    rtcIntersect1(sc.built.scene, &rh, &iargs);
  }
  // Edge tubes in front of the near plane whose center is behind it.
  const ClipT clip = clipRangeT(sc, rd, camDir);
  if (!clip.on || clip.tnear <= 0.0f ||
      std::fabs(tnear0 - clip.tnear) > 1.0e-4f * clip.tnear)
    return;  // not a walk from the near plane
  RTCRayHit eh = rh;
  eh.ray.tnear = 0.0f;
  eh.ray.tfar = clip.tnear;
  eh.ray.mask = kEdgeGeomMask;
  eh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  eh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  rtcIntersect1(sc.built.scene, &eh, &iargs);
  for (int k = 0; k < 16; ++k) {
    if (eh.hit.geomID == RTC_INVALID_GEOMETRY_ID ||
        eh.hit.geomID >= sc.built.records.size())
      return;
    if (!edgeDropped(eh)) {
      eh.ray.mask = rh.ray.mask;
      rh = eh;  // nearer than any hit at or behind the near plane
      return;
    }
    skipTo(eh, eh.ray.tfar, clip.tnear);
    rtcIntersect1(sc.built.scene, &eh, &iargs);
  }
}

// Trace one primary ray and fill the first-hit G-buffer. MIRRORS the G-buffer
// branch of shadeHit (hit_shader.hpp): the mesh path interpolates the slot-0
// smooth normal (face-forwarded via the geometric Ng, the silhouette-stable
// flip) and reads the slot-1 pigment alpha; the primitive path uses the
// analytic Ng and the per-kind color/material side-tables, including the
// edge_line2 axial opacity lerp. Locked against shadeHit by a parity test
// (tests/test_adaptive_aa.cpp); any change to shadeHit's G-buffer capture must
// be reflected here.
inline GBufProbe probeGBuffer(const ShadeContext& sc, const Vec3& org,
                              const Vec3& rd, const Vec3& camDir) {
  GBufProbe g;
  const ClipT clip = clipRangeT(sc, rd, camDir);
  // Slab cap: mirrors integratePixel's cap pixel.
  if (clip.on && clip.tnear > 0.0f) {
    const ClipCapHit cap = clipCapFind(sc, org, rd, clip.tnear);
    if (cap.found()) {
      g.normal = camDir * -1.0f;
      g.viewZ = clip.tnear * dot(rd, camDir);
      g.objectId = static_cast<uint32_t>(cap.group) << 2;
      g.materialId = 0u;
      g.surfAlpha = 1.0f;
      g.clipCut = 1;
      return g;
    }
  }
  RTCRayHit rh;
  rh.ray.org_x = org.x;
  rh.ray.org_y = org.y;
  rh.ray.org_z = org.z;
  rh.ray.dir_x = rd.x;
  rh.ray.dir_y = rd.y;
  rh.ray.dir_z = rd.z;
  rh.ray.tnear = clip.tnear;
  rh.ray.tfar = clip.tfar;
  rh.ray.mask = 0xFFFFFFFFu;
  rh.ray.flags = 0;
  rh.ray.time = 0.0f;
  rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  intersectPrimary(sc, rh, org, rd, camDir);
  if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID ||
      rh.hit.geomID >= sc.built.records.size()) {
    // Background: record what the clip planes removed along the ray (the
    // stroke edge pass's clip-cut discriminator; see PixelResult).
    if (clip.on) {
      // The margins must stay tiny (float-ulp scale): a cut surface nearly
      // PARALLEL to the clip plane has its removed part hugging the plane,
      // and a larger epsilon would swallow exactly the hit the edge pass
      // needs to recognize the cut boundary.
      if (clip.tnear > 0.0f)
        g.clipNearVz = clipProbeRange(sc.built.scene, org, rd, camDir,
                                      std::max(1.0e-4f, 1.0e-6f * clip.tnear),
                                      clip.tnear * (1.0f - 1.0e-6f));
      if (clip.tfar < std::numeric_limits<float>::infinity())
        g.clipFarVz = clipProbeRange(sc.built.scene, org, rd, camDir,
                                     clip.tfar * (1.0f + 1.0e-6f),
                                     std::numeric_limits<float>::infinity());
    }
    return g;  // background sentinels
  }
  if (clip.on && clip.tnear > 0.0f && backfaceHit(rh, rd) &&
      clipConfirmFront(sc.built.scene, org, rd, clip.tnear))
    g.clipCut = 1;

  g.viewZ = rh.ray.tfar * dot(rd, camDir);
  const GeomRecord& rec = sc.built.records[rh.hit.geomID];
  if (isEdgeKind(rec.kind)) {
    // Object-space edge line (mirrors shadeHit's edge branch).
    const bool arc = rec.kind == GeomKind::EdgeArc;
    const BuiltScene& b = sc.built;
    g.normal = faceForward(
        normalize(Vec3{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z}), rd);
    const int group = arc ? b.edgeArcGroup[rh.hit.primID]
                          : b.edgeLineGroup[rh.hit.primID];
    g.objectId = (static_cast<uint32_t>(group) << 2) | 2u;
    g.materialId = 0u;
    g.surfAlpha = arc ? b.edgeArcColor[rh.hit.primID].w
                      : b.edgeLineColor[rh.hit.primID].w;
    return g;
  }
  if (rec.kind == GeomKind::Mesh) {
    // Smooth shading normal (slot 0), face-forwarded via the GEOMETRIC Ng --
    // the same stable flip shadeHit uses (see the comment there).
    float nbuf[3] = {0, 0, 0};
    float cbuf[4] = {0, 0, 0, 1};
    rtcInterpolate0(rec.geom, rh.hit.primID, rh.hit.u, rh.hit.v,
                    RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 0, nbuf, 3);
    rtcInterpolate0(rec.geom, rh.hit.primID, rh.hit.u, rh.hit.v,
                    RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 1, cbuf, 4);
    const Vec3 Ng{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z};
    const Vec3 NgF = faceForward(Ng, rd);
    Vec3 N = normalize(Vec3{nbuf[0], nbuf[1], nbuf[2]});
    if (dot(N, NgF) < 0.0f) N = Vec3{-N.x, -N.y, -N.z};
    g.normal = N;
    const int group = sc.mesh.groupForTri(rh.hit.primID);
    g.objectId = (static_cast<uint32_t>(group) << 2) |
                 static_cast<uint32_t>(rec.kind);  // kindBits: Mesh == 0
    if (!sc.mesh.triMaterialId.empty()) {
      const std::size_t nt = sc.mesh.triMaterialId.size();
      g.materialId =
          static_cast<uint32_t>(sc.mesh.triMaterialId[rh.hit.primID % nt]);
    } else {
      g.materialId = 0u;
    }
    g.surfAlpha = cbuf[3];
  } else {
    const bool isSphere = (rec.kind == GeomKind::Sphere);
    const bool isCapped = (rec.kind == GeomKind::CylinderCapped);
    g.normal = faceForward(
        normalize(Vec3{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z}), rd);
    const BuiltScene& b = sc.built;
    const int group = isSphere ? b.sphereGroup[rh.hit.primID]
                      : isCapped ? b.cylCapGroup[rh.hit.primID]
                                 : b.cylGroup[rh.hit.primID];
    g.objectId = (static_cast<uint32_t>(group) << 2) |
                 static_cast<uint32_t>(rec.kind);  // Sphere=1,Cyl=2,CylCap=3
    if (isSphere)
      g.materialId = b.meshMatCount + b.sphereMatIndex[rh.hit.primID];
    else if (isCapped)
      g.materialId = b.meshMatCount + b.sphereMatCount + b.cylMatCount +
                     b.cylCapMatIndex[rh.hit.primID];
    else
      g.materialId =
          b.meshMatCount + b.sphereMatCount + b.cylMatIndex[rh.hit.primID];
    const Vec4& fc = isSphere ? b.sphereColor[rh.hit.primID]
                     : isCapped ? b.cylCapColor[rh.hit.primID]
                                : b.cylColor[rh.hit.primID];
    g.surfAlpha = fc.w;
    // edge_line2 gradient: opacity varies p0 -> p1 along the segment axis.
    if (!isSphere) {
      const float op1 = isCapped ? b.cylCapOpacity1[rh.hit.primID]
                                 : b.cylOpacity1[rh.hit.primID];
      if (op1 >= 0.0f) {
        float u = rh.hit.u;
        if (u < 0.0f) u = 0.0f;
        if (u > 1.0f) u = 1.0f;
        g.surfAlpha = fc.w * (1.0f - u) + op1 * u;
      }
    }
  }
  return g;
}

// The pixel of a slab cap (clipCapFind): an opaque surface at the near
// plane, so nothing else along the ray is traced. It is the first hit of the
// G-buffer, marked as a clip cut so the stroke edge pass draws no line along
// the cut; it seeds no GI (firstGeomID stays the background sentinel).
inline PixelResult clipCapPixel(const ShadeContext& sc, const ClipCapHit& cap,
                                const Vec3& org, const Vec3& rd,
                                const Vec3& camDir, float t, uint32_t px,
                                uint32_t py) {
  const int group = cap.group;
  const Vec3 P = org + rd * t;
  const HitShade hs = shadeClipCap(sc, cap, P, rd, camDir, px, py);
  PixelResult r;
  r.r = hs.color.x;
  r.g = hs.color.y;
  r.b = hs.color.z;
  r.a = 1.0f;
  r.depth = t;
  r.objectId = hs.objectId;
  r.materialId = hs.materialId;
  r.worldNormal = hs.normal;
  r.viewZ = t * dot(rd, camDir);
  r.albedo = hs.albedo;
  r.bentNormal = hs.bentNormal;
  r.worldPos = P;
  r.firstGroup = group;
  r.firstOpacity = 1.0f;
  r.clipCut = sc.opt.strokeEdges.enable ? 1 : 0;
  r.hatchTone = hs.hatchTone;
  r.hatchHit = 1;
  return r;
}

// Integrate one primary ray (origin `org`, direction `rd`) through the scene,
// compositing transparency. (px, py) is the hi-res pixel for deterministic
// secondary-ray sampling; `camDir` is the camera forward axis (normalized) used
// to convert ray-tfar to linear view-z for the edge G-buffer; `cappedRays`
// counts rays that exhaust the transparent-layer ceiling.
inline PixelResult integratePixel(const ShadeContext& sc, const Vec3& org,
                                  const Vec3& rd, uint32_t px, uint32_t py,
                                  const Vec3& camDir,
                                  std::atomic<long long>& cappedRays) {
  RTCScene rscene = sc.built.scene;
  const RenderOptions& opt = sc.opt;
  const Vec3& bg = sc.bg;

  // Fragment alpha (intrinsic per-color opacity): front-to-back "over", every
  // surface composited (no dedup) -- POV native transmit -- over the nearest
  // opaque floor / background. Reduces to opaque (unchanged) when nothing is
  // transparent along the ray.
  Vec3 Cf{0.0f, 0.0f, 0.0f};  // over (fragment) premultiplied color
  float Af = 0.0f;            // over accumulated coverage
  float nearDepth = 0.0f;
  // Edge G-buffer for the FIRST (nearest) hit. Initialized to the background
  // sentinel; overwritten at the first shadeHit, untouched if the ray escapes.
  uint32_t firstObjectId = 0xFFFFFFFFu;
  uint32_t firstMaterialId = 0xFFFFFFFFu;
  Vec3 firstNormal{0.0f, 0.0f, 0.0f};
  float firstViewZ = 0.0f;
  Vec3 firstAlbedo{0.0f, 0.0f, 0.0f};
  Vec3 firstBent{0.0f, 0.0f, 0.0f};
  float firstContact = 1.0f;
  float firstShape = 1.0f;
  float firstAvgHit = 0.0f;
  Vec3 firstWorldPos{0.0f, 0.0f, 0.0f};
  int firstGroup = -1;
  uint32_t firstGeomID = 0xFFFFFFFFu;
  Vec3 firstGiReflectance{0.0f, 0.0f, 0.0f};
  uint8_t firstGiEligible = 0;
  float firstOpacity = 1.0f;
  uint8_t firstAoPatched = 0;
  float firstReflectivity = 0.0f;
  float firstReflAlpha = 0.0f;
  Vec3 firstReflF0{1.0f, 1.0f, 1.0f};
  Vec3 firstReflTangent{0.0f, 0.0f, 0.0f};
  float firstReflAspect = 1.0f;
  uint8_t firstClipCut = 0;
  float clipNearVzOut = 0.0f;
  float clipFarVzOut = 0.0f;
  float firstHatchTone = 1.0f;
  uint8_t firstHatchHit = 0;
  float firstHatchUv[2] = {0.0f, 0.0f};
  uint8_t firstHatchUvValid = 0;
  Vec3 base = bg;
  float baseCov = opt.transparentBackground ? 0.0f : 1.0f;

  // View clipping (Scene::clipNear/clipFar): the whole transparency walk is
  // clamped to the clip t range, so geometry outside the slab is never
  // composited. Off (the default) leaves the walk byte-identical.
  const ClipT clip = clipRangeT(sc, rd, camDir);

  // Slab cap: the near plane cuts a capped solid here, so the cap is the
  // nearest surface the ray can have.
  if (clip.on && clip.tnear > 0.0f) {
    const ClipCapHit cap = clipCapFind(sc, org, rd, clip.tnear);
    if (cap.found())
      return clipCapPixel(sc, cap, org, rd, camDir, clip.tnear, px, py);
  }

  const float kOpaque = 1.0f - 1e-4f;  // opacity at/above this == opaque
  float tnear = clip.tnear;
  const int maxIters = opt.transparency ? (opt.maxTransparentLayers + 1) : 1;

  for (int iter = 0; iter < maxIters; ++iter) {
    RTCRayHit rh;
    rh.ray.org_x = org.x;
    rh.ray.org_y = org.y;
    rh.ray.org_z = org.z;
    rh.ray.dir_x = rd.x;
    rh.ray.dir_y = rd.y;
    rh.ray.dir_z = rd.z;
    rh.ray.tnear = tnear;
    rh.ray.tfar = clip.tfar;
    rh.ray.mask = 0xFFFFFFFFu;
    rh.ray.flags = 0;
    rh.ray.time = 0.0f;
    rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;

    intersectPrimary(sc, rh, org, rd, camDir);

    if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID ||
        rh.hit.geomID >= sc.built.records.size()) {
      break;  // ray escaped: base stays the background
    }
    const HitShade hs = shadeHit(sc, rh, rd, org, px, py);

    // Capture the edge G-buffer from the FIRST (nearest) hit, before any
    // opaque/transparent compositing decision, so edges draw against the
    // frontmost visible surface. nearDepth doubles as the first-hit guard
    // (it is 0 only before the first hit, see PixelResult sentinel rules).
    if (nearDepth == 0.0f) {
      nearDepth = rh.ray.tfar;
      firstNormal = hs.normal;        // face-forwarded toward the viewer
      firstObjectId = hs.objectId;
      firstMaterialId = hs.materialId;
      // Linear view-z = tfar * dot(rd, camDir): identity under ortho,
      // slant-corrected under perspective (Mol* getViewZ analogue).
      firstViewZ = rh.ray.tfar * dot(rd, camDir);
      firstAlbedo = hs.albedo;
      firstBent = hs.bentNormal;
      firstContact = hs.contactAo;
      firstShape = hs.shapeAo;
      firstAvgHit = hs.avgHitDist;
      // Surface-irradiance-cache seed: the world-space first hit plus the
      // hit's component (group) and Embree geometry id. geomID lets the cache
      // restrict placement to mesh hits (GI gate); the position seeds the voxel.
      firstWorldPos = Vec3{org.x + rd.x * rh.ray.tfar, org.y + rd.y * rh.ray.tfar,
                           org.z + rd.z * rh.ray.tfar};
      firstGroup = hs.group;
      firstGeomID = rh.hit.geomID;
      firstGiReflectance = hs.giReflectance;
      firstGiEligible = hs.giEligible;
      firstOpacity = hs.opacity;
      firstAoPatched = hs.aoPatched;
      firstHatchTone = hs.hatchTone;
      firstHatchHit = 1;
      firstHatchUv[0] = hs.hatchUv[0];
      firstHatchUv[1] = hs.hatchUv[1];
      firstHatchUvValid = hs.hatchUvValid;
      firstReflectivity = hs.reflectivity;
      firstReflAlpha = hs.reflAlpha;
      firstReflF0 = hs.reflF0;
      firstReflTangent = hs.reflTangent;
      firstReflAspect = hs.reflAspect;
      // Clip-cut interior: a backface first hit whose clipped-away front is
      // confirmed by an any-hit ray over [0, clipNear) (edge G-buffer only).
      if (clip.on && clip.tnear > 0.0f && opt.strokeEdges.enable &&
          backfaceHit(rh, rd) &&
          clipConfirmFront(rscene, org, rd, clip.tnear))
        firstClipCut = 1;
    }

    if (!opt.transparency || hs.opacity >= kOpaque) {
      base = hs.color;  // nearest opaque surface = the floor
      baseCov = 1.0f;
      break;
    }

    // over: every fragment composited front-to-back (no dedup)
    const float w = (1.0f - Af) * hs.opacity;
    Cf.x += w * hs.color.x;
    Cf.y += w * hs.color.y;
    Cf.z += w * hs.color.z;
    Af += w;
    if (Af >= kOpaque) break;  // fully saturated
    // Advance just past this surface to find the next one. The step is a
    // self-intersection epsilon: it must clear only floating-point jitter,
    // never a distinct surface sitting just behind this one. A hardcoded
    // step is wrong because the hit-point precision degrades with scale --
    // the camera is ~200 units from the molecule, so the hit coordinates
    // carry an absolute error ~ t * 2^-23. Use a scale-adaptive epsilon, as
    // OSPRay does (modules/cpu/common/DifferentialGeometry.ih, calcEpsilon):
    // max(|hit point|, |dir| * t) scaled by a small float-ULP factor. This
    // adapts to any camera distance / scene scale with no magic constant.
    const Vec3 hitP{org.x + rd.x * rh.ray.tfar, org.y + rd.y * rh.ray.tfar,
                    org.z + rd.z * rh.ray.tfar};
    const float dirMax = std::fmax(
        std::fabs(rd.x), std::fmax(std::fabs(rd.y), std::fabs(rd.z)));
    const float epsScale =
        std::fmax(std::fmax(std::fabs(hitP.x), std::fabs(hitP.y)),
                  std::fmax(std::fabs(hitP.z), dirMax * rh.ray.tfar));
    constexpr float kUlpEps = 0x1.0fp-21f;  // ~5.05e-7 (~4 ULP), OSPRay ulpEpsilon
    tnear = rh.ray.tfar + epsScale * kUlpEps;
    // Reaching the final allowed iteration after compositing a transparent
    // layer means more surfaces may lie behind that we will not trace:
    // record the truncation for the post-loop warning.
    if (iter == maxIters - 1)
      cappedRays.fetch_add(1, std::memory_order_relaxed);
  }

  // Background pixel under clipping: record what the clip planes removed
  // along the ray -- the stroke edge pass's clip-cut discriminator (edge
  // G-buffer only; matches probeGBuffer's miss capture).
  if (clip.on && opt.strokeEdges.enable && nearDepth == 0.0f) {
    // Tiny (float-ulp scale) margins: see probeGBuffer's miss capture.
    if (clip.tnear > 0.0f)
      clipNearVzOut = clipProbeRange(rscene, org, rd, camDir,
                                     std::max(1.0e-4f, 1.0e-6f * clip.tnear),
                                     clip.tnear * (1.0f - 1.0e-6f));
    if (clip.tfar < std::numeric_limits<float>::infinity())
      clipFarVzOut = clipProbeRange(rscene, org, rd, camDir,
                                    clip.tfar * (1.0f + 1.0e-6f),
                                    std::numeric_limits<float>::infinity());
  }

  // Fragments over the opaque floor. The base (floor / background) contributes
  // COLOR only where it is covered (baseCov), so an opaque background
  // (default) leaves opaque scenes byte-unchanged, while a transparent
  // background (baseCov 0) yields a premultiplied result with alpha =
  // accumulated coverage.
  const float floorW = (1.0f - Af) * baseCov;
  float outA = Af + floorW;
  outA = std::fmin(1.0f, std::fmax(0.0f, outA));

  return PixelResult{Cf.x + floorW * base.x,
                     Cf.y + floorW * base.y,
                     Cf.z + floorW * base.z,
                     outA,
                     nearDepth,
                     firstObjectId,
                     firstMaterialId,
                     firstNormal,
                     firstViewZ,
                     firstAlbedo,
                     firstBent,
                     firstContact,
                     firstShape,
                     firstAvgHit,
                     firstWorldPos,
                     firstGroup,
                     firstGeomID,
                     firstGiReflectance,
                     firstGiEligible,
                     firstOpacity,
                     firstAoPatched,
                     firstReflectivity,
                     firstReflAlpha,
                     firstReflF0,
                     firstReflTangent,
                     firstReflAspect,
                     firstClipCut,
                     clipNearVzOut,
                     clipFarVzOut,
                     firstHatchTone,
                     firstHatchHit,
                     {firstHatchUv[0], firstHatchUv[1]},
                     firstHatchUvValid};
}

}  // namespace detail
}  // namespace umbreon
