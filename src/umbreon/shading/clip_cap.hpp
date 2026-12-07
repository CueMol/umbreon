// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Slab cap (Scene::clipCapMesh / Scene::groupClipCap): where the near clip
// plane cuts a capped closed solid, the primary ray sees a flat cap at the
// plane instead of the inside of the surface.
//
// The cap is found per ray by counting the crossings of the ray with each
// group's solid behind the near plane: by parity (an odd count means the ray
// enters the slab inside that solid) or, for a group with
// ClipCapStyle::winding, by the winding sum (not 0 means inside). These are
// the same tests as the stencil counts of the interactive GL view, so the two
// draw the same cap shape.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <embree4/rtcore.h>

#include "shading/hit_shader.hpp"
#include "scene.hpp"

namespace umbreon {
namespace detail {

// The groups whose capped solid contains the point where the ray (org, rd)
// crosses the near plane (ray parameter tNear): `front` among the groups
// whose cap lies in front of the sphere and cylinder caps, `back` among those
// with ClipCapStyle::meshBehind; -1 for none. When the solids of several
// groups contain it, the highest group id wins.
struct ClipCapGroups {
  int front = -1;
  int back = -1;
};
inline ClipCapGroups clipCapGroups(const ShadeContext& sc, const Vec3& org,
                                   const Vec3& rd, float tNear) {
  ClipCapGroups out;
  if (sc.clipCap == nullptr || sc.built.capScene == nullptr || !(tNear > 0.0f))
    return out;
  // A ray crosses the solids of a few groups at most: a small linear table.
  constexpr int kMaxGroups = 16;
  uint16_t gid[kMaxGroups];
  int cnt[kMaxGroups];  // parity (0 / 1) or winding sum, per the group's style
  int n = 0;

  RTCRayHit rh;
  rh.ray.org_x = org.x;
  rh.ray.org_y = org.y;
  rh.ray.org_z = org.z;
  rh.ray.dir_x = rd.x;
  rh.ray.dir_y = rd.y;
  rh.ray.dir_z = rd.z;
  rh.ray.tnear = tNear;
  rh.ray.mask = 0xFFFFFFFFu;
  rh.ray.flags = 0;
  rh.ray.time = 0.0f;
  RTCIntersectArguments iargs;
  rtcInitIntersectArguments(&iargs);
  const float dirMax =
      std::fmax(std::fabs(rd.x), std::fmax(std::fabs(rd.y), std::fabs(rd.z)));
  constexpr int kMaxCrossings = 4096;
  for (int k = 0; k < kMaxCrossings; ++k) {
    rh.ray.tfar = std::numeric_limits<float>::infinity();
    rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
    rtcIntersect1(sc.built.capScene, &rh, &iargs);
    if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID) break;
    const float t = rh.ray.tfar;
    const uint16_t g = sc.built.capTriGroup[rh.hit.primID];
    int i = 0;
    while (i < n && gid[i] != g) ++i;
    if (i == n && n < kMaxGroups) {
      gid[n] = g;
      cnt[n] = 0;
      ++n;
    }
    if (i < n) {
      if ((*sc.clipCap)[g].winding)
        cnt[i] += (rh.hit.Ng_x * rd.x + rh.hit.Ng_y * rd.y + rh.hit.Ng_z * rd.z < 0.0f) ? 1 : -1;
      else
        cnt[i] ^= 1;
    }
    // Step past this crossing by the scale-adaptive self-intersection epsilon
    // of the transparency walk: the neighbor of a shared edge or vertex, hit
    // at nearly the same t, is the same crossing and must not count twice.
    const Vec3 P = org + rd * t;
    const float epsScale =
        std::fmax(std::fmax(std::fabs(P.x), std::fabs(P.y)),
                  std::fmax(std::fabs(P.z), dirMax * t));
    constexpr float kUlpEps = 0x1.0fp-21f;
    rh.ray.tnear = t + epsScale * kUlpEps;
  }
  // (the sign of a winding sum depends on the facing convention; only "not 0"
  // matters)
  for (int i = 0; i < n; ++i) {
    if (cnt[i] == 0) continue;
    const bool behind = (*sc.clipCap)[gid[i]].meshBehind;
    int& best = behind ? out.back : out.front;
    if (int(gid[i]) > best) best = gid[i];
  }
  return out;
}

// The slab cap a primary ray sees, if any: the cap of a group's solid
// (prim < 0) or of one sphere / cylinder (prim = index into
// BuiltScene::capPrims.prims).
struct ClipCapHit {
  int group = -1;
  int prim = -1;
  bool found() const { return group >= 0; }
};

// The sphere or cylinder cap at P (on the near plane), or -1: the sphere with
// the least power distance |P - c|^2 - r^2 among those containing P, else
// the cylinder with the least (distance from the axis)^2 - r^2 among those
// containing P between its flat ends.
inline int clipCapPrimAt(const BuiltScene::CapPrimIndex& ix, const Vec3& P) {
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

// The cap the ray (org, rd) sees where it crosses the near plane (tNear), in
// the order of Scene::groupClipCap: a solid in front, a sphere, a cylinder,
// a solid behind.
inline ClipCapHit clipCapFind(const ShadeContext& sc, const Vec3& org,
                              const Vec3& rd, float tNear) {
  ClipCapHit h;
  if (sc.clipCap == nullptr || !(tNear > 0.0f)) return h;
  const ClipCapGroups g = clipCapGroups(sc, org, rd, tNear);
  if (g.front >= 0) {
    h.group = g.front;
    return h;
  }
  const int p = clipCapPrimAt(sc.built.capPrims, org + rd * tNear);
  if (p >= 0) {
    h.group = sc.built.capPrims.prims[std::size_t(p)].group;
    h.prim = p;
    return h;
  }
  h.group = g.back;
  return h;
}

// Color of the cap grid at P (bilinear; outside the grid, the nearest edge).
inline Vec3 clipCapGridColor(const ClipCapGrid& g, const Vec3& P) {
  if (g.nu < 1 || g.nv < 1 ||
      g.colors.size() < static_cast<std::size_t>(g.nu) * g.nv)
    return Vec3{1.0f, 1.0f, 1.0f};
  const Vec3 d = P - g.origin;
  const float uu = dot(g.du, g.du), vv = dot(g.dv, g.dv);
  float fu = uu > 0.0f ? dot(d, g.du) / uu : 0.0f;
  float fv = vv > 0.0f ? dot(d, g.dv) / vv : 0.0f;
  fu = std::fmin(std::fmax(fu, 0.0f), float(g.nu - 1));
  fv = std::fmin(std::fmax(fv, 0.0f), float(g.nv - 1));
  const int i0 = std::min(int(fu), std::max(g.nu - 2, 0));
  const int j0 = std::min(int(fv), std::max(g.nv - 2, 0));
  const int i1 = std::min(i0 + 1, g.nu - 1);
  const int j1 = std::min(j0 + 1, g.nv - 1);
  const float a = fu - float(i0), b = fv - float(j0);
  auto at = [&](int i, int j) {
    const Vec4& c = g.colors[static_cast<std::size_t>(j) * g.nu + i];
    return Vec3{c.x, c.y, c.z};
  };
  const Vec3 c0 = at(i0, j0) * (1.0f - a) + at(i1, j0) * a;
  const Vec3 c1 = at(i0, j1) * (1.0f - a) + at(i1, j1) * a;
  return c0 * (1.0f - b) + c1 * b;
}

// Shade the cap of `group` at P: a plane facing the camera, lit by the lights
// and the ambient term. Its shadow and AO rays would all leave toward the
// camera side of the plane, where the geometry the plane removed is ignored,
// so they are not traced (no shadow, open AO). It is not GI-eligible: the GI
// gather would trace the same rays.
// A sphere or cylinder cap is shaded the same way, in its own color and
// material.
inline HitShade shadeClipCap(const ShadeContext& c, const ClipCapHit& hit,
                             const Vec3& P, const Vec3& rd, const Vec3& camDir,
                             uint32_t px, uint32_t py) {
  const int group = hit.group;
  const ClipCapStyle& st = (*c.clipCap)[static_cast<std::size_t>(group)];
  const BuiltScene::CapPrim* cp =
      hit.prim >= 0 ? &c.built.capPrims.prims[std::size_t(hit.prim)] : nullptr;
  HitShade hs;
  const Vec3 C = cp != nullptr                    ? cp->color
                 : st.mode == ClipCapMode::Grid ? clipCapGridColor(st.grid, P)
                                                : Vec3{st.color.x, st.color.y,
                                                       st.color.z};
  const Vec3 N = camDir * -1.0f;
  const Vec3 V = normalize(rd * -1.0f);
  const Material& mat = cp != nullptr ? cp->material : st.material;
  Vec3 ambLight = c.ambLight;
  // Under GI the ambient term of a surface is replaced by the gathered
  // indirect light. The cap's gather would see the open environment only
  // (every ray leaves toward the camera side), so its irradiance is that of
  // an unoccluded hemisphere around N, added in closed form below.
  const bool giOpen = c.opt.gi && !mat.toonLike();
  if (c.opt.gi && mat.toonLike()) ambLight = Vec3{1.0f, 1.0f, 1.0f};
  if (giOpen) ambLight = Vec3{0.0f, 0.0f, 0.0f};
  ToneAccum toneAcc;
  toneAcc.wrap = c.opt.hatch.enable ? c.opt.hatch.tone.wrap : 0.0f;
  hs.color = shadeLocal(mat, C, N, V, c.lights, ambLight, c.bg,
                        c.opt.specularScale, Vec3{1.0f, 1.0f, 1.0f}, 1.0f, P,
                        N, 0.0f, c.built.scene, /*shadowsOn=*/false, 0, px, py,
                        /*traceReflection=*/false, nullptr,
                        c.opt.hatch.enable ? &toneAcc : nullptr);
  if (giOpen) {
    // The gather's environment radiance (sky / ground blend by the up axis,
    // see environmentRadiance) averaged over the cosine-weighted hemisphere
    // around N: the mean of dot(wi, up) there is 2/3 dot(N, up).
    const Vec3 sky{c.opt.pt1SkyRadiance[0], c.opt.pt1SkyRadiance[1],
                   c.opt.pt1SkyRadiance[2]};
    const Vec3 ground = c.opt.pt1SkyMode == 1
                            ? Vec3{c.opt.aoGroundColor[0],
                                   c.opt.aoGroundColor[1],
                                   c.opt.aoGroundColor[2]}
                            : sky;
    const float w = 0.5f * (1.0f + (2.0f / 3.0f) * dot(N, c.aoUp));
    const float k = c.opt.giIntensity * c.opt.giEnvIntensity *
                    mat.diffuseWeight();
    hs.color.x += k * C.x * c.ambLight.x * (ground.x + (sky.x - ground.x) * w);
    hs.color.y += k * C.y * c.ambLight.y * (ground.y + (sky.y - ground.y) * w);
    hs.color.z += k * C.z * c.ambLight.z * (ground.z + (sky.z - ground.z) * w);
  }
  hs.opacity = 1.0f;
  hs.group = group;
  hs.normal = N;
  hs.objectId = static_cast<uint32_t>(group) << 2;  // kind bits: Mesh == 0
  hs.materialId = 0u;
  hs.albedo = C;
  hs.bentNormal = N;
  if (c.opt.hatch.enable) {
    const ToneRecipe& tr = c.opt.hatch.tone;
    float t = tr.ambient + tr.diffuseWeight * toneAcc.diffuse;
    t *= hatchRimFactor(tr, N, V, t);
    if (tr.specularCut > 0.0f && toneAcc.specular > tr.specularCut) t = 1.0f;
    hs.hatchTone = t;
  }
  return hs;
}

}  // namespace detail
}  // namespace umbreon
