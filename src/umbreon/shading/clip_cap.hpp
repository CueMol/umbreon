// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Slab cap (Scene::clipCapMesh / Scene::groupClipCap): where the near clip
// plane cuts a capped closed solid, the primary ray sees a flat cap at the
// plane instead of the inside of the surface.
//
// The cap is found per ray by parity: the crossings of the ray with each
// group's solid behind the near plane are counted, and an odd count means the
// ray enters the slab inside that solid. This is the same test as the stencil
// count of the interactive GL view, so the two draw the same cap shape.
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

// The group whose capped solid contains the point where the ray (org, rd)
// crosses the near plane (ray parameter tNear), or -1 for none. When the
// solids of several groups contain it, the highest group id wins.
inline int clipCapGroup(const ShadeContext& sc, const Vec3& org,
                        const Vec3& rd, float tNear) {
  if (sc.clipCap == nullptr || sc.built.capScene == nullptr || !(tNear > 0.0f))
    return -1;
  // A ray crosses the solids of a few groups at most: a small linear table.
  constexpr int kMaxGroups = 16;
  uint16_t gid[kMaxGroups];
  uint8_t odd[kMaxGroups];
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
      odd[n] = 0;
      ++n;
    }
    if (i < n) odd[i] ^= 1u;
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
  int best = -1;
  for (int i = 0; i < n; ++i)
    if (odd[i] && int(gid[i]) > best) best = gid[i];
  return best;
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
inline HitShade shadeClipCap(const ShadeContext& c, int group, const Vec3& P,
                             const Vec3& rd, const Vec3& camDir, uint32_t px,
                             uint32_t py) {
  const ClipCapStyle& st = (*c.clipCap)[static_cast<std::size_t>(group)];
  HitShade hs;
  const Vec3 C = st.mode == ClipCapMode::Grid
                     ? clipCapGridColor(st.grid, P)
                     : Vec3{st.color.x, st.color.y, st.color.z};
  const Vec3 N = camDir * -1.0f;
  const Vec3 V = normalize(rd * -1.0f);
  const Material& mat = st.material;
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
