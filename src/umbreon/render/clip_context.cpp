// Clip planes of transparency groups: context construction and the Embree
// filter (see clip_context.hpp).
#include "render/clip_context.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace umbreon {
namespace detail {

namespace {

// Intersection and occlusion filter of a geometry with clipped primitives.
// Stateless: it only decides whether this hit exists, so the repeated calls
// Embree may make for one hit (spatial splits) are harmless.
void clipFilter(const RTCFilterFunctionNArguments* a) {
  if (!a->valid[0]) return;
  const auto* gc = static_cast<const ClipContext::GeomClip*>(a->geometryUserPtr);
  const unsigned int prim = RTCHitN_primID(a->hit, 1, 0);
  const uint16_t group =
      gc->groups.empty() ? uint16_t(0) : gc->groups[prim % gc->groups.size()];
  const int ip = gc->ctx->planeOfGroup(group);
  if (ip < 0) return;
  const ClipContext::Plane& pl = gc->ctx->planes[static_cast<std::size_t>(ip)];
  // Inside a filter the ray's tfar is the distance of the candidate hit.
  const float ox = RTCRayN_org_x(a->ray, 1, 0);
  const float oy = RTCRayN_org_y(a->ray, 1, 0);
  const float oz = RTCRayN_org_z(a->ray, 1, 0);
  const float dx = RTCRayN_dir_x(a->ray, 1, 0);
  const float dy = RTCRayN_dir_y(a->ray, 1, 0);
  const float dz = RTCRayN_dir_z(a->ray, 1, 0);
  const float t = RTCRayN_tfar(a->ray, 1, 0);
  const float s = pl.n.x * (ox + dx * t) + pl.n.y * (oy + dy * t) +
                  pl.n.z * (oz + dz * t) + pl.d;
  if (s < 0.0f) {
    a->valid[0] = 0;
    return;
  }
  if (gc->rejectBack) {
    const float ng = RTCHitN_Ng_x(a->hit, 1, 0) * dx +
                     RTCHitN_Ng_y(a->hit, 1, 0) * dy +
                     RTCHitN_Ng_z(a->hit, 1, 0) * dz;
    if (ng > 0.0f) a->valid[0] = 0;
  }
}

}  // namespace

// ---- caps -------------------------------------------------------------------

namespace {

// Color of the cap grid at P (bilinear; outside the grid, the nearest edge).
Vec3 gridColor(const ClipCapGrid& g, const Vec3& P) {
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

// True when the point at ray parameter t0 of (org, rd) is inside the solid
// of `group`: its crossings behind the point are counted in the count scene,
// by parity or (winding) by the sum of the facings. The same count as the
// slab cap makes behind the near plane (shading/clip_cap.hpp).
bool insideSolid(const ClipContext& ctx, uint16_t group, bool winding,
                 const float org[3], const float rd[3], float t0) {
  RTCRayHit rh;
  rh.ray.org_x = org[0];
  rh.ray.org_y = org[1];
  rh.ray.org_z = org[2];
  rh.ray.dir_x = rd[0];
  rh.ray.dir_y = rd[1];
  rh.ray.dir_z = rd[2];
  rh.ray.tnear = t0;
  rh.ray.mask = 0xFFFFFFFFu;
  rh.ray.flags = 0;
  rh.ray.time = 0.0f;
  const float dirMax = std::fmax(std::fabs(rd[0]),
                                 std::fmax(std::fabs(rd[1]), std::fabs(rd[2])));
  int cnt = 0;
  constexpr int kMaxCrossings = 4096;
  for (int k = 0; k < kMaxCrossings; ++k) {
    rh.ray.tfar = std::numeric_limits<float>::infinity();
    rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
    rtcIntersect1(ctx.capSolidScene, &rh, nullptr);
    if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID) break;
    const float t = rh.ray.tfar;
    if (ctx.capSolidTriGroup[rh.hit.primID] == group) {
      if (winding)
        cnt += (rh.hit.Ng_x * rd[0] + rh.hit.Ng_y * rd[1] + rh.hit.Ng_z * rd[2] <
                0.0f)
                   ? 1
                   : -1;
      else
        cnt ^= 1;
    }
    // Step past this crossing by the scale-adaptive epsilon of the slab cap
    // count: the neighbor of a shared edge, hit at nearly the same t, is the
    // same crossing.
    const float px = org[0] + rd[0] * t, py = org[1] + rd[1] * t,
                pz = org[2] + rd[2] * t;
    const float epsScale =
        std::fmax(std::fmax(std::fabs(px), std::fabs(py)),
                  std::fmax(std::fabs(pz), dirMax * t));
    constexpr float kUlpEps = 0x1.0fp-21f;
    rh.ray.tnear = t + epsScale * kUlpEps;
  }
  return cnt != 0;
}

// The cap entry (sphere-table primID) the ray hits on cap `ic`, with the
// ray parameter of the plane point; -1 for none.
int capEntryAt(const ClipContext& ctx, unsigned int ic, const float org[3],
               const float rd[3], float tnear, float tfar, float& tOut) {
  const ClipContext::Cap& cap = ctx.caps[ic];
  const Vec3& n = cap.normal;
  const float denom = n.x * rd[0] + n.y * rd[1] + n.z * rd[2];
  if (std::fabs(denom) < 1.0e-12f) return -1;
  const float t =
      -(n.x * org[0] + n.y * org[1] + n.z * org[2] + cap.d) / denom;
  if (!(t > tnear) || !(t < tfar)) return -1;
  const Vec3 P{org[0] + rd[0] * t, org[1] + rd[1] * t, org[2] + rd[2] * t};
  bool counted = false, inside = false;
  auto inSolid = [&]() {
    if (!counted) {
      counted = true;
      inside = insideSolid(ctx, cap.group, cap.style.winding, org, rd, t);
    }
    return inside;
  };
  int entry = -1;
  if (cap.solid && !cap.style.meshBehind && inSolid()) {
    entry = int(cap.solidEntry);
  } else {
    const int p = clipCapPrimAt(cap.prims, P);
    if (p >= 0)
      entry = int(cap.primEntry0) + p;
    else if (cap.solid && cap.style.meshBehind && inSolid())
      entry = int(cap.solidEntry);
  }
  if (entry >= 0) tOut = t;
  return entry;
}

void capBounds(const RTCBoundsFunctionArguments* a) {
  const auto* ctx = static_cast<const ClipContext*>(a->geometryUserPtr);
  const ClipContext::Cap& cap = ctx->caps[a->primID];
  a->bounds_o->lower_x = cap.lo[0];
  a->bounds_o->lower_y = cap.lo[1];
  a->bounds_o->lower_z = cap.lo[2];
  a->bounds_o->upper_x = cap.hi[0];
  a->bounds_o->upper_y = cap.hi[1];
  a->bounds_o->upper_z = cap.hi[2];
}

void capIntersect(const RTCIntersectFunctionNArguments* a) {
  if (!a->valid[0]) return;
  const auto* ctx = static_cast<const ClipContext*>(a->geometryUserPtr);
  RTCRayHit* rh = reinterpret_cast<RTCRayHit*>(a->rayhit);
  const float org[3] = {rh->ray.org_x, rh->ray.org_y, rh->ray.org_z};
  const float rd[3] = {rh->ray.dir_x, rh->ray.dir_y, rh->ray.dir_z};
  float t = 0.0f;
  const int entry =
      capEntryAt(*ctx, a->primID, org, rd, rh->ray.tnear, rh->ray.tfar, t);
  if (entry < 0) return;
  const ClipContext::Cap& cap = ctx->caps[a->primID];
  rh->ray.tfar = t;
  // the cut face looks out of the kept side
  rh->hit.Ng_x = -cap.normal.x;
  rh->hit.Ng_y = -cap.normal.y;
  rh->hit.Ng_z = -cap.normal.z;
  rh->hit.u = 0.0f;
  rh->hit.v = 0.0f;
  rh->hit.geomID = a->geomID;
  // not the user primitive index: the entry of the sphere side tables the
  // shading code reads (see BuiltScene::planeCapEntry0)
  rh->hit.primID = static_cast<unsigned int>(entry);
  rh->hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
}

void capOccluded(const RTCOccludedFunctionNArguments* a) {
  if (!a->valid[0]) return;
  const auto* ctx = static_cast<const ClipContext*>(a->geometryUserPtr);
  RTCRay* ray = reinterpret_cast<RTCRay*>(a->ray);
  const float org[3] = {ray->org_x, ray->org_y, ray->org_z};
  const float rd[3] = {ray->dir_x, ray->dir_y, ray->dir_z};
  float t = 0.0f;
  if (capEntryAt(*ctx, a->primID, org, rd, ray->tnear, ray->tfar, t) >= 0)
    ray->tfar = -std::numeric_limits<float>::infinity();
}

}  // namespace

Vec3 planeCapColor(const BuiltScene& built, unsigned int primID, const Vec3& P,
                   const Vec3& tableColor) {
  if (built.clip == nullptr || primID < built.planeCapEntry0) return tableColor;
  const ClipContext& ctx = *built.clip;
  const std::size_t e = primID - built.planeCapEntry0;
  if (e >= ctx.entryCap.size()) return tableColor;
  const ClipContext::Cap& cap = ctx.caps[ctx.entryCap[e]];
  if (primID != cap.solidEntry || !cap.solid ||
      cap.style.mode != ClipCapMode::Grid)
    return tableColor;
  return gridColor(cap.style.grid, P);
}

void buildPlaneCaps(RTCDevice device, RTCScene rscene, const Scene& scene,
                    BuiltScene& out, ClipContext& clip, bool buildEdgeTables) {
  out.clip = &clip;
  auto planeCapOf = [&](uint16_t g) -> const GroupClipPlane* {
    for (const GroupClipPlane& gp : scene.groupClipPlanes)
      if (gp.group == g) return &gp;
    return nullptr;
  };

  // The solids counted by the caps: the triangles of clipCapMesh whose
  // group has a plane with a solid cap.
  clip.capSolidScene = buildCountScene(
      device, scene.clipCapMesh,
      [&](uint16_t g) {
        const GroupClipPlane* gp = planeCapOf(g);
        return gp != nullptr && gp->cap.mode != ClipCapMode::Off;
      },
      clip.capSolidTriGroup);

  const Mesh& cm = scene.clipCapMesh;
  for (const GroupClipPlane& gp : scene.groupClipPlanes) {
    if (gp.cap.mode == ClipCapMode::Off && gp.cap.prims == ClipCapPrimMode::Off)
      continue;
    ClipContext::Cap cap;
    cap.plane = clip.planeOfGroup(gp.group);
    cap.group = gp.group;
    cap.style = gp.cap;
    const ClipContext::Plane& pl = clip.planes[static_cast<std::size_t>(cap.plane)];
    cap.normal = pl.n;
    cap.d = pl.d;
    cap.origin = gp.point;
    // two unit vectors spanning the plane
    const Vec3 an{std::fabs(pl.n.x), std::fabs(pl.n.y), std::fabs(pl.n.z)};
    const Vec3 e = (an.x <= an.y && an.x <= an.z) ? Vec3{1.0f, 0.0f, 0.0f}
                   : (an.y <= an.z)               ? Vec3{0.0f, 1.0f, 0.0f}
                                                  : Vec3{0.0f, 0.0f, 1.0f};
    cap.right = normalize(cross(pl.n, e));
    cap.up = cross(pl.n, cap.right);

    // Extent of the cap face on the plane: the projection of the solid and
    // the sections of the primitives.
    float a0 = 1.0e30f, a1 = -1.0e30f, b0 = 1.0e30f, b1 = -1.0e30f;
    auto grow = [&](float a, float b) {
      a0 = std::min(a0, a);
      a1 = std::max(a1, a);
      b0 = std::min(b0, b);
      b1 = std::max(b1, b);
    };
    if (gp.cap.mode != ClipCapMode::Off && clip.capSolidScene != nullptr) {
      const std::size_t ntri = cm.triangleCount();
      for (std::size_t t = 0; t < ntri; ++t) {
        if (cm.groupForTri(t) != gp.group) continue;
        cap.solid = true;
        for (int k = 0; k < 3; ++k) {
          const Vec3 r = cm.positions[cm.cornerVertex(t * 3 + std::size_t(k))] -
                         cap.origin;
          grow(dot(r, cap.right), dot(r, cap.up));
        }
      }
    }
    if (gp.cap.prims != ClipCapPrimMode::Off) {
      const uint16_t grp = gp.group;
      const ClipCapStyle* st = &cap.style;
      buildCapPrimIndex(
          scene, cap.origin, pl.n, cap.right, cap.up,
          [grp, st](uint16_t g) { return g == grp ? st : nullptr; }, cap.prims);
      if (!cap.prims.prims.empty()) {
        grow(cap.prims.u0, cap.prims.v0);
        grow(cap.prims.u0 + cap.prims.cell * float(cap.prims.nu),
             cap.prims.v0 + cap.prims.cell * float(cap.prims.nv));
      }
    }
    if (!cap.solid && cap.prims.prims.empty()) continue;  // nothing to cap

    const float pad = 1.0e-4f * std::max({a1 - a0, b1 - b0, 1.0f});
    for (int k = 0; k < 3; ++k) {
      cap.lo[k] = 1.0e30f;
      cap.hi[k] = -1.0e30f;
    }
    for (int c = 0; c < 4; ++c) {
      const Vec3 q = cap.origin + cap.right * ((c & 1) ? a1 : a0) +
                     cap.up * ((c & 2) ? b1 : b0);
      const float v[3] = {q.x, q.y, q.z};
      for (int k = 0; k < 3; ++k) {
        cap.lo[k] = std::min(cap.lo[k], v[k] - pad);
        cap.hi[k] = std::max(cap.hi[k], v[k] + pad);
      }
    }
    clip.caps.push_back(std::move(cap));
  }
  if (clip.caps.empty()) return;

  // The cap entries of the sphere side tables: per cap, one for the cap of
  // its solid and one per capped sphere / cylinder.
  out.planeCapEntry0 = static_cast<uint32_t>(out.sphereColor.size());
  clip.capEntry0 = out.planeCapEntry0;
  auto pushEntry = [&](const Vec3& color, const Material& mat, uint16_t group,
                       uint32_t ic) {
    const uint32_t id = static_cast<uint32_t>(out.sphereColor.size());
    out.sphereColor.push_back(Vec4{color.x, color.y, color.z, 1.0f});
    out.sphereMat.push_back(mat);
    out.sphereGroup.push_back(group);
    out.sphereFromEdge.push_back(0);
    if (buildEdgeTables) out.sphereMatIndex.push_back(id);
    clip.entryCap.push_back(ic);
    return id;
  };
  for (uint32_t ic = 0; ic < clip.caps.size(); ++ic) {
    ClipContext::Cap& cap = clip.caps[ic];
    // The table color of a Grid cap is the mean of the grid: what the
    // secondary rays see (the primary ray interpolates, planeCapColor).
    Vec3 col{cap.style.color.x, cap.style.color.y, cap.style.color.z};
    if (cap.style.mode == ClipCapMode::Grid && !cap.style.grid.colors.empty()) {
      Vec3 sum{0.0f, 0.0f, 0.0f};
      for (const Vec4& c : cap.style.grid.colors)
        sum = sum + Vec3{c.x, c.y, c.z};
      col = sum * (1.0f / float(cap.style.grid.colors.size()));
    }
    cap.solidEntry = pushEntry(col, cap.style.material, cap.group, ic);
    cap.primEntry0 = static_cast<uint32_t>(out.sphereColor.size());
    for (const BuiltScene::CapPrim& cp : cap.prims.prims)
      pushEntry(cp.color, cp.material, cap.group, ic);
  }
  if (buildEdgeTables)
    out.sphereMatCount = static_cast<uint32_t>(out.sphereMatIndex.size());

  RTCGeometry g = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_USER);
  rtcSetGeometryUserPrimitiveCount(g, static_cast<unsigned int>(clip.caps.size()));
  rtcSetGeometryUserData(g, &clip);
  rtcSetGeometryBoundsFunction(g, capBounds, nullptr);
  rtcSetGeometryIntersectFunction(g, capIntersect);
  rtcSetGeometryOccludedFunction(g, capOccluded);
  rtcCommitGeometry(g);
  const unsigned int id = rtcAttachGeometry(rscene, g);
  if (id >= out.records.size()) out.records.resize(id + 1);
  // A cap hit is a Sphere hit to the shading code (see planeCapEntry0).
  out.records[id] = {GeomKind::Sphere, g};
  rtcReleaseGeometry(g);
}

ClipContext* makeClipContext(const Scene& scene) {
  if (scene.groupClipPlanes.empty()) return nullptr;
  auto ctx = std::make_unique<ClipContext>();
  for (const GroupClipPlane& gp : scene.groupClipPlanes) {
    const float len = std::sqrt(dot(gp.normal, gp.normal));
    if (!(len > 0.0f))
      throw std::invalid_argument(
          "Scene::groupClipPlanes: the plane normal of group " +
          std::to_string(gp.group) + " has zero length");
    if (ctx->groupClipped(gp.group))
      throw std::invalid_argument(
          "Scene::groupClipPlanes: group " + std::to_string(gp.group) +
          " has more than one clip plane");
    ClipContext::Plane pl;
    pl.n = gp.normal * (1.0f / len);
    pl.d = -dot(pl.n, gp.point);
    pl.group = gp.group;
    if (gp.group >= ctx->groupPlane.size())
      ctx->groupPlane.resize(static_cast<std::size_t>(gp.group) + 1, int16_t(-1));
    ctx->groupPlane[gp.group] = static_cast<int16_t>(ctx->planes.size());
    ctx->planes.push_back(pl);
  }
  for (ClipContext::GeomClip& gc : ctx->geoms) gc.ctx = ctx.get();

  // Which geometry kinds hold a primitive of a clipped group
  auto mark = [&](GeomKind k) { ctx->kindClipped[static_cast<int>(k)] = true; };
  const Mesh& m = scene.mesh;
  if (m.triangleCount() > 0) {
    if (m.triGroupId.empty()) {
      if (ctx->groupClipped(0)) mark(GeomKind::Mesh);
    } else {
      for (uint16_t g : m.triGroupId)
        if (ctx->groupClipped(g)) {
          mark(GeomKind::Mesh);
          break;
        }
    }
  }
  for (const Sphere& sp : scene.spheres)
    if (ctx->groupClipped(sp.group)) {
      mark(GeomKind::Sphere);
      break;
    }
  for (const Cylinder& cy : scene.cylinders) {
    if (!ctx->groupClipped(cy.group)) continue;
    mark(cy.objEdge != 0 ? GeomKind::EdgeLine
                         : cy.open ? GeomKind::Cylinder
                                   : GeomKind::CylinderCapped);
  }
  for (const EdgeArc& ea : scene.edgeArcs)
    if (ctx->groupClipped(ea.group)) {
      mark(GeomKind::EdgeArc);
      break;
    }
  ctx->geoms[static_cast<int>(GeomKind::Sphere)].rejectBack = true;
  ctx->geoms[static_cast<int>(GeomKind::Cylinder)].rejectBack = true;
  ctx->geoms[static_cast<int>(GeomKind::CylinderCapped)].rejectBack = true;
  return ctx.release();
}

void attachClipFilter(ClipContext* clip, RTCGeometry g, GeomKind kind) {
  if (clip == nullptr || !clip->kindClipped[static_cast<int>(kind)]) return;
  ClipContext::GeomClip& gc = clip->geoms[static_cast<int>(kind)];
  gc.used = true;
  rtcSetGeometryUserData(g, &gc);
  rtcSetGeometryIntersectFilterFunction(g, clipFilter);
  rtcSetGeometryOccludedFilterFunction(g, clipFilter);
  rtcCommitGeometry(g);
}

void adoptClipTables(ClipContext& clip, const Scene& scene,
                     const BuiltScene& built) {
  auto set = [&](GeomKind k, const std::vector<uint16_t>& src) {
    ClipContext::GeomClip& gc = clip.geoms[static_cast<int>(k)];
    if (gc.used) gc.groups = src;
  };
  set(GeomKind::Mesh, scene.mesh.triGroupId);
  set(GeomKind::Sphere, built.sphereGroup);
  set(GeomKind::Cylinder, built.cylGroup);
  set(GeomKind::CylinderCapped, built.cylCapGroup);
  set(GeomKind::EdgeLine, built.edgeLineGroup);
  set(GeomKind::EdgeArc, built.edgeArcGroup);
}

}  // namespace detail
}  // namespace umbreon
