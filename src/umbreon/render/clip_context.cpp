// Clip planes of transparency groups: context construction and the Embree
// filter (see clip_context.hpp).
#include "render/clip_context.hpp"

#include <cmath>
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
