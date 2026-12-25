#include "render/scene_build.hpp"
#include "render/clip_context.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <embree4/rtcore.h>

#include "render/curve_build.hpp"

namespace umbreon {
namespace detail {
namespace {

// --- triangle mesh (de-indexed, replicated per instance offset) ---
void buildTriangleMesh(RTCDevice device, RTCScene rscene, const Mesh& m,
                       const std::vector<Vec3>& bakeOffsets, BuiltScene& out,
                       ClipContext* clip) {
  if (m.vertexCount() < 3 || m.triangleCount() == 0) return;

  const std::size_t baseV = m.vertexCount();
  const std::size_t baseT = m.triangleCount();
  const std::size_t copies = bakeOffsets.size();
  const std::size_t nV = baseV * copies;
  const std::size_t nT = baseT * copies;

  RTCGeometry g = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_TRIANGLE);

  auto* pos = static_cast<float*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, 3 * sizeof(float), nV));
  auto* idx = static_cast<unsigned int*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, 3 * sizeof(unsigned int),
      nT));

  // Two vertex-attribute slots: 0 = shading normal (FLOAT3), 1 = pigment
  // color RGBA (FLOAT4). Interpolated with the hit barycentrics.
  rtcSetGeometryVertexAttributeCount(g, 2);
  auto* nrm = static_cast<float*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 0, RTC_FORMAT_FLOAT3,
      3 * sizeof(float), nV));
  auto* col = static_cast<float*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 1, RTC_FORMAT_FLOAT4,
      4 * sizeof(float), nV));

  for (std::size_t c = 0; c < copies; ++c) {
    const Vec3 off = bakeOffsets[c];
    for (std::size_t v = 0; v < baseV; ++v) {
      const std::size_t d = c * baseV + v;
      const Vec3 p = m.positions[v] + off;
      const Vec3 n = m.normals[v];
      const Vec4 cc = m.colors[v];
      pos[d * 3 + 0] = p.x;
      pos[d * 3 + 1] = p.y;
      pos[d * 3 + 2] = p.z;
      nrm[d * 3 + 0] = n.x;
      nrm[d * 3 + 1] = n.y;
      nrm[d * 3 + 2] = n.z;
      col[d * 4 + 0] = cc.x;
      col[d * 4 + 1] = cc.y;
      col[d * 4 + 2] = cc.z;
      col[d * 4 + 3] = cc.w;
    }
  }
  // Real triangle indices: corner -> vertex via m.cornerVertex (trivial 3t+k
  // when the mesh has no index buffer). primID stays c*baseT + t so the QI
  // face-exclude filter's `primID %= baseTriCount` recovers the base triangle.
  for (std::size_t c = 0; c < copies; ++c) {
    for (std::size_t t = 0; t < baseT; ++t) {
      const std::size_t d = c * baseT + t;
      for (int k = 0; k < 3; ++k) {
        idx[d * 3 + k] = static_cast<unsigned int>(
            c * baseV + m.cornerVertex(t * 3 + static_cast<std::size_t>(k)));
      }
    }
  }

  // Enable the per-geometry argument filter so EmbreeRenderer::occluded's
  // self/adjacent-face exclusion (excludeFaceFilter, invoked via
  // RTC_RAY_QUERY_FLAG_INVOKE_ARGUMENT_FILTER) is actually honored on the mesh.
  // Without this, the flag is silently ignored in Embree4 and a silhouette's own
  // grazing faces falsely self-occlude the QI ray. Narrowest scope: only the
  // mesh geometry (excludeFaceFilter early-outs on non-mesh geomID anyway).
  rtcSetGeometryEnableFilterFunctionFromArguments(g, true);
  rtcCommitGeometry(g);
  unsigned int id = rtcAttachGeometry(rscene, g);
  if (id >= out.records.size()) out.records.resize(id + 1);
  out.records[id] = {GeomKind::Mesh, g};
  attachClipFilter(clip, g, GeomKind::Mesh);
  rtcReleaseGeometry(g);
}

// --- spheres (CueMol balls / silhouette joints) ---
void buildSpheres(RTCDevice device, RTCScene rscene, const Scene& scene,
                  const std::vector<Vec3>& bakeOffsets, BuiltScene& out,
                  bool buildEdgeTables, ClipContext* clip) {
  if (scene.spheres.empty()) return;

  const std::size_t n = scene.spheres.size() * bakeOffsets.size();
  RTCGeometry g = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_SPHERE_POINT);
  auto* vb = static_cast<float*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT4, 4 * sizeof(float), n));
  out.sphereColor.reserve(n);
  out.sphereMat.reserve(n);
  out.sphereGroup.reserve(n);
  out.sphereFromEdge.reserve(n);
  // Edge pass: raw per-primitive material index (phase-1, no dedup) so a pixel
  // can recover a global materialId. Only built when edges are enabled.
  if (buildEdgeTables) out.sphereMatIndex.reserve(n);
  std::size_t k = 0;
  for (const Vec3& off : bakeOffsets) {
    for (const Sphere& s : scene.spheres) {
      vb[k * 4 + 0] = s.center.x + off.x;
      vb[k * 4 + 1] = s.center.y + off.y;
      vb[k * 4 + 2] = s.center.z + off.z;
      vb[k * 4 + 3] = s.radius;
      out.sphereColor.push_back(s.color);
      out.sphereMat.push_back(s.material);
      out.sphereGroup.push_back(s.group);
      out.sphereFromEdge.push_back(s.fromEdgeMacro ? 1 : 0);
      if (buildEdgeTables)
        out.sphereMatIndex.push_back(static_cast<uint32_t>(k));
      ++k;
    }
  }
  if (buildEdgeTables) out.sphereMatCount = static_cast<uint32_t>(n);
  rtcCommitGeometry(g);
  unsigned int id = rtcAttachGeometry(rscene, g);
  if (id >= out.records.size()) out.records.resize(id + 1);
  out.records[id] = {GeomKind::Sphere, g};
  attachClipFilter(clip, g, GeomKind::Sphere);
  rtcReleaseGeometry(g);
}

}  // namespace

BuiltScene buildEmbreeScene(RTCDevice device, const Scene& scene,
                            bool buildEdgeTables, bool forceAxisTables,
                            ClipContext* clip) {
  BuiltScene out;
  RTCScene rscene = rtcNewScene(device);
  out.scene = rscene;
  // Everything below can throw (the builders grow large vectors, so a
  // bad_alloc is realistic on big scenes; the commit reports device errors).
  // Release the partial scene on ANY failure so the only scene handle that
  // ever escapes this function is a fully committed one. The attached
  // geometries are already released (borrowed handles), so releasing the
  // scene reclaims them too.
  try {
    rtcSetSceneFlags(rscene, RTC_SCENE_FLAG_ROBUST);
    // Static offline scene: committed once, then traversed by every primary
    // ray (and every future AO/shadow ray). A one-time HIGH-quality BVH
    // (spatial splits) amortizes over the whole frame, so HIGH is the right
    // default vs Embree's MEDIUM, as OSPRay builds its static scenes. Pure
    // traversal-speed win; it cannot change which primitive a ray hits.
    rtcSetSceneBuildQuality(rscene, RTC_BUILD_QUALITY_HIGH);

    // Instance offsets are baked into the geometry (the .pov scenes have none;
    // the legacy grid path replicates each primitive per offset).
    std::vector<Vec3> bakeOffsets = scene.instanceOffsets;
    if (bakeOffsets.empty()) bakeOffsets.push_back(Vec3{0.0f, 0.0f, 0.0f});

    // Edge pass: mesh materialId is the per-triangle index directly
    // (triMaterialId is uint8, so the mesh block never exceeds 256).
    // meshMatCount is the base offset above which the sphere/cylinder global
    // ids start.
    if (buildEdgeTables)
      out.meshMatCount = static_cast<uint32_t>(scene.mesh.materials.size());

    out.clip = clip;
    // Each builder attaches its geometry and appends its geomID record (and,
    // for the flat outline primitives, the primID side tables the shader
    // reads back).
    buildTriangleMesh(device, rscene, scene.mesh, bakeOffsets, out, clip);
    buildSpheres(device, rscene, scene, bakeOffsets, out, buildEdgeTables,
                 clip);
    // Caps of the group clip planes: entries after the real spheres.
    if (clip != nullptr)
      buildPlaneCaps(device, rscene, scene, out, *clip, buildEdgeTables);
    buildCylinderGeometry(device, rscene, scene, bakeOffsets, out,
                          buildEdgeTables, forceAxisTables, clip);
    buildEdgeArcGeometry(device, rscene, scene, bakeOffsets, out, clip);

    rtcCommitScene(rscene);
    if (RTCError err = rtcGetDeviceError(device); err != RTC_ERROR_NONE)
      throw std::runtime_error(std::string("embree scene build failed: ") +
                               rtcErrorString(err));
    // The clip filters read the primID -> group tables from the context
    // (nothing is traced before this returns).
    if (clip != nullptr) adoptClipTables(*clip, scene, out);
  } catch (...) {
    rtcReleaseScene(rscene);
    throw;
  }
  return out;
}

void buildCapPrimIndex(
    const Scene& scene, const Vec3& origin, const Vec3& dir, const Vec3& right,
    const Vec3& up, const std::function<const ClipCapStyle*(uint16_t)>& style,
    BuiltScene::CapPrimIndex& ix) {
  auto capColor = [](const ClipCapStyle& st, const Vec4& own) {
    const Vec4& c = st.prims == ClipCapPrimMode::Solid ? st.primColor : own;
    return Vec3{c.x, c.y, c.z};
  };

  ix.right = right;
  ix.up = up;
  ix.origin = origin;
  auto planeZ = [&](const Vec3& p) { return dot(p - ix.origin, dir); };
  auto planeUV = [&](const Vec3& p, float& u, float& v) {
    u = dot(p - ix.origin, ix.right);
    v = dot(p - ix.origin, ix.up);
  };

  struct Rect { float u0, v0, u1, v1; };
  std::vector<Rect> rects;
  for (const Sphere& sp : scene.spheres) {
    const ClipCapStyle* st = style(sp.group);
    if (st == nullptr || sp.fromEdgeMacro || !(sp.radius > 0.0f)) continue;
    const float dz = planeZ(sp.center);
    if (std::fabs(dz) >= sp.radius) continue;
    const float rc = std::sqrt(sp.radius * sp.radius - dz * dz);
    float u, v;
    planeUV(sp.center, u, v);
    BuiltScene::CapPrim cp;
    cp.a = sp.center;
    cp.radius = sp.radius;
    cp.group = sp.group;
    cp.color = capColor(*st, sp.color);
    cp.material = sp.material;
    ix.prims.push_back(cp);
    rects.push_back(Rect{u - rc, v - rc, u + rc, v + rc});
  }
  for (const Cylinder& cy : scene.cylinders) {
    const ClipCapStyle* st = style(cy.group);
    if (st == nullptr || cy.fromEdgeMacro || cy.noEdge || cy.objEdge != 0 ||
        !(cy.radius > 0.0f))
      continue;
    // The part of the axis within radius of the plane: |z(t)| <= r
    const float z0 = planeZ(cy.p0), z1 = planeZ(cy.p1), r = cy.radius;
    float t0 = 0.0f, t1 = 1.0f;
    const float dz = z1 - z0;
    if (std::fabs(dz) > 1.0e-12f) {
      float ta = (-r - z0) / dz, tb = (r - z0) / dz;
      if (ta > tb) std::swap(ta, tb);
      t0 = std::max(t0, ta);
      t1 = std::min(t1, tb);
    } else if (std::fabs(z0) > r) {
      continue;
    }
    if (t0 > t1) continue;
    float ua, va, ub, vb;
    planeUV(cy.p0 + (cy.p1 - cy.p0) * t0, ua, va);
    planeUV(cy.p0 + (cy.p1 - cy.p0) * t1, ub, vb);
    BuiltScene::CapPrim cp;
    cp.a = cy.p0;
    cp.b = cy.p1;
    cp.radius = r;
    cp.isCyl = true;
    cp.group = cy.group;
    cp.color = capColor(*st, cy.color);
    cp.material = cy.material;
    ix.prims.push_back(cp);
    rects.push_back(Rect{std::min(ua, ub) - r, std::min(va, vb) - r,
                         std::max(ua, ub) + r, std::max(va, vb) + r});
  }
  if (ix.prims.empty()) return;

  // Uniform grid: a cell about the mean section size, at most 1024 a side
  float bu0 = rects[0].u0, bv0 = rects[0].v0, bu1 = rects[0].u1,
        bv1 = rects[0].v1, mean = 0.0f;
  for (const Rect& q : rects) {
    bu0 = std::min(bu0, q.u0);
    bv0 = std::min(bv0, q.v0);
    bu1 = std::max(bu1, q.u1);
    bv1 = std::max(bv1, q.v1);
    mean += std::max(q.u1 - q.u0, q.v1 - q.v0);
  }
  mean /= float(rects.size());
  const float ext = std::max(bu1 - bu0, bv1 - bv0);
  ix.cell = std::max({mean, ext / 1024.0f, 1.0e-6f});
  ix.u0 = bu0;
  ix.v0 = bv0;
  ix.nu = std::max(1, int(std::ceil((bu1 - bu0) / ix.cell)));
  ix.nv = std::max(1, int(std::ceil((bv1 - bv0) / ix.cell)));
  auto cellRange = [&](const Rect& q, int& i0, int& j0, int& i1, int& j1) {
    i0 = std::clamp(int((q.u0 - ix.u0) / ix.cell), 0, ix.nu - 1);
    j0 = std::clamp(int((q.v0 - ix.v0) / ix.cell), 0, ix.nv - 1);
    i1 = std::clamp(int((q.u1 - ix.u0) / ix.cell), 0, ix.nu - 1);
    j1 = std::clamp(int((q.v1 - ix.v0) / ix.cell), 0, ix.nv - 1);
  };
  const std::size_t ncell = std::size_t(ix.nu) * std::size_t(ix.nv);
  std::vector<uint32_t> count(ncell + 1, 0u);
  for (const Rect& q : rects) {
    int i0, j0, i1, j1;
    cellRange(q, i0, j0, i1, j1);
    for (int j = j0; j <= j1; ++j)
      for (int i = i0; i <= i1; ++i) ++count[std::size_t(j) * ix.nu + i];
  }
  ix.cellStart.assign(ncell + 1, 0u);
  for (std::size_t c = 0; c < ncell; ++c)
    ix.cellStart[c + 1] = ix.cellStart[c] + count[c];
  ix.cellItems.assign(ix.cellStart[ncell], 0u);
  std::vector<uint32_t> fill(ix.cellStart.begin(), ix.cellStart.end() - 1);
  for (std::size_t k = 0; k < rects.size(); ++k) {
    int i0, j0, i1, j1;
    cellRange(rects[k], i0, j0, i1, j1);
    for (int j = j0; j <= j1; ++j)
      for (int i = i0; i <= i1; ++i)
        ix.cellItems[fill[std::size_t(j) * ix.nu + i]++] = uint32_t(k);
  }
}

RTCScene buildCountScene(RTCDevice device, const Mesh& m,
                         const std::function<bool(uint16_t)>& capped,
                         std::vector<uint16_t>& grpOut) {
  const std::size_t ntri = m.triangleCount();
  std::vector<unsigned int> tris;
  std::vector<uint16_t> grp;
  tris.reserve(ntri * 3);
  grp.reserve(ntri);
  for (std::size_t t = 0; t < ntri; ++t) {
    const uint16_t g = m.groupForTri(t);
    if (!capped(g)) continue;
    for (int k = 0; k < 3; ++k)
      tris.push_back(m.cornerVertex(t * 3 + static_cast<std::size_t>(k)));
    grp.push_back(g);
  }
  if (grp.empty()) return nullptr;

  RTCScene cs = rtcNewScene(device);
  try {
    rtcSetSceneFlags(cs, RTC_SCENE_FLAG_ROBUST);
    RTCGeometry g = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_TRIANGLE);
    auto* pos = static_cast<float*>(
        rtcSetNewGeometryBuffer(g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3,
                                3 * sizeof(float), m.vertexCount()));
    for (std::size_t v = 0; v < m.vertexCount(); ++v) {
      pos[v * 3 + 0] = m.positions[v].x;
      pos[v * 3 + 1] = m.positions[v].y;
      pos[v * 3 + 2] = m.positions[v].z;
    }
    auto* idx = static_cast<unsigned int*>(
        rtcSetNewGeometryBuffer(g, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3,
                                3 * sizeof(unsigned int), grp.size()));
    std::copy(tris.begin(), tris.end(), idx);
    rtcCommitGeometry(g);
    rtcAttachGeometry(cs, g);
    rtcReleaseGeometry(g);
    rtcCommitScene(cs);
    if (RTCError err = rtcGetDeviceError(device); err != RTC_ERROR_NONE)
      throw std::runtime_error(std::string("embree cap scene build failed: ") +
                               rtcErrorString(err));
  } catch (...) {
    rtcReleaseScene(cs);
    throw;
  }
  grpOut = std::move(grp);
  return cs;
}

void buildClipCapScene(RTCDevice device, const Scene& scene, BuiltScene& out) {
  if (!scene.clipCapEnabled()) return;
  // The near plane: view-z (along dir from the camera position) = clipNear
  const Camera& cam = scene.camera;
  const Vec3 dir = normalize(cam.direction);
  const Vec3 right = normalize(cross(dir, cam.up));
  const Vec3 up = normalize(cross(right, dir));
  buildCapPrimIndex(
      scene, cam.position + dir * scene.clipNear, dir, right, up,
      [&](uint16_t g) -> const ClipCapStyle* {
        if (g >= scene.groupClipCap.size()) return nullptr;
        const ClipCapStyle& st = scene.groupClipCap[g];
        return st.prims == ClipCapPrimMode::Off ? nullptr : &st;
      },
      out.capPrims);
  out.capScene = buildCountScene(
      device, scene.clipCapMesh,
      [&](uint16_t g) {
        return g < scene.groupClipCap.size() &&
               scene.groupClipCap[g].mode != ClipCapMode::Off;
      },
      out.capTriGroup);
}

}  // namespace detail
}  // namespace umbreon
