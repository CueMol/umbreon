// Embree behaviours the group clip planes rely on (docs/plans/
// clip-group-plane.md), probed against raw Embree 4 with no umbreon code:
//
//  1. A geometry intersection / occlusion filter that rejects a hit lets the
//     traversal go on: to the far side of the same primitive, where the
//     primitive type reports one, and to the geometry behind it.
//  2. A user geometry callback may trace another scene (the cap of a clip
//     plane counts the crossings of its solid there), also from many
//     threads at once.
#include <cmath>
#include <cstdio>
#include <limits>
#include <thread>
#include <vector>

#include <embree4/rtcore.h>

#include "test_util.hpp"

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();

// Rejects every hit in front of the plane z = cut (the half space z > cut is
// "cut away"); the rays of this test run toward -z.
struct CutData {
  float cut = 0.0f;
};

void rejectFront(const RTCFilterFunctionNArguments* a) {
  const auto* d = static_cast<const CutData*>(a->geometryUserPtr);
  RTCRay* ray = reinterpret_cast<RTCRay*>(a->ray);
  // tfar holds the candidate hit distance inside a filter.
  const float z = ray->org_z + ray->dir_z * ray->tfar;
  if (z > d->cut) a->valid[0] = 0;
}

RTCRayHit makeRay(float x, float y) {
  RTCRayHit rh;
  rh.ray.org_x = x;
  rh.ray.org_y = y;
  rh.ray.org_z = 10.0f;
  rh.ray.dir_x = 0.0f;
  rh.ray.dir_y = 0.0f;
  rh.ray.dir_z = -1.0f;
  rh.ray.tnear = 0.0f;
  rh.ray.tfar = kInf;
  rh.ray.mask = 0xFFFFFFFFu;
  rh.ray.flags = 0;
  rh.ray.time = 0.0f;
  rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  return rh;
}

// A large quad at z = zq facing +z (two triangles), with no filter.
unsigned int addBackQuad(RTCDevice dev, RTCScene sc, float zq) {
  RTCGeometry g = rtcNewGeometry(dev, RTC_GEOMETRY_TYPE_TRIANGLE);
  auto* v = static_cast<float*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, 3 * sizeof(float), 4));
  const float q[12] = {-5, -5, zq, 5, -5, zq, 5, 5, zq, -5, 5, zq};
  for (int i = 0; i < 12; ++i) v[i] = q[i];
  auto* ix = static_cast<unsigned int*>(rtcSetNewGeometryBuffer(
      g, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, 3 * sizeof(unsigned int),
      2));
  const unsigned int t[6] = {0, 1, 2, 0, 2, 3};
  for (int i = 0; i < 6; ++i) ix[i] = t[i];
  rtcCommitGeometry(g);
  const unsigned int id = rtcAttachGeometry(sc, g);
  rtcReleaseGeometry(g);
  return id;
}

enum class Prim { Sphere, RoundCurve, ConeCurve };

// One primitive of radius 1 around the origin (the curves run along x), with
// the reject-front filter, in front of a quad at z = -3.
struct ProbeScene {
  RTCScene scene = nullptr;
  unsigned int primGeom = 0;
  unsigned int quadGeom = 0;
};

ProbeScene buildProbe(RTCDevice dev, Prim kind, CutData* cut) {
  ProbeScene ps;
  ps.scene = rtcNewScene(dev);
  rtcSetSceneFlags(ps.scene, RTC_SCENE_FLAG_ROBUST);
  rtcSetSceneBuildQuality(ps.scene, RTC_BUILD_QUALITY_HIGH);
  RTCGeometry g = nullptr;
  if (kind == Prim::Sphere) {
    g = rtcNewGeometry(dev, RTC_GEOMETRY_TYPE_SPHERE_POINT);
    auto* v = static_cast<float*>(rtcSetNewGeometryBuffer(
        g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT4, 4 * sizeof(float), 1));
    v[0] = 0.0f;
    v[1] = 0.0f;
    v[2] = 0.0f;
    v[3] = 1.0f;
  } else {
    g = rtcNewGeometry(dev, kind == Prim::RoundCurve
                                ? RTC_GEOMETRY_TYPE_ROUND_LINEAR_CURVE
                                : RTC_GEOMETRY_TYPE_CONE_LINEAR_CURVE);
    auto* v = static_cast<float*>(rtcSetNewGeometryBuffer(
        g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT4, 4 * sizeof(float), 2));
    const float p[8] = {-2, 0, 0, 1, 2, 0, 0, 1};
    for (int i = 0; i < 8; ++i) v[i] = p[i];
    auto* ix = static_cast<unsigned int*>(rtcSetNewGeometryBuffer(
        g, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT, sizeof(unsigned int), 1));
    ix[0] = 0;
  }
  rtcSetGeometryUserData(g, cut);
  rtcSetGeometryIntersectFilterFunction(g, rejectFront);
  rtcSetGeometryOccludedFilterFunction(g, rejectFront);
  rtcCommitGeometry(g);
  ps.primGeom = rtcAttachGeometry(ps.scene, g);
  rtcReleaseGeometry(g);
  ps.quadGeom = addBackQuad(dev, ps.scene, -3.0f);
  rtcCommitScene(ps.scene);
  return ps;
}

// --- user geometry tracing another scene ------------------------------------

// A disk-shaped "cap" in the plane z = 0: a ray hits it where it crosses the
// plane at a point inside the solid of `inner` (counted by parity along the
// ray, as the cap of a clip plane does).
struct CapData {
  RTCScene inner = nullptr;
};

void capBounds(const RTCBoundsFunctionArguments* a) {
  a->bounds_o->lower_x = -2.0f;
  a->bounds_o->lower_y = -2.0f;
  a->bounds_o->lower_z = -1.0e-3f;
  a->bounds_o->upper_x = 2.0f;
  a->bounds_o->upper_y = 2.0f;
  a->bounds_o->upper_z = 1.0e-3f;
}

bool capHit(const CapData* d, const RTCRay& ray, float& tOut) {
  if (ray.dir_z == 0.0f) return false;
  const float t = -ray.org_z / ray.dir_z;
  if (!(t > ray.tnear) || !(t < ray.tfar)) return false;
  // parity of the crossings of the inner solid behind the plane point
  RTCRayHit rh;
  rh.ray = ray;
  rh.ray.tnear = t;
  rh.ray.mask = 0xFFFFFFFFu;
  int n = 0;
  for (int k = 0; k < 64; ++k) {
    rh.ray.tfar = kInf;
    rh.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rh.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
    rtcIntersect1(d->inner, &rh, nullptr);
    if (rh.hit.geomID == RTC_INVALID_GEOMETRY_ID) break;
    ++n;
    rh.ray.tnear = std::nextafter(rh.ray.tfar, kInf);
  }
  if ((n & 1) == 0) return false;
  tOut = t;
  return true;
}

void capIntersect(const RTCIntersectFunctionNArguments* a) {
  if (!a->valid[0]) return;
  const auto* d = static_cast<const CapData*>(a->geometryUserPtr);
  RTCRayHit* rh = reinterpret_cast<RTCRayHit*>(a->rayhit);
  float t = 0.0f;
  if (!capHit(d, rh->ray, t)) return;
  rh->ray.tfar = t;
  rh->hit.Ng_x = 0.0f;
  rh->hit.Ng_y = 0.0f;
  rh->hit.Ng_z = 1.0f;
  rh->hit.u = 0.0f;
  rh->hit.v = 0.0f;
  rh->hit.geomID = a->geomID;
  rh->hit.primID = a->primID;
  rh->hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
}

void capOccluded(const RTCOccludedFunctionNArguments* a) {
  if (!a->valid[0]) return;
  const auto* d = static_cast<const CapData*>(a->geometryUserPtr);
  RTCRay* ray = reinterpret_cast<RTCRay*>(a->ray);
  float t = 0.0f;
  if (capHit(d, *ray, t)) ray->tfar = -kInf;
}

}  // namespace

int main() {
  umbreon::test::Suite s("embree_clip_probe");
  RTCDevice dev = rtcNewDevice(nullptr);

  // ---- 1. filter rejection ------------------------------------------------
  // The front half (z > 0) of each primitive is rejected. Reported per
  // primitive type: what the center ray hits next.
  const struct {
    Prim kind;
    const char* name;
  } kinds[] = {{Prim::Sphere, "sphere"},
               {Prim::RoundCurve, "round curve"},
               {Prim::ConeCurve, "cone curve"}};
  for (const auto& k : kinds) {
    CutData cut;
    cut.cut = 0.0f;
    ProbeScene ps = buildProbe(dev, k.kind, &cut);

    RTCRayHit rh = makeRay(0.0f, 0.0f);
    rtcIntersect1(ps.scene, &rh, nullptr);
    const bool hitAny = rh.hit.geomID != RTC_INVALID_GEOMETRY_ID;
    const bool farSide = hitAny && rh.hit.geomID == ps.primGeom;
    const float z = hitAny ? 10.0f - rh.ray.tfar : 0.0f;
    std::printf("  info - %s: front rejected -> %s at z = %.3f\n", k.name,
                !hitAny ? "nothing" : farSide ? "its far side" : "the quad", z);
    // Whatever is reported must lie on the kept side: the far wall of the
    // primitive (z = -1) or the quad (z = -3). Never the rejected front
    // (z = 1), and never a miss -- the quad is there.
    s.check(std::string(k.name) + ": a rejected front hit is not returned",
            hitAny && z < 1.0e-3f);
    s.check(std::string(k.name) + ": the hit is the far side or the quad",
            hitAny && (std::fabs(z + 1.0f) < 1.0e-3f ||
                       std::fabs(z + 3.0f) < 1.0e-3f));

    // Everything of the primitive rejected (cut above it is "-inf side"):
    // the ray must reach the quad behind.
    cut.cut = -10.0f;
    rh = makeRay(0.0f, 0.0f);
    rtcIntersect1(ps.scene, &rh, nullptr);
    s.check(std::string(k.name) + ": fully rejected -> the quad behind",
            rh.hit.geomID == ps.quadGeom &&
                std::fabs(10.0f - rh.ray.tfar + 3.0f) < 1.0e-3f);

    // Occlusion: a shadow ray stopping in front of the quad sees only the
    // primitive. Fully rejected -> not occluded; nothing rejected -> occluded.
    RTCRay sh = makeRay(0.0f, 0.0f).ray;
    sh.tfar = 12.0f;  // ends at z = -2, before the quad
    rtcOccluded1(ps.scene, &sh, nullptr);
    s.check(std::string(k.name) + ": fully rejected -> not occluded",
            sh.tfar >= 0.0f);
    cut.cut = 10.0f;
    sh = makeRay(0.0f, 0.0f).ray;
    sh.tfar = 12.0f;
    rtcOccluded1(ps.scene, &sh, nullptr);
    s.check(std::string(k.name) + ": nothing rejected -> occluded",
            sh.tfar < 0.0f);

    rtcReleaseScene(ps.scene);
  }

  // ---- 2. user geometry tracing another scene -------------------------------
  {
    // inner: a unit sphere (the "solid"); outer: the cap user geometry.
    RTCScene inner = rtcNewScene(dev);
    {
      RTCGeometry g = rtcNewGeometry(dev, RTC_GEOMETRY_TYPE_SPHERE_POINT);
      auto* v = static_cast<float*>(rtcSetNewGeometryBuffer(
          g, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT4, 4 * sizeof(float),
          1));
      v[0] = v[1] = v[2] = 0.0f;
      v[3] = 1.0f;
      rtcCommitGeometry(g);
      rtcAttachGeometry(inner, g);
      rtcReleaseGeometry(g);
      rtcCommitScene(inner);
    }
    CapData cd;
    cd.inner = inner;
    RTCScene outer = rtcNewScene(dev);
    unsigned int capGeom = 0;
    {
      RTCGeometry g = rtcNewGeometry(dev, RTC_GEOMETRY_TYPE_USER);
      rtcSetGeometryUserPrimitiveCount(g, 1);
      rtcSetGeometryUserData(g, &cd);
      rtcSetGeometryBoundsFunction(g, capBounds, nullptr);
      rtcSetGeometryIntersectFunction(g, capIntersect);
      rtcSetGeometryOccludedFunction(g, capOccluded);
      rtcCommitGeometry(g);
      capGeom = rtcAttachGeometry(outer, g);
      rtcReleaseGeometry(g);
      rtcCommitScene(outer);
    }

    RTCRayHit in = makeRay(0.3f, 0.2f);  // crosses z = 0 inside the sphere
    rtcIntersect1(outer, &in, nullptr);
    s.check("user geometry: plane point inside the solid -> cap hit at z = 0",
            in.hit.geomID == capGeom && std::fabs(in.ray.tfar - 10.0f) < 1e-4f);
    RTCRayHit out = makeRay(1.5f, 0.0f);  // crosses z = 0 outside the sphere
    rtcIntersect1(outer, &out, nullptr);
    s.check("user geometry: plane point outside the solid -> no hit",
            out.hit.geomID == RTC_INVALID_GEOMETRY_ID);
    RTCRay sh = makeRay(0.3f, 0.2f).ray;
    rtcOccluded1(outer, &sh, nullptr);
    s.check("user geometry: occlusion ray sees the cap", sh.tfar < 0.0f);

    // Many threads tracing through the callback at once agree with the
    // closed form (inside the unit circle or not).
    const int nThreads = 8, nRays = 20000;
    std::vector<int> bad(nThreads, 0);
    std::vector<std::thread> th;
    for (int t = 0; t < nThreads; ++t) {
      th.emplace_back([&, t]() {
        for (int i = 0; i < nRays; ++i) {
          const float x = -1.6f + 3.2f * float((i * 7 + t * 13) % 1009) / 1009.0f;
          const float y = -1.6f + 3.2f * float((i * 11 + t * 5) % 1013) / 1013.0f;
          const float r2 = x * x + y * y;
          if (std::fabs(r2 - 1.0f) < 1.0e-3f) continue;  // on the rim
          RTCRayHit rh = makeRay(x, y);
          rtcIntersect1(outer, &rh, nullptr);
          const bool hit = rh.hit.geomID == capGeom;
          if (hit != (r2 < 1.0f)) ++bad[t];
        }
      });
    }
    for (auto& x : th) x.join();
    int nbad = 0;
    for (int b : bad) nbad += b;
    s.check_eq("user geometry: threaded results match the closed form", nbad, 0);

    rtcReleaseScene(outer);
    rtcReleaseScene(inner);
  }

  rtcReleaseDevice(dev);
  return s.report();
}
