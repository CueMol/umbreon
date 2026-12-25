#include "../log.hpp"
#include "render/embree_renderer.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

#include <embree4/rtcore.h>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include "ao/env_dome.hpp"
#include "render/adaptive_aa.hpp"
#include "render/progress_cost_model.hpp"
#include "shading/hit_shader.hpp"
#include "experimental/irradiance_cache/irradiance_cache.hpp"
#include "integrator/pt1/pt1_integrator.hpp"
#include "integrator/pt1/pt1_upsample.hpp"
#include "integrator/pt2/pt2_adaptive.hpp"
#include "integrator/pt2/pt2_glossy.hpp"
#include "integrator/pt2/pt2_reflect.hpp"
#include "integrator/pt2/pt2_spatial.hpp"
#include "render/scene_build.hpp"
#include "render/clip_context.hpp"
#include "shading/secondary_rays.hpp"
#include "shading/transparency.hpp"

namespace umbreon {

// The Embree scene construction (scene_build.hpp), the per-hit shader
// (hit_shader.hpp) and the transparency integrator (transparency.hpp) live in
// the detail namespace; pull it in so the driver below uses them unqualified.
using namespace detail;

namespace {

// Ray query context for the self-face-excluding occlusion test. Derives from
// RTCRayQueryContext (first member, as Embree requires) and carries the set of
// mesh (geomID, primID) hits to REJECT -- the feature edge's own incident faces.
// Embree passes a pointer to this through to the argument filter below.
struct ExcludeFaceContext {
  RTCRayQueryContext base;        // MUST be first (Embree reinterpret_casts it)
  unsigned int meshGeomID;        // the mesh geometry id (RTC_INVALID if none)
  unsigned int baseTriCount;      // de-indexed base tri count (for baked copies)
  const int* faces;               // excluded base triangle ids
  int nFaces;                     // count
  // Freestyle TANGENTIAL-occluder rejection (ViewMapBuilder.cpp: fabs(u*normal) >
  // 0.0001): a hit whose face is grazed nearly edge-on by the QI ray -- |dir . n|
  // <= this cosine -- is NOT a real occluder (it is the silhouette's own grazing
  // surface or a tessellation neighbour the ray skims), so the filter rejects it.
  // This is the SCALE-INVARIANT self-occlusion discriminator that replaces the old
  // distance dead-zone. <= 0 disables it (shadows/AO, which never set it).
  float grazeCosEps;              // reject hit if |dir . normalize(Ng)| <= this
  // Freestyle COINCIDENT-plane skip (GeomUtils::intersectRayPlane == COINCIDENT):
  // a hit whose face PLANE passes through the silhouette point (the QI ray origin)
  // is that point's OWN surface, not a real occluder. The perpendicular distance
  // from the origin to the hit plane is tHit * |dir . normalize(Ng)| (the origin
  // is on the ray, the hit is on its own plane), so a hit with that distance <=
  // this epsilon is coincident (skip). A genuine front occluder a fold-gap away
  // has a large perpendicular distance (count). World units; <= 0 disables.
  float coplanarEps;
};

// Argument intersection filter: reject (do not count) a hit that lands on one of
// the excluded incident faces of the mesh. With rtcOccluded1 + this filter a
// rejected hit leaves the ray un-occluded, so the ray is occluded only by a
// NON-excluded primitive -- exactly Freestyle's "count occluders, skip the
// edge's own/adjacent faces" (ViewMapBuilder.cpp:2152-2195). N==1 here.
void excludeFaceFilter(const RTCFilterFunctionNArguments* args) {
  const auto* ctx = reinterpret_cast<const ExcludeFaceContext*>(args->context);
  if (ctx == nullptr) return;
  const bool doExclude = ctx->nFaces > 0;
  const bool doGraze = ctx->grazeCosEps > 0.0f;
  const bool doCoplanar = ctx->coplanarEps > 0.0f;
  if (!doExclude && !doGraze && !doCoplanar) return;  // nothing to filter
  int* valid = args->valid;
  RTCHitN* hit = args->hit;
  RTCRayN* ray = args->ray;
  for (unsigned int i = 0; i < args->N; ++i) {
    if (valid[i] == 0) continue;  // already invalid
    const unsigned int geomID = RTCHitN_geomID(hit, args->N, i);
    // (1) Self/adjacent FACE exclusion (the edge's own incident mesh triangles).
    if (doExclude && geomID == ctx->meshGeomID) {
      unsigned int primID = RTCHitN_primID(hit, args->N, i);
      if (ctx->baseTriCount > 0) primID %= ctx->baseTriCount;  // undo baked copies
      bool rejected = false;
      for (int k = 0; k < ctx->nFaces; ++k) {
        if (static_cast<unsigned int>(ctx->faces[k]) == primID) {
          valid[i] = 0;  // reject this self-face hit (not an occluder)
          rejected = true;
          break;
        }
      }
      if (rejected) continue;
    }
    // (2) TANGENTIAL (grazing) + (3) COINCIDENT-plane rejection. A face the QI ray
    // hits nearly edge-on (grazing) OR whose plane passes through the silhouette
    // point (coincident) is the silhouette's OWN surface, not a real occluder.
    if (doGraze || doCoplanar) {
      const float nx = RTCHitN_Ng_x(hit, args->N, i);
      const float ny = RTCHitN_Ng_y(hit, args->N, i);
      const float nz = RTCHitN_Ng_z(hit, args->N, i);
      const float dx = RTCRayN_dir_x(ray, args->N, i);
      const float dy = RTCRayN_dir_y(ray, args->N, i);
      const float dz = RTCRayN_dir_z(ray, args->N, i);
      const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
      const float dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (nlen > 0.0f && dlen > 0.0f) {
        // |dir . n| / (|dir||n|): the cosine; and tHit*that-unnormalized-by-|n| is
        // the perpendicular distance from the ray origin to the hit's plane.
        const float dDotN = nx * dx + ny * dy + nz * dz;
        const float c = std::fabs(dDotN) / (nlen * dlen);
        if (doGraze && c <= ctx->grazeCosEps) {
          valid[i] = 0;  // (2) grazed face: not an occluder
          continue;
        }
        if (doCoplanar) {
          // perp dist(origin, plane) = tHit * |dir . n| / |n| (dir already unit).
          const float tHit = RTCRayN_tfar(ray, args->N, i);
          const float perp = tHit * std::fabs(dDotN) / nlen;
          if (perp <= ctx->coplanarEps) valid[i] = 0;  // (3) coincident self-surface
        }
      }
    }
  }
}

// True if the built scene contains a triangle mesh (the GI / AO gate: indirect
// is gathered for mesh hits only, never for flat outline primitives).
bool meshPresent(const detail::BuiltScene& built) {
  for (const detail::GeomRecord& r : built.records)
    if (r.kind == detail::GeomKind::Mesh) return true;
  return false;
}

// True if the built scene contains a REAL CSG primitive (VdW atom ball /
// chemical bond, fromEdge == 0). The pt1 integrator gathers indirect for these
// too, so a mesh-less all-primitive scene still runs the GI post-pass; outline
// decoration (fromEdge == 1) never counts.
bool realCsgPresent(const detail::BuiltScene& built) {
  auto anyReal = [](const std::vector<uint8_t>& fromEdge, std::size_t count) {
    if (fromEdge.empty()) return count > 0;
    for (uint8_t fe : fromEdge)
      if (!fe) return true;
    return false;
  };
  return anyReal(built.sphereFromEdge, built.sphereColor.size()) ||
         anyReal(built.cylFromEdge, built.cylColor.size()) ||
         anyReal(built.cylCapFromEdge, built.cylCapColor.size());
}

// Per-pixel framebuffer store, factored out of the pixel loop VERBATIM (pure
// code move; every statement and gate is unchanged) so the grid and adaptive-AA
// paths share it. Split in two: the shading channels (color/depth + gated GI
// seeds / albedo / AO AOVs) and the edge/fog G-buffer channels (viewZ, normal,
// objectId/materialId/surfAlpha). The adaptive path replicates ONLY the shading
// channels into an unflagged block when the Phase-0 probe owns the G-buffer
// (edges on); everywhere else both halves run, exactly like the grid loop.
void storeShadingChannels(FrameResult& res, const RenderOptions& opt,
                          std::vector<int>& giGroup,
                          std::vector<uint32_t>& giGeom,
                          std::vector<float>& giRefl,
                          std::vector<uint8_t>& giElig,
                          std::vector<float>& reflAmt,
                          std::vector<float>& reflAlpha,
                          std::vector<float>& reflF0,
                          std::vector<float>& reflTan,
                          std::vector<float>& reflAniso, std::size_t pix,
                          const PixelResult& pr) {
  res.color[pix * 4 + 0] = pr.r;
  res.color[pix * 4 + 1] = pr.g;
  res.color[pix * 4 + 2] = pr.b;
  res.color[pix * 4 + 3] = pr.a;
  res.depth[pix] = pr.depth;
  // GI cache seed: world-space first-hit position + per-pixel component /
  // geomID side-channels read by the cache build below.
  if (opt.gi) {
    res.position[pix * 3 + 0] = pr.worldPos.x;
    res.position[pix * 3 + 1] = pr.worldPos.y;
    res.position[pix * 3 + 2] = pr.worldPos.z;
    giGroup[pix] = pr.firstGroup;
    giGeom[pix] = pr.firstGeomID;
    giRefl[pix * 3 + 0] = pr.giReflectance.x;
    giRefl[pix * 3 + 1] = pr.giReflectance.y;
    giRefl[pix * 3 + 2] = pr.giReflectance.z;
    giElig[pix] = pr.giEligible;
    // pt2 traced-reflection amount of the first hit (buffer allocated only
    // when the pass will run; see the reflAmt sizing in render()).
    if (!reflAmt.empty()) reflAmt[pix] = pr.reflectivity;
    // GGX lobe alpha of the traced reflection (glossy pass pixel ownership;
    // 0 = mirror). Allocated only under pt2Glossy.
    if (!reflAlpha.empty()) reflAlpha[pix] = pr.reflAlpha;
    // Fresnel F0 of the traced reflection (principled; (1,1,1) = the
    // bitwise-neutral POV value). Allocated only when the scene carries a
    // principled material.
    if (!reflF0.empty()) {
      reflF0[pix * 3 + 0] = pr.reflF0.x;
      reflF0[pix * 3 + 1] = pr.reflF0.y;
      reflF0[pix * 3 + 2] = pr.reflF0.z;
    }
    // Anisotropy frame of the glossy lobe (principled sphere/cylinder;
    // zero tangent / aspect 1 = isotropic pixel). Allocated only when an
    // anisotropic principled primitive exists.
    if (!reflTan.empty()) {
      reflTan[pix * 3 + 0] = pr.reflTangent.x;
      reflTan[pix * 3 + 1] = pr.reflTangent.y;
      reflTan[pix * 3 + 2] = pr.reflTangent.z;
      reflAniso[pix] = pr.reflAspect;
    }
  }
  // Albedo guide (denoiser demodulation or AO AOV dump). Written whenever the
  // buffer was allocated above (wantAlbedoGuide).
  if (!res.albedo.empty()) {
    res.albedo[pix * 3 + 0] = pr.albedo.x;
    res.albedo[pix * 3 + 1] = pr.albedo.y;
    res.albedo[pix * 3 + 2] = pr.albedo.z;
  }
  // AO AOVs: contact/shape + bent normal + mean occluder distance.
  if (opt.aoWriteAov) {
    res.bentNormal[pix * 3 + 0] = pr.bentNormal.x;
    res.bentNormal[pix * 3 + 1] = pr.bentNormal.y;
    res.bentNormal[pix * 3 + 2] = pr.bentNormal.z;
    res.contactAo[pix] = pr.contactAo;
    res.shapeAo[pix] = pr.shapeAo;
    res.avgHitDist[pix] = pr.avgHitDist;
  }
  // Coarse-AO fallback mask (debug AOV): written whenever allocated
  // (aoResDiv > 1 with aoResDebug on).
  if (!res.aoPatchMask.empty())
    res.aoPatchMask[pix] = static_cast<float>(pr.aoPatched);
  // Tone-hatching AOVs: first-hit tone + coverage mask, written whenever
  // allocated (hatch.enable). Shading channels, so the adaptive-AA replicated
  // path carries them exactly like the AO AOVs above.
  if (!res.hatchTone.empty()) {
    res.hatchTone[pix] = pr.hatchTone;
    res.hatchMask[pix] = static_cast<float>(pr.hatchHit);
    if (!res.hatchUv.empty() && pr.hatchUvValid) {
      res.hatchUv[pix * 2 + 0] = pr.hatchUv[0];
      res.hatchUv[pix * 2 + 1] = pr.hatchUv[1];
    }
    if (!res.hatchGroup.empty())
      res.hatchGroup[pix] =
          (pr.firstGroup >= 0 && pr.firstGroup < 0xFFFF)
              ? static_cast<std::uint16_t>(pr.firstGroup)
              : 0xFFFFu;
  }
}

void storeGBufChannels(FrameResult& res, const RenderOptions& opt,
                       std::size_t pix, const PixelResult& pr) {
  // Plane eye-z store: written whenever allocated (edges or fog).
  if (!res.viewZ.empty()) res.viewZ[pix] = pr.viewZ;
  // Normal: written whenever allocated (edge pass or AO AOV dump).
  if (!res.normal.empty()) {
    res.normal[pix * 3 + 0] = pr.worldNormal.x;
    res.normal[pix * 3 + 1] = pr.worldNormal.y;
    res.normal[pix * 3 + 2] = pr.worldNormal.z;
  }
  // Remaining edge G-buffer: gated so the default path writes nothing extra.
  if (opt.strokeEdges.enable) {
    res.objectId[pix] = pr.objectId;
    res.materialId[pix] = pr.materialId;
    res.surfAlpha[pix] = pr.firstOpacity;
    if (!res.clipCut.empty()) {
      res.clipCut[pix] = pr.clipCut;
      res.clipNearVz[pix] = pr.clipNearVz;
      res.clipFarVz[pix] = pr.clipFarVz;
    }
  }
}

void storePixelResult(FrameResult& res, const RenderOptions& opt,
                      std::vector<int>& giGroup, std::vector<uint32_t>& giGeom,
                      std::vector<float>& giRefl, std::vector<uint8_t>& giElig,
                      std::vector<float>& reflAmt,
                      std::vector<float>& reflAlpha,
                      std::vector<float>& reflF0,
                      std::vector<float>& reflTan,
                      std::vector<float>& reflAniso, std::size_t pix,
                      const PixelResult& pr) {
  storeShadingChannels(res, opt, giGroup, giGeom, giRefl, giElig, reflAmt,
                       reflAlpha, reflF0, reflTan, reflAniso, pix, pr);
  storeGBufChannels(res, opt, pix, pr);
}

}  // namespace

EmbreeRenderer::~EmbreeRenderer() { releaseEmbree(); }

void EmbreeRenderer::releaseEmbree() {
  if (scene_) {
    rtcReleaseScene(scene_);
    scene_ = nullptr;
  }
  if (capScene_) {
    rtcReleaseScene(capScene_);
    capScene_ = nullptr;
  }
  // after the scenes: their callbacks read it
  delete clip_;
  clip_ = nullptr;
  if (device_) {
    // A shared device belongs to the caller (setSharedDevice); only a device
    // this renderer created is released here.
    if (device_ != sharedDevice_) rtcReleaseDevice(device_);
    device_ = nullptr;
  }
}

bool EmbreeRenderer::occluded(const Vec3& p, const Vec3& q,
                              const int* excludeFaces, int nExclude, float eps,
                              float grazeCosEps, float coplanarEps) const {
  if (!scene_) return false;  // no live BVH (edges/visibility not built)
  const Vec3 d = q - p;
  const float len = length(d);
  if (len <= 0.0f) return false;
  const Vec3 dir = {d.x / len, d.y / len, d.z / len};
  // Trim both ends to the OPEN interval (0, raylength): a tiny absolute+relative
  // epsilon clears the surface the ray leaves and excludes the target itself.
  // Self-occlusion is handled by the FACE exclusion + TANGENTIAL rejection in the
  // filter (Freestyle), so this is only a small numerical guard -- it must NOT be
  // sized to swallow a nearby occluder (the ortho QI ray therefore uses a physical,
  // not fixed-huge, length so eps*len stays small; see qiOccludedAt).
  const float tnear = std::max(eps * len, eps);
  const float tfar = len * (1.0f - eps);
  if (tnear >= tfar) return false;

  // Plain any-hit test only when NO filter stage is needed (no self-faces to
  // exclude AND no tangential AND no coincident-plane rejection -- e.g. a non-QI
  // caller like shadows/AO).
  if ((excludeFaces == nullptr || nExclude == 0 ||
       meshGeomID_ == static_cast<unsigned int>(-1)) &&
      grazeCosEps <= 0.0f && coplanarEps <= 0.0f)
    return detail::occluded(scene_, p, dir, tnear, tfar);

  // Filtered any-hit test: the argument filter rejects (a) hits on the edge's own
  // incident mesh faces and (b) faces grazed nearly edge-on (Freestyle self-face
  // exclusion + tangential-occluder rejection), so neither is counted as an
  // occluder.
  RTCRay r;
  r.org_x = p.x;
  r.org_y = p.y;
  r.org_z = p.z;
  r.dir_x = dir.x;
  r.dir_y = dir.y;
  r.dir_z = dir.z;
  r.tnear = tnear;
  r.tfar = tfar;
  r.mask = 0xFFFFFFFFu;
  r.flags = 0;
  r.time = 0.0f;

  ExcludeFaceContext ctx;
  rtcInitRayQueryContext(&ctx.base);
  ctx.meshGeomID = meshGeomID_;
  ctx.baseTriCount = meshBaseTriCount_;
  ctx.faces = excludeFaces;
  ctx.nFaces = (excludeFaces != nullptr &&
                meshGeomID_ != static_cast<unsigned int>(-1))
                   ? nExclude
                   : 0;
  ctx.grazeCosEps = grazeCosEps;
  ctx.coplanarEps = coplanarEps;

  RTCOccludedArguments oargs;
  rtcInitOccludedArguments(&oargs);
  oargs.flags = RTC_RAY_QUERY_FLAG_INVOKE_ARGUMENT_FILTER;
  oargs.filter = excludeFaceFilter;
  oargs.context = &ctx.base;

  rtcOccluded1(scene_, &r, &oargs);
  return r.tfar < 0.0f;  // a NON-excluded occluder was found
}

namespace {

// ---------------------------------------------------------------------------
// Cold per-frame phases of EmbreeRenderer::render(), factored out of the
// monolithic body. All run once per frame; the hot primary-ray pixel loop
// stays inline in render() (its inlining context is part of the bit-exact
// guarantee).

// Camera basis (POV orthographic framing) + projection half-extents.
struct CameraBasis {
  Vec3 dir, right, trueUp;
  float halfW = 0.0f, halfH = 0.0f;
  // Perspective fallback half-extents at unit distance from the image plane.
  float persHalfW = 0.0f, persHalfH = 0.0f;
};

CameraBasis computeCameraBasis(const Camera& cam, int W, int H) {
  CameraBasis cb;
  const float aspect = static_cast<float>(W) / static_cast<float>(H);
  cb.dir = normalize(cam.direction);
  cb.right = normalize(cross(cb.dir, cam.up));
  cb.trueUp = normalize(cross(cb.right, cb.dir));
  cb.halfH = cam.height * 0.5f;
  cb.halfW = cb.halfH * aspect;
  cb.persHalfH = std::tan(radians(cam.fovy) * 0.5f);
  cb.persHalfW = cb.persHalfH * aspect;
  return cb;
}

// The camera basis in the form the pt1 G-buffer tracer consumes (also reused
// by the coarse-AO pre-pass).
detail::Pt1CameraBasis toPt1Basis(const Camera& cam, const CameraBasis& cb) {
  detail::Pt1CameraBasis camb;
  camb.position = cam.position;
  camb.dir = cb.dir;
  camb.right = cb.right;
  camb.trueUp = cb.trueUp;
  camb.orthographic = cam.orthographic;
  camb.halfW = cb.halfW;
  camb.halfH = cb.halfH;
  camb.persHalfW = cb.persHalfW;
  camb.persHalfH = cb.persHalfH;
  return camb;
}

// Does any material in the scene select the principled shading model?
// Drives the pt2 specular-channel allocation and the non-pt2 advisory below;
// a plain scan, so POV-only scenes pay one pass over the material lists.
bool sceneHasPrincipled(const Scene& scene) {
  if (scene.mesh.material.model == ShadingModel::Principled) return true;
  for (const Material& m : scene.mesh.materials)
    if (m.model == ShadingModel::Principled) return true;
  for (const Sphere& s : scene.spheres)
    if (s.material.model == ShadingModel::Principled) return true;
  for (const Cylinder& c : scene.cylinders)
    if (c.material.model == ShadingModel::Principled) return true;
  return false;
}

// Anisotropic principled primitives (spheres/cylinders): drives the E_spec
// tangent-frame buffer allocation. Mesh materials are excluded -- mesh
// anisotropy is inert until a per-vertex tangent attribute exists.
bool sceneHasPrincipledAniso(const Scene& scene) {
  auto aniso = [](const Material& m) {
    return m.model == ShadingModel::Principled && m.pbr.anisotropy != 0.0f;
  };
  for (const Sphere& s : scene.spheres)
    if (aniso(s.material)) return true;
  for (const Cylinder& c : scene.cylinders)
    if (aniso(c.material)) return true;
  return false;
}

// POV-native lights (direction the light travels -> direction to light), plus
// the optional environment dome fill (opt.envLights > 0): a hemisphere of
// distant diffuse-only lights around the camera-forward axis, meant to be
// used together with AO (estimator in ao/env_dome.hpp).
std::vector<Light> buildSceneLights(const Scene& scene,
                                    const RenderOptions& opt,
                                    const CameraBasis& cb) {
  std::vector<Light> lights;
  lights.reserve(scene.lights.size());
  for (const DistantLight& dl : scene.lights) {
    Light l;
    l.L = normalize(Vec3{-dl.direction.x, -dl.direction.y, -dl.direction.z});
    l.color = Vec3{dl.color.x * dl.intensity, dl.color.y * dl.intensity,
                   dl.color.z * dl.intensity};
    l.highlight = dl.castsHighlight;
    // Soft-shadow angular radius (0 = hard). PRECEDENCE: under pt2 a
    // per-light scene AREA radius (POV area_light via SpecLighting), when
    // present, wins over the global option; everything else -- pt1/cache
    // (their sample streams, and therefore byte-exact outputs, must stay
    // untouched by area scenes), pt2 without a scene radius, and the env
    // dome lights (env_dome.hpp) -- uses radians(opt.lightRadius). The
    // radius only shapes the penumbra of rays that are cast at all: with
    // opt.shadows off neither the direct pass (shading.hpp:shadowsOn) nor
    // the pt2 gather NEE (pt1_gather.hpp:p.shadows) casts shadow rays, so a
    // scene-carried radius cannot keep shadow work alive against the UI
    // switch. Note the adaptive-AA soft-shadow boost keys off
    // opt.lightRadius alone (not l.radius), a known minor inconsistency.
    l.radius = (opt.giIntegrator == 2 && dl.angularRadius > 0.0f)
                   ? dl.angularRadius
                   : radians(opt.lightRadius);
    lights.push_back(l);
  }
  buildEnvDomeLights(lights, opt, cb.dir, cb.right, cb.trueUp);
  return lights;
}

// Frame color/depth buffers + conditional AOV allocation. Every AOV is sized
// ONLY when a feature needs it, so the default path touches no extra memory
// and stays byte-identical.
void allocateFrameBuffers(const Scene& scene, const RenderOptions& opt, int W,
                          int H, FrameResult& res) {
  res.width = W;
  res.height = H;
  res.color.assign(static_cast<std::size_t>(W) * H * 4, 0.0f);
  res.depth.assign(static_cast<std::size_t>(W) * H, 0.0f);
  // Edge G-buffer AOVs: allocated ONLY when edges are enabled. With edges off
  // these stay empty, so no extra memory is touched and the output path is
  // byte-identical to the no-edge render. The plane eye-z (`viewZ`) is also the
  // depth that linear fog needs, so it is additionally allocated when fog is on.
  {
    const std::size_t npix = static_cast<std::size_t>(W) * H;
    if (opt.strokeEdges.enable || scene.fog.enabled)
      res.viewZ.assign(npix, 0.0f);
    if (opt.strokeEdges.enable) {
      res.objectId.assign(npix, 0xFFFFFFFFu);
      res.materialId.assign(npix, 0xFFFFFFFFu);
      res.surfAlpha.assign(npix, 1.0f);
      // Clip-cut G-buffer: only when the scene's view-clip planes are set.
      if (scene.clipEnabled()) {
        res.clipCut.assign(npix, 0);
        res.clipNearVz.assign(npix, 0.0f);
        res.clipFarVz.assign(npix, 0.0f);
      }
    }
    // normal doubles as the OIDN guide / cache spatial key, so it is allocated
    // for the edge pass OR the AO AOV dump. The remaining AO AOVs (albedo, the
    // contact/shape split, bent normal, mean occluder distance) ride aoWriteAov.
    if (opt.strokeEdges.enable || opt.aoWriteAov)
      res.normal.assign(npix * 3, 0.0f);
    // Albedo is the denoiser's demodulation guide as well as an AO AOV, so it is
    // allocated whenever the GI denoise pass will demodulate by it (not only on an
    // explicit AOV dump). The hatch pass also reads it when its base or ink
    // derives from the first-hit albedo.
    const bool wantAlbedoGuide =
        opt.aoWriteAov ||
        (opt.gi && opt.denoiser != 0 && opt.denoiseDemodulateAlbedo) ||
        (opt.hatch.enable && opt.hatch.needsAlbedo());
    if (wantAlbedoGuide) res.albedo.assign(npix * 3, 0.0f);
    if (opt.aoWriteAov) {
      res.bentNormal.assign(npix * 3, 0.0f);
      res.contactAo.assign(npix, 1.0f);
      res.shapeAo.assign(npix, 1.0f);
      res.avgHitDist.assign(npix, 0.0f);
    }
    // Tone-hatching AOVs (--hatch): first-hit shading tone + coverage mask,
    // consumed by applyHatch after the downsample. Tone init 1.0 = paper side
    // (background pixels are masked out anyway), mask init 0.0 = background.
    // The per-section style id buffer only exists when a per-section table
    // was configured (hi-res, never downsampled; 0xFFFF = background).
    if (opt.hatch.enable) {
      res.hatchTone.assign(npix, 1.0f);
      res.hatchMask.assign(npix, 0.0f);
      if (!scene.groupHatchStyle.empty())
        res.hatchGroup.assign(npix, 0xFFFFu);
      // Surface parameterization for the marks. Host-supplied UV is filled
      // by the caller, so allocate for it too (zero = "no UV here").
      if (opt.hatch.uvSource != HatchUvSource::Screen)
        res.hatchUv.assign(npix * 2, 0.0f);
    }
    // GI working buffers: world-space first-hit position (gather seed key) and
    // the interpolated indirect (E, also the denoise target). The normal AOV is
    // also needed as the gather seed normal, so allocate it for the GI path too
    // (harmless: written from the same N, no color change). The record-density
    // viz and the gather-occlusion map are debug-only AOVs (never read by the
    // render itself), so they ride the explicit giWriteAov gate: at production
    // resolutions they alone cost hundreds of MB.
    if (opt.gi) {
      if (res.normal.empty()) res.normal.assign(npix * 3, 0.0f);
      res.position.assign(npix * 3, 0.0f);
      res.indirect.assign(npix * 3, 0.0f);
      if (opt.giWriteAov) {
        res.giRecordViz.assign(npix * 3, 0.0f);
        res.giOcclusion.assign(npix, 0.0f);
      }
    }
  }
  res.effectiveTriangles = scene.effectiveTriangles();
}

  // Everything the per-hit shader reads, gathered once.
  // --- coarse-grid AO (--ao-res out): gather the AO once per coarse cell on a
  // private low-res first-hit G-buffer (the pt1 reduced-grid pattern) BEFORE
  // the pixel loop; hits then interpolate it via ShadeContext::coarseAo with
  // an exact inline fallback at the rims. aoResDiv was resolved (sentinel ->
  // supersample factor, gi fallback) by renderFrame; <= 1 = inline, no work.
std::unique_ptr<CoarseAoGrid> runCoarseAoPrepass(
    const Scene& scene, const RenderOptions& opt, const BuiltScene& built,
    const Mesh& m, const CameraBasis& cb, int W, int H, FrameResult& res) {
  std::unique_ptr<CoarseAoGrid> aoGrid;
  if (opt.aoResDiv > 1 && opt.aoSamples > 0 &&
      (meshPresent(built) || realCsgPresent(built))) {
    const auto ta0 = std::chrono::high_resolution_clock::now();
    const int div = opt.aoResDiv;
    const int hw = (W + div - 1) / div, hh = (H + div - 1) / div;
    const detail::Pt1CameraBasis camb = toPt1Basis(scene.camera, cb);
    detail::IrradianceCacheParams tp;  // the tracer reads scene/built/mesh only
    tp.scene = built.scene;
    tp.built = &built;
    tp.mesh = &m;
    detail::Pt1GBuffer g;
    detail::tracePt1GBuffer(tp, camb, hw, hh, g);
    aoGrid = std::make_unique<CoarseAoGrid>();
    buildCoarseAoGrid(built.scene, opt, hw, hh, g.position.data(),
                      g.normal.data(), g.geomNormal.data(), g.depth.data(),
                      g.hit.data(), *aoGrid);
    const auto ta1 = std::chrono::high_resolution_clock::now();
    res.aoCoarseSeconds = std::chrono::duration<double>(ta1 - ta0).count();
    if (opt.aoResDebug)
      res.aoPatchMask.assign(static_cast<std::size_t>(W) * H, 0.0f);
  }
  return aoGrid;
}

// pt1 diffuse-GI post-pass (opt.giIntegrator == 1): per-pixel path-traced
// gather on a reduced grid, denoise, joint-bilateral upsample, silhouette-rim
// patch, then the [E] composite L += giIntensity * giReflectance * E.
// `budget` slices the GlobalIllum phase's progress units across those
// sub-stages; every slice is inert when the caller passed no RenderProgress.
void runPt1GiPass(const Scene& scene, const RenderOptions& opt,
                  const BuiltScene& built, const Mesh& m,
                  const std::vector<Light>& lights, const Vec3& ambLight,
                  const Vec3& aoUpAxis, const CameraBasis& cb, int W, int H,
                  const std::vector<float>& giRefl,
                  const std::vector<uint8_t>& giElig,
                  const std::vector<float>& reflAmt,
                  const std::vector<float>& reflAlpha,
                  const std::vector<float>& reflF0,
                  const std::vector<float>& reflTan,
                  const std::vector<float>& reflAniso, FrameResult& res,
                  const detail::GiProgressBudget& budget) {
    // Env-dome lights are DIRECT distant lights; the pt1 gather also collects
    // the sky through its miss term, so the combination counts the sky twice.
    if (opt.envLights > 0)
      umbreon::logMessage(umbreon::LogLevel::Warning,
                   "--integrator pt1 with env-dome lights (--env-light"
                   " %d) double-counts the sky energy; use the gather sky "
                   "(--sky/--sky-radiance) instead",
                   opt.envLights);
    const Aabb b = scene.mesh.bounds();
    const float diag = b.valid() ? b.diagonal() : 1.0f;
    detail::IrradianceCacheParams gp;
    gp.scene = built.scene;
    gp.built = &built;
    gp.mesh = &m;
    gp.lights = &lights;
    gp.ambLight = ambLight;
    gp.envUp = aoUpAxis;
    // Gather sky: uniform (sky == ground == --sky-radiance; the all-white
    // default matches the cache's environment exactly) or gradient (zenith =
    // --sky-radiance, ground = --ao-ground). Radiance = this tint * ambLight *
    // --gi-env-intensity, evaluated ONLY at gather misses (see pt1_design.md).
    {
      const Vec3 skyR{opt.pt1SkyRadiance[0], opt.pt1SkyRadiance[1],
                      opt.pt1SkyRadiance[2]};
      gp.skyColor = skyR;
      gp.groundColor = (opt.pt1SkyMode == 1)
                           ? Vec3{opt.aoGroundColor[0], opt.aoGroundColor[1],
                                  opt.aoGroundColor[2]}
                           : skyR;
    }
    gp.envIntensity = opt.giEnvIntensity;
    gp.samples = std::max(1, opt.pt1Spp);
    // Path length for the pt1 gather walk (--gi-bounces; 1 = classic
    // one-bounce). Unlike the cache's prevCache interpolation stages, pt1
    // continues each path with one cosine-sampled ray per vertex.
    gp.bounces = std::max(1, opt.giBounces);
    // Unlike the cache (which truncates at 0.1 * diag for concavity contrast),
    // pt1 is the ground-truth reference: gather to infinity unless the user
    // caps it explicitly.
    gp.maxDistance = (opt.giMaxDistance > 0.0f)
                         ? opt.giMaxDistance
                         : std::numeric_limits<float>::infinity();
    gp.spacing = diag * 0.007f;  // unused by the per-pixel gather; keep valid
    // Gather NEE shadow rays: only pt2 honors the direct pass's composite
    // shadow switch (hit_shader.hpp:shadowsActive -- env dome lights imply
    // shadows). pt1 is the FROZEN anchor: its gather stays always-shadowed
    // regardless of opt.shadows so its output never moves.
    gp.shadows =
        (opt.giIntegrator == 2) ? (opt.shadows || opt.envLights > 0) : true;

    const int spp = std::max(1, opt.pt1Spp);
    detail::Pt1RayStats rayStats;
    // pt2 (giIntegrator == 2) layers its extensions onto this same pass: the
    // Owen-scrambled Sobol / blue-noise sampler and emissive-at-bounce are
    // grid-level opt-ins resolved per pixel inside gatherPt1Grid. pt1 passes
    // null and stays bit-identical.
    detail::Pt2GatherCfg pt2CfgStorage;
    const detail::Pt2GatherCfg* pt2Cfg = nullptr;
    const bool pt2Restir = (opt.giIntegrator == 2) && opt.pt2Rounds > 0;
    // Adaptive spp needs a meaningful half-split estimate (spp >= 2) and does
    // not compose with the reservoir bookkeeping (mutually exclusive).
    const bool pt2Adapt = (opt.giIntegrator == 2) && opt.pt2Adaptive &&
                          !pt2Restir && spp >= 2;
    const int pt2AdaptExtra =
        pt2Adapt ? spp * (std::max(2, opt.pt2AdaptiveMul) - 1) : 0;
    if ((opt.giIntegrator == 2) && opt.pt2Adaptive && pt2Restir)
      umbreon::logMessage(umbreon::LogLevel::Warning,
                   "--pt2-adaptive is ignored with --pt2-rounds > 0 "
                   "(reservoirs do not compose with the two-pass merge)");
    // ReSTIR reservoirs live on the gather grid, sized in each branch below.
    std::vector<detail::Pt2Reservoir> reservoirs;
    detail::Pt2SpatialParams sparams;
    // Emissive NEE (pt2 stage 3 + CSG emitters): built once per GI pass;
    // empty when nothing emits (no emissive mesh material, no emissive REAL
    // CSG primitive), which disables both the NEE draws and the MIS
    // weighting (bit-exact with the pre-NEE pt2).
    detail::Pt2EmissiveLights emissiveLights;
    if (opt.giIntegrator == 2) {
      pt2CfgStorage.pattern = opt.pt2Pattern;
      pt2CfgStorage.emissive = opt.pt2Emissive;
      if (opt.pt2Emissive && opt.pt2EmissiveNee) {
        emissiveLights = detail::pt2BuildEmissiveLights(m, scene);
        if (!emissiveLights.empty()) {
          pt2CfgStorage.emissiveLights = &emissiveLights;
          umbreon::logMessage(umbreon::LogLevel::Info,
                       "pt2: emissive NEE over %zu triangle(s) + %zu CSG "
                       "record(s)",
                       emissiveLights.tris.size(),
                       emissiveLights.csg.size());
        }
      }
      pt2Cfg = &pt2CfgStorage;
      sparams.rounds = opt.pt2Rounds;
      sparams.radius = opt.pt2Radius;
      sparams.unbiased = opt.pt2Unbiased;
      sparams.mCap = opt.pt2MCap;
      sparams.wClamp = opt.pt2WClamp;
      sparams.seedMix = detail::hashU32(opt.pt1Seed);
      sparams.scene = built.scene;
    }
    const char* giTag = (opt.giIntegrator == 2) ? "pt2" : "pt1";
    // Adaptive-spp refinement, shared by the reduced-grid and full-res paths.
    // The base gather has already filled E/occ (means over spp) and halfE
    // (sums over the first spp/2). Mask, dilate twice (5x5 reach), re-gather
    // the masked pixels CONTINUING their sample sequences, merge as a
    // weighted mean. Pure functions of completed buffers at every step, so
    // the 2-pass determinism argument holds.
    std::vector<float> adaptHalfE;
    auto adaptiveRefine = [&](int gw, int gh, const float* pos,
                              const float* nrm, const float* gnrm,
                              const uint8_t* elig, const float* dep,
                              std::vector<float>& E, std::vector<float>& occ) {
      pt2CfgStorage.halfE = nullptr;
      std::vector<uint8_t> amask, tmp;
      detail::pt2AdaptiveMask(gw, gh, E, adaptHalfE, elig, spp,
                              opt.pt2AdaptiveThresh, amask);
      detail::pt2DilateMask(gw, gh, amask, elig, tmp);
      detail::pt2DilateMask(gw, gh, tmp, elig, amask);
      std::size_t nref = 0;
      for (uint8_t v : amask) nref += v;
      if (nref == 0) return;
      pt2CfgStorage.sampleIndexOffset = spp;
      std::vector<float> Er, occr;
      detail::gatherPt1Grid(gp, gw, gh, pos, nrm, gnrm, amask.data(), dep,
                            pt2AdaptExtra, opt.pt1Seed, diag, Er, occr,
                            opt.pt1Ld, opt.pt1Clamp, &rayStats,
                            &budget.gather, pt2Cfg);
      pt2CfgStorage.sampleIndexOffset = 0;
      detail::pt2MergeRefined(gw, gh, amask, spp, pt2AdaptExtra, Er, occr, E,
                              occ);
      umbreon::logMessage(umbreon::LogLevel::Info,
                   "pt2: adaptive refined %zu px (%.1f%% of grid) with +%d "
                   "spp",
                   nref,
                   100.0 * static_cast<double>(nref) /
                       (static_cast<double>(gw) * gh),
                   pt2AdaptExtra);
    };
    // Gather-eligible mask, set per pixel by the hit shader: mesh hits and
    // REAL CSG primitives (atom balls / bonds); outline decoration and the
    // background stay 0. Unlike the cache's geomID/kind gate this is primID-
    // aware, which the fromEdge distinction requires.
    const std::vector<uint8_t>& eligible = giElig;

    // Gather-grid divisor k relative to the RENDER grid (which is the
    // supersampled hi-res W x H). Legacy (pt1GatherDiv == 0) derives 1 or 2
    // from pt1HalfRes; the -1 "output resolution" sentinel was resolved to
    // the supersample factor in renderFrame. k == 2 reproduces the historical
    // half-res grid exactly ((W+1)/2 == ceil(W/2)).
    int gatherDiv = opt.pt1GatherDiv;
    if (gatherDiv == 0) gatherDiv = opt.pt1HalfRes ? 2 : 1;
    if (gatherDiv < 1) gatherDiv = 1;

    std::vector<float> Ebuf, occBuf;
    if (gatherDiv > 1) {
      // Reduced gather grid: shoot one primary ray per low-grid pixel center
      // (the two grids share the same normalized [-1,1] plane) into a private
      // G-buffer, gather and denoise there, then joint-bilateral-upsample E
      // to the render grid.
      const int hw = (W + gatherDiv - 1) / gatherDiv,
                hh = (H + gatherDiv - 1) / gatherDiv;
      const detail::Pt1CameraBasis camb = toPt1Basis(scene.camera, cb);
      detail::Pt1GBuffer g;
      std::vector<float> Eh, occh;
      const auto tg0 = std::chrono::high_resolution_clock::now();
      detail::tracePt1GBuffer(gp, camb, hw, hh, g, &rayStats, &budget.gbuffer);
      budget.gbuffer.finish();
      if (pt2Restir) {
        reservoirs.assign(static_cast<std::size_t>(hw) * hh,
                          detail::Pt2Reservoir{});
        pt2CfgStorage.reservoirs = reservoirs.data();
      }
      if (pt2Adapt) {
        adaptHalfE.assign(static_cast<std::size_t>(hw) * hh * 3, 0.0f);
        pt2CfgStorage.halfE = adaptHalfE.data();
        pt2CfgStorage.sppLayoutTotal =
            static_cast<uint32_t>(spp + pt2AdaptExtra);
      }
      // The private G-buffer carries the geometric normal, so the gather's
      // below-horizon guard is exact here (full-res mode approximates Ng = N).
      detail::gatherPt1Grid(gp, hw, hh, g.position.data(), g.normal.data(),
                            g.geomNormal.data(), g.hit.data(), g.depth.data(),
                            spp, opt.pt1Seed, diag, Eh, occh, opt.pt1Ld,
                            opt.pt1Clamp, &rayStats, &budget.gather, pt2Cfg);
      if (pt2Adapt) {
        adaptiveRefine(hw, hh, g.position.data(), g.normal.data(),
                       g.geomNormal.data(), g.hit.data(), g.depth.data(), Eh,
                       occh);
        pt2CfgStorage.sppLayoutTotal = 0;  // edge patch lays out its own spp
      }
      budget.gather.finish();
      if (pt2Restir) {
        // ReSTIR spatial rounds + resolve overwrite Eh with the resampled
        // estimate BEFORE the denoise (the whole point: cleaner OIDN input).
        detail::pt2SpatialResampleAndResolve(
            hw, hh, g.position.data(), g.normal.data(), g.depth.data(),
            g.hit.data(), reservoirs, sparams, Eh, &budget.spatial);
        // The edge patch below re-gathers rim pixels WITHOUT reservoirs.
        pt2CfgStorage.reservoirs = nullptr;
      }
      budget.spatial.finish();
      const auto tg1 = std::chrono::high_resolution_clock::now();
      res.pt1Timing.gather = std::chrono::duration<double>(tg1 - tg0).count();

      if (opt.pt1Denoise) {
        const auto td0 = std::chrono::high_resolution_clock::now();
        res.pt1DenoiserUsed =
            detail::denoisePt1E(hw, hh, Eh, g.albedo.data(), g.normal.data(),
                                g.position.data(), opt, &budget.denoise);
        const auto td1 = std::chrono::high_resolution_clock::now();
        res.pt1Timing.denoise =
            std::chrono::duration<double>(td1 - td0).count();
      }
      budget.denoise.finish();

      const auto tu0 = std::chrono::high_resolution_clock::now();
      // At k <= 2 keep the historical 2x2-quad-only fallback (byte-identical
      // legacy half-res); coarser grids widen the all-invalid-quad fallback
      // search so sub-k-pixel features keep SOME indirect instead of none.
      std::atomic<uint64_t> upsampleHoles{0};
      std::vector<uint8_t> needsPatch;
      detail::upsampleJointBilateral(
          W, H, res.normal.data(), res.depth.data(), eligible.data(), g, Eh,
          occh, opt.pt1UpsampleNormalPow, opt.pt1UpsampleDepthScale, Ebuf,
          occBuf, gatherDiv <= 2 ? 0 : gatherDiv, &upsampleHoles,
          opt.pt1EdgePatch ? &needsPatch : nullptr,
          opt.pt1EdgePatchThresh, &budget.upsample);
      budget.upsample.finish();
      const uint64_t holes = upsampleHoles.load(std::memory_order_relaxed);
      if (holes > 0 && !opt.pt1EdgePatch)
        umbreon::logMessage(umbreon::LogLevel::Warning,
                     "%s: %llu eligible pixel(s) found no valid gather "
                     "sample in the upsample window (thin features at 1/%d "
                     "gather res lose their indirect)",
                     giTag, static_cast<unsigned long long>(holes), gatherDiv);
      const auto tu1 = std::chrono::high_resolution_clock::now();
      res.pt1Timing.upsample = std::chrono::duration<double>(tu1 - tu0).count();

      // Silhouette-rim patch: the masked pixels have NO compatible low-res
      // sample (their surface is unrepresented in their upsample window), so
      // the copied/zero E above is wrong there. Re-gather exactly those
      // pixels at full resolution -- typically a few percent of the frame --
      // and overwrite. The patched E skips the low-grid denoise (it never
      // belonged to that field); rim noise at low spp is the tradeoff for
      // removing the dark-rim artifact, judged via the comparison images.
      if (opt.pt1EdgePatch && !needsPatch.empty()) {
        std::size_t patchCount = 0;
        for (std::size_t i = 0; i < needsPatch.size(); ++i)
          patchCount += needsPatch[i];
        if (patchCount > 0) {
          const auto tp0 = std::chrono::high_resolution_clock::now();
          // Oversample the patched pixels (they skip the low-grid denoise, so
          // buy the variance down with spp instead -- the set is tiny).
          const int patchSpp =
              spp * std::max(1, opt.pt1EdgePatchSppMul);
          std::vector<float> Ep, occp;
          detail::gatherPt1Grid(gp, W, H, res.position.data(),
                                res.normal.data(), /*geomNormal=*/nullptr,
                                needsPatch.data(), res.depth.data(), patchSpp,
                                opt.pt1Seed, diag, Ep, occp, opt.pt1Ld,
                                opt.pt1Clamp, &rayStats, &budget.edgePatch,
                                pt2Cfg);
          for (std::size_t i = 0; i < needsPatch.size(); ++i) {
            if (!needsPatch[i]) continue;
            Ebuf[i * 3 + 0] = Ep[i * 3 + 0];
            Ebuf[i * 3 + 1] = Ep[i * 3 + 1];
            Ebuf[i * 3 + 2] = Ep[i * 3 + 2];
            occBuf[i] = occp[i];
          }
          // Blend the patched rims into the surrounding (denoised, upsampled)
          // field with the same normal/depth guides -- keeps the raw value
          // where no neighbor is compatible, so no cross-silhouette leakage.
          detail::smoothPatchedPixels(
              W, H, needsPatch, res.normal.data(), res.depth.data(),
              eligible.data(), opt.pt1UpsampleNormalPow,
              opt.pt1UpsampleDepthScale, /*radius=*/2, Ebuf, occBuf);
          const auto tp1 = std::chrono::high_resolution_clock::now();
          res.pt1Timing.gather +=
              std::chrono::duration<double>(tp1 - tp0).count();
          umbreon::logMessage(umbreon::LogLevel::Info,
                       "%s: edge patch re-gathered %zu rim pixel(s) "
                       "(%.1f%% of grid) at full res",
                       giTag, patchCount,
                       100.0 * static_cast<double>(patchCount) /
                           static_cast<double>(needsPatch.size()));
        }
      }
      // The rim set is only known after the upsample, so the patch slice can
      // never be budgeted exactly -- and it is skipped entirely when no rim
      // needed one. Consume the slice either way so the phase still lands on 1.
      budget.edgePatch.finish();
    } else {
      const auto tg0 = std::chrono::high_resolution_clock::now();
      if (pt2Restir) {
        reservoirs.assign(static_cast<std::size_t>(W) * H,
                          detail::Pt2Reservoir{});
        pt2CfgStorage.reservoirs = reservoirs.data();
      }
      if (pt2Adapt) {
        adaptHalfE.assign(static_cast<std::size_t>(W) * H * 3, 0.0f);
        pt2CfgStorage.halfE = adaptHalfE.data();
        pt2CfgStorage.sppLayoutTotal =
            static_cast<uint32_t>(spp + pt2AdaptExtra);
      }
      detail::gatherPt1Grid(gp, W, H, res.position.data(), res.normal.data(),
                            /*geomNormal=*/nullptr, eligible.data(),
                            res.depth.data(), spp, opt.pt1Seed, diag, Ebuf,
                            occBuf, opt.pt1Ld, opt.pt1Clamp, &rayStats,
                            &budget.gather, pt2Cfg);
      if (pt2Adapt) {
        adaptiveRefine(W, H, res.position.data(), res.normal.data(),
                       /*geomNormal=*/nullptr, eligible.data(),
                       res.depth.data(), Ebuf, occBuf);
        pt2CfgStorage.sppLayoutTotal = 0;
      }
      budget.gather.finish();
      if (pt2Restir) {
        detail::pt2SpatialResampleAndResolve(
            W, H, res.position.data(), res.normal.data(), res.depth.data(),
            eligible.data(), reservoirs, sparams, Ebuf, &budget.spatial);
        pt2CfgStorage.reservoirs = nullptr;
      }
      budget.spatial.finish();
      const auto tg1 = std::chrono::high_resolution_clock::now();
      res.pt1Timing.gather = std::chrono::duration<double>(tg1 - tg0).count();

      // Denoise the indirect irradiance ONLY (pre-composite; direct light and
      // albedo are noise-free): OIDN on E with the reflectance/normal guides.
      if (opt.pt1Denoise) {
        const auto td0 = std::chrono::high_resolution_clock::now();
        res.pt1DenoiserUsed =
            detail::denoisePt1E(W, H, Ebuf, giRefl.data(), res.normal.data(),
                                res.position.data(), opt, &budget.denoise);
        const auto td1 = std::chrono::high_resolution_clock::now();
        res.pt1Timing.denoise =
            std::chrono::duration<double>(td1 - td0).count();
      }
      budget.denoise.finish();
    }

    // [E] composite -- same form as the cache path: L += giIntensity *
    // (mat.diffuse * pigment) * E. The constant ambient was already dropped in
    // the shade (gi path); occlusion lives inside E, counted exactly once.
    const float gI = opt.giIntensity;
    const bool writeOcc = !res.giOcclusion.empty();  // giWriteAov gate
    tbb::parallel_for(tbb::blocked_range<int>(0, H),
                      [&](const tbb::blocked_range<int>& rows) {
      for (int py = rows.begin(); py != rows.end(); ++py) {
        for (int px = 0; px < W; ++px) {
          const std::size_t pix = static_cast<std::size_t>(py) * W + px;
          if (!eligible[pix]) continue;
          const Vec3 ind{gI * giRefl[pix * 3 + 0] * Ebuf[pix * 3 + 0],
                         gI * giRefl[pix * 3 + 1] * Ebuf[pix * 3 + 1],
                         gI * giRefl[pix * 3 + 2] * Ebuf[pix * 3 + 2]};
          res.color[pix * 4 + 0] += ind.x;
          res.color[pix * 4 + 1] += ind.y;
          res.color[pix * 4 + 2] += ind.z;
          res.indirect[pix * 3 + 0] = ind.x;
          res.indirect[pix * 3 + 1] = ind.y;
          res.indirect[pix * 3 + 2] = ind.z;
          if (writeOcc) res.giOcclusion[pix] = occBuf[pix];
        }
      }
      budget.composite.addWork(
          static_cast<std::uint64_t>(rows.end() - rows.begin()),
          static_cast<std::uint64_t>(H));
    });
    budget.composite.finish();

    // pt2 traced mirror reflection (full-PT stage 1): after the diffuse
    // composite, add reflection * L(mirror ray) on the first-hit pixels that
    // carry Material::reflection. Runs at the RENDER grid off res.position /
    // res.normal (always filled under gi); shadeLocal skipped its fake term
    // for exactly these pixels (HitShade::reflectivity gate). Pixels whose
    // lobe is glossy (reflAlpha > 0) are excluded here and handled below.
    if (!reflAmt.empty()) {
      detail::pt2ReflectPass(gp, W, H, reflAmt, reflAlpha, reflF0,
                             res.position.data(), res.normal.data(),
                             res.depth.data(), scene.camera.orthographic,
                             scene.camera.position, cb.dir, opt.pt2Emissive,
                             res, &budget.reflect);
    }
    budget.reflect.finish();

    // pt2 glossy GGX reflection (pt2.3-E): the reflective pixels whose finish
    // also carries specular > 0 sample a GGX lobe into a separate E_spec
    // radiance buffer, optionally OIDN-denoised (normal + position guides; no
    // albedo guide -- the reflected image is uncorrelated with the surface
    // pigment), then composited as color += reflection * E_spec on exactly
    // those pixels. A scene without such a material skips everything here
    // (bit-exact, zero cost).
    if (!reflAlpha.empty()) {
      std::size_t nGlossy = 0;
      for (std::size_t i = 0; i < reflAlpha.size(); ++i)
        if (reflAmt[i] > 0.0f && reflAlpha[i] > 0.0f) ++nGlossy;
      if (nGlossy > 0) {
        umbreon::logMessage(umbreon::LogLevel::Info, "pt2: glossy reflection over %zu px (spp=%d)",
                     nGlossy, std::max(1, opt.pt2GlossySpp));
        std::vector<float> Espec;
        detail::pt2GlossyPass(gp, W, H, reflAmt, reflAlpha, reflF0, reflTan,
                              reflAniso,
                              res.position.data(), res.normal.data(),
                              res.depth.data(), scene.camera.orthographic,
                              scene.camera.position, cb.dir, opt.pt2Emissive,
                              std::max(1, opt.pt2GlossySpp),
                              static_cast<uint32_t>(opt.pt1Seed), Espec,
                              &budget.glossy);
        budget.glossy.finish();
        if (opt.pt1Denoise && opt.pt2GlossyDenoise) {
          const int ss = std::max(1, opt.supersample);
          if (ss <= 1 || W % ss != 0 || H % ss != 0) {
            // Render grid == output grid: denoise E_spec in place.
            // Constant-white albedo guide: OIDN rejects a normal guide
            // without an albedo image, and the reflected content is
            // uncorrelated with the surface pigment (a real albedo guide
            // would edge-stop the reflection at pigment boundaries).
            const std::vector<float> albedoOne(
                static_cast<std::size_t>(W) * H * 3, 1.0f);
            const int used =
                detail::denoisePt1E(W, H, Espec, albedoOne.data(),
                                    res.normal.data(), res.position.data(),
                                    opt, &budget.glossyDenoise);
            (void)used;
          } else {
            // Supersampled render grid: OIDN at the full grid costs ss^2 x
            // the output-res filter (measured +3.7 s of a 6.1 s render at
            // ss=3, 700^2 out) for detail the ss^2 box-average largely
            // discards. Instead: glossy-masked box-downsample of E_spec and
            // its guides to the OUTPUT grid, denoise there, joint-bilateral
            // upsample back (same guide weights as the diffuse E upsample).
            const int Wo = W / ss, Ho = H / ss;
            const std::size_t nout = static_cast<std::size_t>(Wo) * Ho;
            detail::Pt1GBuffer g;  // synthetic low-res guide grid
            g.w = Wo;
            g.h = Ho;
            g.normal.assign(nout * 3, 0.0f);
            g.depth.assign(nout, 0.0f);
            g.hit.assign(nout, 0);
            std::vector<float> Eo(nout * 3, 0.0f);
            std::vector<float> posLow(nout * 3, 0.0f);
            tbb::parallel_for(tbb::blocked_range<int>(0, Ho),
                              [&](const tbb::blocked_range<int>& rows) {
              for (int oy = rows.begin(); oy != rows.end(); ++oy) {
                for (int ox = 0; ox < Wo; ++ox) {
                  const std::size_t opix =
                      static_cast<std::size_t>(oy) * Wo + ox;
                  Vec3 eS{0, 0, 0}, nS{0, 0, 0}, pS{0, 0, 0};
                  float zS = 0.0f;
                  int cnt = 0;
                  for (int sy = 0; sy < ss; ++sy) {
                    for (int sx = 0; sx < ss; ++sx) {
                      const std::size_t pix =
                          static_cast<std::size_t>(oy * ss + sy) * W +
                          (ox * ss + sx);
                      if (reflAmt[pix] <= 0.0f || reflAlpha[pix] <= 0.0f)
                        continue;
                      ++cnt;
                      eS.x += Espec[pix * 3 + 0];
                      eS.y += Espec[pix * 3 + 1];
                      eS.z += Espec[pix * 3 + 2];
                      nS.x += res.normal[pix * 3 + 0];
                      nS.y += res.normal[pix * 3 + 1];
                      nS.z += res.normal[pix * 3 + 2];
                      pS.x += res.position[pix * 3 + 0];
                      pS.y += res.position[pix * 3 + 1];
                      pS.z += res.position[pix * 3 + 2];
                      zS += res.depth[pix];
                    }
                  }
                  if (cnt == 0) continue;  // no glossy sample in this cell
                  const float inv = 1.0f / static_cast<float>(cnt);
                  Eo[opix * 3 + 0] = eS.x * inv;
                  Eo[opix * 3 + 1] = eS.y * inv;
                  Eo[opix * 3 + 2] = eS.z * inv;
                  const Vec3 nAvg = safeNormalize(
                      Vec3{nS.x * inv, nS.y * inv, nS.z * inv});
                  g.normal[opix * 3 + 0] = nAvg.x;
                  g.normal[opix * 3 + 1] = nAvg.y;
                  g.normal[opix * 3 + 2] = nAvg.z;
                  g.depth[opix] = zS * inv;
                  posLow[opix * 3 + 0] = pS.x * inv;
                  posLow[opix * 3 + 1] = pS.y * inv;
                  posLow[opix * 3 + 2] = pS.z * inv;
                  g.hit[opix] = 1;
                }
              }
            });
            const std::vector<float> albedoOne(nout * 3, 1.0f);
            const int used =
                detail::denoisePt1E(Wo, Ho, Eo, albedoOne.data(),
                                    g.normal.data(), posLow.data(), opt,
                                    &budget.glossyDenoise);
            (void)used;
            // Joint-bilateral upsample back to the render grid on exactly
            // the glossy pixels (full-res normal/depth as edge stops).
            std::vector<uint8_t> elig(static_cast<std::size_t>(W) * H, 0);
            for (std::size_t i = 0; i < elig.size(); ++i)
              elig[i] = (reflAmt[i] > 0.0f && reflAlpha[i] > 0.0f) ? 1 : 0;
            const std::vector<float> occLow(nout, 1.0f);
            std::vector<float> Eup, occUp;
            detail::upsampleJointBilateral(
                W, H, res.normal.data(), res.depth.data(), elig.data(), g,
                Eo, occLow, opt.pt1UpsampleNormalPow,
                opt.pt1UpsampleDepthScale, Eup, occUp);
            Espec.swap(Eup);
          }
        }
        budget.glossyDenoise.finish();
        tbb::parallel_for(tbb::blocked_range<int>(0, H),
                          [&](const tbb::blocked_range<int>& rows) {
          for (int py = rows.begin(); py != rows.end(); ++py) {
            for (int px = 0; px < W; ++px) {
              const std::size_t pix = static_cast<std::size_t>(py) * W + px;
              if (reflAmt[pix] <= 0.0f || reflAlpha[pix] <= 0.0f) continue;
              res.color[pix * 4 + 0] += reflAmt[pix] * Espec[pix * 3 + 0];
              res.color[pix * 4 + 1] += reflAmt[pix] * Espec[pix * 3 + 1];
              res.color[pix * 4 + 2] += reflAmt[pix] * Espec[pix * 3 + 2];
            }
          }
        });
      } else {
        budget.glossy.finish();
        budget.glossyDenoise.finish();
      }
    } else {
      budget.glossy.finish();
      budget.glossyDenoise.finish();
    }

    res.pt1Rays.gatherRays =
        rayStats.gatherRays.load(std::memory_order_relaxed);
    res.pt1Rays.gatherHits =
        rayStats.gatherHits.load(std::memory_order_relaxed);
    res.pt1Rays.neeRays = rayStats.neeRays.load(std::memory_order_relaxed);
    res.pt1Rays.neeOccluded =
        rayStats.neeOccluded.load(std::memory_order_relaxed);
    res.pt1Rays.gbufferRays =
        rayStats.gbufferRays.load(std::memory_order_relaxed);
    const double totalRays = static_cast<double>(
        res.pt1Rays.gatherRays + res.pt1Rays.neeRays + res.pt1Rays.gbufferRays);
    const double neeFrac =
        totalRays > 0.0 ? static_cast<double>(res.pt1Rays.neeRays) / totalRays
                        : 0.0;
    const double mraysPerSec =
        res.pt1Timing.gather > 0.0
            ? totalRays / res.pt1Timing.gather / 1.0e6
            : 0.0;
    umbreon::logMessage(umbreon::LogLevel::Info,
                 "%s: 1/%d-res gather %dx%d spp=%d -> gather %.3fs denoise "
                 "%.3fs upsample %.3fs\n"
                 "%s: rays gather %.1fM (hit %.0f%%) nee %.1fM (occ %.0f%%) "
                 "nee_frac %.2f  %.1f Mrays/s",
                 giTag, gatherDiv, W, H, spp,
                 res.pt1Timing.gather, res.pt1Timing.denoise,
                 res.pt1Timing.upsample, giTag,
                 res.pt1Rays.gatherRays / 1.0e6,
                 res.pt1Rays.gatherRays
                     ? 100.0 * res.pt1Rays.gatherHits / res.pt1Rays.gatherRays
                     : 0.0,
                 res.pt1Rays.neeRays / 1.0e6,
                 res.pt1Rays.neeRays
                     ? 100.0 * res.pt1Rays.neeOccluded / res.pt1Rays.neeRays
                     : 0.0,
                 neeFrac, mraysPerSec);
}

// Surface-irradiance-cache diffuse-GI post-pass (the default integrator):
// [B] placement + [C] gather/fill + neighbor clamp, then [D] interpolation
// into the indirect (E_cached) and giRecordViz AOVs and the [E] composite.
void runIrradianceCacheGiPass(const Scene& scene, const RenderOptions& opt,
                              const BuiltScene& built, const Mesh& m,
                              const std::vector<Light>& lights,
                              const Vec3& ambLight, const Vec3& aoUpAxis,
                              int W, int H, const std::vector<int>& giGroup,
                              const std::vector<uint32_t>& giGeom,
                              const std::vector<float>& giRefl,
                              FrameResult& res) {
    const Aabb b = scene.mesh.bounds();
    const float diag = b.valid() ? b.diagonal() : 1.0f;
    detail::IrradianceCacheParams gp;
    gp.scene = built.scene;
    gp.built = &built;
    gp.mesh = &m;
    gp.lights = &lights;
    gp.ambLight = ambLight;
    gp.envUp = aoUpAxis;
    gp.skyColor = Vec3{opt.aoSkyColor[0], opt.aoSkyColor[1], opt.aoSkyColor[2]};
    gp.groundColor =
        Vec3{opt.aoGroundColor[0], opt.aoGroundColor[1], opt.aoGroundColor[2]};
    // Environment (sky/ground miss) radiance = scene.ambientColor (gp.ambLight)
    // times the user gi-env-intensity multiplier. scene.ambientColor IS the
    // ambient light energy the GI gathers occlusion-aware; GI is meaningful only
    // when that ambient carries real energy, so the harness moves a fraction of
    // the lighting energy into it when GI is on (the POV radiosity _amb_frac
    // balance) -- otherwise an all-direct lighting starves GI to a near no-op.
    gp.envIntensity = opt.giEnvIntensity;
    gp.samples = std::max(1, opt.giSamples);
    gp.bounces = std::max(1, opt.giBounces);
    gp.gradients = opt.giGradients;
    gp.outlierReject = opt.giOutlierReject;
    // Auto gather distance: a fraction of the scene diagonal. Full-diagonal
    // gather lets distant surfaces fill the hemisphere uniformly, washing out the
    // concavity contrast (every point sees ~the same far geometry); a contact-
    // scale fraction keeps near occluders dominant so pockets read darker, while
    // still collecting the local one-bounce indirect. Tune with --gi-max-dist.
    gp.maxDistance = (opt.giMaxDistance > 0.0f) ? opt.giMaxDistance : diag * 0.1f;
    // Auto record spacing = a small fraction of the scene diagonal. k0 = 0.007
    // (~140 records across the diagonal) is a balanced default: fine enough that
    // the interpolated cache resolves surface concavities without the blocky look
    // of the coarser k0 = 0.01, at ~2x the record count. Override with
    // --gi-spacing; the adaptive step will later refine tight (small-R_i) regions.
    gp.spacing = (opt.giRecordSpacing > 0.0f) ? opt.giRecordSpacing : diag * 0.007f;
    if (gp.spacing <= 0.0f) gp.spacing = 1.0f;
    gp.accuracy = opt.giAccuracy;
    gp.normalReject = opt.giNormalReject;
    gp.componentReject = opt.giComponentReject;
    // The cache evaluator ignores this flag (frozen always-shadowed); keep it
    // pinned true so nothing can drift if that ever changes.
    gp.shadows = true;

    detail::IrradianceCache cache = detail::buildIrradianceCache(
        gp, W, H, res.position.data(), res.normal.data(), giGroup.data(),
        giGeom.data(), opt.giSeedPerVertex);

    // Record-radius heatmap normalization. A record's harmonic-mean radius R_i
    // is small in a concavity (nearby occluders dominate) and large on an open
    // surface; the two extremes span orders of magnitude (Rmin .. maxDistance),
    // so map log(R_i) linearly into [0,1]. Dark = small radius = tight/concave
    // record, bright = large radius = open surface.
    const float densRmin = std::fmax(0.25f * gp.spacing, 1.0e-6f);
    const float densLogLo = std::log(densRmin);
    const float densLogSpan =
        std::fmax(std::log(std::fmax(gp.maxDistance, densRmin)) - densLogLo, 1.0e-6f);

    // [D] per-pixel interpolation into the debug AOVs (parallel, read-only).
    const bool writeOcc = !res.giOcclusion.empty();   // giWriteAov gate
    const bool writeViz = !res.giRecordViz.empty();   // giWriteAov gate
    tbb::parallel_for(tbb::blocked_range<int>(0, H),
                      [&](const tbb::blocked_range<int>& rows) {
      for (int py = rows.begin(); py != rows.end(); ++py) {
        for (int px = 0; px < W; ++px) {
          const std::size_t pix = static_cast<std::size_t>(py) * W + px;
          const uint32_t g = giGeom[pix];
          if (g == 0xFFFFFFFFu) continue;
          if (built.records[g].kind != GeomKind::Mesh) continue;
          const Vec3 X{res.position[pix * 3 + 0], res.position[pix * 3 + 1],
                       res.position[pix * 3 + 2]};
          const Vec3 Nx{res.normal[pix * 3 + 0], res.normal[pix * 3 + 1],
                        res.normal[pix * 3 + 2]};
          Vec3 E{0.0f, 0.0f, 0.0f};
          float occ = 0.0f;
          float rad = gp.maxDistance;
          detail::interpolateIrradiance(cache, gp, X, Nx, giGroup[pix], E, &occ,
                                        &rad);
          // [E] A-route composite: L += giIntensity * (mat.diffuse * pigment) *
          // E_cached. The constant ambient was already dropped from res.color in
          // the shade (gi path), and no AO multiplies here -- occlusion lives
          // inside E_cached, so it is counted exactly once. indirect AOV stores
          // this added term (for denoise demodulation / debug).
          const float gI = opt.giIntensity;
          const Vec3 ind{gI * giRefl[pix * 3 + 0] * E.x,
                         gI * giRefl[pix * 3 + 1] * E.y,
                         gI * giRefl[pix * 3 + 2] * E.z};
          res.color[pix * 4 + 0] += ind.x;
          res.color[pix * 4 + 1] += ind.y;
          res.color[pix * 4 + 2] += ind.z;
          res.indirect[pix * 3 + 0] = ind.x;
          res.indirect[pix * 3 + 1] = ind.y;
          res.indirect[pix * 3 + 2] = ind.z;
          // AO-like concavity map (env-independent).
          if (writeOcc) res.giOcclusion[pix] = occ;
          // Trust-radius heatmap: the interpolated (smooth) record radius R_i.
          // R_i is the harmonic-mean distance to surrounding geometry, so it is
          // SMALL where the surface folds in on itself (a record there only
          // covers a tight area => that is where adaptive seeding would add more
          // records) and LARGE on open surfaces. log-mapped: dark = small R_i =
          // tight concavity / contact, bright = large R_i = open.
          if (writeViz && rad > 0.0f) {
            float h = (std::log(rad) - densLogLo) / densLogSpan;
            if (h < 0.0f) h = 0.0f;
            if (h > 1.0f) h = 1.0f;
            res.giRecordViz[pix * 3 + 0] = h;
            res.giRecordViz[pix * 3 + 1] = h;
            res.giRecordViz[pix * 3 + 2] = h;
          }
        }
      }
    });

    umbreon::logMessage(umbreon::LogLevel::Info,
                 "gi: irradiance cache built -- %zu records (spacing %.4g, "
                 "samples %d, maxDist %.4g)",
                 cache.records.size(), gp.spacing, gp.samples, gp.maxDistance);
}

}  // namespace

FrameResult EmbreeRenderer::render(const Scene& scene, const RenderOptions& opt,
                                   RenderProgress* progress) {
  // A renderer instance renders one scene; if reused, drop the previous BVH
  // before building the new one (keeps the lifetime invariant simple).
  releaseEmbree();

  if (progress) progress->beginPhase(RenderPhase::Setup);
  // A caller-supplied device is borrowed as-is (it already carries its error
  // handler); otherwise this render owns the one it creates.
  RTCDevice device = sharedDevice_;
  if (!device) {
    device = rtcNewDevice(nullptr);
    if (!device) throw std::runtime_error("rtcNewDevice failed");
    rtcSetDeviceErrorFunction(device, embreeErrorCallback, nullptr);
  }

  // Build all Embree geometry (cold, once per frame). On a build error this
  // releases the partial scene and throws; release the device too before
  // propagating so render() leaks neither handle.
  BuiltScene built;
  const auto tBvh0 = std::chrono::high_resolution_clock::now();
  try {
    // Clip planes of groups: the context the Embree filters read. It is
    // owned here before the build, so it outlives the scene on every path
    // (releaseEmbree() frees it after the scene).
    clip_ = makeClipContext(scene);
    built = buildEmbreeScene(
        device, scene, opt.strokeEdges.enable,
        /*forceAxisTables=*/opt.hatch.enable &&
            opt.hatch.uvSource == HatchUvSource::Analytic,
        clip_);
  } catch (...) {
    delete clip_;
    clip_ = nullptr;
    if (device != sharedDevice_) rtcReleaseDevice(device);
    throw;
  }
  const auto tBvh1 = std::chrono::high_resolution_clock::now();

  // Own the device + committed scene NOW, before anything below can throw
  // (frame-buffer allocations, the GI pass, TBB): an exception unwinds through
  // ~EmbreeRenderer -> releaseEmbree(), so neither handle can leak. This also
  // keeps them alive after render() returns so the edge pass (run before the
  // box downsample) can ray-cast against the live BVH via occluded(). They
  // are released in the destructor / on the next render().
  device_ = device;
  scene_ = built.scene;
  // Slab cap count scene (Scene::clipCapMesh), owned the same way.
  buildClipCapScene(device, scene, built);
  capScene_ = built.capScene;

  const Mesh& m = scene.mesh;

  // --- camera basis / lights / frame buffers (cold setup helpers above) ---
  const Camera& cam = scene.camera;
  const int W = opt.width, H = opt.height;
  const CameraBasis cb = computeCameraBasis(cam, W, H);
  // Local aliases so the pixel loop below reads exactly as before.
  const Vec3 dir = cb.dir, right = cb.right, trueUp = cb.trueUp;
  const float halfW = cb.halfW, halfH = cb.halfH;
  const float persHalfW = cb.persHalfW, persHalfH = cb.persHalfH;

  const std::vector<Light> lights = buildSceneLights(scene, opt, cb);
  // Principled materials: direct GGX shading works under every mode; only
  // the traced specular indirect is pt2-gated (elsewhere the fake Fresnel
  // environment term stands in). Advisory only -- bytes unaffected.
  const bool hasPrincipled = sceneHasPrincipled(scene);
  if (hasPrincipled && opt.gi && opt.giIntegrator != 2)
    umbreon::logMessage(umbreon::LogLevel::Warning,
                 "principled: traced specular reflection requires --integrator "
                 "pt2; using the Fresnel*background approximation (cache "
                 "approximates the diffuse weight)");
  // POV ambient radiance: ambient_light defaults to <1,1,1>; the mesh ambient
  // term is material.ambient * pigment, applied below via ambK.
  const Vec3 ambLight = scene.ambientColor;  // expected <1,1,1> on the embree path
  const Vec3 bg = {scene.background.x, scene.background.y, scene.background.z};
  FrameResult res;
  allocateFrameBuffers(scene, opt, W, H, res);

  // Resolve the bent-normal ambient gradient axis once: the camera true-up
  // (view-stable soft-box, the default) or an explicit world axis. Only read
  // when aoBentNormal is on; harmless otherwise.
  const Vec3 aoUpAxis =
      opt.aoUseCameraUp
          ? trueUp
          : safeNormalize(Vec3{opt.aoUp[0], opt.aoUp[1], opt.aoUp[2]}, trueUp);
  // Coarse-grid AO pre-pass (--ao-res out); <= 1 = inline per-hit gather.
  if (progress) progress->beginPhase(RenderPhase::CoarseAo);
  std::unique_ptr<CoarseAoGrid> aoGrid =
      runCoarseAoPrepass(scene, opt, built, m, cb, W, H, res);


  ShadeContext sc{built,     m,   lights, ambLight,
                  bg,        opt, aoUpAxis, aoGrid.get()};
  // View clipping (Scene::clipNear/clipFar): consumed by integratePixel /
  // probeGBuffer; infinite defaults keep the walk byte-identical.
  sc.clipNearZ = scene.clipNear;
  sc.clipFarZ = scene.clipFar;
  if (built.capScene != nullptr || !built.capPrims.prims.empty())
    sc.clipCap = &scene.groupClipCap;

  // Per-pixel GI cache seed side-channels (component id / Embree geomID of the
  // first hit). Kept local to render() (not in FrameResult): the cache build
  // reads them right below. Allocated only when GI is on.
  std::vector<int> giGroup;
  std::vector<uint32_t> giGeom;
  std::vector<float> giRefl;  // per-pixel mat.diffuse * pigment (GI composite)
  std::vector<uint8_t> giElig;  // per-pixel pt1 gather-eligible flag (shader-set)
  // pt2 traced reflection: per-pixel Material::reflection of the first hit
  // (empty = the pass is off, and storeShadingChannels skips the write).
  // reflAlpha is the GGX lobe width of the same hit (glossy pass ownership;
  // 0 = the single-ray mirror pass), allocated only under pt2Glossy.
  // reflF0 is the per-pixel Fresnel F0 (principled), allocated only when a
  // principled material exists -- empty keeps the passes on the verbatim
  // scalar k*L path (byte-identity for POV scenes).
  std::vector<float> reflAmt;
  std::vector<float> reflAlpha;
  std::vector<float> reflF0;
  std::vector<float> reflTan;
  std::vector<float> reflAniso;
  if (opt.gi) {
    const std::size_t npix = static_cast<std::size_t>(W) * H;
    giGroup.assign(npix, -1);
    giGeom.assign(npix, 0xFFFFFFFFu);
    giRefl.assign(npix * 3, 0.0f);
    giElig.assign(npix, 0);
    if (opt.giIntegrator == 2 && opt.pt2Reflect) {
      reflAmt.assign(npix, 0.0f);
      if (opt.pt2Glossy) reflAlpha.assign(npix, 0.0f);
      if (hasPrincipled) reflF0.assign(npix * 3, 1.0f);
      if (opt.pt2Glossy && sceneHasPrincipledAniso(scene)) {
        reflTan.assign(npix * 3, 0.0f);
        reflAniso.assign(npix, 1.0f);
      }
    }
  }

  auto t0 = std::chrono::high_resolution_clock::now();

  // Count primary rays that exhaust the transparent-layer cap so truncation of
  // far transmission is observable (warned once below) rather than silent.
  std::atomic<long long> cappedRays{0};

  // Adaptive-AA gate: opt-in (aaMode == 1), needs a supersampled grid whose
  // dimensions divide by ss (guards direct-API misuse; the pipeline always
  // satisfies it), and is normalized away for GI in renderFrame (the second
  // gi check here only protects direct EmbreeRenderer::render callers).
  const int ssAA = std::max(1, opt.supersample);
  const bool adaptiveAa = opt.aaMode == 1 && (ssAA > 1 || opt.aaDepth > 1) &&
                          (W % ssAA == 0) && (H % ssAA == 0) && !opt.gi;

  if (progress) progress->beginPhase(RenderPhase::Primary,
                                     static_cast<std::uint64_t>(H));
  if (!adaptiveAa) {
  // Parallelize over image rows with TBB (CueMol's unified CPU parallel
  // primitive). Each ray is independent and rtcIntersect1 on a committed scene
  // is thread-safe; pixels write to disjoint framebuffer indices.
  tbb::parallel_for(tbb::blocked_range<int>(0, H),
                    [&](const tbb::blocked_range<int>& rows) {
  // Cooperative cancel: bail before this chunk's rows (any in-flight chunk stops
  // at its next row). A plain atomic load, so the null/default path is untouched
  // and the pixel values stay thread-count invariant.
  if (progress && progress->cancelRequested()) return;
  for (int py = rows.begin(); py != rows.end(); ++py) {
    // Top-left origin: row 0 maps to v = +1 (top), last row to v = -1 (bottom).
    const float v = 1.0f - 2.0f * (static_cast<float>(py) + 0.5f) /
                               static_cast<float>(H);
    for (int px = 0; px < W; ++px) {
      const float u = 2.0f * (static_cast<float>(px) + 0.5f) /
                          static_cast<float>(W) - 1.0f;

      Vec3 org, rd;
      if (cam.orthographic) {
        org = cam.position + right * (u * halfW) + trueUp * (v * halfH);
        rd = dir;
      } else {
        org = cam.position;
        rd = normalize(dir + right * (u * persHalfW) + trueUp * (v * persHalfH));
      }

      const PixelResult pr =
          integratePixel(sc, org, rd, static_cast<uint32_t>(px),
                         static_cast<uint32_t>(py), dir, cappedRays);

      const std::size_t pix = (static_cast<std::size_t>(py) * W + px);
      storePixelResult(res, opt, giGroup, giGeom, giRefl, giElig, reflAmt,
                       reflAlpha, reflF0, reflTan, reflAniso, pix, pr);
    }
  }
  if (progress) progress->advance(
      static_cast<std::uint64_t>(rows.end() - rows.begin()));
  });
  } else {
    // --- adaptive AA driver (three deterministic phases; each parallel loop
    // writes disjoint indices and reads only earlier-phase data, so the output
    // is thread-count invariant exactly like the grid loop). ---
    const int ss = ssAA;
    const int Wf = W / ss, Hf = H / ss;
    const int cSub = ss / 2;  // center subpixel of an output-pixel block
    // Two shading phases (center pass + flagged pass), each Hf output rows.
    if (progress)
      progress->beginPhase(RenderPhase::Primary,
                           static_cast<std::uint64_t>(2) * Hf);

    // Shade one sample at plane coordinates (u, v) with RNG seed (sx, sy) --
    // the same camera math as the grid loop, under the given shade context.
    auto shadeAt = [&](const ShadeContext& scx, float u, float v, uint32_t sx,
                       uint32_t sy) {
      Vec3 org, rd;
      if (cam.orthographic) {
        org = cam.position + right * (u * halfW) + trueUp * (v * halfH);
        rd = dir;
      } else {
        org = cam.position;
        rd = normalize(dir + right * (u * persHalfW) + trueUp * (v * persHalfH));
      }
      return integratePixel(scx, org, rd, sx, sy, dir, cappedRays);
    };

    // Shade one hi-res subpixel with the SAME u/v math as the grid loop
    // (bitwise-identical rays).
    auto shadeSub = [&](const ShadeContext& scx, int px, int py) {
      const float v = 1.0f - 2.0f * (static_cast<float>(py) + 0.5f) /
                                 static_cast<float>(H);
      const float u = 2.0f * (static_cast<float>(px) + 0.5f) /
                          static_cast<float>(W) - 1.0f;
      return shadeAt(scx, u, v, static_cast<uint32_t>(px),
                     static_cast<uint32_t>(py));
    };

    // Edges mode fills the per-subpixel G-buffer the stroke pass consumes.
    // Rather than a separate full-frame probe pass (which would trace every
    // subpixel's primary ray a SECOND time, on top of the shading traces
    // below), the G-buffer is filled inline in Phase 3: subpixels that are
    // shaded anyway (a flagged block's cells, or an unflagged block's center)
    // take it from their integratePixel first hit; the remaining REPLICATED
    // subpixels get it from a shading-free first-hit probe. Every subpixel is
    // then traced exactly once, so edges mode saves shading like the non-edges
    // path instead of paying a redundant primary sweep. probeGBuffer mirrors
    // shadeHit's capture (locked by the parity test), so the extracted line set
    // is IDENTICAL to the grid render either way.
    const bool edgesGbuf = opt.strokeEdges.enable;
    // Write a probed first-hit G-buffer for one replicated subpixel.
    auto storeProbeGBuf = [&](int px, int py, std::size_t pix) {
      const float v = 1.0f - 2.0f * (static_cast<float>(py) + 0.5f) /
                                 static_cast<float>(H);
      const float u = 2.0f * (static_cast<float>(px) + 0.5f) /
                          static_cast<float>(W) - 1.0f;
      Vec3 org, rd;
      if (cam.orthographic) {
        org = cam.position + right * (u * halfW) + trueUp * (v * halfH);
        rd = dir;
      } else {
        org = cam.position;
        rd = normalize(dir + right * (u * persHalfW) + trueUp * (v * persHalfH));
      }
      const GBufProbe gp = probeGBuffer(sc, org, rd, dir);
      res.viewZ[pix] = gp.viewZ;
      res.normal[pix * 3 + 0] = gp.normal.x;
      res.normal[pix * 3 + 1] = gp.normal.y;
      res.normal[pix * 3 + 2] = gp.normal.z;
      res.objectId[pix] = gp.objectId;
      res.materialId[pix] = gp.materialId;
      res.surfAlpha[pix] = gp.surfAlpha;
      if (!res.clipCut.empty()) {
        res.clipCut[pix] = gp.clipCut;
        res.clipNearVz[pix] = gp.clipNearVz;
        res.clipFarVz[pix] = gp.clipFarVz;
      }
    };

    // Phase 1: shade ONE center subpixel per output pixel at its true hi-res
    // (px, py) seed and PLAIN sample counts -- each value is bitwise the grid
    // render's value of that subpixel, so a flagged pixel reuses it as its
    // center cell (no wasted work) and the mask sees exactly the contrast a
    // grid render would produce.
    std::vector<PixelResult> centers(static_cast<std::size_t>(Wf) * Hf);
    tbb::parallel_for(tbb::blocked_range<int>(0, Hf),
                      [&](const tbb::blocked_range<int>& rows) {
      if (progress && progress->cancelRequested()) return;
      for (int Y = rows.begin(); Y != rows.end(); ++Y)
        for (int X = 0; X < Wf; ++X)
          centers[static_cast<std::size_t>(Y) * Wf + X] =
              shadeSub(sc, X * ss + cSub, Y * ss + cSub);
      if (progress) progress->advance(
          static_cast<std::uint64_t>(rows.end() - rows.begin()));
    });

    // Phase 2: refinement mask over the output grid -- a pure function of the
    // Phase-1 centers (predicates + one dilation; see adaptive_aa.hpp). The
    // mask governs only where the SURFACE color is refined vs replicated; in
    // edges mode the G-buffer the stroke pass reads is filled full-res
    // regardless (Phase 3 below), so a sub-center sliver missed by the mask
    // costs at most a slightly-off surface color under a stroke that is drawn
    // anyway -- no need for a hi-res intra-block probe here.
    AaMaskParams mp;
    mp.threshold = opt.aaThreshold;
    mp.perspective = !cam.orthographic;
    const float pixelWorldSize =
        cam.orthographic ? (cam.height / static_cast<float>(Hf))
                         : (2.0f * persHalfH / static_cast<float>(Hf));
    const std::vector<uint8_t> mask =
        buildAaMask(Wf, Hf, centers.data(), pixelWorldSize, mp);
    if (opt.aaDebug) res.aaMask.assign(mask.begin(), mask.end());

    // --aa-depth fine lattice: a FLAGGED pixel's cells can sample finer than
    // the ss grid. k fine samples per hi-res-cell axis (effective per-output-
    // pixel lattice ss*k, i.e. aaDepth rounded up to a multiple of ss); the k^2
    // samples of a cell are box-averaged into that cell, so the framebuffer
    // stays at ss resolution and the pipeline downsample is unchanged. Seeds
    // live on the virtual (W*k) x (H*k) lattice (seedW = W*k). k == 1 is
    // structurally the plain subpixel sample: same u/v expression, same seed
    // lattice (seedW = W), so flagged blocks stay bitwise-equal to the grid.
    const int kFine = std::max(1, (opt.aaDepth + ss - 1) / ss);
    ShadeContext scFine = sc;
    scFine.seedW = W * kFine;
    auto shadeCell = [&](int px, int py) {
      if (kFine == 1) return shadeSub(sc, px, py);
      PixelResult acc;
      for (int b = 0; b < kFine; ++b) {
        for (int a = 0; a < kFine; ++a) {
          const int pxk = px * kFine + a, pyk = py * kFine + b;
          const float v = 1.0f - 2.0f * (static_cast<float>(pyk) + 0.5f) /
                                     static_cast<float>(H * kFine);
          const float u = 2.0f * (static_cast<float>(pxk) + 0.5f) /
                              static_cast<float>(W * kFine) - 1.0f;
          const PixelResult pr = shadeAt(scFine, u, v,
                                         static_cast<uint32_t>(pxk),
                                         static_cast<uint32_t>(pyk));
          if (a == 0 && b == 0) {
            acc = pr;  // discrete fields (ids/group/geomID/seeds): first sample
          } else {
            acc.r += pr.r;
            acc.g += pr.g;
            acc.b += pr.b;
            acc.a += pr.a;
            acc.depth += pr.depth;
            acc.viewZ += pr.viewZ;
          }
        }
      }
      // Box-average the continuous display channels only. The AO/GI guide AOVs
      // keep the first sample (debug/guide channels; GI is grid-only anyway).
      const float inv = 1.0f / static_cast<float>(kFine * kFine);
      acc.r *= inv;
      acc.g *= inv;
      acc.b *= inv;
      acc.a *= inv;
      acc.depth *= inv;
      acc.viewZ *= inv;
      return acc;
    };

    // Replication context for UNFLAGGED pixels: the AO / soft-shadow sample
    // counts are boosted by ss^2 so the one shared center evaluation carries
    // the effective sample count of the ss^2 subpixel box-average it replaces
    // (plan decision: flat-region AO quality is preserved, cost stays ~grid).
    // Soft shadows boost only when they are actually stochastic (samples > 1
    // AND a light radius), because samples <= 1 selects the hard single-ray
    // path and a boost would silently switch the estimator. With no stochastic
    // effect at all the boosted evaluation would be bitwise the Phase-1 value,
    // so it is skipped entirely (the AO-off fast path).
    // With the coarse AO grid active the AO is already smooth (interpolated),
    // so the ss^2 AO boost is skipped: it would only multiply the inline-
    // fallback patch gathers at exactly the expensive pixels. Soft shadows
    // keep their boost regardless.
    const bool coarseAoOn = aoGrid != nullptr;
    const bool softShadows = opt.shadowSamples > 1 && opt.lightRadius > 0.0f;
    const bool needBoost =
        ss > 1 && ((opt.aoSamples > 0 && !coarseAoOn) || softShadows);
    ShadeContext scBoost = sc;
    scBoost.aoSampleMul = coarseAoOn ? 1 : ss * ss;
    scBoost.shadowSampleMul = softShadows ? ss * ss : 1;

    // Phase 3: flagged pixels shade EVERY subpixel cell at its true seed and
    // plain sample counts -- bitwise-identical to the grid render there when
    // kFine == 1 (the center cell reuses the Phase-1 value, which IS the grid
    // value of that subpixel). Unflagged blocks replicate one center result --
    // re-evaluated with the boosted sample counts when a stochastic effect
    // benefits. In edges mode the G-buffer is filled inline: a shaded subpixel
    // (flagged cell or the unflagged center) carries the G-buffer of its own
    // integratePixel first hit; the other replicated subpixels get it from a
    // shading-free probe. Every subpixel is traced exactly once.
    tbb::parallel_for(tbb::blocked_range<int>(0, Hf),
                      [&](const tbb::blocked_range<int>& rows) {
      if (progress && progress->cancelRequested()) return;
      for (int Y = rows.begin(); Y != rows.end(); ++Y) {
        for (int X = 0; X < Wf; ++X) {
          const std::size_t XY = static_cast<std::size_t>(Y) * Wf + X;
          if (!mask[XY]) {
            const bool boosted = needBoost;
            const PixelResult rep =
                boosted ? shadeSub(scBoost, X * ss + cSub, Y * ss + cSub)
                        : centers[XY];
            for (int j = 0; j < ss; ++j) {
              for (int i = 0; i < ss; ++i) {
                const int px = X * ss + i, py = Y * ss + j;
                const std::size_t pix = static_cast<std::size_t>(py) * W + px;
                if (edgesGbuf) {
                  storeShadingChannels(res, opt, giGroup, giGeom, giRefl,
                                       giElig, reflAmt, reflAlpha, reflF0,
                                       reflTan, reflAniso, pix, rep);
                  // Center subpixel: exact G-buffer from its own first hit
                  // (centers[XY] traced this subpixel). Others: probe.
                  if (i == cSub && j == cSub)
                    storeGBufChannels(res, opt, pix, centers[XY]);
                  else
                    storeProbeGBuf(px, py, pix);
                } else {
                  storePixelResult(res, opt, giGroup, giGeom, giRefl, giElig,
                                   reflAmt, reflAlpha, reflF0, reflTan,
                                   reflAniso, pix, rep);
                }
              }
            }
            continue;
          }
          for (int j = 0; j < ss; ++j) {
            for (int i = 0; i < ss; ++i) {
              const int px = X * ss + i, py = Y * ss + j;
              const std::size_t pix = static_cast<std::size_t>(py) * W + px;
              const PixelResult pr =
                  (kFine == 1 && i == cSub && j == cSub)
                      ? centers[XY]
                      : shadeCell(px, py);
              // Flagged cells are shaded (kFine==1) or box-averaged (kFine>1);
              // either way pr carries the first-hit G-buffer, so a full store
              // reproduces the grid render's G-buffer bitwise.
              storePixelResult(res, opt, giGroup, giGeom, giRefl, giElig,
                               reflAmt, reflAlpha, reflF0, reflTan, reflAniso,
                               pix, pr);
            }
          }
        }
      }
      if (progress) progress->advance(
          static_cast<std::uint64_t>(rows.end() - rows.begin()));
    });
  }

  if (const long long capped = cappedRays.load(std::memory_order_relaxed);
      capped > 0) {
    umbreon::logMessage(umbreon::LogLevel::Warning,
                 "%lld ray(s) reached the transparent-layer cap (%d); "
                 "transmission past that depth was dropped -- raise "
                 "maxTransparentLayers if it is visible",
                 capped, opt.maxTransparentLayers);
  }

  auto t1 = std::chrono::high_resolution_clock::now();
  res.renderSeconds = std::chrono::duration<double>(t1 - t0).count();
  res.pt1Timing.bvhBuild = std::chrono::duration<double>(tBvh1 - tBvh0).count();
  res.pt1Timing.primary = res.renderSeconds;

  // --- diffuse GI post-pass on the live BVH, at the (supersampled) hi-res
  // W*H. Two alternative indirect integrators share the seam: the surface
  // irradiance cache (default) and the pt1 per-pixel path-traced gather
  // (opt.giIntegrator == 1; integrator/pt1/). Both add giIntensity *
  // giReflectance * E to res.color and fill the same `indirect` AOV, on top of
  // the unchanged direct shading from the pixel loop above.
  // Progress: GI is the DOMINANT phase whenever it is on (measured 71-90% of
  // the render), so the phase carries a unit budget sliced across the pt1
  // sub-stages (see GiProgressBudget) instead of a single boundary tick -- a
  // lone tick is what used to freeze the bar here for most of the render. The
  // cache integrator is experimental and stays uninstrumented: its lump is
  // estimated so the phase SHARE is honest, but the bar does not move within
  // it. If cancellation was requested during the primary loop, skip the GI pass
  // -- the partial frame is returned below with cancelled == true.
  const detail::GiProgressBudget giBudget =
      detail::makeGiBudget(progress, detail::giCostEstimate(opt, W, H));
  if (progress) progress->beginPhase(RenderPhase::GlobalIllum, giBudget.total);
  const bool giCancelled = progress && progress->cancelRequested();
  if (!giCancelled && opt.gi &&
      (meshPresent(built) || realCsgPresent(built)) && opt.giIntegrator >= 1) {
    runPt1GiPass(scene, opt, built, m, lights, ambLight, aoUpAxis, cb, W, H,
                 giRefl, giElig, reflAmt, reflAlpha, reflF0, reflTan,
                 reflAniso, res, giBudget);
  } else if (!giCancelled && opt.gi && meshPresent(built)) {
    runIrradianceCacheGiPass(scene, opt, built, m, lights, ambLight, aoUpAxis,
                             W, H, giGroup, giGeom, giRefl, res);
  }
  // Land the phase on exactly 1.0 -- whether GI ran fully, stopped early, or
  // never ran (GI off / no mesh / the uninstrumented cache path). A monotone
  // seek, so this reconciles the sub-stage rounding without ever rewinding.
  if (progress) progress->advanceTo(giBudget.total);


  // Record the mesh geometry identity so occluded() can map an excluded
  // mesh-triangle id to an Embree (geomID, primID) hit for Freestyle self-face
  // exclusion. The mesh is attached first (scene_build.cpp), so it is geomID 0
  // when present; find it by kind to stay robust if the build order changes or
  // the scene has no mesh.
  meshGeomID_ = static_cast<unsigned int>(-1);  // RTC_INVALID_GEOMETRY_ID
  for (std::size_t g = 0; g < built.records.size(); ++g)
    if (built.records[g].kind == GeomKind::Mesh) {
      meshGeomID_ = static_cast<unsigned int>(g);
      break;
    }
  meshBaseTriCount_ = static_cast<unsigned int>(scene.mesh.triangleCount());

  // Flag a cooperative cancel so renderFrame skips the post-passes and the
  // caller sees a partial frame. False (unchanged) whenever no cancel was asked.
  if (progress) res.cancelled = progress->cancelRequested();
  return res;
}

}  // namespace umbreon
