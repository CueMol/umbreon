// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Per-hit shading dispatch for the umbreon renderer: given a primary/transparency
// ray hit, pick the right shading path (smooth-shaded mesh vs flat outline
// primitive), interpolate or read the surface attributes, drive the AO/shadow
// secondary rays, and return the hit's color, opacity and transparency group.
//
// This is on the hot per-hit path, so it is `inline` here: embree_renderer.cpp
// and transparency.hpp include it and the compiler inlines it into the pixel
// loop exactly as if it were still a local lambda (no LTO needed).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <embree4/rtcore.h>

#include "ao/ao_coarse.hpp"
#include "ao/ao_shade.hpp"
#include "render/render_types.hpp"
#include "render/scene_build.hpp"
#include "render/clip_context.hpp"
#include "shading/secondary_rays.hpp"
#include "shading/shading.hpp"
#include "scene.hpp"

namespace umbreon {
namespace detail {

// One shaded hit: linear HDR color, its opacity, and the CueMol transparency
// group (section) used by the front-to-back compositor. The `normal`/`objectId`/
// `materialId` fields feed the screen-space edge G-buffer (Stage A); they are
// always populated but only read when RenderOptions::edges is enabled.
struct HitShade {
  Vec3 color{0.0f, 0.0f, 0.0f};
  float opacity = 1.0f;
  int group = 0;
  Vec3 normal{0.0f, 0.0f, 0.0f};   // face-forwarded SMOOTH shading normal (mesh)
                                   // or analytic normal (sphere/cyl); crease AOV
  uint32_t objectId = 0;           // (group << 2) | kindBits
  uint32_t materialId = 0;         // global per-primitive material id
  // AO / G-buffer AOVs, populated only when RenderOptions::aoWriteAov is on
  // (else left at the open/neutral defaults). These are the OIDN guide / surface
  // irradiance cache inputs and AO-tuning debug channels; the color path never
  // reads them, so enabling them does not change the rendered color.
  Vec3 albedo{0.0f, 0.0f, 0.0f};   // pigment color (OIDN guide / cache albedo)
  Vec3 bentNormal{0.0f, 0.0f, 0.0f};  // average unoccluded direction
  // Diffuse reflectance mat.diffuse * pigment of the FIRST mesh hit, captured
  // for the GI composite L += giIntensity * giReflectance * E_cached (post-pass).
  // Zero unless RenderOptions::gi is on and the hit is a mesh.
  Vec3 giReflectance{0.0f, 0.0f, 0.0f};
  // Gather-eligible flag for the pt1 per-pixel GI: 1 = this hit receives the
  // indirect composite (mesh hit, or a REAL CSG primitive under pt1). The cache
  // integrator keeps its own mesh-only geomID gate and never reads this.
  uint8_t giEligible = 0;
  float contactAo = 1.0f;          // small-radius (contact) openness
  float shapeAo = 1.0f;            // mid+large-radius (shape) openness
  float avgHitDist = 0.0f;         // mean occluder distance (world units)
  // Coarse-AO debug: 1 = this hit's bilateral lookup was rejected and the AO
  // gathered inline (only ever set when ShadeContext::coarseAo is active).
  uint8_t aoPatched = 0;
  // NPR hatch shading tone (ToneRecipe applied to the lighting scalars and
  // the AO split), computed ONLY when RenderOptions::hatch.enable is on.
  // 1 = fully lit (paper side). Never feeds the color.
  float hatchTone = 1.0f;
  // NPR hatch surface parameterization of this hit (HatchUvSource::Analytic).
  // hatchUvValid stays 0 where the surface has no analytic tangent (mesh
  // hits, sphere poles, cylinder caps), which the ink pass reads as "use
  // screen coordinates for this pixel".
  float hatchUv[2] = {0.0f, 0.0f};
  std::uint8_t hatchUvValid = 0;
  // Material::reflection of this hit, recorded ONLY when pt2's traced
  // reflection owns the term (giIntegrator == 2 && pt2Reflect): the local
  // shade then skips its fake reflection*background and the GI post-pass
  // composites reflection * L(mirror ray) instead. 0 otherwise.
  float reflectivity = 0.0f;
  // GGX roughness alpha of the traced reflection lobe (pt2 glossy pass):
  // > 0 only when reflectivity > 0, pt2Glossy is on and the finish carries
  // specular > 0 (a highlight-bearing surface reflects with the SAME width as
  // its Blinn highlight). 0 = the single-ray mirror pass owns the pixel.
  float reflAlpha = 0.0f;
  // Fresnel F0 of the traced reflection (principled materials): the mirror /
  // glossy passes weigh each reflected sample by Schlick(F0, cos). The
  // NEUTRAL default (1,1,1) makes Schlick identically 1, so POV pixels in a
  // mixed scene reproduce the plain k*L composite bitwise.
  Vec3 reflF0{1.0f, 1.0f, 1.0f};
  // Anisotropy frame of the traced glossy lobe (principled sphere/cylinder):
  // rotation-baked world tangent (zero vector = isotropic pixel) and the
  // Disney aspect (1 = isotropic). Shared definition with the direct pass.
  Vec3 reflTangent{0.0f, 0.0f, 0.0f};
  float reflAspect = 1.0f;
};

// Everything shadeHit() reads, gathered once per frame. References point at the
// built Embree scene + side tables, the mesh, the converted lights and the
// render options; copies hold the two scene constants (ambient + background).
struct ShadeContext {
  const BuiltScene& built;
  const Mesh& mesh;
  const std::vector<Light>& lights;
  Vec3 ambLight;
  Vec3 bg;
  const RenderOptions& opt;
  // Resolved up axis for the bent-normal sky/ground ambient gradient: the camera
  // true-up (view-stable) or an explicit world axis. Computed once per frame.
  Vec3 aoUp{0.0f, 1.0f, 0.0f};
  // Coarse-grid AO (--ao-res out): when non-null, hits interpolate the
  // precomputed grid instead of gathering inline, falling back to the exact
  // inline gather where the bilateral guides reject. Null (default) = the
  // unchanged per-hit gather path.
  const CoarseAoGrid* coarseAo = nullptr;
  // Adaptive-AA overrides, neutral by default so the legacy path is untouched:
  // seedW is the RNG lattice width for the deterministic per-pixel streams
  // (0 = opt.width, the hi-res grid); the sample multipliers boost the AO /
  // soft-shadow ray counts of a shared (replicated) center evaluation so its
  // effective sample count matches the ss^2 subpixel box-average it replaces.
  int seedW = 0;
  int aoSampleMul = 1;
  int shadowSampleMul = 1;
  // View-space clip range (Scene::clipNear/clipFar): integratePixel and
  // probeGBuffer clamp primary rays to it and, with the stroke edge pass on,
  // capture the clip-cut G-buffer the edge pass consumes. Infinite defaults
  // keep clipping off (byte-identical legacy path).
  float clipNearZ = -std::numeric_limits<float>::infinity();
  float clipFarZ = std::numeric_limits<float>::infinity();
  // Slab cap styles (Scene::groupClipCap), set only when the cap count scene
  // (BuiltScene::capScene) was built; null = no cap anywhere.
  const std::vector<ClipCapStyle>* clipCap = nullptr;
};

// AO factors for one hit: with the coarse grid active (--ao-res out), try the
// bilateral lookup first -- the hit is its own guide (N + primary hit distance
// hitT) -- and derive the shading factors from the interpolated openness/bent;
// where the guides reject (silhouette rim, transparency layer behind the
// front surface, sub-cell feature) fall back to the EXACT inline gather with
// the unchanged hi-res seeds, marking `patched` for the debug mask. With the
// grid off (coarseAo == nullptr) this is byte-for-byte the plain inline path.
inline AoShade aoShadeForHit(const ShadeContext& c, RTCScene rscene,
                             const Vec3& P, const Vec3& Ng, const Vec3& N,
                             const Vec3& C, float secEps, float hitT,
                             uint32_t px, uint32_t py, uint8_t* patched) {
  if (c.coarseAo != nullptr && c.opt.aoSamples > 0) {
    const int latW = c.seedW ? c.seedW : c.opt.width;
    const int latH = static_cast<int>(static_cast<int64_t>(latW) *
                                      c.opt.height / c.opt.width);
    float openness;
    AOResult aov;
    if (sampleCoarseAo(*c.coarseAo, latW, latH, px, py, N, hitT, openness,
                       aov))
      return aoApplyFactors(c.opt, c.ambLight, c.aoUp, openness, aov, C);
    if (patched != nullptr) *patched = 1;
    // Fallback pixels skip the grid's structural smoothing, so they carry
    // raw gather variance; oversample just them (aoResFallbackSppMul, a few
    // percent of the frame). The coordinate-based seeding is untouched, so
    // determinism is preserved; mul 1 is the previous output bitwise.
    return computeAoShade(rscene, c.opt, c.ambLight, c.aoUp, P, Ng, N, C,
                          secEps, px, py,
                          c.aoSampleMul *
                              std::max(1, c.opt.aoResFallbackSppMul),
                          c.seedW ? c.seedW : c.opt.width);
  }
  return computeAoShade(rscene, c.opt, c.ambLight, c.aoUp, P, Ng, N, C, secEps,
                        px, py, c.aoSampleMul,
                        c.seedW ? c.seedW : c.opt.width);
}

// Rim (contour) darkening for the NPR hatch tone: surfaces turning away
// from the viewer darken toward the silhouette. This is the shading a
// draftsman actually applies -- it follows the FORM rather than a light
// direction, so it survives a flat frontal key light, where N.L alone
// leaves nothing to hatch. 1 (no change) when rimDarken is 0.
inline float hatchRimFactor(const ToneRecipe& tr, const Vec3& N,
                            const Vec3& V, float lightTone) {
  if (tr.rimDarken <= 0.0f) return 1.0f;
  float ndv = dot(N, V);
  if (ndv < 0.0f) ndv = 0.0f;
  if (ndv > 1.0f) ndv = 1.0f;
  // How contour-facing this point is (0 head-on, 1 at the silhouette).
  float edge = 1.0f - ndv;
  if (tr.rimPower != 1.0f) edge = std::pow(edge, tr.rimPower);
  // Weigh it by how UNLIT the point already is, so the contour darkens on
  // the shaded side of each form instead of ringing every silhouette
  // equally (a uniform ring reads as an outline and erases the light).
  float lit = lightTone;
  if (lit < 0.0f) lit = 0.0f;
  if (lit > 1.0f) lit = 1.0f;
  const float bias = 1.0f - tr.rimLightBias * lit;
  const float d = std::min(1.0f, tr.rimDarken) * edge * bias;
  return 1.0f - d;
}

// Analytic surface tangent of a CSG primitive, in world space: sphere =
// the meridian direction off the world +Y pole, cylinder = its axis
// projected into the tangent plane. Returns false where the primitive has
// no well-defined tangent (sphere pole, cylinder cap, degenerate
// projection), which every caller treats as "no frame here".
//
// Pole = world +Y (the vertical/up axis). CueMol exports scenes in CAMERA
// coordinates (view axis = z), so a z pole would face the camera on every
// sphere -- putting the tangent-field singularity dead center in the
// highlight. The up axis keeps the poles at the top/bottom rim, at grazing.
//
// Shared by the principled anisotropy frame and the NPR hatch UV, so the
// two agree by construction on what "along this surface" means.
inline bool analyticSurfaceTangent(const ShadeContext& c, bool isSphere,
                                   bool isCapped, unsigned primID,
                                   const Vec3& N, const Vec3& Ng,
                                   Vec3& outT) {
  if (isSphere) {
    if (std::fabs(N.y) >= 0.999f) return false;  // pole: no meridian
    const Vec3 tPhi = safeNormalize(cross(Vec3{0.0f, 1.0f, 0.0f}, N));
    outT = cross(N, tPhi);  // meridian (theta) direction
    return true;
  }
  const std::vector<Vec3>& axes =
      isCapped ? c.built.cylCapAxis : c.built.cylAxis;
  if (axes.empty()) return false;
  const Vec3 A = axes[primID];
  const Vec3 ngu = safeNormalize(Ng, N);
  if (std::fabs(dot(ngu, A)) >= 0.99f) return false;  // cap hit
  const float andn = dot(A, N);
  const Vec3 proj{A.x - N.x * andn, A.y - N.y * andn, A.z - N.z * andn};
  if (dot(proj, proj) < 1.0e-12f) return false;
  outT = safeNormalize(proj);
  return true;
}

// Surface parameterization for the NPR hatch, built from that tangent:
// (u, v) = (P.T, P.B) with B = N x T. The lattice is periodic, so the
// arbitrary constant offset of projecting the world position is harmless;
// what matters is that u runs ALONG the form (a cylinder's u is exactly
// its axial distance), which is what makes strokes follow it instead of
// the screen. Returns false when the primitive has no tangent.
inline bool hatchAnalyticUv(const ShadeContext& c, bool isSphere,
                            bool isCapped, unsigned primID, const Vec3& N,
                            const Vec3& Ng, const Vec3& P, float& outU,
                            float& outV) {
  Vec3 T;
  if (!analyticSurfaceTangent(c, isSphere, isCapped, primID, N, Ng, T))
    return false;
  const Vec3 B = cross(N, T);
  outU = dot(P, T);
  outV = dot(P, B);
  return true;
}

// Shade a single ray hit. `rh` is the Embree hit, `rd` the ray direction, `org`
// the ray origin, and (px, py) the hi-res pixel (for deterministic AO/shadow
// sampling).
inline HitShade shadeHit(const ShadeContext& c, const RTCRayHit& rh,
                         const Vec3& rd, const Vec3& org, uint32_t px,
                         uint32_t py) {
  HitShade hs;
  RTCScene rscene = c.built.scene;
  // The environment dome (opt.envLights > 0) only works if its lights cast
  // shadows, so it implicitly turns shadows on (in addition to the explicit
  // --shadows flag). Outline primitives are still excluded at their call site.
  const bool shadowsActive = c.opt.shadows || c.opt.envLights > 0;
  const GeomRecord& rec = c.built.records[rh.hit.geomID];
  const Vec3 V = normalize(Vec3{-rd.x, -rd.y, -rd.z});
  if (isEdgeKind(rec.kind)) {
    // Object-space edge line: its exact color, untouched by lights, shadows,
    // ambient, AO or GI (not GI-eligible, so the composite leaves it alone).
    const bool arc = rec.kind == GeomKind::EdgeArc;
    const Vec4& fc = arc ? c.built.edgeArcColor[rh.hit.primID]
                         : c.built.edgeLineColor[rh.hit.primID];
    hs.color = Vec3{fc.x, fc.y, fc.z};
    hs.opacity = fc.w;
    hs.group = arc ? c.built.edgeArcGroup[rh.hit.primID]
                   : c.built.edgeLineGroup[rh.hit.primID];
    hs.normal = faceForward(
        normalize(Vec3{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z}), rd);
    // Id as an open cylinder of its section (kind bits 2).
    hs.objectId = (static_cast<uint32_t>(hs.group) << 2) | 2u;
    return hs;
  }
  if (rec.kind == GeomKind::Mesh) {
    // Interpolate the shading normal and pigment color (slots 0/1).
    float nbuf[3] = {0, 0, 0};
    float cbuf[4] = {0, 0, 0, 1};
    rtcInterpolate0(rec.geom, rh.hit.primID, rh.hit.u, rh.hit.v,
                    RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 0, nbuf, 3);
    rtcInterpolate0(rec.geom, rh.hit.primID, rh.hit.u, rh.hit.v,
                    RTC_BUFFER_TYPE_VERTEX_ATTRIBUTE, 1, cbuf, 4);
    // Face-forward the SMOOTH shading normal using the GEOMETRIC normal Ng, NOT
    // the interpolated normal itself. At grazing incidence on a smoothly curved
    // surface (e.g. a tube bending toward the viewer, seen nearly along its axis)
    // dot(N_interp, rd) is ~0 and noisy across neighboring pixels, so a faceForward
    // keyed on N_interp flips it erratically per pixel -- a jagged dark shading
    // wedge. Ng is piecewise-constant per triangle and changes sign cleanly only at
    // the true silhouette, so keying the flip on Ng is stable. (rh.hit.Ng follows
    // the mesh winding, which CueMol emits consistently outward.)
    const Vec3 Ng{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z};
    const Vec3 NgF = faceForward(Ng, rd);
    Vec3 N = normalize(Vec3{nbuf[0], nbuf[1], nbuf[2]});
    if (dot(N, NgF) < 0.0f) N = Vec3{-N.x, -N.y, -N.z};
    const Vec3 C = {cbuf[0], cbuf[1], cbuf[2]};
    const Material& triMat = c.mesh.materialForTri(rh.hit.primID);
    // Hit point. The GEOMETRIC normal Ng (declared above) is shared by the AO and
    // shadow secondary rays; offsetting the secondary-ray origin along Ng avoids
    // self-hits on concave meshes.
    const Vec3 P{org.x + rd.x * rh.ray.tfar, org.y + rd.y * rh.ray.tfar,
                 org.z + rd.z * rh.ray.tfar};
    // Self-intersection epsilon for the secondary (AO/shadow) rays: the SAME
    // scale-adaptive value the transparency walk uses, from the PRIMARY ray
    // length rh.ray.tfar. A far camera makes the hit-point error ~ tfar*2^-23,
    // so a fixed / t=1 epsilon is far too small and the surface shadows itself
    // (shadow acne).
    const float secEps = selfIntersectEps(P, rd, rh.ray.tfar);
    // AO darkens ONLY the ambient term; gated off by default (aoSamples == 0)
    // so the flag-less render stays bit-exact (aoFactor == 1 -> x*1 == x).
    // aoFactor is per-channel (Vec3); the legacy path fills {s,s,s} so the
    // ambient float ops are unchanged. With any enhancement requested
    // (aoEnhanced) the multi-scale/falloff estimator runs instead; otherwise the
    // legacy binary computeAO runs verbatim, keeping --ao-samples-only renders
    // bit-identical too.
    AoShade ao = aoShadeForHit(c, rscene, P, Ng, N, C, secEps, rh.ray.tfar, px,
                               py, &hs.aoPatched);
    Vec3 aoFactor = ao.aoFactor;
    Vec3 ambLight = ao.ambLight;
    float diffuseAo = ao.diffuseAo;  // direct-diffuse AO scale (1 = ambient-only)
    AOResult aoAov = ao.aov;         // captured for the AOVs (default = open)
    // Main-path AO / G-buffer AOVs (OIDN guide + surface-irradiance-cache input
    // + AO-tuning debug). Gated on aoWriteAov; the color computed above is
    // unchanged whether or not these are written.
    if (c.opt.aoWriteAov) {
      hs.albedo = C;
      hs.normal = N;
      hs.bentNormal = aoAov.bent;
      hs.contactAo = aoAov.contact;
      hs.shapeAo = aoAov.shape;
      hs.avgHitDist = aoAov.avgHitDist;
    } else if (c.opt.gi || c.opt.aaMode == 1) {
      // GI cache seeds need the smooth shading normal and pigment at the first
      // mesh hit even when the AO AOVs are off; the adaptive-AA mask needs the
      // normal for its normal-delta predicate. Neither feeds the color.
      hs.albedo = C;
      hs.normal = N;
    }
    // A-route GI composite: when GI is on, DROP the constant ambient term from
    // the local shade (zero ambLight for this mesh hit) and instead add the
    // gathered, occlusion-aware indirect in a post-pass. Folding the receiver's
    // diffuse reflectance (mat.diffuse * pigment) here lets the post-pass do a
    // plain L += giIntensity * giReflectance * E_cached. The outline/primitive
    // path keeps its ambient (flat color) and gets no indirect. Toon/NPR
    // finishes (Material::toonLike -- incl. the unlit "nolighting" flat
    // color, whose only light IS the ambient term) are exempt: GI neither
    // replaces their ambient nor composites indirect onto them, and their
    // ambient evaluates at UNIT ambient -- under GI the scene ambientColor
    // carries the gather's energy split (the bench dims it to
    // _light_inten * _amb_frac), not the toon look's base color, so unit
    // ambient makes the GI render match the non-GI look. Outside GI
    // (basic/AO modes) toon follows the scene ambient/AO exactly as before.
    if (c.opt.gi && triMat.toonLike()) {
      ambLight = Vec3{1.0f, 1.0f, 1.0f};
    } else if (c.opt.gi) {
      hs.giReflectance =
          Vec3{triMat.diffuseWeight() * C.x, triMat.diffuseWeight() * C.y,
               triMat.diffuseWeight() * C.z};
      hs.giEligible = 1;
      ambLight = Vec3{0.0f, 0.0f, 0.0f};
    }
    // Traced-reflection ownership: POV materials opt in via `reflection`;
    // principled materials whenever their specular lobe exists (metallic or
    // dielectric F0 > 0). Principled folds the Fresnel into the pass
    // (reflF0), so reflectivity is 1 and the lobe width is alpha = r^2
    // (below the mirror cut the single-ray mirror pass owns the pixel;
    // pt2Glossy off keeps every principled reflection a mirror).
    const bool principled = triMat.model == ShadingModel::Principled;
    const bool pbrSpec =
        principled &&
        (triMat.pbr.metallic > 1e-4f || triMat.pbr.specular > 1e-4f);
    const bool traceRefl =
        c.opt.giIntegrator == 2 && c.opt.pt2Reflect && c.opt.gi &&
        (principled ? pbrSpec : triMat.reflection > 0.0f);
    if (traceRefl) {
      if (principled) {
        hs.reflectivity = 1.0f;
        hs.reflF0 = principledF0(triMat, C);
        if (c.opt.pt2Glossy) {
          const float a = triMat.pbr.roughness * triMat.pbr.roughness;
          hs.reflAlpha = (a >= kPt2GlossyAlphaMin) ? a : 0.0f;
        }
      } else {
        hs.reflectivity = triMat.reflection;
        if (c.opt.pt2Glossy && triMat.specular > 0.0f)
          hs.reflAlpha = pt2GgxAlphaFromRoughness(triMat.roughness);
      }
    }
    ToneAccum toneAcc;
    toneAcc.wrap = c.opt.hatch.enable ? c.opt.hatch.tone.wrap : 0.0f;
    hs.color = shadeLocal(triMat, C, N, V, c.lights, ambLight, c.bg,
                          c.opt.specularScale, aoFactor, diffuseAo, P, Ng, secEps,
                          rscene, shadowsActive,
                          c.opt.shadowSamples * c.shadowSampleMul, px, py,
                          traceRefl, nullptr,
                          c.opt.hatch.enable ? &toneAcc : nullptr);
    hs.opacity = cbuf[3];
    hs.group = c.mesh.groupForTri(rh.hit.primID);
    // NPR hatch tone (ToneRecipe): lighting-only scalar from the shadowed
    // per-light diffuse sum plus the AO split. Uses the quality gather's
    // contact/shape when it ran (aoEnhanced/aoWriteAov), else the raw
    // openness for both. The albedo AOV feeds the Albedo base / FromAlbedo
    // ink of the hatch composite.
    if (c.opt.hatch.enable) {
      const ToneRecipe& tr = c.opt.hatch.tone;
      const bool aoQuality = c.opt.aoEnhanced() || c.opt.aoWriteAov;
      const float cAo = aoQuality ? aoAov.contact : ao.openness;
      const float sAo = aoQuality ? aoAov.shape : ao.openness;
      float t = tr.ambient + tr.diffuseWeight * toneAcc.diffuse;
      t *= std::pow(cAo, tr.contactAoPow) * std::pow(sAo, tr.shapeAoPow);
      t *= hatchRimFactor(tr, N, V, t);
      if (tr.specularCut > 0.0f && toneAcc.specular > tr.specularCut)
        t = 1.0f;
      hs.hatchTone = t;
      if (c.opt.hatch.needsAlbedo()) hs.albedo = C;
    }
    // Edge G-buffer (only when the stroke edge pass is on; otherwise the
    // material-index side-tables are empty and these reads must not happen).
    if (c.opt.strokeEdges.enable) {
      // Crease AOV: store the SMOOTH interpolated shading normal N (slot-0
      // interpolated, already face-forwarded at line above). The geometric Ng
      // is piecewise-constant per triangle and would crease at EVERY facet edge
      // of a smooth CueMol SES/ribbon mesh; the smooth N only diverges across a
      // genuine geometric crease, which is what the crease class must detect.
      hs.normal = N;
      hs.objectId = (static_cast<uint32_t>(hs.group) << 2) |
                    static_cast<uint32_t>(rec.kind);  // kindBits: Mesh == 0
      // Mesh materialId is the per-triangle index directly (base 0;
      // triMaterialId is uint8 so it never collides with the sphere/cyl offsets
      // above it). For instanced meshes the primID indexes the replicated tris,
      // so reduce it modulo the base triangle count before reading the table.
      if (!c.mesh.triMaterialId.empty()) {
        const std::size_t nt = c.mesh.triMaterialId.size();
        hs.materialId =
            static_cast<uint32_t>(c.mesh.triMaterialId[rh.hit.primID % nt]);
      } else {
        hs.materialId = 0u;
      }
    }
  } else {
    // Outline / VdW primitives: shade with the per-primitive material.
    // The Embree geometric normal Ng is valid for SPHERE_POINT and for both
    // linear-curve modes (ROUND swept-sphere and CONE capped-cone): in round
    // mode and on the cone surface Ng is the non-normalized geometric surface
    // normal POV shades against (flat-curve tangent semantics do not apply).
    // Each cylinder geometry has its own primID space and side-tables; select
    // the table set by kind (Sphere / Cylinder=round edge / capped=cone bond).
    const bool isSphere = (rec.kind == GeomKind::Sphere);
    const bool isCapped = (rec.kind == GeomKind::CylinderCapped);
    const Vec4& fc = isSphere ? c.built.sphereColor[rh.hit.primID]
                     : isCapped ? c.built.cylCapColor[rh.hit.primID]
                                : c.built.cylColor[rh.hit.primID];
    const Material& pm = isSphere ? c.built.sphereMat[rh.hit.primID]
                         : isCapped ? c.built.cylCapMat[rh.hit.primID]
                                    : c.built.cylMat[rh.hit.primID];
    Vec3 N = faceForward(
        normalize(Vec3{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z}), rd);
    // Adaptive-AA mask needs the analytic normal for its normal-delta predicate
    // (otherwise only filled under strokeEdges / pt1 below). Never feeds color.
    if (c.opt.aaMode == 1) hs.normal = N;
    const Vec3 P{org.x + rd.x * rh.ray.tfar, org.y + rd.y * rh.ray.tfar,
                 org.z + rd.z * rh.ray.tfar};
    // The cap of a group clip plane is a Sphere-table entry (see
    // BuiltScene::planeCapEntry0); a grid-painted one takes its color at P.
    const Vec3 C = (isSphere && rh.hit.primID >= c.built.planeCapEntry0)
                       ? planeCapColor(c.built, rh.hit.primID, P,
                                       Vec3{fc.x, fc.y, fc.z})
                       : Vec3{fc.x, fc.y, fc.z};
    const Vec3 Ng{rh.hit.Ng_x, rh.hit.Ng_y, rh.hit.Ng_z};
    const float secEps = selfIntersectEps(P, rd, rh.ray.tfar);
    // Distinguish a REAL CSG primitive (CueMol VdW atom ball / chemical bond)
    // from a baked NPR outline decoration (silhouette edge cylinder / joint dot)
    // via the fromEdge side-tables. Real primitives receive AO AND cast/receive
    // shadows exactly like the mesh (so a CPK atom buried in a pocket darkens
    // like the SES around it instead of floating bright); outline decoration
    // stays flat and unshadowed -- the original gate, now scoped to outline
    // geometry only. With AO and shadows off (aoSamples == 0, shadows == false)
    // the helper/shadow are neutral, so the flag-less render is byte-identical.
    const bool fromEdge =
        isSphere ? (!c.built.sphereFromEdge.empty() &&
                    c.built.sphereFromEdge[rh.hit.primID])
        : isCapped ? (!c.built.cylCapFromEdge.empty() &&
                      c.built.cylCapFromEdge[rh.hit.primID])
                   : (!c.built.cylFromEdge.empty() &&
                      c.built.cylFromEdge[rh.hit.primID]);
    Vec3 aoFactor{1.0f, 1.0f, 1.0f};
    Vec3 ambLight = c.ambLight;
    float diffuseAo = 1.0f;
    // Hatch-tone AO inputs, hoisted out of the !fromEdge scope (baked NPR
    // outline decoration gets no AO, so its tone keeps the open defaults).
    float toneContact = 1.0f;
    float toneShape = 1.0f;
    if (!fromEdge) {
      AoShade ao = aoShadeForHit(c, rscene, P, Ng, N, C, secEps, rh.ray.tfar,
                                 px, py, &hs.aoPatched);
      aoFactor = ao.aoFactor;
      ambLight = ao.ambLight;
      diffuseAo = ao.diffuseAo;
      if (c.opt.hatch.enable) {
        const bool aoQuality = c.opt.aoEnhanced() || c.opt.aoWriteAov;
        toneContact = aoQuality ? ao.aov.contact : ao.openness;
        toneShape = aoQuality ? ao.aov.shape : ao.openness;
      }
      // pt1/pt2 only (giIntegrator >= 1): a REAL CSG primitive receives
      // gathered indirect exactly like the mesh -- drop its constant ambient
      // and record the reflectance for the post-pass composite. Gated on the
      // integrator so the cache path stays byte-identical (its GI remains
      // mesh-only). The normal/albedo AOVs feed the full-res gather and the
      // OIDN guides. Toon/unlit finishes are exempt and evaluate their
      // ambient at UNIT ambient under GI (see the mesh branch).
      if (c.opt.gi && c.opt.giIntegrator >= 1 && pm.toonLike()) {
        ambLight = Vec3{1.0f, 1.0f, 1.0f};
      } else if (c.opt.gi && c.opt.giIntegrator >= 1) {
        hs.giReflectance =
            Vec3{pm.diffuseWeight() * C.x, pm.diffuseWeight() * C.y,
                 pm.diffuseWeight() * C.z};
        hs.giEligible = 1;
        hs.albedo = C;
        hs.normal = N;
        ambLight = Vec3{0.0f, 0.0f, 0.0f};
      }
    }
    // Real primitives receive light shadows (a buried atom is occluded from the
    // lights); outline decoration is never shadowed (silhouette must not darken).
    const bool primShadows = !fromEdge && shadowsActive;
    // Anisotropy tangent frame (principled sphere/cylinder only), from the
    // shared analytic tangent: poles, caps and degenerate projections fall
    // back to isotropic (tanValid stays false). The anisotropyRotation is
    // baked into the tangent HERE so the direct highlight and the E_spec
    // glossy pass share one frame definition.
    Vec3 anisoT{0.0f, 0.0f, 0.0f};
    float anisoAspect = 1.0f;
    bool tanValid = false;
    if (pm.model == ShadingModel::Principled && pm.pbr.anisotropy != 0.0f &&
        !fromEdge) {
      Vec3 t1{0.0f, 0.0f, 0.0f};
      tanValid = analyticSurfaceTangent(c, isSphere, isCapped, rh.hit.primID,
                                        N, Ng, t1);
      if (tanValid) {
        if (pm.pbr.anisotropyRotation != 0.0f) {
          const float ang = pm.pbr.anisotropyRotation * 6.2831853072f;
          const Vec3 t2 = cross(N, t1);
          const float ca = std::cos(ang), sa = std::sin(ang);
          t1 = Vec3{ca * t1.x + sa * t2.x, ca * t1.y + sa * t2.y,
                    ca * t1.z + sa * t2.z};
        }
        anisoT = t1;
        anisoAspect = principledAspect(pm.pbr.anisotropy);
      }
    }
    // Traced-reflection ownership, primitive path (see the mesh branch).
    const bool principledP = pm.model == ShadingModel::Principled;
    const bool pbrSpecP =
        principledP && (pm.pbr.metallic > 1e-4f || pm.pbr.specular > 1e-4f);
    const bool traceReflP =
        c.opt.giIntegrator == 2 && c.opt.pt2Reflect && c.opt.gi && !fromEdge &&
        (principledP ? pbrSpecP : pm.reflection > 0.0f);
    if (traceReflP) {
      if (principledP) {
        hs.reflectivity = 1.0f;
        hs.reflF0 = principledF0(pm, C);
        if (c.opt.pt2Glossy) {
          const float a = pm.pbr.roughness * pm.pbr.roughness;
          hs.reflAlpha = (a >= kPt2GlossyAlphaMin) ? a : 0.0f;
          if (tanValid) {
            hs.reflTangent = anisoT;
            hs.reflAspect = anisoAspect;
          }
        }
      } else {
        hs.reflectivity = pm.reflection;
        if (c.opt.pt2Glossy && pm.specular > 0.0f)
          hs.reflAlpha = pt2GgxAlphaFromRoughness(pm.roughness);
      }
    }
    ToneAccum toneAcc;
    toneAcc.wrap = c.opt.hatch.enable ? c.opt.hatch.tone.wrap : 0.0f;
    hs.color = shadeLocal(pm, C, N, V, c.lights, ambLight, c.bg,
                          c.opt.specularScale, aoFactor, diffuseAo, P, Ng, secEps,
                          rscene, primShadows,
                          c.opt.shadowSamples * c.shadowSampleMul, px, py,
                          traceReflP, tanValid ? &anisoT : nullptr,
                          c.opt.hatch.enable ? &toneAcc : nullptr);
    hs.opacity = fc.w;
    // NPR hatch tone: same recipe as the mesh branch (see there); the AO
    // split values were hoisted above so fromEdge decoration stays neutral.
    if (c.opt.hatch.enable) {
      const ToneRecipe& tr = c.opt.hatch.tone;
      float t = tr.ambient + tr.diffuseWeight * toneAcc.diffuse;
      t *= std::pow(toneContact, tr.contactAoPow) *
           std::pow(toneShape, tr.shapeAoPow);
      t *= hatchRimFactor(tr, N, V, t);
      if (tr.specularCut > 0.0f && toneAcc.specular > tr.specularCut)
        t = 1.0f;
      hs.hatchTone = t;
      if (c.opt.hatch.needsAlbedo()) hs.albedo = C;
      // Surface-following stroke coordinate, from the same analytic frame
      // the principled anisotropy uses. Mesh hits have no such frame, so
      // only this (CSG primitive) branch can fill it.
      if (c.opt.hatch.uvSource == HatchUvSource::Analytic) {
        float uu = 0.0f, vv = 0.0f;
        if (hatchAnalyticUv(c, isSphere, isCapped, rh.hit.primID, N, Ng, P,
                            uu, vv)) {
          hs.hatchUv[0] = uu;
          hs.hatchUv[1] = vv;
          hs.hatchUvValid = 1;
        }
      }
    }
    hs.group = isSphere ? c.built.sphereGroup[rh.hit.primID]
               : isCapped ? c.built.cylCapGroup[rh.hit.primID]
                          : c.built.cylGroup[rh.hit.primID];
    // Edge G-buffer (only when the edge pass is on; the material-index
    // side-tables are empty otherwise, so these reads must be gated).
    if (c.opt.strokeEdges.enable) {
      hs.normal = N;  // analytic face-forwarded normal: the TRUE smooth normal
                      // of a sphere/cylinder surface (no facet interpolation)
      hs.objectId = (static_cast<uint32_t>(hs.group) << 2) |
                    static_cast<uint32_t>(rec.kind);  // Sphere=1,Cyl=2,CylCap=3
      // Global materialId: per-kind offset above the mesh material block plus the
      // precomputed raw per-primitive index.
      const BuiltScene& b = c.built;
      if (isSphere)
        hs.materialId = b.meshMatCount + b.sphereMatIndex[rh.hit.primID];
      else if (isCapped)
        hs.materialId = b.meshMatCount + b.sphereMatCount + b.cylMatCount +
                        b.cylCapMatIndex[rh.hit.primID];
      else
        hs.materialId =
            b.meshMatCount + b.sphereMatCount + b.cylMatIndex[rh.hit.primID];
    }
    // edge_line2 gradient: opacity varies p0 (fc.w) -> p1 (opacity1) along the
    // segment. For both linear-curve modes rh.hit.u is the axial curve fraction
    // in [0,1], so a linear lerp reproduces POV's "gradient z" transmit fade
    // (uniform when opacity1 < 0). Opaque outlines and uniform bonds
    // (opacity1 < 0) are unaffected.
    if (!isSphere) {
      const float op1 = isCapped ? c.built.cylCapOpacity1[rh.hit.primID]
                                 : c.built.cylOpacity1[rh.hit.primID];
      if (op1 >= 0.0f) {
        float u = rh.hit.u;
        if (u < 0.0f) u = 0.0f;
        if (u > 1.0f) u = 1.0f;
        hs.opacity = fc.w * (1.0f - u) + op1 * u;
      }
    }
  }
  return hs;
}

}  // namespace detail
}  // namespace umbreon
