// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Embree 4 rendering wrapper: turns a Scene into a rendered framebuffer using
// primary camera rays plus direct POV-Ray-style local shading, with optional
// ambient occlusion and shadows (secondary rays; both off by default). No
// global illumination.
//
// Uses the shared RenderOptions / FrameResult structs (render_types.hpp) so the
// two renderers are interchangeable from the bench harness.
#pragma once

#include <embree4/rtcore.h>

#include "render/render_types.hpp"
#include "scene.hpp"

namespace umbreon {

namespace detail {
struct ClipContext;
}

// Renders a Scene with Intel Embree 4.
//
// LIFETIME: render() builds the Embree device + committed scene (BVH) and, by
// default, KEEPS THEM ALIVE in the renderer until the renderer is destroyed (not
// released at the end of render()). This lets the Freestyle stroke edge pass
// (render/stroke_edges.cpp) cast ray-cast-visibility occlusion queries against
// the live BVH after primary rendering, via occluded(). The default (edges off)
// render is byte-identical: the same image is produced; only the device/scene
// teardown is deferred to the destructor.
class EmbreeRenderer {
 public:
  EmbreeRenderer() = default;
  ~EmbreeRenderer();
  EmbreeRenderer(const EmbreeRenderer&) = delete;
  EmbreeRenderer& operator=(const EmbreeRenderer&) = delete;

  // Renders one frame. When `progress` is non-null it receives Setup/CoarseAo/
  // Primary/GlobalIllum phase + per-row updates and is polled for cooperative
  // cancellation at row and pass boundaries; a cancelled render returns a partial
  // FrameResult with cancelled == true. Null keeps the default path byte-identical.
  FrameResult render(const Scene& scene, const RenderOptions& opt,
                     RenderProgress* progress = nullptr);

  // Render against a device the CALLER owns instead of creating one per
  // render(). An RTCDevice is scene-independent -- it is a container for
  // scenes/geometries, and building several scenes from one device in sequence
  // is its normal use -- but creating one re-initialises Embree's task
  // scheduler, which the group-alpha multipass (umbreon.cpp) would otherwise
  // pay once per pass for nothing. The device must outlive this renderer and is
  // NOT released here; nullptr restores the owned-device default.
  void setSharedDevice(RTCDevice device) { sharedDevice_ = device; }

  // Any-hit occlusion test against the live committed scene along the segment
  // P->Q, trimmed by `eps` (relative + absolute floor) at both ends to skip
  // self-hits. True if any geometry occludes the segment in the OPEN interval
  // (matching Freestyle's (0, raylength)). The mesh triangles in
  // `excludeFaces`/`nExclude` (the edge's OWN incident faces) are NOT counted as
  // occluders -- Freestyle self/adjacent-face exclusion -- implemented with an
  // Embree argument intersection filter that rejects hits on the excluded
  // (meshGeomID, primID). When `grazeCosEps` > 0 the same filter ALSO rejects a
  // hit whose face is grazed nearly edge-on (|dir . normalize(Ng)| <= grazeCosEps,
  // Freestyle's fabs(u*normal) > 0.0001): the scale-invariant discriminator that
  // stops a silhouette's own grazing surface from self-occluding without a
  // distance dead zone. When `coplanarEps` (world units) > 0 the filter ALSO
  // rejects a hit whose face PLANE passes through the ray origin (perpendicular
  // distance <= coplanarEps) -- the silhouette point's OWN surface, Freestyle's
  // GeomUtils::COINCIDENT skip -- while counting a real occluder a fold-gap away;
  // this geometric self-surface test lets the topological exclude be just the
  // literal incident faces. Returns false if no scene is currently built.
  bool occluded(const Vec3& p, const Vec3& q, const int* excludeFaces,
                int nExclude, float eps = 1.0e-4f, float grazeCosEps = 0.0f,
                float coplanarEps = 0.0f) const;

 private:
  // Release the currently held device/scene (if any). Idempotent.
  void releaseEmbree();

  RTCDevice device_ = nullptr;
  // Caller-owned device (setSharedDevice). While device_ == sharedDevice_ the
  // handle is borrowed and releaseEmbree() must not release it.
  RTCDevice sharedDevice_ = nullptr;
  RTCScene scene_ = nullptr;  // committed BVH; owned, released in releaseEmbree()
  RTCScene capScene_ = nullptr;  // slab cap count scene; owned like scene_
  // Data of the clip filters registered in scene_ (Scene::groupClipPlanes);
  // null without clip planes. Owned; freed after scene_ in releaseEmbree().
  detail::ClipContext* clip_ = nullptr;
  // Mesh geometry identity captured at render() time, so occluded() can map an
  // excluded mesh-triangle id to an Embree (geomID, primID) hit. meshGeomID_ is
  // RTC_INVALID_GEOMETRY_ID when the scene has no mesh; meshBaseTriCount_ is the
  // de-indexed base triangle count (primID == triId for the first instance copy;
  // primID % meshBaseTriCount_ recovers the base id when instances are baked).
  unsigned int meshGeomID_ = static_cast<unsigned int>(-1);  // RTC_INVALID_GEOMETRY_ID
  unsigned int meshBaseTriCount_ = 0;
};

}  // namespace umbreon
