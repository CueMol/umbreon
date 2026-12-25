// libumbreon INTERNAL header -- not installed, not part of the public API.
// Implementation detail; may change without notice. Do not include downstream.
// Clip planes of transparency groups (Scene::groupClipPlanes): the data the
// Embree callbacks read.
//
// A geometry that holds primitives of a clipped group gets an intersection
// and an occlusion filter (clipFilter). The filter rejects every hit on the
// cut side of the group's plane, so the removed part does not exist for any
// ray kind -- primary, transparency walk, shadow, AO, GI, reflection, the
// edge pass probes -- without the callers knowing.
//
// Lifetime: the callbacks run for as long as the main scene is traced, which
// is longer than EmbreeRenderer::render() (the stroke edge pass traces it
// afterwards) and longer than BuiltScene, a local of render(). So everything
// a callback reads lives here, in one heap object the renderer owns next to
// the scene handle and frees after it; nothing here points into Scene or
// BuiltScene.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <embree4/rtcore.h>

#include "render/scene_build.hpp"
#include "scene.hpp"

namespace umbreon {
namespace detail {

struct ClipContext {
  // dot(n, x) + d < 0 is cut away.
  struct Plane {
    Vec3 n;
    float d = 0.0f;
    uint16_t group = 0;
  };
  std::vector<Plane> planes;
  // group id -> index into planes, or -1. Sized to the highest clipped group
  // + 1; a group beyond it has no plane.
  std::vector<int16_t> groupPlane;

  // What the filter of one geometry reads (its geometry user data).
  struct GeomClip {
    const ClipContext* ctx = nullptr;
    // group of primID % groups.size(); empty = every primitive in group 0
    // (a mesh without triGroupId). The modulo folds the baked instance
    // copies of Scene::instanceOffsets onto the source primitive.
    std::vector<uint16_t> groups;
    // Also reject the hits that leave the primitive (spheres and cylinders).
    // Embree reports the far side of a sphere or curve once its near side is
    // rejected, which would show the inside of a cut atom; the interactive
    // view never draws that, and the cap closes the cut.
    bool rejectBack = false;
    bool used = false;  // the filter is registered on this geometry
  };
  // One slot per geometry kind (GeomKind as index); addresses are stable.
  GeomClip geoms[6];
  // The scene has a primitive of a clipped group in this kind (only those
  // geometries get the filter).
  bool kindClipped[6] = {false, false, false, false, false, false};

  int planeOfGroup(uint16_t g) const {
    return g < groupPlane.size() ? groupPlane[g] : -1;
  }
  bool groupClipped(uint16_t g) const { return planeOfGroup(g) >= 0; }

  // True when the point is on the cut side of the plane of group g.
  bool cuts(uint16_t g, const Vec3& P) const {
    const int ip = planeOfGroup(g);
    if (ip < 0) return false;
    const Plane& pl = planes[static_cast<std::size_t>(ip)];
    return dot(pl.n, P) + pl.d < 0.0f;
  }
};

// Build the context of scene.groupClipPlanes, or null when there is none.
// Throws std::invalid_argument for a group given twice or a zero normal.
ClipContext* makeClipContext(const Scene& scene);

// Register the clip filter on geometry `g` of `kind` when the scene has a
// primitive of a clipped group in that kind, and commit the geometry again.
// Call after the geometry is set up and before rtcCommitScene. No-op when
// clip is null.
void attachClipFilter(ClipContext* clip, RTCGeometry g, GeomKind kind);

// Copy the primID -> group tables of the built scene into the context.
// Call after buildEmbreeScene and before the first ray.
void adoptClipTables(ClipContext& clip, const Scene& scene,
                     const BuiltScene& built);

}  // namespace detail
}  // namespace umbreon
