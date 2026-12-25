// Tests for the view-space clipping planes (Scene::clipNear/clipFar): primary
// rays are clamped to the [clipNear, clipFar] view-z range, and with the
// stroke edge pass on the renderer captures the clip-cut G-buffer (clipCut /
// clipNearVz / clipFarVz) the edge pass uses to keep cut boundaries
// line-free. The material-sphere scene of render_test_util frames a radius-1
// sphere at the origin from an ortho camera at z=10, so the center ray's
// front hit is at view-z 9 and the interior back-wall hit at view-z 11.
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "render_test_util.hpp"
#include "test_util.hpp"

int main() {
  umbreon::test::Suite s("clip_planes");
  const umbreon::Vec4 red{1.0f, 0.0f, 0.0f, 1.0f};
  const umbreon::Vec3 bg{0.0f, 0.0f, 1.0f};  // blue background
  umbreon::Material mat;
  mat.ambient = 0.2f;
  mat.diffuse = 0.8f;
  auto scene = [&]() { return makeMaterialSphereScene(red, mat, bg); };
  umbreon::RenderOptions o;
  o.width = 5;
  o.height = 5;
  o.supersample = 1;

  // --- no clip: the defaults leave the sphere visible (regression guard).
  {
    umbreon::FrameResult f = umbreon::render(scene(), o);
    s.check("no clip: center hits the sphere (red-ish)",
            f.color[kCenterRgba] > 0.3f && f.color[kCenterRgba + 2] < 0.5f);
  }

  // --- far plane in front of the sphere: everything clipped -> background.
  {
    umbreon::Scene sc = scene();
    sc.clipFar = 8.0f;
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("clipFar 8: sphere fully clipped -> background",
            approx(f.color[kCenterRgba + 2], bg.z, 1e-4f) &&
                f.color[kCenterRgba] < 1e-4f);
  }

  // --- near plane behind the sphere: everything clipped -> background.
  {
    umbreon::Scene sc = scene();
    sc.clipNear = 12.0f;
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("clipNear 12: sphere fully clipped -> background",
            f.color[kCenterRgba] < 1e-4f);
  }

  // --- near plane through the center: the front hemisphere is clipped and
  // the center ray sees the INTERIOR of the back wall (a backface hit at
  // view-z 11). With edges on, the clip-cut G-buffer marks it (confirmed by
  // the any-hit ray finding the clipped front hemisphere).
  {
    umbreon::Scene sc = scene();
    sc.clipNear = 10.0f;
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;
    umbreon::FrameResult f = umbreon::render(sc, oe);
    s.check("clipNear 10: center still hits (interior back wall)",
            f.viewZ[kCenterPix] > 10.5f && f.viewZ[kCenterPix] < 11.5f);
    s.check_eq("clipNear 10: clip-cut interior flagged",
               static_cast<int>(f.clipCut[kCenterPix]), 1);
    // A corner ray misses the sphere entirely: nothing was clipped along it.
    s.check_eq("clipNear 10: miss ray far from the sphere stays unflagged",
               static_cast<int>(f.clipCut[0]), 0);
    s.check("clipNear 10: unclipped miss ray records no removed hit",
            f.clipNearVz[0] == 0.0f && f.clipFarVz[0] == 0.0f);
  }

  // --- far plane in front: the center becomes a BACKGROUND pixel whose ray
  // records the removed front hit (view-z 9) in clipFarVz.
  {
    umbreon::Scene sc = scene();
    sc.clipFar = 8.0f;
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;
    umbreon::FrameResult f = umbreon::render(sc, oe);
    s.check("clipFar 8: removed hit recorded beyond the plane",
            approx(f.clipFarVz[kCenterPix], 9.0f, 1e-2f));
    s.check("clipFar 8: nothing recorded in front of a near plane",
            f.clipNearVz[kCenterPix] == 0.0f);
  }

  // --- near plane behind: the removed hit lands in clipNearVz instead.
  {
    umbreon::Scene sc = scene();
    sc.clipNear = 12.0f;
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;
    umbreon::FrameResult f = umbreon::render(sc, oe);
    s.check("clipNear 12: removed hit recorded in front of the plane",
            approx(f.clipNearVz[kCenterPix], 9.0f, 1e-2f));
  }

  // --- edges off: the clip-cut planes stay unallocated (no extra memory).
  {
    umbreon::Scene sc = scene();
    sc.clipNear = 10.0f;
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("edges off: clip-cut planes not allocated", f.clipCut.empty());
  }

  // --- slab cap (Scene::clipCapMesh / groupClipCap). A closed cube
  // [-1,1]^3 is the cap solid of group 0; the near plane at view-z 10 cuts it
  // at z = 0, and the center ray starts inside it.
  auto cube = []() {
    using umbreon::Vec3;
    umbreon::Mesh m;
    const Vec3 c[8] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
                       {-1, -1, 1},  {1, -1, 1},  {1, 1, 1},  {-1, 1, 1}};
    const int f[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                          {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2},
                          {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5}};
    for (const Vec3& p : c) {
      m.positions.push_back(p);
      m.normals.push_back(Vec3{0, 0, 1});
      m.colors.push_back(umbreon::Vec4{1, 1, 1, 1});
    }
    for (const auto& t : f)
      for (int k = 0; k < 3; ++k) m.index.push_back(std::uint32_t(t[k]));
    return m;
  };
  auto capScene = [&](umbreon::ClipCapMode mode) {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    sc.mesh = cube();
    sc.clipCapMesh = cube();
    sc.clipNear = 10.0f;
    umbreon::ClipCapStyle st;
    st.mode = mode;
    st.color = umbreon::Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    st.material = mat;
    sc.groupClipCap.push_back(st);
    return sc;
  };
  // Head-on key light on a plane facing the camera: lit = 0.2 + 0.8 * 0.5.
  const float capLit = 0.6f;

  // Solid: the center shows the cap color at the near plane, flagged as a
  // clip cut; a ray beside the cube still sees the background.
  {
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;
    umbreon::FrameResult f =
        umbreon::render(capScene(umbreon::ClipCapMode::Solid), oe);
    s.check("cap solid: center is the lit cap color",
            approx(f.color[kCenterRgba + 1], capLit, 1e-3f) &&
                f.color[kCenterRgba] < 1e-4f);
    s.check("cap solid: at the near plane",
            approx(f.viewZ[kCenterPix], 10.0f, 1e-3f));
    s.check_eq("cap solid: marked as a clip cut",
               static_cast<int>(f.clipCut[kCenterPix]), 1);
    s.check("cap solid: outside the solid stays background",
            approx(f.color[2], bg.z, 1e-4f));
  }

  // Grid: the color is interpolated on the plane (red at x = -1, blue at
  // x = +1, so the center x = 0 is the mix).
  {
    umbreon::Scene sc = capScene(umbreon::ClipCapMode::Grid);
    umbreon::ClipCapGrid& g = sc.groupClipCap[0].grid;
    g.origin = umbreon::Vec3{-1, -1, 0};
    g.du = umbreon::Vec3{2, 0, 0};
    g.dv = umbreon::Vec3{0, 2, 0};
    g.nu = 2;
    g.nv = 2;
    g.colors = {red, {0, 0, 1, 1}, red, {0, 0, 1, 1}};
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("cap grid: center is the interpolated color",
            approx(f.color[kCenterRgba], 0.5f * capLit, 1e-3f) &&
                approx(f.color[kCenterRgba + 2], 0.5f * capLit, 1e-3f));
  }

  // The cap solid is never drawn: with no visible mesh and the near plane in
  // front of the cube, the center is background.
  {
    umbreon::Scene sc = capScene(umbreon::ClipCapMode::Solid);
    sc.mesh = umbreon::Mesh{};
    sc.clipNear = 5.0f;
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("cap solid not drawn: center is background",
            approx(f.color[kCenterRgba + 2], bg.z, 1e-4f) &&
                f.color[kCenterRgba + 1] < 1e-4f);
  }

  // Winding count (ClipCapStyle::winding): two overlapping closed cubes of
  // one group (the second moved by (0.5, 0, 0.5), so no faces coincide). The
  // center ray starts inside both: the parity count sees an even number of
  // crossings (no cap), the winding count their union (cap).
  {
    auto overlapped = [&](bool winding) {
      umbreon::Scene sc = capScene(umbreon::ClipCapMode::Solid);
      sc.mesh = umbreon::Mesh{};
      umbreon::Mesh m = cube();
      const umbreon::Mesh b = cube();
      const std::uint32_t base = std::uint32_t(m.positions.size());
      for (const umbreon::Vec3& p : b.positions)
        m.positions.push_back(p + umbreon::Vec3{0.5f, 0.0f, 0.5f});
      m.normals.insert(m.normals.end(), b.normals.begin(), b.normals.end());
      m.colors.insert(m.colors.end(), b.colors.begin(), b.colors.end());
      for (std::uint32_t i : b.index) m.index.push_back(base + i);
      sc.clipCapMesh = m;
      sc.groupClipCap[0].winding = winding;
      return umbreon::render(sc, o);
    };
    const umbreon::FrameResult fp = overlapped(false);
    const umbreon::FrameResult fw = overlapped(true);
    s.check("cap parity: the overlap of two solids is a hole",
            fp.color[kCenterRgba + 1] < 1e-4f);
    s.check("cap winding: the overlap is capped (the union)",
            approx(fw.color[kCenterRgba + 1], capLit, 1e-3f));
  }

  // Sphere caps (ClipCapStyle::prims): two overlapping spheres cut through
  // their centers split along the radical plane (x = 0.24), not halfway
  // between the centers (x = -0.05): the center pixel (x = 0) is inside both
  // and shows the large red sphere, whose power distance there is the least.
  {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    sc.clipNear = 10.0f;
    umbreon::Sphere a;
    a.center = {-0.6f, 0.0f, 0.0f};
    a.radius = 1.0f;
    a.color = red;
    a.material = mat;
    umbreon::Sphere b = a;
    b.center = {0.5f, 0.0f, 0.0f};
    b.radius = 0.6f;
    b.color = umbreon::Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    sc.spheres = {a, b};
    umbreon::ClipCapStyle st;
    st.prims = umbreon::ClipCapPrimMode::Own;
    sc.groupClipCap.push_back(st);
    umbreon::FrameResult f = umbreon::render(sc, o);
    const std::size_t right = (2 * 5 + 3) * 4;  // x = 0.8: inside b only
    s.check("sphere caps: the least power distance wins",
            approx(f.color[kCenterRgba], capLit, 1e-3f) &&
                f.color[kCenterRgba + 1] < 1e-4f);
    s.check("sphere caps: own color beyond the radical plane",
            approx(f.color[right + 1], capLit, 1e-3f) && f.color[right] < 1e-4f);
  }

  // --- clip planes of groups (Scene::groupClipPlanes). The 5x5 ortho image
  // samples x = -1.6, -0.8, 0, 0.8, 1.6 along the middle row; the unit
  // sphere covers the three inner columns.
  const std::size_t kLeft = (2 * 5 + 1) * 4, kRight = (2 * 5 + 3) * 4;
  auto isBg = [&](const umbreon::FrameResult& f, std::size_t at) {
    return f.color[at] < 1e-4f && approx(f.color[at + 2], bg.z, 1e-4f);
  };
  auto isRed = [&](const umbreon::FrameResult& f, std::size_t at) {
    return f.color[at] > 0.1f && f.color[at + 2] < 0.5f;
  };

  // A plane across the view direction keeps x >= 0.4 of the sphere: the cut
  // side shows the background (neither the removed near side nor the inside
  // of the far side), the kept side the sphere.
  {
    umbreon::Scene sc = scene();
    umbreon::GroupClipPlane gp;
    gp.group = 0;
    gp.normal = umbreon::Vec3{2.0f, 0.0f, 0.0f};  // any length
    gp.point = umbreon::Vec3{0.4f, 0.0f, 0.0f};
    sc.groupClipPlanes.push_back(gp);
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("group plane: cut side of the sphere -> background",
            isBg(f, kLeft) && isBg(f, kCenterRgba));
    s.check("group plane: kept side of the sphere stays", isRed(f, kRight));

    // The plane of another group does not cut this sphere.
    sc.groupClipPlanes[0].group = 1;
    f = umbreon::render(sc, o);
    s.check("group plane: a sphere of another group is not cut",
            isRed(f, kLeft) && isRed(f, kCenterRgba) && isRed(f, kRight));
  }

  // A mesh is cut the same way (quad in z = 0, plane keeps x >= 0).
  {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    sc.mesh = makeQuad(red);
    umbreon::GroupClipPlane gp;
    gp.normal = umbreon::Vec3{1.0f, 0.0f, 0.0f};
    sc.groupClipPlanes.push_back(gp);
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("group plane: cut side of the mesh -> background", isBg(f, kLeft));
    s.check("group plane: kept side of the mesh stays", isRed(f, kRight));
  }

  // The removed part does not exist for secondary rays either. A sphere
  // (group 1) hangs between the head-on light and a quad (group 0): it hides
  // the quad center and shadows it. Cut the whole sphere away and the center
  // shows the quad, lit (0.2 + 0.8 * 0.5 = 0.6), not in shadow (0.2).
  {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    sc.mesh = makeQuad(red);
    umbreon::Sphere sp;
    sp.center = {0, 0, 3};
    sp.radius = 1.0f;
    sp.color = umbreon::Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    sp.material = mat;
    sp.group = 1;
    sc.spheres.push_back(sp);
    umbreon::RenderOptions os = o;
    os.shadows = true;

    umbreon::FrameResult f = umbreon::render(sc, os);
    s.check("no group plane: the sphere hides the quad center",
            f.color[kCenterRgba + 1] > 0.3f && f.color[kCenterRgba] < 0.1f);

    umbreon::GroupClipPlane gp;
    gp.group = 1;
    gp.normal = umbreon::Vec3{0.0f, 0.0f, 1.0f};
    gp.point = umbreon::Vec3{0.0f, 0.0f, 100.0f};  // the sphere is all below
    sc.groupClipPlanes.push_back(gp);
    f = umbreon::render(sc, os);
    s.check("group plane: the removed sphere is not seen",
            f.color[kCenterRgba + 1] < 1e-4f);
    s.check("group plane: the removed sphere casts no shadow",
            approx(f.color[kCenterRgba], 0.6f, 1e-3f));
  }

  // --- caps of group clip planes (GroupClipPlane::cap). The cube
  // [-1,1]^3 of group 0 is cut at z = 0, keeping z <= 0: the cap is the
  // square at z = 0 facing the camera (view-z 10).
  auto planeCapScene = [&](umbreon::ClipCapMode mode) {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    sc.mesh = cube();
    sc.clipCapMesh = cube();
    umbreon::GroupClipPlane gp;
    gp.normal = umbreon::Vec3{0.0f, 0.0f, -1.0f};
    gp.cap.mode = mode;
    gp.cap.color = umbreon::Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    gp.cap.material = mat;
    sc.groupClipPlanes.push_back(gp);
    return sc;
  };

  // Solid: lit like any head-on face, at the plane, with the outward normal
  // (-normal). Outside the solid the plane paints nothing. With the edge
  // pass on (it traces the scene after render() returns) nothing breaks, and
  // the cap is not flagged as a slab cut.
  {
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;
    umbreon::FrameResult f =
        umbreon::render(planeCapScene(umbreon::ClipCapMode::Solid), oe);
    s.check("plane cap solid: center is the lit cap color",
            approx(f.color[kCenterRgba + 1], capLit, 1e-3f) &&
                f.color[kCenterRgba] < 1e-4f);
    s.check("plane cap solid: at the plane",
            approx(f.viewZ[kCenterPix], 10.0f, 1e-3f));
    s.check("plane cap solid: the normal is -normal of the plane",
            approx(f.normal[kCenterPix * 3 + 2], 1.0f, 1e-4f));
    // (without the edge pass: the cap is a real face, so the silhouette of
    // the cut solid gets its stroke line, which reaches the corner pixel)
    const umbreon::FrameResult fn =
        umbreon::render(planeCapScene(umbreon::ClipCapMode::Solid), o);
    s.check("plane cap solid: outside the solid stays background",
            approx(fn.color[2], bg.z, 1e-4f) && fn.color[1] < 1e-4f);
    s.check_eq("plane cap solid: not a slab clip cut",
               f.clipCut.empty() ? 0 : static_cast<int>(f.clipCut[kCenterPix]),
               0);
  }

  // Off (the default): the cut is open and shows the inside of the mesh.
  {
    umbreon::Scene sc = planeCapScene(umbreon::ClipCapMode::Off);
    umbreon::RenderOptions oe = o;
    oe.strokeEdges.enable = true;  // for the view-z buffer
    umbreon::FrameResult f = umbreon::render(sc, oe);
    s.check("plane cap off: the far wall of the cube shows",
            approx(f.viewZ[kCenterPix], 11.0f, 1e-3f));
  }

  // Grid: interpolated on the plane, as the slab cap grid.
  {
    umbreon::Scene sc = planeCapScene(umbreon::ClipCapMode::Grid);
    umbreon::ClipCapGrid& g = sc.groupClipPlanes[0].cap.grid;
    g.origin = umbreon::Vec3{-1, -1, 0};
    g.du = umbreon::Vec3{2, 0, 0};
    g.dv = umbreon::Vec3{0, 2, 0};
    g.nu = 2;
    g.nv = 2;
    g.colors = {red, {0, 0, 1, 1}, red, {0, 0, 1, 1}};
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("plane cap grid: center is the interpolated color",
            approx(f.color[kCenterRgba], 0.5f * capLit, 1e-3f) &&
                approx(f.color[kCenterRgba + 2], 0.5f * capLit, 1e-3f));
  }

  // The cap is ordinary geometry for the lights. Light from the side (45
  // degrees): the removed half of the cube lies between the cap center and
  // the light and must not shadow it (0.2 + 0.8 * 0.5 * cos 45), while a
  // sphere of another group on that line does (ambient only, 0.2).
  {
    umbreon::Scene sc = planeCapScene(umbreon::ClipCapMode::Solid);
    sc.lights[0].direction = umbreon::Vec3{-1.0f, 0.0f, -1.0f};
    umbreon::RenderOptions os = o;
    os.shadows = true;
    umbreon::FrameResult f = umbreon::render(sc, os);
    const float side = 0.2f + 0.8f * 0.5f * 0.70710678f;
    s.check("plane cap: the removed part does not shadow the cap",
            approx(f.color[kCenterRgba + 1], side, 2e-3f));

    umbreon::Sphere sp;
    sp.center = {1.5f, 0.0f, 1.5f};
    sp.radius = 0.5f;
    sp.color = red;
    sp.material = mat;
    sp.group = 1;
    sc.spheres.push_back(sp);
    f = umbreon::render(sc, os);
    s.check("plane cap: what stays in front shadows the cap",
            approx(f.color[kCenterRgba + 1], 0.2f, 2e-3f));
  }

  // GI integrators reach the cap through their own hit dispatch: pt1 and the
  // irradiance cache both render it, lit (not black).
  {
    for (int integ = 0; integ <= 1; ++integ) {
      umbreon::RenderOptions og = o;
      og.gi = true;
      og.giIntegrator = integ;
      umbreon::FrameResult f =
          umbreon::render(planeCapScene(umbreon::ClipCapMode::Solid), og);
      s.check(std::string("plane cap under GI integrator ") +
                  std::to_string(integ) + ": lit, not black",
              f.color[kCenterRgba + 1] > 0.2f && f.color[kCenterRgba] < 0.1f);
    }
  }

  // Sphere caps on the plane split along the radical plane, like the slab
  // sphere caps (the same two spheres, cut at z = 0).
  {
    umbreon::Scene sc;
    sc.camera = makeOrthoCam();
    sc.lights.push_back(makeKeyLight());
    sc.background = bg;
    umbreon::Sphere a;
    a.center = {-0.6f, 0.0f, 0.0f};
    a.radius = 1.0f;
    a.color = red;
    a.material = mat;
    umbreon::Sphere b = a;
    b.center = {0.5f, 0.0f, 0.0f};
    b.radius = 0.6f;
    b.color = umbreon::Vec4{0.0f, 1.0f, 0.0f, 1.0f};
    sc.spheres = {a, b};
    umbreon::GroupClipPlane gp;
    gp.normal = umbreon::Vec3{0.0f, 0.0f, -1.0f};
    gp.cap.prims = umbreon::ClipCapPrimMode::Own;
    sc.groupClipPlanes.push_back(gp);
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("plane sphere caps: the least power distance wins",
            approx(f.color[kCenterRgba], capLit, 1e-3f) &&
                f.color[kCenterRgba + 1] < 1e-4f);
    s.check("plane sphere caps: own color beyond the radical plane",
            approx(f.color[kRight + 1], capLit, 1e-3f) &&
                f.color[kRight] < 1e-4f);
  }

  // Slab cap and group plane together: the slab cap of a group is dropped
  // where the group's own plane cuts the near plane point, and the slab cap
  // of another group under it stays. Two cubes share the solid space (groups
  // 0 and 1); the near plane cuts both at z = 0, and group 1 (the higher id,
  // which would win) is cut away for x < 0.4.
  {
    umbreon::Scene sc = capScene(umbreon::ClipCapMode::Solid);
    umbreon::Mesh two = cube();
    const umbreon::Mesh b = cube();
    const std::uint32_t base = std::uint32_t(two.positions.size());
    // slightly smaller, so that no faces coincide (coincident faces count
    // as one crossing)
    for (const umbreon::Vec3& q : b.positions)
      two.positions.push_back(q * 0.9f);
    two.normals.insert(two.normals.end(), b.normals.begin(), b.normals.end());
    two.colors.insert(two.colors.end(), b.colors.begin(), b.colors.end());
    for (std::uint32_t i : b.index) two.index.push_back(base + i);
    two.triGroupId.assign(12, 0);
    two.triGroupId.insert(two.triGroupId.end(), 12, 1);
    sc.mesh = two;
    sc.clipCapMesh = two;
    umbreon::ClipCapStyle st1 = sc.groupClipCap[0];
    st1.color = umbreon::Vec4{1.0f, 0.0f, 0.0f, 1.0f};
    sc.groupClipCap.push_back(st1);  // group 1: red slab cap
    umbreon::GroupClipPlane gp;
    gp.group = 1;
    gp.normal = umbreon::Vec3{1.0f, 0.0f, 0.0f};
    gp.point = umbreon::Vec3{0.4f, 0.0f, 0.0f};
    sc.groupClipPlanes.push_back(gp);
    umbreon::FrameResult f = umbreon::render(sc, o);
    s.check("slab cap + plane: the cut group's cap is dropped, the other shows",
            approx(f.color[kCenterRgba + 1], capLit, 1e-3f) &&
                f.color[kCenterRgba] < 1e-4f);
    s.check("slab cap + plane: the kept side keeps the higher group's cap",
            approx(f.color[kRight], capLit, 1e-3f) &&
                f.color[kRight + 1] < 1e-4f);
  }

  // Invalid planes are refused.
  {
    umbreon::Scene sc = scene();
    umbreon::GroupClipPlane gp;
    sc.groupClipPlanes.push_back(gp);
    sc.groupClipPlanes.push_back(gp);
    bool threw = false;
    try {
      umbreon::render(sc, o);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    s.check("group plane: two planes for one group are refused", threw);
  }

  return s.report();
}
