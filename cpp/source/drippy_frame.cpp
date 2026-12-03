// Drippy - rain on a surface, scrubbable on the timeline.
// Copyright (C) 2026 Cornelius Dammrich
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.
//
// This file is also conveyed by its author, the sole copyright holder,
// under a separate proprietary licence as part of the Drippy plugins for
// Cinema 4D and Houdini. That does not affect your rights under the GPL above.

#include "drippy_frame.h"

#include "drippy_mesh.h"
#include "drippy_pose.h"
#include "drippy_tiles.h"

#include <algorithm>

namespace drippy {

namespace {

// Where `p` lies over triangle `tri` of `m`: the weights of corners 1 and 2
// and its height off the face.
Vec3 PlaceOver(const Mesh& m, int tri, const Vec3& p) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  const Vec3& a = m.points[static_cast<std::size_t>(v[0])];
  double w[3];
  Barycentric(a, m.points[static_cast<std::size_t>(v[1])],
              m.points[static_cast<std::size_t>(v[2])], p, w);
  return Vec3{w[1], w[2], Dot(p - a, m.normals[static_cast<std::size_t>(tri)])};
}

// That place on `m` as it stands.
Vec3 PlaceOn(const Mesh& m, int tri, const Vec3& at) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  return m.points[static_cast<std::size_t>(v[0])] * (1.0 - at.x - at.y) +
         m.points[static_cast<std::size_t>(v[1])] * at.x +
         m.points[static_cast<std::size_t>(v[2])] * at.y +
         m.normals[static_cast<std::size_t>(tri)] * at.z;
}

// How fast the skin moves at that place, from each corner's speed.
Vec3 SpeedAt(const Mesh& m, const std::vector<Vec3>& velocity, int tri,
             const Vec3& at) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  return velocity[static_cast<std::size_t>(v[0])] * (1.0 - at.x - at.y) +
         velocity[static_cast<std::size_t>(v[1])] * at.x +
         velocity[static_cast<std::size_t>(v[2])] * at.y;
}

// The directions fixed to triangle `tri` of `m`, or the world's where it has
// none.
TriFrame FrameAt(const Mesh& m, int tri) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  TriFrame f;
  if (!FrameOf(m.points[static_cast<std::size_t>(v[0])],
               m.points[static_cast<std::size_t>(v[1])],
               m.normals[static_cast<std::size_t>(tri)], &f)) {
    f.u = Vec3{1.0, 0.0, 0.0};
    f.w = Vec3{0.0, 0.0, 1.0};
    f.n = Vec3{0.0, 1.0, 0.0};
  }
  return f;
}

// An axis in a triangle's directions, and back.
Vec3 Into(const TriFrame& f, const Vec3& x) {
  return Vec3{Dot(f.u, x), Dot(f.w, x), Dot(f.n, x)};
}
Vec3 OutOf(const TriFrame& f, const Vec3& c) {
  return f.u * c.x + f.w * c.y + f.n * c.z;
}

// Droplets bound to the triangle nearest each: those whose centre stands
// further off the surface than `inAir` times their size are in the air and
// left out when `inAir` is above 0. `keep` says which were kept.
void BindDroplets(const Mesh& pose, const TriangleTree& tree,
                  const std::vector<Instance>& droplets, double inAir,
                  std::vector<Instance>* keptDroplets, std::vector<int>* tri,
                  std::vector<Vec3>* at, std::vector<std::array<Vec3, 3>>* axes,
                  std::vector<char>* keep) {
  keep->assign(droplets.size(), 1);
  for (std::size_t i = 0; i < droplets.size(); ++i) {
    const Instance& d = droplets[i];
    const SurfacePoint near = NearestOnMesh(pose, tree, d.pos);
    const double size = std::max({Length(d.x), Length(d.y), Length(d.z)});
    if (near.tri < 0 || (inAir > 0.0 && Length(near.pos - d.pos) > inAir * size)) {
      (*keep)[i] = 0;
      continue;
    }
    const TriFrame f = FrameAt(pose, near.tri);
    keptDroplets->push_back(d);
    tri->push_back(near.tri);
    at->push_back(PlaceOver(pose, near.tri, d.pos));
    axes->push_back({Into(f, d.x), Into(f, d.y), Into(f, d.z)});
  }
}

template <class T>
void KeepWhere(std::vector<T>* v, const std::vector<char>& keep) {
  if (v->size() != keep.size()) return;
  std::size_t n = 0;
  for (std::size_t i = 0; i < keep.size(); ++i) {
    if (keep[i]) (*v)[n++] = (*v)[i];
  }
  v->resize(n);
}

// A splash droplet whose centre stands further off the surface than this
// many times its size is in the air; one lying is pressed flat onto it, its
// centre within its own size.
constexpr double kInAir = 1.5;

// The triangles of `in` less what was in the air, falling drops and
// raindrops, and only the points they use, renumbered; each kept point's
// number in `in` goes into `kept`.
void WithoutTheAir(const Surface& in, Surface* out, std::vector<std::size_t>* kept) {
  const bool kinds = in.kind.size() == in.tris.size();
  std::vector<int> newIndex(in.points.size(), -1);
  for (std::size_t t = 0; t < in.tris.size(); ++t) {
    if (kinds && (in.kind[t] == WaterKind::Falling ||
                  in.kind[t] == WaterKind::Raindrop)) {
      continue;
    }
    std::array<int, 3> tri = in.tris[t];
    for (int& c : tri) {
      int& to = newIndex[static_cast<std::size_t>(c)];
      if (to < 0) {
        to = static_cast<int>(kept->size());
        kept->push_back(static_cast<std::size_t>(c));
      }
      c = to;
    }
    out->tris.push_back(tri);
    AppendTriChannels(out, in, t);
  }
}

// `shape` placed as `d` places it, onto the end of `out`: points and
// triangles only.
void AppendCopy(Surface* out, const Surface& shape, const Instance& d) {
  const int base = static_cast<int>(out->points.size());
  for (const Vec3& p : shape.points) {
    out->points.push_back(d.pos + d.x * p.x + d.y * p.y + d.z * p.z);
  }
  for (const std::array<int, 3>& f : shape.tris) {
    out->tris.push_back({{base + f[0], base + f[1], base + f[2]}});
  }
}

// The passes of a frame, in the order DrawFrame runs them, and where each
// runs on a Big Surface plan: on every strip as it is drawn to be copied
// (kOnStrip, DrawStripFrame), on the whole frame once the copies are in it
// (kOnWhole), or on both. A plan without tiles is a whole and runs every
// pass that runs on one. A pass added to a frame is added here first, so
// whether the copies get it, once each or once with the rest, is decided in
// one place: Softening was added at the end of DrawFrame and softened every
// copy twice (the audit of 2026-10-07, M8), and the frame and the strip
// were told apart by a setting zeroed by hand (the audit of 2026-11-24, F29).
enum FramePass {
  kSkeletonPass,   // Curves and Points: the detail plan's; a copy carries none
  kWaterPass,      // the plan's water, its mist as instances or triangles
  kSplashPass,     // the plan's own splashes: a strip plans none
  kCopiesPass,     // Big Surface's copies of its strips and its splashes
  kSourcePass,     // the source channel filled to every point and triangle
  kLeaveOutPass,   // the kinds the request hides, left out
  kSoftenPass,     // Softening, which rounds the copies with everything else
  kFramePasses
};
constexpr unsigned kOnStrip = 1u;
constexpr unsigned kOnWhole = 2u;
constexpr unsigned kPassRuns[kFramePasses] = {
    kOnWhole,              // kSkeletonPass
    kOnStrip | kOnWhole,   // kWaterPass
    kOnWhole,              // kSplashPass
    kOnWhole,              // kCopiesPass
    kOnStrip | kOnWhole,   // kSourcePass: a copy hands its points' on
    kOnStrip | kOnWhole,   // kLeaveOutPass: a copy leaves out what the frame does
    kOnWhole,              // kSoftenPass
};

// DrawFrame's passes that run `on` (kOnStrip or kOnWhole).
int DrawPasses(Frame* out, const Mesh& mesh, const Plan& plan,
               const Settings& given, const FrameRequest& r,
               const ForParts& threads, unsigned on) {
  const auto runs = [on](FramePass pass) { return (kPassRuns[pass] & on) != 0; };
  // Big Surface greys out Fuse and Adaptive (the user, 2026-10-06), so a tiled
  // plan is drawn without them in every host, its detail water and every copy:
  // they were greyed out and still applied (the audit of 2026-11-24, F27).
  Settings untiled;
  if (plan.tiles) {
    untiled = given;
    untiled.joinWater = 0.0;
    untiled.adaptive = 0.0;
  }
  const Settings& s = plan.tiles ? untiled : given;
  ClearSurface(&out->surface);
  out->mist.droplets.clear();
  out->mist.id.clear();
  out->mist.velocity.clear();
  out->splashDroplets.droplets.clear();
  out->splashDroplets.id.clear();
  out->splashDroplets.velocity.clear();
  out->tiles.shapes.clear();
  out->tiles.shape.clear();
  out->tiles.at.clear();
  out->tiles.firstSplash = -1;
  out->skeleton = Skeleton();
  if (!PlanFitsMesh(plan, mesh)) return 0;
  if (runs(kSkeletonPass) && r.skeleton) {
    FrameSkeleton(&out->skeleton, mesh, plan, r.t, s, r.posing, r.hidden);
  }
  // What is left out is found by its kind, asked for or not.
  FrameChannels channels = r.channels;
  if (r.hidden != 0) channels.kind = true;
  const int left = !runs(kWaterPass) ? 0 : AppendFrameSurface(
      &out->surface, mesh, plan, r.t, s,
      r.mistAsInstances ? &out->mist : nullptr, channels, r.posing, threads,
      r.sourceStreaks, r.hidden);
  const std::uint32_t splashBits =
      (1u << static_cast<int>(WaterKind::Splash)) | (1u << static_cast<int>(WaterKind::Raindrop));
  if (runs(kSplashPass) && r.splashes && !plan.splashes.empty() &&
      (r.hidden & splashBits) != splashBits) {
    AppendSplashSurface(&out->surface, &out->splashDroplets, mesh, plan, r.t,
                        s, channels, r.posing, threads, r.crowns);
    // A splash's droplets drawn as copies are its kind.
    if ((r.hidden & (1u << static_cast<int>(WaterKind::Splash))) != 0) {
      out->splashDroplets.droplets.clear();
      out->splashDroplets.id.clear();
      out->splashDroplets.velocity.clear();
    }
  }
  // Big Surface's copies of its strips (drippy_tiles.h). Not on another
  // pose (a preview carried with a child that moves before its bake): they
  // would stand where the object was; Bake plans the motion, copying
  // nothing (the second review of 2026-10-05).
  if (runs(kCopiesPass) && plan.tiles && r.posing.planned == nullptr) {
    // With the kind forced as above: without it every copied triangle was
    // padded as a streak, and Streaks off took them all (F85).
    FrameRequest tiled = r;
    tiled.channels = channels;
    AppendTiles(out, mesh, plan, s, tiled, threads);
    AppendTileSplashes(out, mesh, plan, s, tiled);
  }
  // Splashes are the rain's: no source water in them.
  if (runs(kSourcePass) && r.channels.source) {
    out->surface.source.resize(out->surface.points.size(), 0.0f);
    out->surface.sourceOf.resize(out->surface.tris.size(), -1);
  }
  // What was left out of the water before its join is left out of what came
  // after it too: splashes, and Big Surface's copies drawn as triangles.
  if (runs(kLeaveOutPass) && r.hidden != 0) {
    LeaveOutKinds(&out->surface, r.hidden);
    if (!r.channels.kind) out->surface.kind.clear();
  }
  // Softening rounds all of it, joined water, splashes and copies alike;
  // droplets handed out as copies of one shape are not rounded.
  if (runs(kSoftenPass)) {
    SoftenSurface(&out->surface, s.softening, threads);
    for (Surface& shape : out->tiles.shapes) SoftenSurface(&shape, s.softening, threads);
  }
  return left;
}

}  // namespace

int DrawFrame(Frame* out, const Mesh& mesh, const Plan& plan,
              const Settings& given, const FrameRequest& r,
              const ForParts& threads) {
  return DrawPasses(out, mesh, plan, given, r, threads, kOnWhole);
}

int DrawStripFrame(Frame* out, const Mesh& mesh, const Plan& plan,
                   const Settings& s, const FrameRequest& r,
                   const ForParts& threads) {
  return DrawPasses(out, mesh, plan, s, r, threads, kOnStrip);
}

void FreezeFrame(FrozenFrame* out, const Frame& given, const Mesh& pose,
                 const ForParts& threads) {
  // Big Surface's copies handed out as instances are held as the triangles
  // they stand for: a held frame keeps no instances.
  Frame expanded;
  if (!given.tiles.at.empty()) {
    expanded = given;
    ExpandTiles(&expanded);
  }
  const Frame& drawn = given.tiles.at.empty() ? given : expanded;
  *out = FrozenFrame();
  out->triCount = static_cast<int>(pose.tris.size());
  out->triKey = TrianglesKey(pose);
  if (pose.tris.empty()) return;
  // The surface less what was in the air: its triangles, then only the
  // points they use, renumbered.
  const Surface& in = drawn.surface;
  Surface& s = out->frame.surface;
  std::vector<std::size_t> keptPoints;
  WithoutTheAir(in, &s, &keptPoints);
  for (std::size_t p : keptPoints) {
    s.points.push_back(in.points[p]);
    AppendPointChannels(&s, in, p);
  }
  // Held still: DrawFrozen gives each point the skin's speed under it.
  std::fill(s.velocity.begin(), s.velocity.end(), Vec3{});
  // Each point on the triangle nearest it, in parts: a frame holds hundreds
  // of thousands.
  const TriangleTree tree = BuildTriangleTree(pose);
  out->tri.assign(s.points.size(), -1);
  out->at.assign(s.points.size(), Vec3{});
  InParts(threads, s.points.size(), 4096, [&](std::size_t from, std::size_t to) {
    for (std::size_t i = from; i < to; ++i) {
      const SurfacePoint near = NearestOnMesh(pose, tree, s.points[i]);
      out->tri[i] = near.tri;
      // A point found on no triangle (one that is not a number) stays -1,
      // which FrozenIsWhole refuses, rather than reading triangle -1.
      out->at[i] = near.tri >= 0 ? PlaceOver(pose, near.tri, s.points[i]) : Vec3{};
    }
  });
  // Mist lies on the surface, every droplet of it; a splash droplet only
  // once it has landed.
  std::vector<char> keep;
  MistInstances& mist = out->frame.mist;
  BindDroplets(pose, tree, drawn.mist.droplets, 0.0, &mist.droplets,
               &out->mistTri, &out->mistAt, &out->mistAxes, &keep);
  mist.id = drawn.mist.id;
  KeepWhere(&mist.id, keep);
  if (drawn.mist.velocity.size() == drawn.mist.droplets.size()) {
    mist.velocity.assign(mist.droplets.size(), Vec3{});
  }
  SplashInstances& splash = out->frame.splashDroplets;
  BindDroplets(pose, tree, drawn.splashDroplets.droplets, kInAir,
               &splash.droplets, &out->splashTri, &out->splashAt,
               &out->splashAxes, &keep);
  splash.id = drawn.splashDroplets.id;
  KeepWhere(&splash.id, keep);
  if (drawn.splashDroplets.velocity.size() == drawn.splashDroplets.droplets.size()) {
    splash.velocity.assign(splash.droplets.size(), Vec3{});
  }
}

Surface LyingWater(const Frame& given, const Mesh& pose, const Settings& s) {
  // Big Surface's copies as the triangles they stand for.
  Frame expanded;
  if (!given.tiles.at.empty()) {
    expanded = given;
    ExpandTiles(&expanded);
  }
  const Frame& drawn = given.tiles.at.empty() ? given : expanded;
  Surface out;
  std::vector<std::size_t> kept;
  WithoutTheAir(drawn.surface, &out, &kept);
  // Points and triangles only.
  ForTriChannels([&out](auto ch, auto, auto) { (out.*ch).clear(); });
  for (std::size_t p : kept) out.points.push_back(drawn.surface.points[p]);
  if (!drawn.mist.droplets.empty()) {
    const Surface lens = MistLens(s);
    for (const Instance& d : drawn.mist.droplets) AppendCopy(&out, lens, d);
  }
  if (!drawn.splashDroplets.droplets.empty() && !pose.tris.empty()) {
    const Surface ball = SplashDroplet(s);
    const TriangleTree tree = BuildTriangleTree(pose);
    for (const Instance& d : drawn.splashDroplets.droplets) {
      const SurfacePoint near = NearestOnMesh(pose, tree, d.pos);
      const double size = std::max({Length(d.x), Length(d.y), Length(d.z)});
      if (near.tri < 0 || Length(near.pos - d.pos) > kInAir * size) continue;
      AppendCopy(&out, ball, d);
    }
  }
  return out;
}

void DrawFrozen(Frame* out, const FrozenFrame& frozen, const Mesh& now,
                const std::vector<Vec3>* velocity, const ForParts& threads, bool trianglesKnown) {
  *out = frozen.frame;
  if (static_cast<int>(now.tris.size()) != frozen.triCount ||
      (!trianglesKnown && frozen.triKey != 0 && TrianglesKey(now) != frozen.triKey) || !FrozenIsWhole(frozen)) {
    return;
  }
  const bool moving = velocity != nullptr && velocity->size() == now.points.size();
  Surface& s = out->surface;
  InParts(threads, s.points.size(), 4096, [&](std::size_t from, std::size_t to) {
    for (std::size_t i = from; i < to; ++i) {
      s.points[i] = PlaceOn(now, frozen.tri[i], frozen.at[i]);
      if (moving && i < s.velocity.size()) {
        s.velocity[i] = SpeedAt(now, *velocity, frozen.tri[i], frozen.at[i]);
      }
    }
  });
  auto place = [&](std::vector<Instance>* droplets, std::vector<Vec3>* speed,
                   const std::vector<int>& tri, const std::vector<Vec3>& at,
                   const std::vector<std::array<Vec3, 3>>& axes) {
    for (std::size_t i = 0; i < droplets->size(); ++i) {
      const TriFrame f = FrameAt(now, tri[i]);
      Instance& d = (*droplets)[i];
      d.pos = PlaceOn(now, tri[i], at[i]);
      d.x = OutOf(f, axes[i][0]);
      d.y = OutOf(f, axes[i][1]);
      d.z = OutOf(f, axes[i][2]);
      if (moving && i < speed->size()) {
        (*speed)[i] = SpeedAt(now, *velocity, tri[i], at[i]);
      }
    }
  };
  place(&out->mist.droplets, &out->mist.velocity, frozen.mistTri,
        frozen.mistAt, frozen.mistAxes);
  place(&out->splashDroplets.droplets, &out->splashDroplets.velocity,
        frozen.splashTri, frozen.splashAt, frozen.splashAxes);
}

bool FrozenIsWhole(const FrozenFrame& f) {
  const Surface& s = f.frame.surface;
  const std::size_t np = s.points.size(), nt = s.tris.size();
  auto either = [](std::size_t n, std::size_t want) { return n == 0 || n == want; };
  // Every channel one per point or per triangle, or not there at all.
  bool channels = true;
  ForPointChannels([&](auto ch, auto, auto) {
    if (!either((s.*ch).size(), np)) channels = false;
  });
  ForTriChannels([&](auto ch, auto, auto) {
    if (!either((s.*ch).size(), nt)) channels = false;
  });
  if (f.tri.size() != np || f.at.size() != np || !channels) return false;
  for (const std::array<int, 3>& t : s.tris) {
    for (int c : t) {
      if (c < 0 || static_cast<std::size_t>(c) >= np) return false;
    }
  }
  auto onMesh = [&f](const std::vector<int>& tris) {
    for (int t : tris) {
      if (t < 0 || t >= f.triCount) return false;
    }
    return true;
  };
  const std::size_t nm = f.frame.mist.droplets.size();
  const std::size_t ns = f.frame.splashDroplets.droplets.size();
  return onMesh(f.tri) && onMesh(f.mistTri) && onMesh(f.splashTri) &&
         f.mistTri.size() == nm && f.mistAt.size() == nm && f.mistAxes.size() == nm &&
         either(f.frame.mist.id.size(), nm) && either(f.frame.mist.velocity.size(), nm) &&
         f.splashTri.size() == ns && f.splashAt.size() == ns &&
         f.splashAxes.size() == ns && either(f.frame.splashDroplets.id.size(), ns) &&
         either(f.frame.splashDroplets.velocity.size(), ns);
}

double DrawLooksAhead(const Settings& s) {
  const double scale = s.timeScale > 0.0 ? s.timeScale : 1.0;
  return s.filamentLife > 0.0 ? 2.0 * s.filamentLife / scale : 0.0;
}

}  // namespace drippy
