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

// Turning what the engine records into the surface a renderer sees.
//
// One rule decides the whole module: water on a wall is ONE surface. A drop
// and the trail behind it are not two objects that happen to overlap, they are
// a single skin, because anything else leaves an internal face and a water
// shader draws that as a seam.
//
// So there is no drop primitive here. A run is swept along its own points and
// closed with a rounded cap at each end, and the cap at the head, being a dome
// of the radius recorded there, IS the drop. A drop with no trail is the same
// code with one point.
#pragma once

#include "drippy_core.h"
#include "drippy_mesh.h"

#include <array>
#include <cstdint>
#include <vector>

namespace drippy {

// What kind of water a triangle is part of, for a host that wants to treat
// the kinds apart: a ripple shader on the pools alone, say. A drop and the
// streak behind it are one skin on purpose, so the drop heading a run is Run
// too; where the drop ends and the streak begins is the age, not the kind.
enum class WaterKind : std::uint8_t {
  Run,       // a streak, with or without its drop at the head
  Drop,      // a still drop drawn as a lens
  Hanging,   // a still drop drawn as a pendant
  Pool,      // never drawn since the pools went (2026-10-02); kept so every
             // kind after it keeps the number a host has stored
  Running,   // a running drop that heads no run
  Falling,   // a drop that has let go
  Bead,      // a loose droplet a trail left
  Mist,      // a mist droplet drawn as triangles
  Splash,    // a splash's crown and rim, and its droplets drawn as triangles
  Raindrop,  // a raindrop coming in to land
};
// How many kinds there are: every list by kind, in the engine, the harness and
// each host, is this long (the audit of 2026-11-24, F39).
constexpr int kWaterKinds = static_cast<int>(WaterKind::Raindrop) + 1;
static_assert(kWaterKinds == 10, "a kind of water was added: give it its place in every list by kind and in each host");

// Plain geometry. Deliberately not a Mesh: nothing here needs neighbours or
// areas, and building them for something that is thrown away every frame would
// cost more than the surface itself.
struct Surface {
  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;
  // Filled by AppendFrameSurface only when FrameChannels asks for them, and
  // then one per point and one per triangle.
  //
  // How fast each point is moving, in metres per display second, for motion
  // blur: the triangles change from frame to frame, so a renderer cannot
  // work it out by comparing two frames.
  std::vector<Vec3> velocity;
  // Which body each triangle is part of: the drop slot for a drop and for a
  // run, whose drop it is, and -1 for a loose bead or mist. A slot is handed
  // on to a new drop, so a trail that outlives its drop can share it with
  // the drop now in that slot.
  std::vector<int> body;
  // Which kind of water each triangle is, one per triangle.
  std::vector<WaterKind> kind;
  // How long ago the water at each point was laid, in display seconds, one
  // per point: 0 at a drop, a pool or anything moving, rising along a trail
  // behind its drop, and since it landed for a loose bead or mist.
  std::vector<float> age;
  // How much of the water at each point came out of a flow source, 0 for
  // rain to 1, one per point; and the source that gave most of the water of
  // each triangle where that is more than half of it, or -1, one per
  // triangle (docs/superpowers/specs/2026-09-30-flow-sources-design.md).
  std::vector<float> source;
  std::vector<int> sourceOf;
};

// What a frame hands the host besides its shape. Nothing that is not asked
// for is filled or costs anything.
struct FrameChannels {
  bool velocity = false;
  bool body = false;
  bool kind = false;
  bool age = false;
  bool source = false;
};

// Every channel of a Surface besides its points and triangles, said once:
// those kept one per point, and those kept one per triangle, each handed to
// `f` as its member, the value a piece that drew nothing there gives it, and
// the FrameChannels flag that asks for it. Every step that clears, pads,
// copies, compacts or checks a Surface goes through these, so a channel
// added to Surface is listed here and carried everywhere (the audit of
// 2026-11-24, F38).
template <class F>
void ForPointChannels(F&& f) {
  f(&Surface::velocity, Vec3{}, &FrameChannels::velocity);
  f(&Surface::age, 0.0f, &FrameChannels::age);
  f(&Surface::source, 0.0f, &FrameChannels::source);
}
template <class F>
void ForTriChannels(F&& f) {
  f(&Surface::body, -1, &FrameChannels::body);
  f(&Surface::kind, WaterKind::Run, &FrameChannels::kind);
  f(&Surface::sourceOf, -1, &FrameChannels::source);
}

// Emptied, its memory kept, so a surface drawn into again reuses it.
inline void ClearSurface(Surface* s) {
  s->points.clear();
  s->tris.clear();
  ForPointChannels([s](auto ch, auto, auto) { (s->*ch).clear(); });
  ForTriChannels([s](auto ch, auto, auto) { (s->*ch).clear(); });
}

// Each channel `asked` names made one per point of the first `points` and
// one per triangle of the first `tris`, what it gains given its empty value.
inline void PadChannels(Surface* s, const FrameChannels& asked,
                        std::size_t points, std::size_t tris) {
  ForPointChannels([&](auto ch, auto none, bool FrameChannels::*on) {
    if (asked.*on) (s->*ch).resize(points, none);
  });
  ForTriChannels([&](auto ch, auto none, bool FrameChannels::*on) {
    if (asked.*on) (s->*ch).resize(tris, none);
  });
}
// The same, to as many points and triangles as `s` has.
inline void PadChannels(Surface* s, const FrameChannels& asked) {
  PadChannels(s, asked, s->points.size(), s->tris.size());
}

// Point `i` of `from`, or triangle `t`, onto the end of each of `to`'s
// channels that `from` carries in full; the point or triangle itself is the
// caller's to add.
inline void AppendPointChannels(Surface* to, const Surface& from, std::size_t i) {
  const std::size_t n = from.points.size();
  ForPointChannels([&](auto ch, auto, auto) {
    if ((from.*ch).size() == n) (to->*ch).push_back((from.*ch)[i]);
  });
}
inline void AppendTriChannels(Surface* to, const Surface& from, std::size_t t) {
  const std::size_t n = from.tris.size();
  ForTriChannels([&](auto ch, auto, auto) {
    if ((from.*ch).size() == n) (to->*ch).push_back((from.*ch)[t]);
  });
}

// Within `s`, point `from` moved to `to`, or triangle `from` to `to`, in
// every channel it carries in full of `n` (the count before compacting); and
// each such channel cut to `kept` once the compacting is done.
inline void MovePointChannels(Surface* s, std::size_t n, std::size_t from, std::size_t to) {
  ForPointChannels([&](auto ch, auto, auto) {
    if ((s->*ch).size() == n) (s->*ch)[to] = (s->*ch)[from];
  });
}
inline void MoveTriChannels(Surface* s, std::size_t n, std::size_t from, std::size_t to) {
  ForTriChannels([&](auto ch, auto, auto) {
    if ((s->*ch).size() == n) (s->*ch)[to] = (s->*ch)[from];
  });
}
inline void CutPointChannels(Surface* s, std::size_t n, std::size_t kept) {
  ForPointChannels([&](auto ch, auto, auto) {
    if ((s->*ch).size() == n) (s->*ch).resize(kept);
  });
}
inline void CutTriChannels(Surface* s, std::size_t n, std::size_t kept) {
  ForTriChannels([&](auto ch, auto, auto) {
    if ((s->*ch).size() == n) (s->*ch).resize(kept);
  });
}

// A frame of a plan made on a moving mesh. `mesh` is then the mesh as it
// stands at the moment asked, PosedMesh of the host's points, and this says
// what the plan was made on; the water is moved onto `mesh` before the skin
// is built on it, so a pendant hangs down in the pose. Everything the skin
// fixes to the surface, its irregularity and the pools of a trail, is asked
// on the planned mesh, so it stays on the skin as the skin moves.
struct Posing {
  const Mesh* planned = nullptr;
  // How fast each point of `mesh` moves, per display second, for motion
  // blur: added to every point of the water on it.
  const std::vector<Vec3>* velocity = nullptr;
};

// One mist droplet placed on the surface: the lens from MistLens, turned,
// sized and moved. Point p of the lens lands at
//   pos + x * p.x + y * p.y + z * p.z
// so the three axes are the columns of a matrix a host takes as it is. They
// are at right angles and of equal length, which is the droplet's size.
struct Instance {
  Vec3 pos;
  Vec3 x, y, z;
};

// Mist droplets handed out as copies of MistLens: a matrix each, which bead
// of the plan each is, the same droplet under the same number in every frame
// it lies, and how fast it moves in metres per display second, for motion
// blur, filled only when FrameChannels asks for velocity. As splash droplets
// are handed out; bare matrices could be neither blurred nor followed from
// one frame to the next (the audit of 2026-09-24).
struct MistInstances {
  std::vector<Instance> droplets;
  std::vector<int> id;
  std::vector<Vec3> velocity;
};

// The one lens every mist droplet is a copy of, at size 1 and at the origin,
// with the surface under it facing +y.
//
// A droplet of mist is a single flattened lens, and nothing about its SHAPE
// differs from one to the next: the flattening is one setting, the surface
// noise only makes it bigger or smaller and moves it sideways. So it is one
// lens and a matrix each. Its resolution is the one for the Mist size
// setting, and mist built as triangles takes that same resolution. Measured at 250 drops, mist was 56 per cent of a frame's triangles.
Surface MistLens(const Settings& s);

// One frame's water, whole, in one buffer.
//
// This is the call a host wants: it reads the runs, the loose beads and the
// resting drops, and it leaves out anything that would have a surface nobody
// can see. A lens entirely inside another body shows nothing from outside,
// but its surface is still there INSIDE the water and a shader that refracts
// draws every one of them.
//
// It has to happen here rather than in the plan, because being inside
// something is a fact about a moment: a droplet lies inside a drop until the
// drop runs on. Measured at 250 drops, 909 of 11283 lenses a frame.
//
// With `mist` given, mist droplets come out as instances of MistLens there
// instead of as triangles in `out`. A droplet hanging under an overhang is
// still triangles, because a pendant's shape depends on how steep the
// surface is. Without it, everything is triangles, as it always was.
//
// Returns how many were left out.
//
// With `channels`, the surface also carries each point's velocity and each
// triangle's body. A drop moves with its velocity, a falling one with its
// fall; the head of a run moves with its drop and the trail behind it is
// lying still, over one and a half to three of the drop's radii; loose beads
// and mist are still.
//
// With `threads`, the frame is spread over the host's threads and comes out
// the same to the bit. Scrubbing is what a customer feels frame by frame, and
// on the dancing character at Amount 1350 a frame on one core is 95 ms.
//
// With `sourceStreaks`, one per flow source of the plan, how tall and wide its
// streaks are drawn, in place of Streak height and Streak width
// (FrameRequest::sourceStreaks).
//
// With `hidden`, a bit per WaterKind (1u << kind), that water is left out,
// before Join water joins what is left (FrameRequest::hidden).
int AppendFrameSurface(Surface* out, const Mesh& mesh, const Plan& plan,
                       double t, const Settings& s,
                       MistInstances* mist = nullptr,
                       const FrameChannels& channels = FrameChannels(),
                       const Posing& posing = Posing(),
                       const ForParts& threads = ForParts(),
                       const std::vector<SourceStreak>* sourceStreaks = nullptr,
                       std::uint32_t hidden = 0);

// What a frame's skin is built from, for an artist who builds his own
// (Alex, 2026-10-06, F19): every streak as a curve, tail first and its drop
// last, and every drop, bead and droplet of mist drawn on its own as a
// point. Not the skin's points: the plan's, as the skin is swept along them.
struct Skeleton {
  // Curve c has the points from curveStart[c] up to curveStart[c + 1].
  std::vector<Vec3> curvePoints;
  std::vector<int> curveStart;       // one more than there are curves
  std::vector<float> curveRadius;    // per curve point: the water there
  std::vector<float> curveWidth;     // how wide its track is there
  std::vector<float> curveAge;       // display seconds since it was laid
  std::vector<int> curveDrop;        // per curve: the drop that laid it
  // Per curve and per point: the flow source that gave most of the water,
  // or -1, as Surface::sourceOf says it of the triangles drawn from it.
  std::vector<int> curveSource;
  std::vector<Vec3> points;
  std::vector<float> pointRadius;
  std::vector<Vec3> pointVelocity;   // metres per display second
  std::vector<WaterKind> pointKind;  // Drop, Hanging, Running, Falling, Bead or Mist
  // The drop's number for a drop, the bead's for a bead or mist, as
  // FrameChannels::body and MistInstances::id number them.
  std::vector<int> pointId;
  std::vector<int> pointSource;
};

// The skeleton of the frame at `t`, on `mesh` as AppendFrameSurface takes
// it, the kinds in `hidden` left out. Lying water stands still: the skin's
// own speed on a moving mesh is not in it.
void FrameSkeleton(Skeleton* out, const Mesh& mesh, const Plan& plan, double t,
                   const Settings& given, const Posing& posing = Posing(),
                   std::uint32_t hidden = 0);

// Smooths the mesh of `s` by `amount`, 0 to 1 (Settings::softening), as a
// smoothing deformer does: up to 80 passes moving every point halfway to
// the middle of its neighbours, and every fourth pass each body pushed out
// along its normals until it holds its water again, so lumps and creases
// melt while no body shrinks, flattens or lifts off. A body of fewer than
// 64 points, a droplet or a small bead, stays as it is. The triangles and
// every channel stay as they are; 0 leaves `s` untouched to the bit.
void SoftenSurface(Surface* s, double amount, const ForParts& threads = ForParts());

// Leaves out of `s` every triangle whose kind is a bit of `hidden`, and the
// points only they used, every channel with them. Needs `s.kind`.
void LeaveOutKinds(Surface* s, std::uint32_t hidden);

}  // namespace drippy
