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

// One frame, the one call a host makes for it.
//
// A frame is the water on the surface, then the splashes on the same Surface
// after it, with the mist droplets and the splash droplets handed out as
// copies of one lens and one ball. That order lived only in the harness, and
// the Cinema 4D plugin and the Blender addon would each have written it again
// (the audit of 2026-09-24).
//
// The wet map is apart: a host builds it once per plan with BuildWetMap and
// asks it per frame (drippy_wet.h).
#pragma once

#include "drippy_core.h"
#include "drippy_shape.h"
#include "drippy_splash.h"

#include <vector>

namespace drippy {

// What is asked of a frame.
struct FrameRequest {
  // Display seconds.
  double t = 0.0;
  // Where the mesh stands at `t` when it moves: see Posing. Default, the
  // planned mesh as it is.
  Posing posing;
  // A flow source's own Streak height and Streak width, one per source of
  // the plan: drawing only, so they plan nothing
  // (docs/superpowers/specs/2026-09-30-flow-sources-design.md).
  const std::vector<SourceStreak>* sourceStreaks = nullptr;
  // What each point and triangle carries besides its shape.
  FrameChannels channels;
  // Mist droplets as copies of MistLens rather than as triangles.
  bool mistAsInstances = true;
  bool splashes = true;
  // A splash's crown drawn with it. Off for the texture bake: a crown stands
  // on the skin but is not water lying on it, and every other part of a
  // splash, its droplets, beads and streaks, is drawn as ever.
  bool crowns = true;
  // Water left out of the frame, a bit per WaterKind (1u << kind), the rest
  // drawn as ever (Alex, 2026-10-06, F20): left out before Join water joins
  // what stays, with the condensation and splash droplets drawn as copies
  // of their kind. 0 hands out everything.
  std::uint32_t hidden = 0;
  // Also what the water is built from, into Frame::skeleton (F19).
  bool skeleton = false;
};

// Big Surface's copies handed out as instances (Settings::tileInstances):
// each strip as one column shows it, once, in that column's own space, and
// a place for every column showing it, its axes taking the shape's x, y and z
// onto the object. A strip's shapes carry the channels a frame was asked for;
// a splash's carry its kind alone (drippy_tilesplash.cpp; the audit of
// 2026-11-24, F97).
struct TileInstances {
  std::vector<Surface> shapes;
  std::vector<int> shape;       // per place, which shape
  std::vector<Instance> at;     // per place
  // Big Surface's splashes are the shapes from here on, -1 for none
  // (AppendTileSplashes).
  int firstSplash = -1;
};

// What a frame is. Kept by the host and drawn into again, so its buffers are
// not made anew every frame.
struct Frame {
  Surface surface;
  MistInstances mist;               // copies of MistLens(s)
  SplashInstances splashDroplets;   // copies of SplashDroplet(s)
  TileInstances tiles;              // Big Surface's copies as instances
  Skeleton skeleton;                // when asked (FrameRequest::skeleton)
};

// The frame at `request.t` into `out`, emptied first. `mesh` is the mesh as
// it stands at that moment, the planned mesh when it stands still, exactly
// as AppendFrameSurface takes it. Returns how many bodies were left out
// because another hides them, as AppendFrameSurface does.
int DrawFrame(Frame* out, const Mesh& mesh, const Plan& plan,
              const Settings& s, const FrameRequest& request,
              const ForParts& threads = ForParts());

// A frame frozen: drawn once and held, every piece of it riding the place on
// the mesh it lies on, so it follows the mesh as the mesh moves and deforms
// and nothing in it moves on its own; a hanging drop stays as it hung, fixed
// to the skin (the user, 2026-10-01, for the look of dried blood). Falling
// drops, raindrops and splash droplets in flight are left out, since they
// lie on nothing. Mist and beads a moving object throws off are kept as they
// are drawn, flying ones included, each riding the triangle nearest it:
// Freeze holds what is there, and an artist who wants no spray in the held
// frame switches Splashes or Falling drops off before freezing (the user,
// 2026-10-04).
//
// Each point keeps the triangle nearest it and where it lies over that
// triangle: two weights on its corners and its height off its face, as a
// moving mesh's water is carried onto its pose (PosedPlace). A mist or
// splash droplet lying on the surface keeps its centre that way and turns
// with its triangle.
struct FrozenFrame {
  Frame frame;               // as drawn when it froze, less what was in the air
  int triCount = 0;          // the triangles of the mesh it froze on
  // And which they are (TrianglesKey), so a mesh with as many but other
  // triangles is told apart; 0 for a frame frozen before it was kept, which
  // is then known by its count alone.
  std::uint64_t triKey = 0;
  std::vector<int> tri;      // per point of frame.surface
  std::vector<Vec3> at;      // per point: weights of corners 1 and 2, height
  std::vector<int> mistTri;  // per mist droplet
  std::vector<Vec3> mistAt;
  std::vector<int> splashTri;  // per splash droplet lying on the surface
  std::vector<Vec3> splashAt;
  // Each droplet's axes against its triangle's own directions (TriFrame),
  // three numbers an axis, so they turn with it: mist then splash droplets.
  std::vector<std::array<Vec3, 3>> mistAxes;
  std::vector<std::array<Vec3, 3>> splashAxes;
};

// `drawn`, drawn on `pose`, frozen onto it. `drawn` must carry the kind of
// water per triangle to leave out what was in the air.
void FreezeFrame(FrozenFrame* out, const Frame& drawn, const Mesh& pose,
                 const ForParts& threads = ForParts());

// The water of `drawn` that lies on the skin, as one surface for the texture
// bake: what is falling and the raindrops left out, mist added as triangles
// of MistLens and every splash droplet that lies (its centre within one and a
// half times its size of `pose`, the rule Freeze keeps one by) as triangles of
// SplashDroplet. Points and triangles only. `drawn` must carry the kind of
// water per triangle and have been drawn on `pose`; draw it without crowns,
// which stand on the skin but are not lying water (FrameRequest::crowns).
Surface LyingWater(const Frame& drawn, const Mesh& pose, const Settings& s);

// The frozen frame on the mesh as it stands now, `now`, which has the
// triangles it froze on. With `velocity`, each point of `now`'s speed per
// display second, the water moves as fast as the skin under it, for motion
// blur; else it stands still. On a mesh with other triangles, by count or by
// which they are, it is drawn as it froze.
// A host that has made sure `now` has the triangles it froze on passes
// `trianglesKnown`, which spares hashing them every frame.
void DrawFrozen(Frame* out, const FrozenFrame& frozen, const Mesh& now,
                const std::vector<Vec3>* velocity = nullptr,
                const ForParts& threads = ForParts(), bool trianglesKnown = false);

// Whether every count and index inside `frozen` agrees with the table it
// names, for a host reading one back.
bool FrozenIsWhole(const FrozenFrame& frozen);

// How far past a moment a plan has to reach, in display seconds, for that
// moment to be drawn as the plan of the whole shot draws it. The drawing
// looks ahead: a thread thins over up to twice its life before it parts
// (Plan::beadPinch), and when it parts can be settled that late, by the
// next bead a drop lays or by the drop leaving (LetTrailGo). A host
// planning a preview plans this far past the frame it shows, and never
// past its range: at a thread life of 0.35 s that is 0.7 s, at 2 s it is 4.
double DrawLooksAhead(const Settings& s);

}  // namespace drippy
