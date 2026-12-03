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

// Big Surface: a big still object planned as strips copied across its flat
// stretches, the rest in full (docs/engine/big-surface.md,
// docs/superpowers/specs/2026-10-05-big-surface-design.md).
#pragma once

#include "drippy_core.h"
#include "drippy_frame.h"
#include "drippy_mesh.h"
#include "drippy_wet.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace drippy {

// The artist's controls of Big Surface, in engine units.
struct TileSettings {
  double tileWidth = 1.0;        // metres across the fall line
  int variants = 4;              // strips planned per slope, each its own seed
  double flatness = 5.0;         // degrees a zone's faces may differ by
  double perSquareMetre = 20.0;  // bodies of water a square metre at once
};

// A stretch of the object that is flat enough and evenly rained on to be
// tiled: its triangles, which way it faces, which way down it runs and
// across, where its strip coordinates start, and how far it reaches.
struct Zone {
  std::vector<int> tris;      // ascending
  Vec3 normal;                // area-weighted, unit
  Vec3 down;                  // unit, in the face: the fall line
  Vec3 across;                // unit, Cross(normal, down)
  Vec3 origin;                // a point of the zone's plane: u = v = 0
  double uMin = 0.0, uMax = 0.0;  // its reach across, from origin
  double vMin = 0.0, vMax = 0.0;  // its reach down, from origin
  double slope = 0.0;         // radians between its normal and up
  // The way on past its foot, into the face beyond it, unit, in object
  // space: on the tower's walls into the underside. Zero where the foot is
  // an open border. A strip bends that way past its foot, so water at the
  // foot meets the fold it meets on the object.
  Vec3 footAway;
  int strip = -1;             // which strip set it takes (BuildTiledPlan)
};

// How much rain reaches triangle `tri`, 0 to 1.
using RainExposureFn = std::function<double(int tri)>;

// The zones of `m` standing still under `gravity`, in a fixed order (by
// their first triangle). A zone is connected triangles whose normals lie
// within `flatness` of its first triangle's and whose points lie within a
// millimetre of its plane, since tiled water is drawn on that plane; that all get the same rain,
// within 5 per cent, by `sky` (empty: rain everywhere alike); none of which
// `excluded` marks (a flow source's, may be null); that are not level (a
// fall line exists: at least 2 degrees off level, either way); that are at
// least two tile widths across; and that fill the rectangle of their reach
// across and down, since a column is cut to its zone as a rectangle.
std::vector<Zone> FindZones(const Mesh& m, const Vec3& gravity,
                            const TileSettings& ts,
                            const RainExposureFn& sky = RainExposureFn(),
                            const std::vector<std::uint8_t>* excluded = nullptr);

// How far a strip reaches past its core on either side, and past its
// longest zone's foot, in metres: water wandering out of the core and water
// leaving the zone have somewhere to be seen going.
constexpr double kStripMargin = 0.25;
constexpr double kStripRunout = 0.25;
// How fine a strip's grid is, in metres. The strip is flat, so the grid
// only bounds how far a drop walks before its stretch ends.
constexpr double kStripCell = 0.05;

// A strip: a flat rectangle at a zone's slope, in its own space, and the
// settings it plans with. Across is x, the core from 0 to `width` with a
// margin of kStripMargin each side; down the fall line is -y, from 0 at the
// top to -(length + kStripRunout); its face looks along +z. Rain falls on the
// core alone, above the runout, `perSquareMetre` bodies a square metre of it, mist in the
// proportion the object's settings have to their bodies.
// Past the foot the runout goes `foot`'s way, a unit direction in strip
// space square to x: (0, -1, 0) straight on, (0, 0, -1) round into a face
// beneath, as under the tower's walls.
struct Strip {
  Mesh mesh;              // RainOnlyOn its core
  Settings settings;
  double length = 0.0;    // of the zones it serves, without the runout
  double width = 0.0;     // its core: the tile width
  Vec3 foot{0.0, -1.0, 0.0};
};
Strip MakeStrip(const Settings& s, const TileSettings& ts, double slope,
                double length, std::uint64_t seed,
                const Vec3& foot = Vec3{0.0, -1.0, 0.0});

// How many time shifts a column chooses from, and how far apart, in
// display seconds.
constexpr int kTimeShifts = 8;
constexpr double kShiftStep = 0.75;

// One column of a zone: which strip plan it shows, mirrored or not, shifted
// how far in time, and where in the zone it stands. It shows its plan's
// time t at display time t - shift.
struct Column {
  int zone = -1;
  int strip = -1;        // index into PlanTiles::strips
  int variant = 0;       // which of the strip set's plans
  bool mirror = false;   // across the fall line only, which keeps gravity
  double shift = 0.0;    // display seconds
  double u0 = 0.0;       // its left edge in the zone, from Zone::origin
};

// One strip set per slope, foot and length: `variants` plans of one strip,
// each its own seed.
struct StripSet {
  Strip strip;               // variant 0's; the others differ by seed alone
  std::vector<Plan> plans;   // one per variant
  double slope = 0.0;
};

// Big Surface's splashes (the user, 2026-10-06): none is planned on the
// object. A few are planned once on a flat patch, one for each of three
// sizes, and a frame places them wherever the rain lands at that moment,
// worked out from the seed alone, each showing the moment of its life it is
// at: instances of a few shapes. Each stands on the face it lands on, that
// face's normal its up, turned at random about it, and keeps clear of
// nothing; its droplets fly and are gone where they land.
struct TileSplashes {
  std::vector<Plan> plans;     // one splash each, planned on SplashPatch()
  std::vector<double> life;    // per plan: display seconds from landing until it is gone
  std::vector<double> weight;  // running sum over the object's triangles: where rain lands
  std::vector<double> share;   // the rain per frame of the range, frameStart first; empty is all
  double perSecond = 0.0;      // landings a display second over the object, in all the rain
};

// The flat patch Big Surface's splashes are planned on: 0.8 m square, its
// normal up (+y), centred on the origin.
Mesh SplashPatch();

// Big Surface's splashes for `m` (TileSplashes): `exposure` per triangle how
// much of the rain reaches it (empty: all of it), `rain` the rain over time.
// None where Splashes or Whole Surface is off.
TileSplashes PlanTileSplashes(const Mesh& m, const Settings& s,
                              const std::vector<double>& exposure,
                              const RainOverTime* rain, const ForParts& threads = ForParts());

// What a plan made with Big Surface draws its copies from (Plan::tiles):
// the zones, a strip set per slope, where each strip is copied, and its
// splashes.
struct PlanTiles {
  std::vector<Zone> zones;
  std::vector<StripSet> strips;
  std::vector<Column> columns;
  TileSplashes splashes;
};

// A big still object planned as strips copied across its zones and the rest
// planned in full with the water the strips hand on (BuildTiledPlan).
// `detail.tiles` is `tiles`, so DrawFrame on `detail` draws the whole.
struct TiledPlan {
  std::shared_ptr<PlanTiles> tiles;
  Mesh detailMesh;                 // RainOnlyOn all but the zones
  Plan detail;                     // the rest of the object, with the arrivals
  std::vector<Arrival> handedOn;   // in the order they arrive
};

// Big Surface's controls from the settings.
TileSettings TileSettingsOf(const Settings& s);

// The columns of `zones`, each zone's taking its `strip` set: tileWidth
// apart from its uMin, the last one cut where the width does not divide;
// variant, mirror and shift from a hash of seed, zone and column. With
// `shifts` false every column shows its strip at the moment shown: rain
// that comes and goes must do so on every column at once.
std::vector<Column> LayOut(const std::vector<Zone>& zones, const TileSettings& ts,
                           std::uint64_t seed, bool shifts = true);

// The water column `c` hands on: every drop of its plan, margins included,
// that leaves the zone, at its foot or round a side, at the instant it does,
// on `m`, shown from the start of `s`'s warmup to `tEnd` display seconds;
// and every drop that lets go on the zone, handed on falling. A column is a
// stamp: its water runs over its neighbours', and only the zone's own edges
// cut it.
std::vector<Arrival> HandOffs(const PlanTiles& tiles, const Column& c,
                              const Mesh& m, const TriangleTree& tree,
                              double tEnd, const Settings& s);

// The whole: zones, a strip set per slope, the layout, the water handed on,
// and the detail plan with it, Amount `ts.perSquareMetre` throughout. No
// zones: `detail` is the plan of `m` alone at that density, nothing else.
// `rain`, `sources` and `progress` as BuildPlan takes them: the rain on every
// strip and the detail plan, the sources' faces never a zone and their water
// the detail plan's. `s.tiles` is not read: the strips and the detail plan
// are planned as Standard plans.
TiledPlan BuildTiledPlan(const Mesh& m, const Settings& s, const TileSettings& ts,
                         const ForParts& threads = ForParts(),
                         const RainOverTime* rain = nullptr,
                         const SourceList* sources = nullptr,
                         const PlanProgress* progress = nullptr);

// BuildPlan with Big Surface on a still object: BuildTiledPlan's detail plan
// carrying its tiles, keyed and set as `given` asks, so a host keeps, saves
// and asks it again as any plan.
Plan PlanBigSurface(const Mesh& m, const Settings& given, const PlanProgress* progress,
                    const RainOverTime* rain, const ForParts& threads,
                    const SourceList* sources);

// The copies of a plan made with Big Surface, appended to `out` as DrawFrame
// draws them: each strip plan at each shift drawn once at t + shift, moved
// onto every column showing it, mirrored where it is, and cut where the zone
// ends: a drop drawn as a body of its own by where it touches, the rest by
// each triangle's centre; what falls is the detail plan's. The channels the
// request asks for go with the copies, velocity turned as the water is, and
// a copy's bodies, mist and splash droplets numbered apart from every
// other's. With `s.tileInstances` the copies are not appended but handed out
// as instances (Frame::tiles): each strip as one column shows it, once, and
// a place for every column showing it the same.
// `mesh` is the mesh the plan was made on, whose zones' own outlines cut the
// copies.
void AppendTiles(Frame* out, const Mesh& mesh, const Plan& plan, const Settings& s,
                 const FrameRequest& r, const ForParts& threads);

// One strip plan's frame as AppendTiles copies it, in drippy_frame.cpp:
// DrawFrame's passes that run on a strip (kPassRuns there), so whatever runs
// on the whole frame, Softening among it, runs once on the copies with the
// rest and not again on each.
int DrawStripFrame(Frame* out, const Mesh& mesh, const Plan& plan,
                   const Settings& s, const FrameRequest& r,
                   const ForParts& threads);

// Big Surface's splashes at `request.t` (TileSplashes), on `mesh`, the mesh
// the plan was made on: as instances (Frame::tiles, from
// TileInstances::firstSplash on) with `s.tileInstances`, else as triangles of
// kind Splash. None without `request.crowns`.
void AppendTileSplashes(Frame* out, const Mesh& mesh, const Plan& plan, const Settings& s,
                        const FrameRequest& request);

// Big Surface's copies handed out as instances (Frame::tiles) as triangles
// of the frame's surface instead, the channels the frame has with them: for
// what reads a frame's triangles, Freeze and the texture bake, and a host
// that hands no instances out.
void ExpandTiles(Frame* frame);

// The wet map of the copies: every place the strips' water was, moved onto
// each column showing it and shifted in time, appended to `map` before it is
// filed (BuildWetMap).
void AppendTileStamps(const Plan& plan, const Mesh& mesh, const Settings& s, WetMap* map);

// Per triangle of the mesh the plan was made on, the zone it is in, or -1:
// for a host showing the zones.
std::vector<int> ZoneOfTriangles(const Plan& plan);

// The frame of a TiledPlan: DrawFrame on its detail plan, which carries the
// tiles.
void DrawTiledFrame(Frame* out, const TiledPlan& tp, const Settings& s, const FrameRequest& request,
                    const ForParts& threads = ForParts());

}  // namespace drippy
