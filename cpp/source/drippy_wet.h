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

// The wet map: how wet the object itself is, anywhere on it, at any moment.
//
// Water that lies on a surface or runs over it leaves the surface wet, and
// wet ground is darker and glossier than dry. The engine knows where every
// drop, trail and droplet has been and for how long, so it can say how wet
// any place is at any time from the plan alone, with no frame before it, and
// a host darkens and glosses its own material by that. It is data and never
// a material: every render engine and every artist builds that part their
// own way.
//
// Rain wetting the whole object evenly is not in it. That is one number over
// time, the artist's to animate; the part only the engine knows is where
// water ran and lay.
#pragma once

#include "drippy_core.h"
#include "drippy_mesh.h"

#include <array>
#include <cstdint>
#include <vector>

namespace drippy {

// Every place water has been, filed for asking. Built once from a plan and
// never changed, so asking it about any moment in any order gives the same
// answer: it holds no frame.
struct WetMap {
  // One place water was, as wide as it was DRAWN at each moment (the user,
  // 2026-10-03): a disc at `p`, or a band from `p` to `q` along which the
  // moments run smoothly from one end's to the other's. Its knots say how far
  // out from it the water reached over time, straight between them, and
  // after the last it is gone: a resting drop as wide as it lies, a running
  // drop the moment it passed along a band between two points of its path, a
  // trail's thread as wide as its drop until it parts, and every trail bead
  // and mist droplet at the size it is drawn, down to nothing as it goes.
  struct Knot {
    double t = 0.0;   // display seconds
    double r = 0.0;
  };
  struct Stamp {
    Vec3 p, q;       // where, on the mesh the plan was made on; q == p a disc
    Vec3 n;          // which way the triangle under it faces
    int knot = 0;    // its first knot in `knots`; a band's `q` end follows
    int count = 0;   // knots at each end
    bool band = false;
    double widest = 0.0;
    double on = 0.0;   // its first knot and its last, display seconds
    double off = 0.0;
  };
  std::vector<Stamp> stamps;
  std::vector<Knot> knots;
  // Filed by how far each can reach, a level per doubling, each level's cells
  // twice as wide as the furthest anything on it reaches: then everything
  // that can reach a point lies in the two by two by two cells nearest it.
  // Per level, cell keys in order with the stamp in each, and within a cell
  // in order of when the water went, so a question skips at once past all
  // the water that had long dried: most of it, with thirty seconds of rain
  // before the first frame.
  //
  // A cell is found through a hash table per level rather than by searching
  // the sorted keys: a question asks eight cells on every level anything is
  // filed on, and searching made that most of what a question cost.
  double base = 0.0;
  std::vector<double> cell;                              // per level
  std::vector<std::vector<double>> offs;                 // per level, filed
  std::vector<std::vector<int>> which;                   // same order
  // Per level, a table of 2^bits slots: the cell key in each, and where its
  // run of filed stamps begins and ends, `from` equal to `to` when empty.
  struct Table {
    int bits = 0;
    std::vector<std::uint64_t> key;
    std::vector<std::uint32_t> from, to;
  };
  std::vector<Table> tables;
  double timeScale = 1.0;
  // The wetMapReach it was filed for. Asked with a larger one it can only
  // reach as far as this, so a host builds it again: see WetMapFits.
  double reach = 0.0;
  // The Streak width, Width varies and flow sources' own widths it was
  // drawn as wide as; another needs it built again (WetMapFits).
  double width = 1.0;
  double widthVary = 0.0;
  std::vector<double> sourceWidths;
};

// Every place water went in `plan`, on `planned`, the mesh it was made on,
// filed for the wetMapReach of `s`, as wide as Streak width draws the water
// and, with `streaks`, as each flow source's own width draws its water
// (FrameRequest::sourceStreaks). Tens of milliseconds on the skull.
WetMap BuildWetMap(const Plan& plan, const Mesh& planned, const Settings& s,
                   const std::vector<SourceStreak>* streaks = nullptr);

// Whether `map` can answer at the wetMapReach of `s`, or has to be built
// again. A smaller reach it answers exactly; filing for the largest reach
// the table allows cost the skull a question more than twice as dear.
// Built for another Streak width, Width varies or source width, it has to be
// built again.
bool WetMapFits(const WetMap& map, const Settings& s,
                const std::vector<SourceStreak>* streaks = nullptr);

// How wet the place `p` is at `t`, from 0 dry to 1 under water, on a surface
// facing `n`: the wettest of every place water was by then, 1 while water is
// drawn over it and falling smoothly to 0 over `wetMapDry` from the moment
// the water drew back from it, and faded out from the edge of the water to
// `wetMapReach` of its width beyond. Water on
// a surface facing more than 70 degrees away wets nothing here, so the far
// side of a thin sheet stays dry.
double WetnessAt(const WetMap& map, const Vec3& p, const Vec3& n, double t,
                 const Settings& s);

// The stamps that can wet some place within `radius` of `centre` at `t`,
// gathered once for many places close together, and how wet one of those
// places is from them: for every place within `radius` of `centre`,
// WetnessFrom over the gathered stamps is WetnessAt to the bit. The texture
// bake asks a patch of texels this way, which asked one by one spent most of
// a bake finding the same stamps again (the speed round of 2026-10-03).
void WetStampsNear(const WetMap& map, const Vec3& centre, double radius, double t, const Settings& s,
                   std::vector<int>* out);
double WetnessFrom(const WetMap& map, const std::vector<int>& stamps, const Vec3& p, const Vec3& n, double t,
                   const Settings& s);
// Whether gathering for `places` places within `radius` of one centre costs
// less than asking each on its own. Gathering streaks in a box of cells as wide
// as the patch, which grows with the cube of it over the finest cell, while
// asking costs the same few cells each: the texture bake gathered for every
// tile, and a smaller texture, whose tiles span more of the object, got
// slower (the audit of 2026-10-04).
bool WetGatherPays(const WetMap& map, double radius, std::size_t places);

// One value per point of `planned`, each asked with the average normal of
// the triangles meeting there. On a moving mesh a point is the same point in
// every pose, so these go onto the pose as they are.
void WetnessAtPoints(const WetMap& map, const Mesh& planned, double t,
                     const Settings& s, std::vector<float>* out);

// The same for the points from `from` up to `to`, into `out[from]` onwards.
// Every point is its own question, so a host with threads hands each a part:
// the engine itself stays single threaded and the host decides.
void WetnessAtPoints(const WetMap& map, const Mesh& planned, double t,
                     const Settings& s, std::size_t from, std::size_t to,
                     float* out);

// The map as a `w` by `h` texture, row 0 at v = 0, through the host's UVs:
// `uv` holds u and v of each corner of each face the host handed to
// BuildMesh, in the host's own order and each face's own corner order, so a
// face BuildMesh left out shifts nothing. Every texel whose centre falls inside a triangle's
// UVs is asked at the matching place on it. A texel no triangle covers takes
// the value of a covered one up to two texels away, so a filtered lookup at
// the edge of a UV island does not pull in dry ground that is not there.
void BakeWetness(const WetMap& map, const Mesh& planned,
                 const std::vector<std::array<float, 6>>& uv, int w, int h,
                 double t, const Settings& s, std::vector<float>* out);

// BakeWetness in two parts, for a host with threads: the rows from `rowFrom`
// up to `rowTo` of a `w` by `h` texture, each thread its own rows, into `out`
// and `covered`, both w * h and zero to begin with; then, once every row is
// done, WetMargin on the whole.
void BakeWetnessRows(const WetMap& map, const Mesh& planned,
                     const std::vector<std::array<float, 6>>& uv, int w, int h,
                     double t, const Settings& s, int rowFrom, int rowTo,
                     float* out, std::uint8_t* covered);
void WetMargin(int w, int h, float* out, std::uint8_t* covered);

}  // namespace drippy
