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

// The surface drops walk on: triangles plus the neighbour graph that lets a
// drop step from one triangle into the next without any parameterisation.
#pragma once

#include "drippy_math.h"

#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

namespace drippy {

// What BuildMesh found in what it was given. The mesh itself is never
// changed: a host's object is taken exactly as it is, open seams and all.
// These are read from it so that a mesh water behaves oddly on can be told
// from a defect in the water.
struct MeshReport {
  int droppedFaces = 0;      // a corner that does not exist or is not finite
  int flatFaces = 0;         // faces of no area, facing as their neighbours do
  int nonManifoldEdges = 0;  // edges a third face met, left unjoined there
};

// Coarser versions of a mesh, for water that covers far more triangles than
// can be asked one by one. In drippy_mesh.cpp; see FootprintNormal.
struct FootprintLevels;

struct Mesh {
  // How the mesh was cleaned. See MeshReport.
  MeshReport report;

  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;
  // For every triangle, the number of the face the host handed in that it
  // came from: its own number unless BuildMesh left a face out, which shifts
  // every triangle after it. A host's per-face data, its UVs among them, is
  // read through this (the audit of 2026-09-24). Empty for a mesh not made
  // by BuildMesh, which is then read as it stands.
  std::vector<int> hostFace;

  // Derived by BuildMesh.
  std::vector<Vec3> normals;                    // unit, per triangle
  std::vector<double> areas;                    // per triangle
  std::vector<double> areaPrefix;               // running sum, size tris+1
  std::vector<std::array<int, 3>> neighbours;   // per triangle, -1 on border
  std::vector<Vec3> centres;                    // per triangle

  // Where rain, mist and splashes land, as a running sum of the area of the
  // triangles they land on, size tris+1; empty where they land by area
  // alone, which is every mesh BuildMesh or PosedMesh makes. Only
  // RainOnlyOn fills it. Read through RainPrefix, never directly: it was
  // kept in `areaPrefix` itself, so that `areaPrefix` meant the rained area
  // on such a mesh and the area on every other (the audit of 2026-11-24,
  // F103).
  std::vector<double> rainPrefix;

  // How the surface bends, per POINT, positive where it closes around the
  // point, in units of one over metres.
  //
  // Per point and never per triangle. Milestone 4 stored a field per triangle
  // and it was a staircase: the push flipped direction at every crossing, it
  // cost five times the pass and bought 11 per cent, and it was removed.
  // Interpolated from the corners the value is continuous across an edge,
  // which is the whole difference.
  std::vector<double> curvature;

  // Which triangles meet at each point: the ones for point i are
  // pointTris[pointAt[i]] up to pointAt[i + 1].
  //
  // The first thing the mesh knows about points other than the curvature, and
  // it is here because a fold cannot be walked past a vertex without it: the
  // neighbour graph answers "what is across this edge" and never "what else
  // meets at this corner".
  //
  // Flattened rather than a vector per point, because eighty thousand
  // triangles would otherwise be forty thousand heap allocations for a table
  // that never changes after it is built.
  std::vector<int> pointTris;
  std::vector<int> pointAt;      // size points + 1

  // Built the first time a body of water covers far more triangles than can
  // be asked one by one, and shared by copies, which have the same points.
  // A mesh at other points gets its own. See FootprintNormal.
  std::shared_ptr<FootprintLevels> footprint;
};

// Edge e of a triangle runs from local vertex e to local vertex (e+1)%3.
//
// Takes the mesh exactly as it is and says what it found in Mesh::report.
// Only a face naming a corner that does not exist, or one that is not finite,
// is left out, because nothing can be built on it. A face of no area is kept
// and faces the way its neighbours do rather than a direction made up; an
// edge three faces share joins its first two, so every link has one back.
Mesh BuildMesh(std::vector<Vec3> points, std::vector<std::array<int, 3>> tris);

// Which triangles `m` has, corner by corner, as one number: two meshes with
// as many triangles but other ones (an edge turned, points numbered anew)
// differ in it. Never 0.
std::uint64_t TrianglesKey(const Mesh& m);

// The same triangles at other points: where a moving mesh stands at one
// frame. Normals, areas, centres and curvature are worked out again from the
// points as BuildMesh would; the triangles, the neighbours and which
// triangles meet at a point are kept, so it costs no search for edges.
// Nothing is welded or moved, as ever.
Mesh PosedMesh(const Mesh& planned, std::vector<Vec3> points);

// The points moved `distance` metres along the surface's normal at each,
// out to the side water lies on (the triangles' winding, as BuildMesh reads
// it), inwards when negative: the host's Surface offset, so water lies on
// a surface a renderer displaces rather than inside it. A point's normal is
// the area-weighted normal of every triangle touching a point at the same
// place, so a mesh split along a seam moves as one piece and does not open.
// A point no triangle faces stays where it is. For the host to hand in in
// place of its own points; the host's object itself is never changed.
std::vector<Vec3> OffsetPoints(const std::vector<Vec3>& points, const std::vector<std::array<int, 3>>& tris,
                               double distance);

// True when p, assumed to lie in the triangle's plane, is inside it.
bool InsideTri(const Mesh& m, int tri, const Vec3& p, double eps);

// How much the surface closes around a triangle, averaged over its corners.
//
// A value rather than a direction, and that is the whole design. A field
// stored per point and read as a SLOPE cannot help flipping at a crease,
// because a piecewise linear field has no triangle where its gradient is
// zero: the shove reverses at full strength either side of the fold, the drop
// chatters across it, and since a segment ends at every crossing the plan
// grows without bound. Built and measured that way: it ran to 7.6 GB. A
// scalar has no direction to flip.
double CurvatureAt(const Mesh& m, const std::vector<double>& curve, int tri);

// Which way the surface faces under a body of water `radius` across, standing
// at `at` on triangle `tri`.
//
// One triangle is the surface only while it is bigger than the water on it.
// A scanned skull is cut into triangles a quarter of a millimetre across, and
// one of them lying flat in a steep wall is a scan artefact nobody can see;
// a 7 mm drop taking it as the surface was drawn as a shelf standing out of
// the wall with its lower half inside the bone. The water covers hundreds of
// such triangles and rests on what they make together.
//
// Each triangle within reach counts by how much of the footprint it can
// cover, fading to nothing at the rim, so the answer moves smoothly as the
// water moves or grows and a triangle never arrives in it whole. Where no
// other triangle is within reach, which is almost everywhere on a mesh whose
// triangles are bigger than the water, it is exactly the triangle's own
// normal.
//
// `keepFolds` is for the plan, which has to tell a fold from a speck. It then
// averages only over triangles at least eight of which fit under the water,
// fading out by four, and returns the triangle's own normal to the bit when
// nothing else counted. That is detail finer than the water, which the water
// bridges. A face about the size of the drop is a face it stands on, and the
// edge between two of them is a fold the plan already handles: a drop on a
// level sill beside its front edge is held there by the edge and must not
// start sliding because its rim reaches over it. Measured with the looser
// share of one to two footprints, the windowsill and the wall with a lip
// both changed; at this one they are identical to the bit.
//
// Water far bigger than the triangles under it, more than 4096 of them, is
// asked of a coarser version of the mesh instead: patches of triangles, each
// counted as one, cut an eighth of the water across and finer only where a
// patch holds a triangle too big to be read that way. Found on an object
// scaled to a hundredth, where 1.5 mm drops stood on 0.016 mm triangles and
// the plan took minutes; asking only the nearest 4096 kept it to seconds but
// read a fraction of the water.
Vec3 FootprintNormal(const Mesh& m, int tri, const Vec3& at, double radius,
                     bool keepFolds = false);

// The triangles sorted into nested boxes, so asking whether a line crosses
// the mesh visits the few boxes it passes through rather than every triangle.
// A skull is 457k triangles and mist asks this a few hundred thousand times.
struct TriangleTree {
  struct Node {
    Vec3 lo, hi;
    int first = 0;  // a leaf: its triangles are order[first, first + count)
    int count = 0;  // 0 for a branch, whose children are first and first + 1
  };
  std::vector<Node> nodes;
  std::vector<int> order;
};

// The tree reads only the points, the triangles and each triangle's middle,
// so it is built of those rather than of a Mesh: the texture bake's water is
// no Mesh, and was made into part of one to be asked (the audit of
// 2026-11-24, F103). `centres` are the middles as BuildMesh keeps them,
// (a + b + c) / 3 in that order.
TriangleTree BuildTriangleTree(const std::vector<Vec3>& points,
                               const std::vector<std::array<int, 3>>& tris,
                               const std::vector<Vec3>& centres);
inline TriangleTree BuildTriangleTree(const Mesh& m) {
  return BuildTriangleTree(m.points, m.tris, m.centres);
}

// The same tree, every node split as BuildTriangleTree splits it, built a
// level at a time with the nodes of a level on `threads` (a ForParts of
// drippy_core.h): every line and place it is asked meets what the tree built
// node by node meets, and it is the same to the bit on any number of
// threads; only its nodes are numbered level by level. For a tree built anew
// every frame over a million triangles, where node by node took most of half
// a second on one core (the speed round of 2026-10-03).
using TreeThreads = std::function<void(std::size_t, std::size_t,
                                       const std::function<void(std::size_t, std::size_t)>&)>;
TriangleTree BuildTriangleTree(const std::vector<Vec3>& points,
                               const std::vector<std::array<int, 3>>& tris,
                               const std::vector<Vec3>& centres,
                               const TreeThreads& threads);
inline TriangleTree BuildTriangleTree(const Mesh& m, const TreeThreads& threads) {
  return BuildTriangleTree(m.points, m.tris, m.centres, threads);
}

// Grows the tree's boxes round the triangles where they now stand, keeping
// how it split them. For a moving mesh, whose triangles never change: far
// cheaper than building it again, and a line finds exactly what it would in
// a tree built there, only by a longer way where the pose has moved far.
void RefitTriangleTree(const std::vector<Vec3>& points,
                       const std::vector<std::array<int, 3>>& tris, TriangleTree* tree);
inline void RefitTriangleTree(const Mesh& m, TriangleTree* tree) {
  RefitTriangleTree(m.points, m.tris, tree);
}

// Does the line from `from`, `length` metres along the unit `dir`, pass
// through any triangle? From either side, since a sheet shelters from both.
bool LineHitsMesh(const Mesh& m, const TriangleTree& tree, const Vec3& from,
                  const Vec3& dir, double length);

// The nearest place the same line meets the mesh, from either side: how far
// along it, in metres, and on which triangle. False where it meets nothing
// within `length`. For a splash droplet, which lands on the first thing its
// flight reaches rather than on anything it would have reached.
bool LineFirstHit(const std::vector<Vec3>& points,
                  const std::vector<std::array<int, 3>>& tris,
                  const TriangleTree& tree, const Vec3& from, const Vec3& dir,
                  double length, double* at, int* tri);
inline bool LineFirstHit(const Mesh& m, const TriangleTree& tree, const Vec3& from,
                         const Vec3& dir, double length, double* at, int* tri) {
  return LineFirstHit(m.points, m.tris, tree, from, dir, length, at, tri);
}

struct SurfacePoint {
  int tri = -1;
  Vec3 pos;
};

// The place on the mesh nearest `p`, anywhere on it, and the triangle it is
// on; of two as near, the one the tree reaches first, which is the same on
// every machine. No triangle (tri -1) only on a mesh with none.
SurfacePoint NearestOnMesh(const Mesh& m, const TriangleTree& tree, const Vec3& p);

// Picks a triangle with probability proportional to its area, then a uniform
// point inside it. Draws exactly three random numbers per call, always, so the
// sequence stays comparable between runs.
SurfacePoint ScatterPoint(const Mesh& m, Rng& rng);

// The same over a running sum of the caller's own, one entry more than the
// triangles: a flow source's faces by area times strength. ScatterPoint is
// this over where the rain lands (RainPrefix).
SurfacePoint ScatterPointBy(const Mesh& m, const std::vector<double>& prefix,
                            Rng& rng);

// A copy of `m` on which rain, mist and splashes land only on the triangles
// `rained` marks: its `rainPrefix` counts only theirs, and everything else,
// the points, triangles, neighbours, areas and `areaPrefix`, is `m`'s; where
// that counts every triangle's area, as with every triangle marked, it is
// left empty, a mesh rained on by area. For Big Surface's detail plan and
// its strips (drippy_tiles.h); never handed back to a host. The plan key
// tells it from `m` (RainedAreas).
Mesh RainOnlyOn(const Mesh& m, const std::vector<std::uint8_t>& rained);

// Whether rain lands on `m` other than by area alone: a mesh RainOnlyOn
// made with a triangle of some area left out.
bool RainedAreas(const Mesh& m);

// Where rain, mist and splashes land on `m`, as a running sum, size tris+1:
// `rainPrefix` where RainOnlyOn set one, the areas' own sum everywhere else.
// What everything that scatters or counts the rain asks.
inline const std::vector<double>& RainPrefix(const Mesh& m) {
  return m.rainPrefix.empty() ? m.areaPrefix : m.rainPrefix;
}

}  // namespace drippy
