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

// Texture Bake: the wet map, the water's height and its normal through the
// host's UVs, one image a map a frame, for a renderer's material or for any
// texture work (docs/superpowers/specs/2026-10-03-texture-bake-design.md).
//
// Each texel is asked where it lies on the object, through the UVs, and the
// answer is read there: the wet map at that place on the mesh the plan was
// made on, and the water drawn at that frame along the object's normal at
// that place on its pose. So a deforming object bakes as a still one does:
// the UVs do not move. It is data and never a material, as the wet map is.
#pragma once

#include "drippy_core.h"
#include "drippy_mesh.h"
#include "drippy_shape.h"
#include "drippy_wet.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace drippy {

// Where every texel of one object's UV islands lies on the mesh. Built once
// per bake, since the UVs do not move.
struct TexLayout {
  int size = 0;
  bool antialias = false;
  // Per triangle of the mesh, its corners in texel units (u and v times
  // size, row 0 at v = 0). The host hands v counted up the image, as OBJ
  // and OpenGL count it, and writes row 0 as the bottom row: the Normal
  // map's green is +v, so a v counted down the image (Cinema 4D's) gives
  // DirectX's green. Then whether it is baked at all: a face of another
  // object, one with no UVs or no area in them, or one wholly outside the
  // square is not.
  std::vector<std::array<double, 6>> uv;
  std::vector<char> baked;
  // Per triangle, how far one texel spans on it, in metres.
  std::vector<double> texel;
  std::vector<std::vector<int>> bands;
};

// The layout of the faces of `planned` whose host object `group` says is
// `which` (every face with `group` empty). `uv` and `group` are per face the
// host handed to BuildMesh, as BakeWetness takes `uv`: read through
// Mesh::hostFace, so a face BuildMesh left out shifts nothing.
TexLayout BuildTexLayout(const Mesh& planned, const std::vector<std::array<float, 6>>& uv,
                         const std::vector<int>& group, int which, int size, bool antialias);

// The share of the covered cells of a `cells` by `cells` grid over the
// square that two triangles cover: 0 for clean UVs. Where UVs overlap a
// texel shows one of the faces, which a host says.
double TexOverlap(const TexLayout& layout, int cells = 256);


// The object's surface frame at each corner of each triangle of `pose`: the
// normal as the host smooths it, the tangent along u, and the sign that turns
// cross(normal, tangent) into the bitangent along v, after MikkTSpace's
// rules (each face's tangent from its UVs, the corners sharing a point, a UV,
// a sign and a normal averaged by their angle there, then made square to the
// normal); the same as the reference code on an ordinary mesh, not to the
// bit on a degenerate one. A face of one host object (`group`, per host face,
// empty for one object) is smoothed with another of the same object meeting
// it at a point where their normals are within that object's
// `smoothDegrees` (180 for every object when empty), 0 flat. Only the faces
// `layout` bakes get a frame.
struct TexFrames {
  std::vector<std::array<Vec3, 3>> normal, tangent;
  std::vector<std::array<double, 3>> sign;
};
TexFrames BuildTexFrames(const Mesh& pose, const TexLayout& layout,
                         const std::vector<int>& group, const std::vector<double>& smoothDegrees);

// Which maps a bake fills.
struct TexMaps {
  bool wet = false;
  bool height = false;
  bool normal = false;
  bool mask = false;   // white where water lies, black elsewhere
};

// How a bake fills them.
struct TexBakeOptions {
  int size = 1024;            // texels a side
  double maxHeight = 0.005;   // metres of water written as 1 in Height
  bool directX = false;       // Normal's green flipped, as DirectX reads it
  bool antialias = true;      // a texel the mean of its four corners, else its centre
  int border = 16;            // texels every island is carried outward
};

// A frame's lying water (LyingWater in drippy_frame.h), wound with its outside
// out as every body of water is, filed for lines: its points and triangles, a
// tree over them, and the normal at each point, area-weighted over the
// triangles meeting there. With `skin`, the mesh at that frame, also the
// object filed for lines, so water on another surface across a gap is told
// from this place's own (WaterOver in the .cpp); `skin` must outlive it.
struct TexWater {
  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;
  std::vector<Vec3> centres;   // each triangle's middle, as the tree takes it
  TriangleTree tree;
  std::vector<Vec3> normals;
  const Mesh* skin = nullptr;
  std::shared_ptr<const TriangleTree> skinTree;
};
// Its trees are built on `threads`, the same on any number of them. `skinTree`,
// when given, is `skin`'s tree built before: a still object's is the same on
// every frame, and was built again for each (the audit of 2026-10-07, L5).
TexWater BuildTexWater(const Surface& lying, const Mesh* skin = nullptr, const ForParts& threads = ForParts(),
                       std::shared_ptr<const TriangleTree> skinTree = nullptr);

// One frame's images, `size` by `size` texels each, row 0 at v = 0, filled
// only for the maps asked: Wet and Height one value a texel, 0 to 1; Normal
// three, 0.5 + 0.5 n in the object's tangent space; Mask one, 1 where at
// least half the texel lies under water and 0 elsewhere, nothing between, so
// its edge is where Height's and Normal's edges are (the user, 2026-10-03).
// `covered` says which texels an island reaches.
struct TexImages {
  int size = 0;
  std::vector<float> wet, height, normal, mask;
  std::vector<std::uint8_t> covered;
};

// What a frame's maps are read from.
struct TexFrameIn {
  const Mesh* planned = nullptr;      // the mesh the plan was made on
  const Mesh* pose = nullptr;         // the mesh at this frame; `planned` when it stands still
  const WetMap* wet = nullptr;        // for Wet
  const TexWater* water = nullptr;    // for Height and Normal
  const TexFrames* frames = nullptr;  // for Height and Normal, on `pose`
  double t = 0.0;                     // display seconds
};

// A whole frame: StartTexImages, the rows in bands on `threads`, the margin.
// The same images on any number of threads. `stop`, if set, is asked before
// each band; once it says yes the rest is left and the call returns false,
// the images then unfinished, so a host's Cancel is not held for a frame.
bool BakeTexFrame(const TexLayout& layout, const TexFrameIn& in, const Settings& s,
                  const TexBakeOptions& o, const TexMaps& maps, TexImages* out,
                  const ForParts& threads = ForParts(),
                  const std::function<bool()>& stop = std::function<bool()>());

}  // namespace drippy
