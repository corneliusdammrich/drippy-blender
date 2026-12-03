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

// What a host hands the layer of the object it puts water on: the mesh as
// the engine takes it, and what a host keeps beside it. Engine and std types
// only; a host converts its own at the door. The mesh is read as it is and
// never changed (the user's rule).
#pragma once

#include "drippy.h"
#include "drippy_host_controls.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace drippy::host {

// What the texture bake reads of the object, one entry per triangle handed
// to BuildMesh (a quad is two): its UVs, u and v of each corner in the order
// the triangle was handed in, with v counted up the image, as the engine's
// tangent frame and OBJ count it, and which object it is on; per object its
// name (UTF-8), its smoothing angle in degrees (0: flat) and whether it has
// the UVs asked for. Read only when a texture bake asks, and never part of
// the shape's hash: UVs move no water
// (docs/superpowers/specs/2026-10-03-texture-bake-design.md).
struct TexInput {
  std::vector<std::array<float, 6>> uv;
  std::vector<int> object;
  std::vector<std::string> names;
  std::vector<double> phongDegrees;
  std::vector<char> hasUv;
  // Why an object with UVs of that name has none all the same, or empty: a
  // UV list with fewer entries than the object has polygons was read past
  // its end and crashed Cinema 4D (the audit of 2026-10-04).
  std::vector<std::string> uvNote;
};

// Where every hash of the layer starts (FNV-1a's offset basis): one number for
// the shape, the topology, the bake's check and the rest (F143).
constexpr std::uint64_t kFnvBasis = 1469598103934665603ull;

// FNV-1a of `n` bytes on from `h`: the layer's one hash (the audit of
// 2026-11-24, F113).
std::uint64_t Fnv(std::uint64_t h, const void* data, std::size_t n);

struct Input {
  Mesh mesh;
  Vec3 gravity{0.0, -9.81, 0.0};
  std::uint64_t shape = 0;   // points, triangles and gravity, hashed
  // The points and triangles alone, hashed: what says a still object is the
  // same while the Drippy object turns over it (the audit of 2026-11-24, F107).
  std::uint64_t form = 0;
  // Where the object stands in the host's object space, in the host's own
  // units. Kept out of the points and the hash, so moving the object
  // without turning it plans nothing (review of 2026-09-25, I4): the water
  // goes where the object goes. The layer only keeps it with the plan.
  Vec3 offset;
  // The host object's scale in the world, along each of its axes: the
  // object is planned at the size it stands in the world, and the water
  // drawn back in the object's own space. 1 when it is not scaled.
  Vec3 scale{1.0, 1.0, 1.0};
  // The point count and the triangles, hashed: what a pose of the same
  // object keeps while it moves or deforms.
  std::uint64_t topo = 0;
  // MeshKeyPart(mesh), the mesh's part of a plan key, worked out once with
  // the object (Fingerprint) and handed to every "is it the same water"
  // since; asked from the points every frame, it took 45 ms a frame on a
  // million triangles (the audit of 2026-10-07, H8). 0: not worked out.
  std::uint64_t meshKey = 0;

  // A moving object's bake: every point at every sample it was planned on,
  // frame `motionStart` first, `motionSubs` a frame, and the engine's view of
  // it; `mesh` is then the first sample and holds the object's own position
  // (`offset` stays zero).
  std::shared_ptr<const std::vector<std::vector<Vec3>>> samples;
  std::shared_ptr<MeshMotion> motion;
  int motionStart = 0;
  int motionSubs = 1;
  // For a moving bake: the viewport object's `topo` when it was baked, which
  // is what says a later pass is still the same object.
  std::uint64_t guardTopo = 0;
  // Surface Offset in the host's units, as the points were moved by it.
  double surfaceOffset = 0.0;
  // An animated rain control: the share of the rain at every frame, and the
  // largest value of the control, which the rain itself ran at; -1 if not.
  std::shared_ptr<RainOverTime> rain;
  double rainControl = -1.0;
  // The rain control's value at every frame of the range, read with every
  // pass from its animation curve, empty where it is not animated or the host
  // reads no curve: what says a bake of a keyed control still has its curve
  // (SameWater; the audit of 2026-11-24, F40).
  std::vector<double> rainNow;
  // The flow sources switched on, as the engine takes them, and the name of
  // each (UTF-8) for the selection of its water
  // (docs/superpowers/specs/2026-09-30-flow-sources-design.md). Null without one.
  std::shared_ptr<SourceList> sources;
  std::vector<std::string> sourceNames;
  // Each source's own Streak height and Streak width as shares, -1 for the
  // object's: drawing only, so they are handed to the frame, not the plan.
  std::vector<SourceStreak> sourceStreaks;
  // The UVs, objects and smoothing angles for the texture bake; null unless
  // it was asked for.
  std::shared_ptr<const TexInput> tex;
};

// `shape` and `topo` of what `in` holds.
void Fingerprint(Input* in);

// A flow source onto `in`: its controls, its name (UTF-8) and its strength
// per triangle handed to BuildMesh. Only one that gives water somewhere is
// added, as Cinema 4D always took them; true when it was. Every host hands
// its sources on through this (the audit of 2026-11-24, F74).
bool AddSource(Input* in, const std::string& name, const SourceControls& c, std::vector<float> strength);

// The scale an object stands at in the world from the length of each of its
// axes, as every host takes it: an axis within 1e-9 of 1 is 1, so a turned
// object is not taken as scaled, and one of no length (or not a number) is
// 1, so nothing is divided by it (the audit of 2026-11-24, F74).
Vec3 ScaleAlong(const Vec3& axisLengths);

// What a moving bake keeps as `guardTopo`: `topo`, and the Surface Offset
// where there is one, so moving the control asks for a new bake; kept apart
// from `topo`, which a mesh read back from a scene has without the control.
std::uint64_t GuardTopo(const Input& in);

// Whether two lists of flow sources are the same to the value, either null
// for none: what a host asks before it takes the object it read last for the
// object it reads now.
bool SameSources(const SourceList* a, const SourceList* b);

// The mesh of `points` on the triangles a host handed in (`handed`): the last
// mesh posed when the triangles are the ones it was built from
// (`lastHanded`) and every point is a number, built anew otherwise. A
// deforming child was built again on every frame, 0.8 s on two million
// triangles against 70 ms posed (the audit of 2026-10-07, H7); a point that
// is not a number makes BuildMesh leave faces out, which only building
// again finds. Either may be null: built anew.
Mesh MeshFor(const Mesh* last, const std::vector<std::array<int, 3>>* lastHanded, std::vector<Vec3> points,
             const std::vector<std::array<int, 3>>& handed);

// What a moving object's samples take in a scene file.
std::size_t MotionBytes(const Input& in);

// A motion the engine can read from samples kept as `Input::samples` are.
std::shared_ptr<MeshMotion> MotionOf(std::shared_ptr<const std::vector<std::vector<Vec3>>> samples,
                                     int start, int subs);

// Where a moving bake stands: sample `k` of `Input::samples`, and `w` of the
// way on to the next one.
struct SampleAt {
  std::size_t k = 0;
  double w = 0.0;
};

// The sample of `on` (a moving bake, its samples not empty) at frame `frame`
// and `past` of a frame after it (0 to 1): before the motion's first frame
// its first sample, past its last its last. The one place a frame becomes a
// sample, for the viewport, Freeze and Bake Textures alike (the audit of
// 2026-11-24, F111).
SampleAt PoseAt(const Input& on, int frame, double past = 0.0);

// `on.mesh` posed there: on sample `k`, or `w` of the way to the next.
Mesh PosedAt(const Input& on, const SampleAt& at);

}  // namespace drippy::host
