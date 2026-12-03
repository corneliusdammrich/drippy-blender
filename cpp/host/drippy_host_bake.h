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

// A bake, and a frame held by Freeze, as bytes and back, for a host that
// keeps them in its scene (Blender: an ID property; Houdini: a file under
// $HIP; Cinema 4D: the object's chunk of the .c4d and its cache file, since
// disk level 7, the bake in parts since level 8).
#pragma once

#include "drippy_host_cache.h"
#include "drippy_host_session.h"

#include <cstddef>
#include <vector>

namespace drippy::host {

// `kept` as bytes: a marker, a format number, the plan version that made it,
// the parts, and a checksum.
std::vector<unsigned char> SaveBake(const Kept& kept);

// The bake in `data` into `out`; false, keeping nothing, on anything cut
// short, changed, of another format, or a plan whose triangles are not its
// object's. Whether it still fits the scene is for the first frame to say.
// A bake of the format before the plan version was kept reads with
// Kept::planVersion 0.
bool LoadBake(const unsigned char* data, std::size_t size, Kept* out);

// The same in parts, for a host that keeps a moving bake's samples apart
// (Cinema 4D's disk level 8): SaveBakeParts is SaveBake without the samples'
// points, which the host writes from `kept.mesh->samples` itself, one block
// a sample, so no copy of them all is made beside the bake's own and no one
// block holds them all. LoadBakeParts takes those bytes and the samples read
// back, in order and handed over, and refuses them as LoadBake does, a
// sample missing or changed included. Bytes of one are never the other's.
std::vector<unsigned char> SaveBakeParts(const Kept& kept);
bool LoadBakeParts(const unsigned char* data, std::size_t size, std::vector<std::vector<Vec3>> samples, Kept* out);

// A frame held by Freeze as bytes and back, so a scene opens frozen
// without its bake or any plan; the engine's frozen water inside
// (SaveFrozen). False, keeping nothing, on anything not whole.
std::vector<unsigned char> SaveHeld(const Held& held);
bool LoadHeld(const unsigned char* data, std::size_t size, Held* out);

}  // namespace drippy::host
