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

// A plan as bytes, for a host to keep beside the scene and read back instead
// of planning again: a scene opened tomorrow shows its water at once, and
// only a change that moves the water plans anew.
//
// The engine knows nothing about files. A host writes these bytes where it
// likes and hands them back; whether the plan still fits the scene is
// NeedsReplan's to say, from the key the plan carries, so a plan read back
// against another mesh, other settings, another motion or another rain curve
// is planned again rather than shown.
//
// The same bytes on every machine this builds for: little-endian, written
// field by field rather than as memory, so no padding or compiler goes into
// them. A plan saved on Windows reads on a Mac, and draws there the water
// that was planned here.
#pragma once

#include "drippy_core.h"
#include "drippy_frame.h"

#include <cstddef>
#include <vector>

namespace drippy {

std::vector<unsigned char> SavePlan(const Plan& plan);

// False, with `plan` untouched, when the bytes are not a whole plan of a
// format this build reads: cut short, damaged, of a format before the first
// it reads or after its own (drippy_planio.h), not a plan at all, or a plan
// whose counts and indexes do not agree with its own tables (PlanIsWhole).
// A field that arrived after the bytes' format is read at its default.
bool LoadPlan(const unsigned char* data, std::size_t size, Plan* plan);

// Whether every count and index inside `plan` agrees with the table it names:
// the drops' offsets with the segments, a bead's neighbours, the drop that
// took it, its mist slot and its flight with theirs, the mist tables with the
// beads, a splash's droplets and feet with theirs, and every triangle a
// record stands on with the mesh's size the plan carries. LoadPlan refuses a
// plan for which this is false: a checksum catches a flipped bit, not a
// writer that writes it again, and one count raised that way read past the
// end on the first frame (the audit of 2026-09-24). Whether the plan fits a
// mesh it is drawn on is PlanFitsMesh's to say; every reader asks it.
bool PlanIsWhole(const Plan& plan);

// The water a plan holds, as bytes: SavePlan without its header, its keys,
// its settings and whether it was made on a motion, which say what built the
// plan rather than what it is. Two plans hold the same water to the bit
// exactly when these are equal, so the tests and the fingerprint compare
// this rather than a list of fields kept by hand, which fell behind twice
// (the audits of 2026-09-21 and 2026-09-24).
std::vector<unsigned char> PlanContent(const Plan& plan);

// A frozen frame as bytes and back, for a host to keep in its scene: its own
// format number and checksum, little-endian field by field like a plan, so
// a frame frozen by one build is read by the next or refused, never misread
// (raw memory of the engine's structs was the plugin's first way, and the
// first change to one of them would have made every frozen scene
// unreadable). LoadFrozen refuses anything cut short, damaged, of a format
// it does not read, or not FrozenIsWhole; as LoadPlan, it reads an older
// format with the fields that arrived since at their defaults.
std::vector<unsigned char> SaveFrozen(const FrozenFrame& frozen);
bool LoadFrozen(const unsigned char* data, std::size_t size, FrozenFrame* out);

}  // namespace drippy
