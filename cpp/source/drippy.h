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

// The whole of what a host calls, in one header: planning, the settings and
// the controls, a frame, splashes, the wet map and a plan kept beside the
// scene. Nothing internal and no test objects (the audit of 2026-09-24:
// there was no single header, and the one a host reached for brought in
// test meshes and physics internals with it).
#pragma once

#include "drippy_core.h"
#include "drippy_settings.h"
#include "drippy_controls.h"
#include "drippy_shape.h"
#include "drippy_splash.h"
#include "drippy_frame.h"
#include "drippy_wet.h"
#include "drippy_texbake.h"
#include "drippy_planfile.h"

#include <vector>

namespace drippy {

// Per triangle of the mesh the plan was made on, the zone of Big Surface it is
// in, or -1: for a host showing the zones (drippy_tiles.cpp). Big Surface's
// zones, strips, columns and tiled plan stay inside the engine
// (drippy_tiles.h), which this header brought in whole (the audit of
// 2026-11-24, F101).
std::vector<int> ZoneOfTriangles(const Plan& plan);

// How many flat stretches a plan made in Big Surface copies, and in how many
// columns; false for a plan made without it.
bool TileCounts(const Plan& plan, std::size_t* zones, std::size_t* columns);

}  // namespace drippy
