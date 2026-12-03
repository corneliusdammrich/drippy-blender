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

// One polygon of a host's surface into triangles, the same in every host.
#pragma once

#include "drippy.h"

#include <array>
#include <vector>

namespace drippy::host {

// The triangles of one polygon by its corners in order, as indices into
// `corners`, in the polygon's own winding. A triangle, a quad and a convex
// polygon are a fan from the first corner, (0, k, k + 1), as Cinema 4D hands
// polygons in; a concave polygon of more than four corners has its ears
// clipped in its own plane, so no triangle lies across its notch (the audit
// of 2026-11-24, F56). What has no ear left (a degenerate polygon) is fanned.
// Fewer than three corners give none.
//
// The answer depends on where the corners stand: a host works it out once
// per layout of its polygons and keeps it for every later pose, or a moving
// surface would change its triangles from frame to frame and its bake fit
// no frame where they changed.
std::vector<std::array<int, 3>> PolygonTriangles(const std::vector<Vec3>& corners);

}  // namespace drippy::host
