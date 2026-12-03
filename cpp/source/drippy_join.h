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

// Touching bodies of water drawn as one (Join water).
//
// The skin draws every run, drop and bead as a closed body of its own, and
// where two touch they intersect: every face of one inside the other is a
// surface inside the water, which a refracting renderer draws as flicker and
// odd highlights (the user in Octane, 2026-09-29). This takes a drawn frame,
// finds every group of lying and running bodies that touch, and draws each
// group again as one closed surface: the boundary of their union, found on a
// grid in space fixed to the world, where every corner of the grid is asked
// whether it is inside any of the bodies and every edge of the grid that
// crosses the boundary puts a point on it where the drawing's own surface
// crosses that edge. The crease where two bodies meet is then rounded over
// the meniscus radius.
//
// A group is drawn again whole, so nothing is cut and stitched: the surface
// is closed by construction, on any object, bent or folded. Bodies that touch
// nothing are left exactly as the skin drew them.
//
// Drawing only, from the frame alone: nothing is planned and nothing is read
// from another frame, so a frame is what it is wherever the timeline is
// scrubbed to. docs/research/research-streak-crossings.md has the argument,
// viewer/prototype_streak_join.html the look the user judged.
#pragma once

#include "drippy_mesh.h"
#include "drippy_shape.h"

namespace drippy {

// Joins the touching lying and running water of `out` in place. `out->kind`
// must be one per triangle; the other channels are carried where they are
// filled. The meniscus radius is `s.joinWater`, 0 leaving `out` exactly as it
// was. The groups run on `threads` where there are any, and draw the same
// on any number of them.
void JoinTouchingWater(Surface* out, const Settings& s,
                       const ForParts& threads = ForParts());

}  // namespace drippy
