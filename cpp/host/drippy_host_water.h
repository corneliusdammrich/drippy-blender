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

// A frame as flat arrays, the way every host takes geometry: points and
// triangles, and every channel one value per point or per triangle. Blender
// and Houdini hand these on; Cinema 4D builds its Water object from them
// (c4d/source/drippy_c4d_mesh.cpp, WaterObject), so a channel's rule is
// written once (the audit of 2026-11-24, F114).
#pragma once

#include "drippy.h"

#include <cstdint>
#include <vector>

namespace drippy::host {

// Which channels to fill; nothing else costs anything.
struct WaterChannels {
  bool kind = false;       // the kind of water per triangle
  bool age = false;        // AgeShare per point
  bool dropId = false;     // DropValue of each point's drop per point
  bool velocity = false;   // metres a second per point, three floats
  bool source = false;     // the share of source water per point, and the source per triangle
  bool instances = true;   // the droplets handed out as instances, as matrices
};

struct WaterArrays {
  std::vector<double> points;          // x, y, z per point, metres, in the object's space
  std::vector<int> tris;               // three point indices per triangle
  std::vector<std::uint8_t> kind;      // WaterKind per triangle
  std::vector<float> age, dropId;      // per point
  std::vector<float> velocity;         // x, y, z per point
  std::vector<float> source;           // per point
  std::vector<int> sourceOf;           // per triangle, -1 where no source gave most of it
  // Droplets handed out as instances: per droplet its place and three axes,
  // 12 numbers (pos, x, y, z), the axes the columns of its matrix.
  std::vector<double> mist, splash;
};

// `frame` as arrays: its surface, then with `dropletsAsTriangles` each
// splash droplet as the triangles of SplashDroplet(s) placed by its
// instance, of kind Splash, with its own Drop ID and its own velocity.
// Without it the splash droplets, and mist drawn as instances, come as
// instance matrices (with `want.instances`; a host that reads them off the
// frame itself asks none).
WaterArrays BuildWaterArrays(const Frame& frame, const Settings& s, bool dropletsAsTriangles,
                             const WaterChannels& want);

}  // namespace drippy::host
