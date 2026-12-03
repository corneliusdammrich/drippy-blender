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

// What the plan and the skin both obey, so neither reaches into the other's
// file for it: the plan called SpeedShare in the skin's file, so a change
// made there only to the look could move the water (the audit of
// 2026-09-24).
#pragma once

#include "drippy_core.h"
#include "drippy_math.h"

#include <algorithm>

namespace drippy {

// Above this share of gravity pulling a still body off its face it hangs as a
// pendant rather than lying as a lens: what the skin draws and what the plan
// lets go by, one number (the audit of 2026-11-24, F37).
constexpr double kHangsAsPendant = 0.01;

// Where `speed` sits between Settings::speedSlow, 0, and speedFast, 1,
// smoothly. Two sliders an artist can pull past each other: the lower is
// slow and the higher fast, and never closer than a tenth apart, so neither
// goes dead over the part of its range beyond the other (`sweep.py`).
inline double SpeedShare(double speed, const Settings& s) {
  const double lo = std::min(s.speedSlow, s.speedFast);
  const double hi = std::max(std::max(s.speedSlow, s.speedFast), lo * 1.1);
  return hi > lo ? Smoothstep01((speed - lo) / (hi - lo)) : 0.0;
}

}  // namespace drippy
