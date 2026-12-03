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

// Value noise on an integer lattice, smoothstep between. Our own, for the
// same reason the random generator is: a standard library one would differ
// between compilers and two machines would then render different water.
#pragma once

#include "drippy_math.h"

#include <cmath>
#include <cstdint>

namespace drippy {

inline double LatticeValue(std::int64_t x, std::int64_t y, std::int64_t z,
                           std::uint64_t seed) {
  std::uint64_t h = seed;
  h = MixSeed(h, static_cast<std::uint64_t>(x) * 0x1F1F1F1Full);
  h = MixSeed(h, static_cast<std::uint64_t>(y) * 0x2C2C2C2Bull);
  h = MixSeed(h, static_cast<std::uint64_t>(z) * 0x3B3B3B3Dull);
  // Top 53 bits mapped to [-1, 1].
  return static_cast<double>(h >> 11) * (2.0 / 9007199254740992.0) - 1.0;
}

inline double Noise3(const Vec3& p, std::uint64_t seed) {
  const double fx = std::floor(p.x);
  const double fy = std::floor(p.y);
  const double fz = std::floor(p.z);
  const std::int64_t ix = ToInt64(fx);
  const std::int64_t iy = ToInt64(fy);
  const std::int64_t iz = ToInt64(fz);
  const double tx = p.x - fx;
  const double ty = p.y - fy;
  const double tz = p.z - fz;
  // Smoothstep, so the field has no creases for a drop to catch on.
  const double sx = tx * tx * (3.0 - 2.0 * tx);
  const double sy = ty * ty * (3.0 - 2.0 * ty);
  const double sz = tz * tz * (3.0 - 2.0 * tz);

  double acc = 0.0;
  for (int k = 0; k < 2; ++k) {
    for (int j = 0; j < 2; ++j) {
      for (int i = 0; i < 2; ++i) {
        const double w =
            (i ? sx : 1.0 - sx) * (j ? sy : 1.0 - sy) * (k ? sz : 1.0 - sz);
        acc += w * LatticeValue(ix + i, iy + j, iz + k, seed);
      }
    }
  }
  return acc;
}

}  // namespace drippy
