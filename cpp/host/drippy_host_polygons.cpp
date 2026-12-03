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

#include "drippy_host_polygons.h"

#include <cstddef>

namespace drippy::host {

namespace {

// The polygon's normal by Newell's sum, as long as twice its area: right
// for a polygon that is not flat or not convex too.
Vec3 NewellNormal(const std::vector<Vec3>& p) {
  Vec3 n;
  const std::size_t count = p.size();
  for (std::size_t i = 0; i < count; ++i) {
    const Vec3& a = p[i];
    const Vec3& b = p[(i + 1) % count];
    n.x += (a.y - b.y) * (a.z + b.z);
    n.y += (a.z - b.z) * (a.x + b.x);
    n.z += (a.x - b.x) * (a.y + b.y);
  }
  return n;
}

// How far a corner may turn the wrong way, as the sine of the angle, and the
// polygon still count as convex: a corner bent back by a few hundredths of a
// degree is drawn as the fan, as before.
constexpr double kConvexSine = 1e-3;

bool Convex(const std::vector<Vec3>& p, const Vec3& normal) {
  const std::size_t n = p.size();
  const double along = Length(normal);
  if (!(along > 0.0)) return true;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec3 in = p[i] - p[(i + n - 1) % n];
    const Vec3 out = p[(i + 1) % n] - p[i];
    const double turn = Dot(Cross(in, out), normal);
    if (turn < -kConvexSine * Length(in) * Length(out) * along) return false;
  }
  return true;
}

void Fan(std::size_t n, std::vector<std::array<int, 3>>* out) {
  for (std::size_t k = 1; k + 1 < n; ++k) out->push_back({{0, (int)k, (int)(k + 1)}});
}

}  // namespace

std::vector<std::array<int, 3>> PolygonTriangles(const std::vector<Vec3>& p) {
  std::vector<std::array<int, 3>> out;
  const std::size_t n = p.size();
  if (n < 3) return out;
  const Vec3 normal = NewellNormal(p);
  if (n <= 4 || Convex(p, normal)) {
    Fan(n, &out);
    return out;
  }
  auto turn = [&](int a, int b, int c) {
    return Dot(Cross(p[(std::size_t)b] - p[(std::size_t)a], p[(std::size_t)c] - p[(std::size_t)a]), normal);
  };
  std::vector<int> left(n);
  for (std::size_t i = 0; i < n; ++i) left[i] = (int)i;
  while (left.size() > 3) {
    bool clipped = false;
    const std::size_t m = left.size();
    for (std::size_t i = 0; i < m && !clipped; ++i) {
      const int a = left[(i + m - 1) % m], b = left[i], c = left[(i + 1) % m];
      if (!(turn(a, b, c) > 0.0)) continue;
      bool inside = false;
      for (int q : left) {
        if (q == a || q == b || q == c) continue;
        if (turn(a, b, q) >= 0.0 && turn(b, c, q) >= 0.0 && turn(c, a, q) >= 0.0) {
          inside = true;
          break;
        }
      }
      if (inside) continue;
      out.push_back({{a, b, c}});
      left.erase(left.begin() + (std::ptrdiff_t)i);
      clipped = true;
    }
    if (!clipped) break;
  }
  for (std::size_t k = 1; k + 1 < left.size(); ++k) out.push_back({{left[0], left[k], left[k + 1]}});
  return out;
}

}  // namespace drippy::host
