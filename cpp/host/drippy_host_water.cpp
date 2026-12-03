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

#include "drippy_host_water.h"

#include "drippy_host_controls.h"

namespace drippy::host {

namespace {

void AddInstances(const std::vector<Instance>& from, std::vector<double>* to) {
  to->reserve(12 * from.size());
  for (const Instance& in : from) {
    for (const Vec3& v : {in.pos, in.x, in.y, in.z}) {
      to->push_back(v.x);
      to->push_back(v.y);
      to->push_back(v.z);
    }
  }
}

}  // namespace

WaterArrays BuildWaterArrays(const Frame& frame, const Settings& s, bool dropletsAsTriangles,
                             const WaterChannels& want) {
  WaterArrays w;
  const Surface& sk = frame.surface;
  const std::size_t drops = dropletsAsTriangles ? frame.splashDroplets.droplets.size() : 0;
  const Surface ball = drops > 0 ? SplashDroplet(s) : Surface();
  const std::size_t np = sk.points.size() + drops * ball.points.size();
  const std::size_t nt = sk.tris.size() + drops * ball.tris.size();
  w.points.reserve(3 * np);
  w.tris.reserve(3 * nt);
  // A droplet's triangles are splashes, its points of no age, of no source.
  if (want.kind) w.kind.assign(nt, (std::uint8_t)WaterKind::Splash);
  if (want.age) w.age.assign(np, 0.0f);
  if (want.dropId) w.dropId.assign(np, 0.0f);
  if (want.velocity) w.velocity.assign(3 * np, 0.0f);
  const bool sourced = want.source && sk.sourceOf.size() == sk.tris.size() && sk.source.size() == sk.points.size();
  if (sourced) {
    w.source.assign(np, 0.0f);
    w.sourceOf.assign(nt, -1);
  }
  for (std::size_t i = 0; i < sk.points.size(); ++i) {
    w.points.push_back(sk.points[i].x);
    w.points.push_back(sk.points[i].y);
    w.points.push_back(sk.points[i].z);
    if (want.age && i < sk.age.size()) w.age[i] = AgeShare(sk.age[i]);
    if (sourced) w.source[i] = sk.source[i];
  }
  for (std::size_t i = 0; i < sk.tris.size(); ++i) {
    for (int v : sk.tris[i]) w.tris.push_back(v);
    if (want.kind && i < sk.kind.size()) w.kind[i] = (std::uint8_t)sk.kind[i];
    // A body's triangles share its points; a loose bead or mist (-1) stays 0.
    if (want.dropId && i < sk.body.size() && sk.body[i] >= 0)
      for (int v : sk.tris[i]) w.dropId[(std::size_t)v] = DropValue((std::uint32_t)sk.body[i]);
    if (sourced) w.sourceOf[i] = sk.sourceOf[i];
  }
  // Metres a second, as the engine has them.
  for (std::size_t i = 0; want.velocity && i < sk.velocity.size(); ++i) {
    w.velocity[3 * i] = (float)sk.velocity[i].x;
    w.velocity[3 * i + 1] = (float)sk.velocity[i].y;
    w.velocity[3 * i + 2] = (float)sk.velocity[i].z;
  }
  for (std::size_t k = 0; k < drops; ++k) {
    const Instance& in = frame.splashDroplets.droplets[k];
    const int base = (int)(w.points.size() / 3);
    // Apart from the drops' numbers: a droplet's is its own.
    const float id = k < frame.splashDroplets.id.size()
                         ? DropValue(0x80000000u + (std::uint32_t)frame.splashDroplets.id[k])
                         : 0.0f;
    const bool moves = want.velocity && k < frame.splashDroplets.velocity.size();
    for (const Vec3& b : ball.points) {
      const std::size_t at = w.points.size() / 3;
      if (want.dropId) w.dropId[at] = id;
      if (moves) {
        const Vec3& v = frame.splashDroplets.velocity[k];
        w.velocity[3 * at] = (float)v.x;
        w.velocity[3 * at + 1] = (float)v.y;
        w.velocity[3 * at + 2] = (float)v.z;
      }
      const Vec3 p = in.pos + in.x * b.x + in.y * b.y + in.z * b.z;
      w.points.push_back(p.x);
      w.points.push_back(p.y);
      w.points.push_back(p.z);
    }
    for (const std::array<int, 3>& t : ball.tris)
      for (int v : t) w.tris.push_back(base + v);
  }
  if (want.instances) {
    if (!dropletsAsTriangles) AddInstances(frame.splashDroplets.droplets, &w.splash);
    AddInstances(frame.mist.droplets, &w.mist);
  }
  return w;
}

}  // namespace drippy::host
