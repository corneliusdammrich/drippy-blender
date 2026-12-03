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

// Raindrops landing on the object: a crown, the droplets it throws and the
// beads they leave, as a layer on top of the water. The plan records every
// impact and every droplet once (Plan::splashes, Plan::splashDrops) and a
// frame reads them with no state; nothing here is read by the water or
// writes into it. See docs/superpowers/specs/2026-09-21-splashes-design.md.
#pragma once

#include "drippy_core.h"
#include "drippy_shape.h"

#include <vector>

namespace drippy {

// The ball every splash droplet is a copy of: radius 1 at the origin. Its
// resolution goes with Quality.
Surface SplashDroplet(const Settings& s);

// The droplets of a frame's splashes, in flight, swelling on their spikes and
// lying as beads, each a copy of SplashDroplet: point p of the ball lands at
//   pos + x * p.x + y * p.y + z * p.z.
// The axes are at right angles. They are of equal length for a droplet in
// the air, and one lying on the surface is pressed flat along the surface's
// normal, so a droplet never changes shape between flying and lying.
struct SplashInstances {
  std::vector<Instance> droplets;
  // Which droplet each is, one each, by its place in Plan::splashDrops: the
  // same droplet has the same number in every frame it is seen, from swelling
  // on its spike to soaking away, which is what a renderer matches across
  // frames for motion blur.
  std::vector<int> id;
  // How fast each droplet moves, in metres per display second, one each,
  // filled only when FrameChannels asks for velocity.
  std::vector<Vec3> velocity;
};

// One frame of splashes at display time `t`: the crowns, their rims and the
// raindrops coming in are appended to `out` as triangles, with the channels
// asked for, kind Splash or Raindrop and body -1; the droplets go to `inst`.
// Settings are read as the skin reads them (SkinSettings), so Falling drop and
// Beads stay draw without a new plan.
//
// Called beside AppendFrameSurface and after it, on the same Surface; it
// touches nothing that call made. Returns how many splashes it drew.
// With `threads`, the splashes are drawn on the host's threads, the same to
// the bit. Without `crowns` the crowns are left out and nothing else changes.
int AppendSplashSurface(Surface* out, SplashInstances* inst, const Mesh& mesh,
                        const Plan& plan, double t, const Settings& s,
                        const FrameChannels& channels = FrameChannels(),
                        const Posing& posing = Posing(),
                        const ForParts& threads = ForParts(),
                        bool crowns = true);

}  // namespace drippy
