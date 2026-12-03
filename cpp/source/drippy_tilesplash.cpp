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

// Big Surface's splashes: a few planned once on a flat patch and placed as
// instances wherever the rain lands (drippy_tiles.h, TileSplashes).
#include "drippy_tiles.h"

#include "drippy_frame.h"
#include "drippy_fmath.h"
#include "drippy_internal.h"
#include "drippy_splash.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace drippy {

namespace {

// The three sizes, as shares of the way from Smallest to Biggest.
constexpr double kSizes[] = {0.15, 0.5, 0.85};
// How long the patch is planned for, display seconds, and how far into it a
// splash is taken: late enough that its crown is a full one, early enough
// that it is gone before the end.
constexpr double kPatchSeconds = 3.0;
constexpr double kTakenFrom = 0.2, kTakenTo = 1.0;
// Landings a square metre and display second on the patch: enough that
// every size has one near the middle.
constexpr double kPatchAmount = 400.0;
// The longest a splash is shown, and the most landings a display second on
// one object.
constexpr double kLongest = 2.0;
constexpr double kMostPerSecond = 1e5;
// How many triangles a raindrop stands on the object is measured with this
// many raindrops a display second over this long.
constexpr double kMeasurePerSecond = 200.0;
constexpr double kMeasureSeconds = 0.5;
// Rain is placed a tenth of a display second at a time, each bucket by its
// own number, so the same seconds land the same rain whatever is asked.
constexpr double kBucket = 0.1;

// The steps a splash's life is shown in: a frame, and every landing is on a
// frame, so a frame shows each splash at a step exactly and a few shapes
// serve them all. A moment between two frames shows the step before it.
double PhaseStep(const Settings& s) { return 1.0 / std::max(s.fps, 1.0); }

// The plan of `all` with its impact `i` alone.
Plan OnlyImpact(const Plan& all, std::size_t i) {
  Plan one = all;
  SplashImpact im = all.splashes[i];
  one.splashes.clear();
  one.splashDrops.clear();
  one.splashFeet.clear();
  one.splashLandings.clear();
  one.splashClears.clear();
  for (int k = im.firstDrop; k < im.firstDrop + im.dropCount; ++k) {
    one.splashDrops.push_back(all.splashDrops[static_cast<std::size_t>(k)]);
  }
  im.firstDrop = 0;
  im.firstFoot = -1;   // the patch is flat and stays so
  one.splashes.push_back(im);
  return one;
}

// Splash `one` at `age` display seconds after it landed, in its own space:
// x along the way the rain came, y out of the surface, z across, the place
// it landed at the origin. Its droplets in the air as triangles; one that
// has landed is gone. False where nothing of it is left.
bool SplashAt(const Mesh& patch, const Plan& one, double age, const Settings& s,
              const Surface& droplet, bool kind, Surface* out) {
  const SplashImpact& im = one.splashes[0];
  Surface drawn;
  SplashInstances inst;
  FrameChannels ch;
  AppendSplashSurface(&drawn, &inst, patch, one, im.at + age, s, ch);
  const Vec3 along = im.along, up = im.normal, across = Cross(im.along, im.normal);
  auto local = [&](const Vec3& p) {
    const Vec3 d = p - im.place;
    return Vec3{Dot(d, along), Dot(d, up), Dot(d, across)};
  };
  out->points.clear();
  out->tris.clear();
  for (const Vec3& p : drawn.points) out->points.push_back(local(p));
  out->tris = drawn.tris;
  bool flying = false;
  for (const Instance& d : inst.droplets) {
    const double r = std::max({Length(d.x), Length(d.y), Length(d.z)});
    // On its way still: clear of the surface by more than itself.
    if (!(Dot(d.pos - im.place, up) > 1.2 * r)) continue;
    flying = true;
    const int first = static_cast<int>(out->points.size());
    for (const Vec3& q : droplet.points) out->points.push_back(local(d.pos + d.x * q.x + d.y * q.y + d.z * q.z));
    for (const std::array<int, 3>& t : droplet.tris) {
      out->tris.push_back({{first + t[0], first + t[1], first + t[2]}});
    }
  }
  out->kind.clear();
  if (kind) out->kind.assign(out->tris.size(), WaterKind::Splash);
  // A splash whose droplets all lie counts itself drawn: its crown's own
  // triangles say whether anything of it stands.
  return !drawn.tris.empty() || flying;
}

}  // namespace

Mesh SplashPatch() {
  constexpr int n = 20;
  constexpr double half = 0.4;
  std::vector<Vec3> pts;
  std::vector<std::array<int, 3>> tris;
  for (int j = 0; j <= n; ++j) {
    for (int i = 0; i <= n; ++i) {
      pts.push_back(Vec3{-half + 2.0 * half * i / n, 0.0, -half + 2.0 * half * j / n});
    }
  }
  for (int j = 0; j < n; ++j) {
    for (int i = 0; i < n; ++i) {
      const int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
      // Wound so the normal is +y.
      tris.push_back({{a, c, b}});
      tris.push_back({{b, c, d}});
    }
  }
  return BuildMesh(std::move(pts), std::move(tris));
}

TileSplashes PlanTileSplashes(const Mesh& m, const Settings& s,
                              const std::vector<double>& exposure,
                              const RainOverTime* rain, const ForParts& threads) {
  TileSplashes out;
  if (!(s.splashAmount > 0.0) || !(s.wholeSurface > 0.0) || m.tris.empty()) return out;
  const double pull = Length(s.gravity);
  const Vec3 up = pull > 0.0 ? s.gravity * (-1.0 / pull) : Vec3{0.0, 1.0, 0.0};
  // Where rain lands: by area, as much as reaches it, never on a face
  // turned down, which rain does not meet.
  out.weight.assign(m.tris.size() + 1, 0.0);
  for (std::size_t t = 0; t < m.tris.size(); ++t) {
    double w = m.areas[t];
    if (t < exposure.size()) w *= exposure[t];
    if (Dot(m.normals[t], up) < -0.1) w = 0.0;
    out.weight[t + 1] = out.weight[t] + w;
  }
  const double area = out.weight.back();
  if (!(area > 0.0)) return TileSplashes();
  const double ts = s.timeScale > 0.0 ? s.timeScale : 1.0;
  if (rain != nullptr) out.share = rain->share;

  // The patch: no water but the splashes, which keep clear of nothing and
  // leave no streaks, under the object's own pull.
  Settings g = s;
  g.tiles = 0.0;   // planned as Standard, or it would plan its own splashes again
  g.dropCount = 0;
  g.mistCount = 0;
  g.wholeSurface = 1.0;
  g.mistFalloff = 0.0;
  g.splashStreaks = 0.0;
  g.rimStreaks = 0.0;
  g.splashAvoidsWater = 0.0;
  g.splashClears = 0.0;
  g.splashLanding = 0.0;
  g.splashTaken = 0.0;
  g.splashAmount = kPatchAmount;
  g.frameStart = 0;
  g.frameEnd = static_cast<int>(std::ceil(kPatchSeconds * std::max(s.fps, 1.0)));
  g.warmup = 0.0;
  g.gravity = Vec3{0.0, -(pull > 0.0 ? pull : 9.81), 0.0};
  const Mesh patch = SplashPatch();
  const Plan all = BuildPlan(patch, g, nullptr, nullptr, nullptr, nullptr, threads);

  // As many raindrops as Standard lands on this object (the user,
  // 2026-10-06; without it 500 a square metre landed on every square metre,
  // a hundred times Standard's): Amount a square metre held to Standard's
  // ceiling for the whole object, turned away where the rain does not
  // reach, then to as many as stand Standard's most triangles at once. How
  // many a raindrop stands is the object's own, since a wall throws its
  // droplets off and a floor keeps them as streaks (2.5 times as many on a
  // flat patch as on the tower): measured on the object, with no water and
  // a few raindrops for half a second, as Standard counts them.
  const double whole = m.areaPrefix.empty() ? area : m.areaPrefix.back();
  double rate = std::min(s.splashAmount * whole, kSplashMostPerSecond) * (area / std::max(whole, 1e-12)) * ts;
  {
    Settings c = s;
    c.tiles = 0.0;
    c.dropCount = 0;
    c.mistCount = 0;
    c.frameStart = 0;
    c.frameEnd = std::max(1, static_cast<int>(std::ceil(kMeasureSeconds * std::max(s.fps, 1.0))));
    c.warmup = 0.0;
    c.splashAmount = kMeasurePerSecond / std::max(whole, 1e-12);
    const Plan counted = BuildPlan(m, c, nullptr, nullptr, nullptr, nullptr, threads);
    int landed = 0;
    for (const SplashImpact& im : counted.splashes) {
      if (im.seg < 0 && !im.fall && im.at >= counted.t0 && im.at < counted.t1) ++landed;
    }
    const double measuredRate = landed / std::max(counted.t1 - counted.t0, 1e-9);
    const double standing = SplashStanding(counted, c);
    if (measuredRate > 0.0 && standing > 0.0) {
      const double perRaindrop = standing / measuredRate;
      rate = std::min(rate, kSplashMostTriangles / perRaindrop);
    }
  }
  out.perSecond = std::min(rate, kMostPerSecond);
  const double smallest = std::min(s.splashSmallest, s.splashBiggest);
  const double biggest = std::max(s.splashSmallest, s.splashBiggest);
  const Surface droplet = SplashDroplet(g);
  const double step = PhaseStep(s);
  for (double share : kSizes) {
    const double want = smallest + (biggest - smallest) * share;
    std::size_t best = all.splashes.size();
    double gap = 1e300;
    for (std::size_t i = 0; i < all.splashes.size(); ++i) {
      const SplashImpact& im = all.splashes[i];
      if (im.seg >= 0 || im.fall || !(im.keep >= 1.0)) continue;
      if (std::fabs(im.place.x) > 0.1 || std::fabs(im.place.z) > 0.1) continue;
      if (im.at < kTakenFrom || im.at > kTakenTo) continue;
      const double d = std::fabs(im.diameter - want);
      if (d < gap) {
        gap = d;
        best = i;
      }
    }
    if (best == all.splashes.size()) continue;
    Plan one = OnlyImpact(all, best);
    // How long it shows: until its crown is gone and no droplet flies.
    double life = step;
    Surface shape;
    while (life < kLongest && SplashAt(patch, one, life, g, droplet, false, &shape)) life += step;
    out.plans.push_back(std::move(one));
    out.life.push_back(life);
  }
  if (out.plans.empty()) return TileSplashes();
  return out;
}

void AppendTileSplashes(Frame* out, const Mesh& mesh, const Plan& plan, const Settings& s,
                        const FrameRequest& request) {
  if (!plan.tiles || !request.crowns) return;
  // Output Splashes off leaves them out, as DrawFrame does the plan's own
  // (the audit of 2026-11-24, F85).
  const std::uint32_t splashBits =
      (1u << static_cast<int>(WaterKind::Splash)) | (1u << static_cast<int>(WaterKind::Raindrop));
  if ((request.hidden & splashBits) == splashBits) return;
  const TileSplashes& sp = plan.tiles->splashes;
  if (sp.plans.empty() || !(sp.perSecond > 0.0) || !std::isfinite(request.t)) return;
  if (sp.weight.size() != mesh.tris.size() + 1) return;
  const Settings& ps = plan.settings;
  const double step = PhaseStep(ps);
  const double t = request.t;
  double longest = 0.0;
  for (double l : sp.life) longest = std::max(longest, l);
  const Mesh patch = SplashPatch();
  const Surface droplet = SplashDroplet(SkinSettings(sp.plans[0], s));
  // The rain at display time `at`, as the plan had it.
  auto rainAt = [&](double at) {
    if (sp.share.empty()) return 1.0;
    const long long f = static_cast<long long>(std::floor(at * ps.fps + 0.5)) - ps.frameStart;
    const std::size_t k = static_cast<std::size_t>(
        std::clamp<long long>(f, 0, static_cast<long long>(sp.share.size()) - 1));
    const double v = sp.share[k];
    return std::isfinite(v) ? std::clamp(v, 0.0, 1.0) : 1.0;
  };
  TileInstances& tiles = out->tiles;
  // Each size and step of a life shown once, as one shape.
  std::map<std::pair<int, int>, int> shapes;
  const std::size_t sizes = sp.plans.size();
  const long long b0 = static_cast<long long>(std::floor((t - longest) / kBucket)) - 1;
  const long long b1 = static_cast<long long>(std::floor(t / kBucket));
  for (long long b = b0; b <= b1; ++b) {
    Rng rng(MixSeed(ps.seed + 0xB165A5ull, static_cast<std::uint64_t>(b + (1ll << 40))));
    const double expected = sp.perSecond * kBucket * rainAt((static_cast<double>(b) + 0.5) * kBucket);
    const double whole = std::floor(expected);
    const int count = static_cast<int>(whole) + (rng.Uniform() < expected - whole ? 1 : 0);
    for (int i = 0; i < count; ++i) {
      // Every landing draws the same numbers whether it is shown or not, so
      // the next one does not move.
      const double at = std::floor((static_cast<double>(b) + rng.Uniform()) * kBucket / step) * step;
      const SurfacePoint where = ScatterPointBy(mesh, sp.weight, rng);
      const std::size_t size = std::min(sizes - 1, static_cast<std::size_t>(rng.Uniform() * static_cast<double>(sizes)));
      const double turn = rng.Uniform() * 2.0 * kPi;
      const double scale = 0.85 + 0.3 * rng.Uniform();
      const double age = t - at;
      if (age < 0.0 || where.tri < 0) continue;
      const int phase = static_cast<int>(std::floor(age / step + 1e-6));
      if (static_cast<double>(phase) * step >= sp.life[size]) continue;
      const std::pair<int, int> key{static_cast<int>(size), phase};
      auto found = shapes.find(key);
      if (found == shapes.end()) {
        Surface shape;
        if (!SplashAt(patch, sp.plans[size], phase * step, s, droplet, request.channels.kind, &shape)) {
          found = shapes.emplace(key, -1).first;
        } else {
          if (tiles.firstSplash < 0) tiles.firstSplash = static_cast<int>(tiles.shapes.size());
          found = shapes.emplace(key, static_cast<int>(tiles.shapes.size())).first;
          tiles.shapes.push_back(std::move(shape));
        }
      }
      if (found->second < 0) continue;
      const Vec3 n = mesh.normals[static_cast<std::size_t>(where.tri)];
      // Along the face: a world axis with its part along the normal taken
      // out, or the crown was sheared on any face leaning towards it (the
      // audit of 2026-11-24, F24).
      const Vec3 a = Normalized(AlongSurface(AnyAcross(n), n));
      const Vec3 c = Cross(n, a);
      const Vec3 along = a * Cos(turn) + c * Sin(turn);
      Instance put;
      put.pos = where.pos;
      put.x = along * scale;
      put.y = n * scale;
      put.z = Cross(along, n) * scale;
      tiles.shape.push_back(found->second);
      tiles.at.push_back(put);
    }
  }
  // As triangles of the water where no instances are handed out.
  if (!(s.tileInstances > 0.0)) ExpandTiles(out);
}

}  // namespace drippy
