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

// Big Surface (drippy_tiles.h).
#include "drippy_tiles.h"

#include "drippy_fmath.h"
#include "drippy_internal.h"
#include "drippy_math.h"
#include "drippy_pose.h"
#include "drippy_settings.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <tuple>

namespace drippy {

namespace {

// `bodies` bodies of water at once into `out`, with mist in the proportion to
// the bodies `s`, the object's own settings, have: a strip's and the detail
// plan's counts, written out twice word for word (the audit of 2026-11-24,
// F102). The product is the caller's, each in the order it always was.
void Bodies(Settings* out, const Settings& s, double bodies) {
  out->dropCount = static_cast<int>(std::min(1e7, std::round(bodies)));
  out->mistCount =
      s.dropCount > 0 ? RoundToInt(static_cast<double>(s.mistCount) / s.dropCount * out->dropCount) : 0;
}

// Below this many degrees off level a stretch has no fall line.
constexpr double kLevel = 2.0;
// Rain within this share of a zone's first triangle's counts as the same.
constexpr double kEvenRain = 0.05;
// How far off its first triangle's plane a zone's points may lie, in metres.
// Tiled water is drawn on the zone's plane, so a wall with a kink within
// Flatness is two zones, not one with water standing centimetres off its far
// side (the review of 2026-10-05).
constexpr double kOnPlane = 1e-3;
// How much of its reach across and down a zone must cover: a column is cut
// to the zone as a rectangle (InColumn), so a zone of another outline, the
// triangle of a pointed roof, is not tiled yet (docs/engine/big-surface.md).
constexpr double kFillsItsReach = 0.95;

// The way on past zone `z`'s foot, into the faces beyond it: over every edge
// of the zone at its foot, from the edge into the face across it, square to
// the edge, weighted by the edge's length. Zero where nothing is across.
Vec3 FootAway(const Mesh& m, const Zone& z) {
  std::vector<std::uint8_t> in(m.tris.size(), 0);
  for (int t : z.tris) in[static_cast<std::size_t>(t)] = 1;
  const double reach = 1e-6 * std::max(1.0, z.vMax - z.vMin);
  Vec3 sum;
  for (int t : z.tris) {
    const std::array<int, 3>& tri = m.tris[static_cast<std::size_t>(t)];
    for (int e = 0; e < 3; ++e) {
      const int nb = m.neighbours[static_cast<std::size_t>(t)][static_cast<std::size_t>(e)];
      if (nb < 0 || in[static_cast<std::size_t>(nb)]) continue;
      const Vec3& a = m.points[static_cast<std::size_t>(tri[static_cast<std::size_t>(e)])];
      const Vec3& b = m.points[static_cast<std::size_t>(tri[static_cast<std::size_t>((e + 1) % 3)])];
      if (Dot(a - z.origin, z.down) < z.vMax - reach || Dot(b - z.origin, z.down) < z.vMax - reach) {
        continue;   // not at the foot
      }
      const Vec3 along = b - a;
      const double length = Length(along);
      if (!(length > 0.0)) continue;
      const Vec3 dir = along * (1.0 / length);
      Vec3 away = m.centres[static_cast<std::size_t>(nb)] - (a + b) * 0.5;
      away = away - dir * Dot(away, dir);
      if (!(Length(away) > 0.0)) continue;
      sum = sum + Normalized(away) * length;
    }
  }
  return Length(sum) > 0.0 ? Normalized(sum) : Vec3{};
}

}  // namespace

std::vector<Zone> FindZones(const Mesh& m, const Vec3& gravity,
                            const TileSettings& ts, const RainExposureFn& sky,
                            const std::vector<std::uint8_t>* excluded) {
  std::vector<Zone> out;
  const double pull = Length(gravity);
  if (m.tris.empty() || !(pull > 0.0) || !(ts.tileWidth > 0.0)) return out;
  const Vec3 up = gravity * (-1.0 / pull);
  const double cosFlat = Cos(Radians(ts.flatness));
  const double sinLevel = Sin(Radians(kLevel));
  const std::size_t n = m.tris.size();
  std::vector<std::uint8_t> taken(n, 0);
  auto blocked = [&](std::size_t t) {
    return excluded != nullptr && t < excluded->size() && (*excluded)[t] != 0;
  };
  auto rainOn = [&](int t) { return sky ? sky(t) : 1.0; };
  // A level triangle has no fall line, so it is never part of a zone, also
  // beside a stretch sloping gently within Flatness (the review of
  // 2026-10-05).
  auto level = [&](std::size_t t) {
    const Vec3& k = m.normals[t];
    return Length(k - up * Dot(k, up)) < sinLevel;
  };
  for (std::size_t seed = 0; seed < n; ++seed) {
    if (taken[seed] || blocked(seed) || level(seed)) continue;
    const Vec3 n0 = m.normals[seed];
    const double rain0 = rainOn(static_cast<int>(seed));
    const Vec3 at0 = m.centres[seed];
    auto onPlane = [&](std::size_t t) {
      for (int c : m.tris[t]) {
        if (std::fabs(Dot(m.points[static_cast<std::size_t>(c)] - at0, n0)) > kOnPlane) return false;
      }
      return true;
    };
    Zone z;
    std::vector<int> stack{static_cast<int>(seed)};
    taken[seed] = 1;
    while (!stack.empty()) {
      const int t = stack.back();
      stack.pop_back();
      z.tris.push_back(t);
      for (int nb : m.neighbours[static_cast<std::size_t>(t)]) {
        if (nb < 0) continue;
        const std::size_t b = static_cast<std::size_t>(nb);
        if (taken[b] || blocked(b) || level(b) || Dot(m.normals[b], n0) < cosFlat ||
            !onPlane(b)) {
          continue;
        }
        if (std::fabs(rainOn(nb) - rain0) > kEvenRain * std::max(rain0, 1e-9)) continue;
        taken[b] = 1;
        stack.push_back(nb);
      }
    }
    std::sort(z.tris.begin(), z.tris.end());
    Vec3 sum;
    for (int t : z.tris) {
      sum = sum + m.normals[static_cast<std::size_t>(t)] * m.areas[static_cast<std::size_t>(t)];
    }
    z.normal = Normalized(sum);
    z.down = Normalized(gravity - z.normal * Dot(gravity, z.normal));
    z.across = Cross(z.normal, z.down);
    z.slope = Acos(std::max(-1.0, std::min(1.0, Dot(z.normal, up))));
    z.origin = m.points[static_cast<std::size_t>(m.tris[static_cast<std::size_t>(z.tris[0])][0])];
    z.uMin = z.vMin = 1e300;
    z.uMax = z.vMax = -1e300;
    for (int t : z.tris) {
      for (int c : m.tris[static_cast<std::size_t>(t)]) {
        const Vec3 d = m.points[static_cast<std::size_t>(c)] - z.origin;
        const double u = Dot(d, z.across), v = Dot(d, z.down);
        z.uMin = std::min(z.uMin, u);
        z.uMax = std::max(z.uMax, u);
        z.vMin = std::min(z.vMin, v);
        z.vMax = std::max(z.vMax, v);
      }
    }
    if (z.uMax - z.uMin < 2.0 * ts.tileWidth) continue;   // too narrow to save anything
    // Too short as well: a bevel along a wall's edge, 7 mm down it, was a
    // zone, a strip planned for nothing (the user's 10 m object, 2026-10-06).
    if (z.vMax - z.vMin < ts.tileWidth) continue;
    double area = 0.0;
    for (int t : z.tris) area += m.areas[static_cast<std::size_t>(t)];
    if (area < kFillsItsReach * (z.uMax - z.uMin) * (z.vMax - z.vMin)) continue;
    z.footAway = FootAway(m, z);
    out.push_back(std::move(z));
  }
  return out;
}

Strip MakeStrip(const Settings& s, const TileSettings& ts, double slope,
                double length, std::uint64_t seed, const Vec3& foot) {
  Strip st;
  st.width = ts.tileWidth;
  st.length = length;
  {
    // Square to x and unit; straight on where it is not a way at all, or
    // where it folds straight back up the zone (a fin), which leaves no side
    // to tell the zone's from the runout's.
    const Vec3 f{0.0, foot.y, foot.z};
    st.foot = Length(f) > 0.0 ? Normalized(f) : Vec3{0.0, -1.0, 0.0};
    if (st.foot.y > 0.999) st.foot = Vec3{0.0, -1.0, 0.0};
  }
  const double x0 = -kStripMargin, x1 = ts.tileWidth + kStripMargin;
  const int nx = std::max(1, static_cast<int>(std::ceil((x1 - x0) / kStripCell - 1e-9)));
  // Rows down to the foot and rows of the runout apart, so the foot is a
  // row of the grid and the fold there is sharp: across a cell it was a
  // chamfer, on which no drop hung (2026-10-05).
  const int nyFlat = std::max(1, static_cast<int>(std::ceil(length / kStripCell - 1e-9)));
  const int nyRun = std::max(1, static_cast<int>(std::ceil(kStripRunout / kStripCell - 1e-9)));
  const int ny = nyFlat + nyRun;
  std::vector<Vec3> pts;
  std::vector<std::array<int, 3>> tris;
  // Past the foot the grid goes the foot's way, so water there meets the
  // fold it meets on the object.
  for (int j = 0; j <= ny; ++j) {
    for (int i = 0; i <= nx; ++i) {
      const double x = x0 + (x1 - x0) * i / nx;
      pts.push_back(j <= nyFlat
                        ? Vec3{x, -length * j / nyFlat, 0.0}
                        : Vec3{x, -length, 0.0} +
                              st.foot * (kStripRunout * (j - nyFlat) / nyRun));
    }
  }
  const int row = nx + 1;
  for (int j = 0; j < ny; ++j) {
    for (int i = 0; i < nx; ++i) {
      const int p = j * row + i;
      tris.push_back({{p, p + row + 1, p + 1}});
      tris.push_back({{p, p + row, p + row + 1}});
    }
  }
  const Mesh grid = BuildMesh(std::move(pts), std::move(tris));
  std::vector<std::uint8_t> core(grid.tris.size(), 0);
  for (std::size_t t = 0; t < grid.tris.size(); ++t) {
    // The core: the tile width across, down to the zones' foot, the rows
    // above it. The runout below takes water leaving and gets no rain, or
    // the zones got length / (length + runout) of Amount (the review of
    // 2026-10-05).
    const double x = grid.centres[t].x;
    const int j = static_cast<int>(t) / (2 * nx);
    core[t] = x > 0.0 && x < ts.tileWidth && j < nyFlat ? 1 : 0;
  }
  st.mesh = RainOnlyOn(grid, core);
  st.settings = s;
  const double g = Length(s.gravity);
  st.settings.gravity = Vec3{0.0, -g * Sin(slope), -g * Cos(slope)};
  Bodies(&st.settings, s, ts.perSquareMetre * ts.tileWidth * length);
  st.settings.seed = seed;
  return st;
}

std::vector<Column> LayOut(const std::vector<Zone>& zones, const TileSettings& ts,
                           std::uint64_t seed, bool shifts) {
  std::vector<Column> out;
  const int variants = std::max(1, ts.variants);
  for (std::size_t zi = 0; zi < zones.size(); ++zi) {
    const Zone& z = zones[zi];
    const int count =
        static_cast<int>(std::ceil((z.uMax - z.uMin) / ts.tileWidth - 1e-9));
    for (int k = 0; k < count; ++k) {
      Rng rng(MixSeed(MixSeed(seed, zi), static_cast<std::uint64_t>(k)));
      Column c;
      c.zone = static_cast<int>(zi);
      c.strip = z.strip;
      c.variant = std::min(variants - 1, static_cast<int>(rng.Uniform() * variants));
      c.mirror = rng.Uniform() < 0.5;
      const double shift =
          kShiftStep * std::min(kTimeShifts - 1, static_cast<int>(rng.Uniform() * kTimeShifts));
      c.shift = shifts ? shift : 0.0;
      c.u0 = z.uMin + k * ts.tileWidth;
      out.push_back(c);
    }
  }
  return out;
}

namespace {

// Where strip point `p` of column `c` stands on the object: across from the
// column's left edge, mirrored within the tile width where the column is,
// down from the zone's top, and off its face.
Vec3 OnObject(const Zone& z, const Column& c, double width, const Vec3& p) {
  const double x = c.mirror ? width - p.x : p.x;
  return z.origin + z.across * (c.u0 + x) + z.down * (z.vMin - p.y) + z.normal * p.z;
}


// A zone's own triangles in its plane, u across and v down from its
// origin, on a grid: a zone need not be its rectangle (a face with rounded
// sides on the user's 10 m object, 2026-10-06, where the copies stood up to
// 40 cm in the air), and a copy is cut to the zone itself.
class ZoneShape {
 public:
  ZoneShape(const Zone& z, const Mesh& m) : z_(&z) {
    const double du = z.uMax - z.uMin, dv = z.vMax - z.vMin;
    cell_ = std::max(0.02, std::max(du, dv) / 64.0);
    nu_ = std::max(1, static_cast<int>(std::ceil(du / cell_)));
    nv_ = std::max(1, static_cast<int>(std::ceil(dv / cell_)));
    cells_.assign(static_cast<std::size_t>(nu_) * static_cast<std::size_t>(nv_), {});
    for (int t : z.tris) {
      std::array<std::pair<double, double>, 3> c;
      double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
      for (int k = 0; k < 3; ++k) {
        const Vec3 d = m.points[static_cast<std::size_t>(m.tris[static_cast<std::size_t>(t)][static_cast<std::size_t>(k)])] - z.origin;
        c[static_cast<std::size_t>(k)] = {Dot(d, z.across), Dot(d, z.down)};
        u0 = std::min(u0, c[static_cast<std::size_t>(k)].first);
        u1 = std::max(u1, c[static_cast<std::size_t>(k)].first);
        v0 = std::min(v0, c[static_cast<std::size_t>(k)].second);
        v1 = std::max(v1, c[static_cast<std::size_t>(k)].second);
      }
      const int id = static_cast<int>(tris_.size());
      tris_.push_back(c);
      for (int j = Row(v0); j <= Row(v1); ++j) {
        for (int i = Col(u0); i <= Col(u1); ++i) cells_[static_cast<std::size_t>(j * nu_ + i)].push_back(id);
      }
    }
  }

  // Whether (u, v) lies on one of the zone's triangles, or within `slack`
  // of one.
  bool Covers(double u, double v, double slack) const {
    for (int j = Row(v - slack); j <= Row(v + slack); ++j) {
      for (int i = Col(u - slack); i <= Col(u + slack); ++i) {
        for (int id : cells_[static_cast<std::size_t>(j * nu_ + i)]) {
          if (Near(tris_[static_cast<std::size_t>(id)], u, v, slack)) return true;
        }
      }
    }
    return false;
  }

 private:
  using Tri = std::array<std::pair<double, double>, 3>;
  int Col(double u) const {
    return std::clamp(static_cast<int>(std::floor((u - z_->uMin) / cell_)), 0, nu_ - 1);
  }
  int Row(double v) const {
    return std::clamp(static_cast<int>(std::floor((v - z_->vMin) / cell_)), 0, nv_ - 1);
  }
  static bool Near(const Tri& t, double u, double v, double slack) {
    // Inside: on the same side of all three edges.
    double sides[3];
    for (int k = 0; k < 3; ++k) {
      const auto& a = t[static_cast<std::size_t>(k)];
      const auto& b = t[static_cast<std::size_t>((k + 1) % 3)];
      sides[k] = (b.first - a.first) * (v - a.second) - (b.second - a.second) * (u - a.first);
    }
    const bool in = (sides[0] >= 0.0 && sides[1] >= 0.0 && sides[2] >= 0.0) ||
                    (sides[0] <= 0.0 && sides[1] <= 0.0 && sides[2] <= 0.0);
    if (in) return true;
    if (!(slack > 0.0)) return false;
    for (int k = 0; k < 3; ++k) {
      const auto& a = t[static_cast<std::size_t>(k)];
      const auto& b = t[static_cast<std::size_t>((k + 1) % 3)];
      const double eu = b.first - a.first, ev = b.second - a.second;
      const double len = eu * eu + ev * ev;
      const double f = len > 0.0 ? std::clamp(((u - a.first) * eu + (v - a.second) * ev) / len, 0.0, 1.0) : 0.0;
      const double du = u - (a.first + f * eu), dv = v - (a.second + f * ev);
      if (du * du + dv * dv <= slack * slack) return true;
    }
    return false;
  }
  const Zone* z_;
  double cell_ = 1.0;
  int nu_ = 1, nv_ = 1;
  std::vector<Tri> tris_;
  std::vector<std::vector<int>> cells_;
};

// Whether column `c`, its strip `width` wide with its margins, lies wholly
// on its zone's own triangles: asked on a grid of 5 cm, edges included. A
// column that does needs no asking of the shape for every point it draws.
bool ColumnWholly(const Zone& z, const Column& c, double width, const ZoneShape& shape) {
  const double u0 = std::max(z.uMin, c.u0 - kStripMargin);
  const double u1 = std::min(z.uMax, c.u0 + width + kStripMargin);
  const int nu = std::max(1, static_cast<int>(std::ceil((u1 - u0) / 0.05)));
  const int nv = std::max(1, static_cast<int>(std::ceil((z.vMax - z.vMin) / 0.05)));
  for (int j = 0; j <= nv; ++j) {
    for (int i = 0; i <= nu; ++i) {
      if (!shape.Covers(u0 + (u1 - u0) * i / nu, z.vMin + (z.vMax - z.vMin) * j / nv, 1e-9)) return false;
    }
  }
  return true;
}

// Whether strip point `p` of column `c` lies on the zone: within its reach
// across, anywhere across the strip, margins included; and on the zone's
// side of its foot, where the strip turns into its runout: the side of the
// line halfway between up the zone and on along the runout, so water lying
// at a fold, its underside reaching into the object (Embed), stays the
// zone's until it has gone round. A drop is asked by where it touches with
// `slack` its radius: one hanging on the fold touches a hair past it, and
// asked without, every drop hanging on the foot was handed on and drawn by
// neither, which halved the big drops there (2026-10-05).
// The side of the line below a strip's zone, which OnZone asks: the same for
// every point of a strip, worked out once a frame by AppendTiles (it was a
// fifth of a Big Surface frame, the audit of 2026-10-07, M9).
Vec3 StripSide(const Strip& st) { return Normalized(Vec3{0.0, 1.0, 0.0} - st.foot); }

bool OnZone(const Zone& z, const Column& c, const Strip& st, const Vec3& side, const ZoneShape* shape,
            const Vec3& p, double slack = 0.0) {
  const double u = c.u0 + (c.mirror ? st.width - p.x : p.x);
  if (u < z.uMin || u > z.uMax) return false;
  // On the zone's own triangles, across and down to its foot; past the foot
  // the line below says. No shape: the column lies wholly on its zone.
  const double v = std::clamp(z.vMin - p.y, z.vMin, z.vMax);
  if (shape != nullptr && !shape->Covers(u, v, slack)) return false;
  const Vec3 w{0.0, p.y + st.length, p.z};
  return Dot(w, side) >= -slack;
}

bool OnZone(const Zone& z, const Column& c, const Strip& st, const ZoneShape* shape, const Vec3& p,
            double slack = 0.0) {
  return OnZone(z, c, st, StripSide(st), shape, p, slack);
}

// A strip's velocity, direction or axis on the object: across, mirrored
// where the column is, down and off the face.
Vec3 Turned(const Zone& z, const Column& c, const Vec3& v) {
  return z.across * (c.mirror ? -v.x : v.x) + z.down * (-v.y) + z.normal * v.z;
}

}  // namespace

TileSettings TileSettingsOf(const Settings& s) {
  TileSettings ts;
  ts.tileWidth = s.tileWidth;
  ts.variants = std::max(1, static_cast<int>(std::lround(s.tileVariants)));
  ts.flatness = s.tileFlatness;
  ts.perSquareMetre = s.tilesPerM2;
  return ts;
}

std::vector<Arrival> HandOffs(const PlanTiles& tiles, const Column& c,
                              const Mesh& m, const TriangleTree& tree,
                              double tEnd, const Settings& s) {
  std::vector<Arrival> out;
  const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
  const ZoneShape shape(z, m);
  const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
  const Plan& p = set.plans[static_cast<std::size_t>(c.variant)];
  const bool wholly = ColumnWholly(z, c, set.strip.width, shape);
  const double width = set.strip.width;
  // How finely a stretch is walked for the instant it leaves, in display
  // seconds: a 240th of a simulated second, as a fall is asked.
  const double piece = 1.0 / (240.0 * p.timeScale);
  const double from = static_cast<double>(s.frameStart) / s.fps - s.warmup / p.timeScale;
  for (int d = 0; d < p.dropCount; ++d) {
    bool gone = false, lay = false;
    for (int i = p.dropOffset[static_cast<std::size_t>(d)];
         i < p.dropOffset[static_cast<std::size_t>(d) + 1]; ++i) {
      const Segment& seg = p.segs[static_cast<std::size_t>(i)];
      if (seg.replaced) gone = lay = false;    // a new drop in this slot
      if (gone || !(seg.radius > 0.0)) continue;
      if (seg.falling) {
        // It let go while on the zone: handed on falling, from where it let
        // go, so the object below catches it as it would a drop dripping off
        // the object. A piece of a break-up that never lay is its parent's.
        gone = true;
        if (!lay) continue;
        const double shown = seg.t0 - c.shift;
        if (shown > tEnd || shown < from) continue;
        Arrival a;
        a.t = shown;
        a.falling = true;
        a.pos = OnObject(z, c, width, seg.p0);
        const SurfacePoint sp = NearestOnMesh(m, tree, a.pos);
        if (sp.tri < 0) continue;
        a.tri = sp.tri;
        a.from = sp.pos;
        a.radius = seg.radius;
        a.vel = Turned(z, c, seg.v0 * p.timeScale);   // per display second
        out.push_back(a);
        continue;
      }
      const Motion mo{seg.vT, seg.tau};
      const int steps =
          std::max(1, static_cast<int>(std::ceil((seg.t1 - seg.t0) / piece)));
      for (int k = 0; k <= steps; ++k) {
        const double t = seg.t0 + (seg.t1 - seg.t0) * k / steps;
        const double shown = t - c.shift;
        if (shown > tEnd) break;
        const double dt = (t - seg.t0) * p.timeScale;
        const Vec3 at = PosAt(seg.p0, seg.v0, mo, dt);
        if (OnZone(z, c, set.strip, wholly ? nullptr : &shape, at, seg.radius)) {
          lay = true;   // on the zone: what leaves it from here is handed on
          continue;
        }
        gone = true;
        // Rain that landed past the zone, in a column reaching beyond it, is
        // the strip's alone and handed on nowhere: handed on, it arrived on
        // the corner, more of it the less the Tile width fits the wall (the
        // audit of 2026-11-24, F25).
        if (!lay) break;
        // It rains before the first frame (Warmup), and what reaches the
        // foot then gathers there before the shot as it does in a full plan;
        // before the detail plan's own warmup begins it has no time to take
        // it in.
        if (shown < from) break;
        // Left at its foot or at a side, round a corner: either way the
        // detail plan takes it on from there (the review of 2026-10-05).
        Arrival a;
        a.t = shown;
        const SurfacePoint sp = NearestOnMesh(m, tree, OnObject(z, c, width, at));
        if (sp.tri < 0) break;
        a.tri = sp.tri;
        a.pos = sp.pos;
        a.radius = seg.radius;
        a.vel = Turned(z, c, VelAt(seg.v0, mo, dt) * p.timeScale);   // per display second
        out.push_back(a);
        break;
      }
    }
  }
  return out;
}

TiledPlan BuildTiledPlan(const Mesh& m, const Settings& given, const TileSettings& ts,
                         const ForParts& threads, const RainOverTime* rain,
                         const SourceList* sources, const PlanProgress* progress) {
  TiledPlan tp;
  tp.tiles = std::make_shared<PlanTiles>();
  PlanTiles& tiles = *tp.tiles;
  // Planned as Standard plans: no strip or detail plan tiles again, and
  // none plans splashes: Big Surface's are placed as instances
  // (TileSplashes; the user, 2026-10-06).
  Settings s = given;
  s.tiles = 0.0;
  s.splashAmount = 0.0;
  // Amount per square metre over `area`, with mist in the proportion to the
  // bodies the object's own settings have.
  auto densely = [&](double area) {
    Settings out = s;
    Bodies(&out, s, ts.perSquareMetre * area);
    return out;
  };
  // A source's faces are never a zone: its water comes out of them alone.
  std::vector<std::uint8_t> sourced;
  if (sources != nullptr && !sources->sources.empty()) {
    sourced.assign(m.tris.size(), 0);
    for (const Source& src : sources->sources) {
      for (std::size_t t = 0; t < m.tris.size(); ++t) {
        const std::size_t face = t < m.hostFace.size() ? static_cast<std::size_t>(m.hostFace[t]) : t;
        if (face < src.strength.size() && src.strength[face] > 0.0f) sourced[t] = 1;
      }
    }
  }
  // Rain reaching a stretch unevenly, under an eave, makes no zone there
  // (Rain shadow).
  const double shadow =
      s.mistFalloff < 0.0 ? 0.0 : (s.mistFalloff > 1.0 ? 1.0 : s.mistFalloff);
  std::unique_ptr<RainExposure> sky;
  if ((shadow > 0.0 || s.dryTops > 0.0) && !m.tris.empty()) {
    sky.reset(new RainExposure(m, Validated(AtScale(s)), shadow));
  }
  RainExposureFn skyAt;
  std::vector<double> exposure;
  if (sky) {
    skyAt = [&](int t) {
      SurfacePoint sp;
      sp.tri = t;
      sp.pos = m.centres[static_cast<std::size_t>(t)];
      return sky->Weight(sp, 0.0);
    };
    exposure.resize(m.tris.size());
    for (std::size_t t = 0; t < m.tris.size(); ++t) exposure[t] = skyAt(static_cast<int>(t));
  }
  tiles.splashes = PlanTileSplashes(m, given, exposure, rain, threads);
  // One bar over every plan made here, each piece its share of it, and the
  // host told which piece it is at; only the last, the rest of the object,
  // says where its water stands (PlanProgress::piece).
  PlanProgress pieceProgress;
  auto pieceOf = [&](int i, int n) -> const PlanProgress* {
    if (progress == nullptr) return nullptr;
    pieceProgress = PlanProgress();
    const PlanProgress* outer = progress;
    pieceProgress.report = [outer, i, n](double f) {
      return outer->report ? outer->report((static_cast<double>(i) + std::clamp(f, 0.0, 1.0)) / n) : true;
    };
    if (i == n - 1) pieceProgress.at = outer->at;
    if (outer->piece) outer->piece(i, n);
    return &pieceProgress;
  };
  tiles.zones = FindZones(m, s.gravity, ts, skyAt, sourced.empty() ? nullptr : &sourced);
  if (tiles.zones.empty()) {
    tp.detailMesh = m;
    tp.detail = BuildPlan(m, densely(m.areaPrefix.empty() ? 0.0 : m.areaPrefix.back()),
                          pieceOf(0, 1), nullptr, rain, nullptr, threads, sources);
    tp.detail.tiles = tp.tiles;
    return tp;
  }
  // One strip set per slope, foot and length: zones within Flatness of its
  // slope, whose foot goes on within Flatness of its way and whose length
  // is its own within a millimetre, share it (within a grid cell, water was
  // drawn 4 cm past a shorter zone's foot: the second review of 2026-10-05). A strip is the zone from top to
  // foot, so a zone longer or shorter would get water from above it that
  // the object does not give it, or a foot where it has none.
  const double flat = Radians(ts.flatness);
  const double cosFlat = Cos(flat);
  for (Zone& z : tiles.zones) {
    const Vec3 foot =
        Length(z.footAway) > 0.0
            ? Vec3{0.0, -Dot(z.footAway, z.down), Dot(z.footAway, z.normal)}
            : Vec3{0.0, -1.0, 0.0};
    const Vec3 way = Length(foot) > 0.0 ? Normalized(foot) : Vec3{0.0, -1.0, 0.0};
    const double length = z.vMax - z.vMin;
    for (std::size_t k = 0; k < tiles.strips.size(); ++k) {
      const StripSet& set = tiles.strips[k];
      if (std::fabs(set.slope - z.slope) <= flat && Dot(set.strip.foot, way) >= cosFlat &&
          std::fabs(set.strip.length - length) <= kOnPlane) {
        z.strip = static_cast<int>(k);
        break;
      }
    }
    if (z.strip < 0) {
      z.strip = static_cast<int>(tiles.strips.size());
      tiles.strips.push_back(StripSet{});
      tiles.strips.back().slope = z.slope;
      tiles.strips.back().strip.foot = way;
      tiles.strips.back().strip.length = length;
    }
  }
  // Rain that comes and goes does so on every column at once: no shifts.
  // Nor where the water has not settled by the first frame, so a column
  // shown seconds ahead carries seconds more streaks: with Streaks stay, and
  // where streaks hold longer than it rained before the first frame
  // (Breaks up after past Warmup; 2026-10-06, a frame twice as slow as
  // Standard's).
  bool noShifts = s.trailKeepsWater > 0.0 || s.filamentLife > s.warmup;
  if (rain != nullptr) {
    for (double share : rain->share) noShifts = noShifts || share != 1.0;
  }
  // The strips run past the range by the longest shift, so a shifted column
  // has water to the last frame.
  Settings longer = s;
  if (!noShifts) {
    longer.frameEnd =
        s.frameEnd + static_cast<int>(std::ceil((kTimeShifts - 1) * kShiftStep * s.fps - 1e-9));
  }
  const int pieces = static_cast<int>(tiles.strips.size()) * std::max(1, ts.variants) + 1;
  int piece = 0;
  for (StripSet& set : tiles.strips) {
    const double length = set.strip.length;
    for (int v = 0; v < std::max(1, ts.variants); ++v) {
      const Strip st = MakeStrip(longer, ts, set.slope, length,
                                 MixSeed(s.seed, static_cast<std::uint64_t>(v) + 1),
                                 set.strip.foot);
      set.plans.push_back(BuildPlan(st.mesh, st.settings, pieceOf(piece++, pieces), nullptr, rain, nullptr,
                                    threads));
      if (v == 0) set.strip = st;
      if (set.plans.back().cancelled) {
        tp.detail.cancelled = true;
        return tp;
      }
    }
  }
  tiles.columns = LayOut(tiles.zones, ts, s.seed, !noShifts);
  // The water handed on, in the order it arrives, ties by column and drop.
  const TriangleTree tree = BuildTriangleTree(m);
  const double tEnd = static_cast<double>(s.frameEnd) / s.fps;
  for (const Column& c : tiles.columns) {
    const std::vector<Arrival> a = HandOffs(tiles, c, m, tree, tEnd, s);
    tp.handedOn.insert(tp.handedOn.end(), a.begin(), a.end());
  }
  std::stable_sort(tp.handedOn.begin(), tp.handedOn.end(),
                   [](const Arrival& a, const Arrival& b) { return a.t < b.t; });
  // The rest: rain everywhere but on the zones, the sources' water, and the
  // water handed on.
  std::vector<std::uint8_t> rained(m.tris.size(), 1);
  for (const Zone& z : tiles.zones) {
    for (int t : z.tris) rained[static_cast<std::size_t>(t)] = 0;
  }
  tp.detailMesh = RainOnlyOn(m, rained);
  SourceList list;
  if (sources != nullptr) list.sources = sources->sources;
  list.arrivals = tp.handedOn;
  tp.detail = BuildPlan(tp.detailMesh, densely(RainPrefix(tp.detailMesh).back()), pieceOf(piece, pieces),
                        nullptr, rain, nullptr, threads, &list);
  tp.detail.tiles = tp.tiles;
  return tp;
}

Plan PlanBigSurface(const Mesh& m, const Settings& given, const PlanProgress* progress,
                    const RainOverTime* rain, const ForParts& threads,
                    const SourceList* sources) {
  const Settings asked = Validated(AtScale(given));
  TiledPlan tp = BuildTiledPlan(m, asked, TileSettingsOf(asked), threads, rain, sources, progress);
  Plan plan = std::move(tp.detail);
  if (plan.cancelled) {
    Plan stopped;
    stopped.cancelled = true;
    return stopped;
  }
  // What a host keeps it by: the settings and the keys of what was asked,
  // Big Surface's own among them, so NeedsReplan says whether it still fits.
  plan.settings = asked;
  plan.meshTris = static_cast<int>(m.tris.size());
  int bad = -1;
  const PlanKeys keys = PlanKeysChecked(m, asked, nullptr, rain, &bad, true, sources);
  plan.key = keys.all;
  plan.waterKey = keys.water;
  plan.splashKey = keys.splash;
  plan.badFrame = bad;
  // Nothing to copy and no splashes of its own: a plain plan.
  if (tp.tiles->zones.empty() && tp.tiles->splashes.plans.empty()) plan.tiles.reset();
  return plan;
}

void AppendTiles(Frame* out, const Mesh& mesh, const Plan& plan, const Settings& s,
                 const FrameRequest& request, const ForParts& threads) {
  if (!plan.tiles || plan.tiles->columns.empty()) return;
  const PlanTiles& tiles = *plan.tiles;
  std::vector<ZoneShape> zoneShapes;
  for (const Zone& z : tiles.zones) zoneShapes.emplace_back(z, mesh);
  // Each column's shape to ask, none where it lies wholly on its zone.
  std::vector<const ZoneShape*> cut(tiles.columns.size(), nullptr);
  for (std::size_t ci = 0; ci < tiles.columns.size(); ++ci) {
    const Column& c = tiles.columns[ci];
    const ZoneShape& sh = zoneShapes[static_cast<std::size_t>(c.zone)];
    const double width = tiles.strips[static_cast<std::size_t>(c.strip)].strip.width;
    if (!ColumnWholly(tiles.zones[static_cast<std::size_t>(c.zone)], c, width, sh)) cut[ci] = &sh;
  }
  auto shapeOf = [&](const Column& c) { return cut[static_cast<std::size_t>(&c - tiles.columns.data())]; };
  const bool instances = s.tileInstances > 0.0;
  // The strips drawn as strips (DrawStripFrame): the frame they are copied
  // into is softened whole once at its end, the copies with it; drawn
  // softened, a copy was softened twice (the audit of 2026-10-07, M8).
  // Each strip plan at each shift in use, drawn once: the ones in use found
  // in the columns' order, then drawn side by side on the host's threads,
  // each on one, which draws it to the bit as on many; one after another
  // they were most of a Big Surface frame (the audit of 2026-10-07, M9).
  using Key = std::tuple<int, int, double>;
  std::map<Key, Frame> drawn;
  std::map<Key, std::vector<Sample>> drops;
  std::vector<const Column*> first;
  for (const Column& c : tiles.columns) {
    const Key key{c.strip, c.variant, c.shift};
    if (drawn.count(key) != 0) continue;
    drawn[key];
    drops[key];
    first.push_back(&c);
  }
  InParts(threads, first.size(), 1, [&](std::size_t a, std::size_t b) {
    for (std::size_t n = a; n < b; ++n) {
      const Column& c = *first[n];
      const Key key{c.strip, c.variant, c.shift};
      const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
      FrameRequest q = request;
      q.t = request.t + c.shift;
      q.posing = Posing();
      q.sourceStreaks = nullptr;
      // As instances each column's copy is one shape: its mist in it.
      q.mistAsInstances = request.mistAsInstances && !instances;
      // Each triangle's body and kind, to cut a drop whole by where it is and
      // to leave out what falls.
      q.channels.body = q.channels.kind = true;
      DrawStripFrame(&drawn.at(key), set.strip.mesh, set.plans[static_cast<std::size_t>(c.variant)], s,
                     q, ForParts());
      drops.at(key) = EvaluateFrame(set.plans[static_cast<std::size_t>(c.variant)], q.t);
    }
  });
  const FrameChannels& ch = request.channels;
  std::vector<Vec3> sides(tiles.strips.size());
  for (std::size_t k = 0; k < tiles.strips.size(); ++k) sides[k] = StripSide(tiles.strips[k].strip);
  auto sideOf = [&](const Column& c) { return sides[static_cast<std::size_t>(c.strip)]; };
  // Whether triangle `i` of `from`, column `c`'s copy of its strip, is kept.
  auto keeps = [&](const Column& c, const Strip& strip, const Surface& from,
                   const std::vector<Sample>& heads, std::vector<std::int8_t>* dropOn,
                   std::size_t i) {
    const WaterKind kind = i < from.kind.size() ? from.kind[i] : WaterKind::Run;
    // What falls is the detail plan's: it was handed on as it let go.
    if (kind == WaterKind::Falling) return false;
    const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
    const int body = i < from.body.size() ? from.body[i] : -1;
    const bool whole =
        kind == WaterKind::Drop || kind == WaterKind::Hanging || kind == WaterKind::Running;
    if (whole && body >= 0 && static_cast<std::size_t>(body) < heads.size()) {
      std::int8_t& on = (*dropOn)[static_cast<std::size_t>(body)];
      if (on < 0) {
        const Sample& head = heads[static_cast<std::size_t>(body)];
        on = OnZone(z, c, strip, sideOf(c), shapeOf(c), head.pos, head.radius) ? 1 : 0;
      }
      return on != 0;
    }
    const std::array<int, 3>& tri = from.tris[i];
    const Vec3 mid = (from.points[static_cast<std::size_t>(tri[0])] +
                      from.points[static_cast<std::size_t>(tri[1])] +
                      from.points[static_cast<std::size_t>(tri[2])]) *
                     (1.0 / 3.0);
    // A stamp, not a cut-out: the column's water runs into its margins,
    // over its neighbour's, and is cut only where the zone ends, at its
    // sides and at its foot, where what leaves is handed on.
    return OnZone(z, c, strip, sideOf(c), shapeOf(c), mid);
  };
  // A copy's bodies, mist and splash droplets numbered after the detail
  // plan's and every copy's before it.
  int splashBase = static_cast<int>(plan.splashDrops.size());
  // Mist and splash droplets drawn as instances: each one on the zone,
  // moved onto it, its own axes turned with it; a mirrored column's droplet
  // turned back once more, which a droplet's own symmetry hides. As
  // geometry and as instances alike: a strip's splash droplets are always
  // instances (the second review of 2026-10-05).
  auto place = [&](const Column& c, const Strip& strip, const std::vector<Instance>& in,
                   const std::vector<int>& ids, const std::vector<Vec3>& speed, int base,
                   std::vector<Instance>* outAt, std::vector<int>* outIds, std::vector<Vec3>* outSpeed) {
    const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
    for (std::size_t k = 0; k < in.size(); ++k) {
      if (!OnZone(z, c, strip, sideOf(c), shapeOf(c), in[k].pos)) continue;
      Instance d;
      d.pos = OnObject(z, c, strip.width, in[k].pos);
      d.x = Turned(z, c, in[k].x);
      d.y = Turned(z, c, in[k].y);
      d.z = Turned(z, c, in[k].z);
      if (c.mirror) d.x = d.x * -1.0;
      outAt->push_back(d);
      if (k < ids.size()) outIds->push_back(ids[k] < 0 ? ids[k] : base + ids[k]);
      if (k < speed.size()) outSpeed->push_back(Turned(z, c, speed[k]));
    }
  };
  // Column `c`'s copy of its strip into `made`: on the object, its bodies
  // numbered from `bodyBase`, or in the column's own space (x across,
  // mirrored there where the column is, y up the zone, z off its face). Only
  // reads what every column shares, so the columns are copied on the host's
  // threads, each into its own surface, and laid one after another in their
  // order: the same triangles, points and numbers as copied one by one,
  // which took half a dense frame on one thread (the audit of 2026-10-07, M9).
  auto copyColumn = [&](const Column& c, bool onObject, int bodyBase, Surface* made) {
    const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
    const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
    const double width = set.strip.width;
    const Key key{c.strip, c.variant, c.shift};
    const Surface& from = drawn.at(key).surface;
    const std::vector<Sample>& heads = drops.at(key);
    std::vector<std::int8_t> dropOn(heads.size(), -1);
    std::vector<int> map(from.points.size(), -1);
    for (std::size_t i = 0; i < from.tris.size(); ++i) {
      if (!keeps(c, set.strip, from, heads, &dropOn, i)) continue;
      std::array<int, 3> put{};
      for (std::size_t k = 0; k < 3; ++k) {
        const std::size_t src = static_cast<std::size_t>(from.tris[i][k]);
        int& at = map[src];
        if (at < 0) {
          at = static_cast<int>(made->points.size());
          const Vec3& p = from.points[src];
          made->points.push_back(onObject ? OnObject(z, c, width, p) : Vec3{c.mirror ? width - p.x : p.x, p.y, p.z});
          ForPointChannels([&](auto chan, auto, bool FrameChannels::*on) {
            if (ch.*on && src < (from.*chan).size()) (made->*chan).push_back((from.*chan)[src]);
          });
          // A speed turns with the copy.
          if (ch.velocity && src < from.velocity.size()) {
            const Vec3& v = from.velocity[src];
            made->velocity.back() = onObject ? Turned(z, c, v) : Vec3{c.mirror ? -v.x : v.x, v.y, v.z};
          }
        }
        put[k] = at;
      }
      // Strip space goes onto (across, -down, normal), which keeps
      // handedness; a mirrored column turns it once, so its winding is
      // turned back.
      if (c.mirror) std::swap(put[1], put[2]);
      made->tris.push_back(put);
      ForTriChannels([&](auto chan, auto, bool FrameChannels::*on) {
        if (ch.*on && i < (from.*chan).size()) (made->*chan).push_back((from.*chan)[i]);
      });
      // A body is numbered apart for each copy on the object.
      if (ch.body && i < from.body.size()) {
        const int b = from.body[i];
        made->body.back() = onObject && b >= 0 ? bodyBase + b : b;
      }
    }
  };
  if (instances) {
    // Each strip as one column shows it, once, in the column's own space
    // (x across, mirrored there where the column is, y up the zone, z off
    // its face); every column showing it the same a place of its own. What
    // a column keeps depends on where it stands only by the zone's sides,
    // so all but the columns at a zone's sides share their shape.
    using Shape = std::tuple<int, int, double, bool, double, double, int>;
    std::map<Shape, int> shapes;
    // Which shape each column shows, decided in the columns' order, and the
    // column each new shape is made from; then the new ones made in parts.
    std::vector<int> shown(tiles.columns.size(), -1);
    std::vector<std::size_t> madeFrom;
    const std::size_t had = out->tiles.shapes.size();
    for (std::size_t ci = 0; ci < tiles.columns.size(); ++ci) {
      const Column& c = tiles.columns[ci];
      const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
      const double width = tiles.strips[static_cast<std::size_t>(c.strip)].strip.width;
      // The part of the column's own space the zone covers across.
      const double lo = std::max(z.uMin - c.u0, -kStripMargin - 1.0);
      const double hi = std::min(z.uMax - c.u0, width + kStripMargin + 1.0);
      // A column the zone's own outline cuts, a rounded side or a hole, is
      // a shape of its own; one wholly on it shares its shape.
      const bool wholly = cut[ci] == nullptr;
      const Shape shape{c.strip, c.variant, c.shift, c.mirror, lo, hi, wholly ? -1 : static_cast<int>(ci)};
      auto found = shapes.find(shape);
      if (found == shapes.end()) {
        found = shapes.emplace(shape, static_cast<int>(had + madeFrom.size())).first;
        madeFrom.push_back(ci);
      }
      shown[ci] = found->second;
    }
    out->tiles.shapes.resize(had + madeFrom.size());
    InParts(threads, madeFrom.size(), 1, [&](std::size_t a, std::size_t b) {
      for (std::size_t k = a; k < b; ++k)
        copyColumn(tiles.columns[madeFrom[k]], false, 0, &out->tiles.shapes[had + k]);
    });
    for (std::size_t ci = 0; ci < tiles.columns.size(); ++ci) {
      const Column& c = tiles.columns[ci];
      const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
      const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
      Instance at;
      at.pos = z.origin + z.across * c.u0 + z.down * z.vMin;
      at.x = z.across;
      at.y = z.down * -1.0;
      at.z = z.normal;
      out->tiles.shape.push_back(shown[ci]);
      out->tiles.at.push_back(at);
      const Plan& stripPlan = set.plans[static_cast<std::size_t>(c.variant)];
      const Frame& frame = drawn.at(Key{c.strip, c.variant, c.shift});
      place(c, set.strip, frame.splashDroplets.droplets, frame.splashDroplets.id,
            frame.splashDroplets.velocity, splashBase, &out->splashDroplets.droplets,
            &out->splashDroplets.id, &out->splashDroplets.velocity);
      splashBase += static_cast<int>(stripPlan.splashDrops.size());
    }
    return;
  }
  // Each column's copy, its mist and its splash droplets made apart on the
  // host's threads, then laid one after another in the columns' order.
  struct Piece {
    Surface s;
    std::vector<Instance> mist, splash;
    std::vector<int> mistId, splashId;
    std::vector<Vec3> mistSpeed, splashSpeed;
  };
  const std::size_t columns = tiles.columns.size();
  std::vector<int> bodyBases(columns), mistBases(columns), splashBases(columns);
  {
    int body = plan.dropCount, mist = static_cast<int>(plan.beads.size()), splash = splashBase;
    for (std::size_t ci = 0; ci < columns; ++ci) {
      const Column& c = tiles.columns[ci];
      const Plan& stripPlan = tiles.strips[static_cast<std::size_t>(c.strip)].plans[static_cast<std::size_t>(c.variant)];
      bodyBases[ci] = body;
      mistBases[ci] = mist;
      splashBases[ci] = splash;
      body += stripPlan.dropCount;
      mist += static_cast<int>(stripPlan.beads.size());
      splash += static_cast<int>(stripPlan.splashDrops.size());
    }
  }
  std::vector<Piece> pieces(columns);
  InParts(threads, columns, 1, [&](std::size_t a, std::size_t b) {
    for (std::size_t ci = a; ci < b; ++ci) {
      const Column& c = tiles.columns[ci];
      const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
      const Frame& frame = drawn.at(Key{c.strip, c.variant, c.shift});
      Piece& piece = pieces[ci];
      copyColumn(c, true, bodyBases[ci], &piece.s);
      place(c, set.strip, frame.mist.droplets, frame.mist.id, frame.mist.velocity, mistBases[ci], &piece.mist,
            &piece.mistId, &piece.mistSpeed);
      place(c, set.strip, frame.splashDroplets.droplets, frame.splashDroplets.id, frame.splashDroplets.velocity,
            splashBases[ci], &piece.splash, &piece.splashId, &piece.splashSpeed);
    }
  });
  Surface& to = out->surface;
  std::size_t points = to.points.size(), tris = to.tris.size();
  for (const Piece& piece : pieces) {
    points += piece.s.points.size();
    tris += piece.s.tris.size();
  }
  to.points.reserve(points);
  to.tris.reserve(tris);
  auto append = [](auto* into, const auto& from) { into->insert(into->end(), from.begin(), from.end()); };
  for (const Piece& piece : pieces) {
    const int shift = static_cast<int>(to.points.size());
    append(&to.points, piece.s.points);
    for (std::array<int, 3> tri : piece.s.tris) {
      for (int& v : tri) v += shift;
      to.tris.push_back(tri);
    }
    ForPointChannels([&](auto chan, auto, auto) { append(&(to.*chan), piece.s.*chan); });
    ForTriChannels([&](auto chan, auto, auto) { append(&(to.*chan), piece.s.*chan); });
    append(&out->mist.droplets, piece.mist);
    append(&out->mist.id, piece.mistId);
    append(&out->mist.velocity, piece.mistSpeed);
    append(&out->splashDroplets.droplets, piece.splash);
    append(&out->splashDroplets.id, piece.splashId);
    append(&out->splashDroplets.velocity, piece.splashSpeed);
  }
}

void ExpandTiles(Frame* frame) {
  TileInstances& tiles = frame->tiles;
  if (tiles.at.empty()) {
    tiles.shapes.clear();
    tiles.shape.clear();
    return;
  }
  Surface& to = frame->surface;
  // A channel the frame was drawn with: the rest's surface has it, or a
  // shape does where the rest has no water at all (the second review of
  // 2026-10-05). Where the rest lacks it, its points and triangles get the
  // empty value first.
  auto has = [&](auto member) {
    if (!(to.*member).empty()) return true;
    for (const Surface& sh : tiles.shapes) {
      if (!(sh.*member).empty()) return true;
    }
    return false;
  };
  const std::size_t points = to.points.size(), tris = to.tris.size();
  // Each channel the frame was drawn with, on the rest's points and
  // triangles and then on each place's, its empty value where a shape lacks
  // it; each kind of channel apart, which keeps each in its order.
  auto carry = [&](auto chan, auto none, std::size_t before, bool perPoint) {
    if (!has(chan)) return;
    auto& v = to.*chan;
    v.resize(before, none);
    for (std::size_t k = 0; k < tiles.at.size(); ++k) {
      const Surface& shape = tiles.shapes[static_cast<std::size_t>(tiles.shape[k])];
      const auto& from = shape.*chan;
      const std::size_t n = perPoint ? shape.points.size() : shape.tris.size();
      for (std::size_t i = 0; i < n; ++i) v.push_back(i < from.size() ? from[i] : none);
    }
  };
  ForPointChannels([&](auto chan, auto none, auto) { carry(chan, none, points, true); });
  ForTriChannels([&](auto chan, auto none, auto) { carry(chan, none, tris, false); });
  // Each place's bodies numbered apart from every other's, the rest's first.
  int bodyBase = 0;
  for (std::size_t t = 0; t < tris && t < to.body.size(); ++t) {
    bodyBase = std::max(bodyBase, to.body[t] + 1);
  }
  std::size_t p = points, t = tris;
  for (std::size_t k = 0; k < tiles.at.size(); ++k) {
    const Surface& shape = tiles.shapes[static_cast<std::size_t>(tiles.shape[k])];
    const Instance& at = tiles.at[k];
    const int first = static_cast<int>(to.points.size());
    int most = 0;
    for (std::size_t i = 0; i < shape.points.size(); ++i, ++p) {
      const Vec3& q = shape.points[i];
      to.points.push_back(at.pos + at.x * q.x + at.y * q.y + at.z * q.z);
      // A speed turns with its place.
      if (to.velocity.size() > p) {
        const Vec3 v = to.velocity[p];
        to.velocity[p] = at.x * v.x + at.y * v.y + at.z * v.z;
      }
    }
    for (std::size_t i = 0; i < shape.tris.size(); ++i, ++t) {
      const std::array<int, 3>& f = shape.tris[i];
      to.tris.push_back({{first + f[0], first + f[1], first + f[2]}});
      if (to.body.size() > t) {
        const int b = to.body[t];
        to.body[t] = b < 0 ? b : bodyBase + b;
        most = std::max(most, b + 1);
      }
    }
    bodyBase += most;
  }
  tiles.shapes.clear();
  tiles.shape.clear();
  tiles.at.clear();
}

void AppendTileStamps(const Plan& plan, const Mesh& mesh, const Settings& s, WetMap* map) {
  if (!plan.tiles || plan.tiles->columns.empty()) return;
  const PlanTiles& tiles = *plan.tiles;
  std::vector<ZoneShape> zoneShapes;
  for (const Zone& z : tiles.zones) zoneShapes.emplace_back(z, mesh);
  // Each strip plan's own wet map, once.
  std::map<std::pair<int, int>, WetMap> strips;
  for (const Column& c : tiles.columns) {
    const std::pair<int, int> key{c.strip, c.variant};
    if (strips.count(key) != 0) continue;
    const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
    strips[key] = BuildWetMap(set.plans[static_cast<std::size_t>(c.variant)], set.strip.mesh, s);
  }
  for (const Column& c : tiles.columns) {
    const Zone& z = tiles.zones[static_cast<std::size_t>(c.zone)];
    const StripSet& set = tiles.strips[static_cast<std::size_t>(c.strip)];
    const WetMap& from = strips[std::pair<int, int>{c.strip, c.variant}];
    for (const WetMap::Stamp& st : from.stamps) {
      // Where the water was on the zone: a band by either of its ends.
      if (!OnZone(z, c, set.strip, &zoneShapes[static_cast<std::size_t>(c.zone)], st.p, st.widest) &&
          !OnZone(z, c, set.strip, &zoneShapes[static_cast<std::size_t>(c.zone)], st.q, st.widest)) {
        continue;
      }
      WetMap::Stamp put = st;
      put.p = OnObject(z, c, set.strip.width, st.p);
      put.q = OnObject(z, c, set.strip.width, st.q);
      put.n = Turned(z, c, st.n);
      put.knot = static_cast<int>(map->knots.size());
      const int knots = st.band ? 2 * st.count : st.count;
      for (int k = 0; k < knots; ++k) {
        WetMap::Knot kn = from.knots[static_cast<std::size_t>(st.knot + k)];
        kn.t -= c.shift;   // the column shows the strip's t at t - shift
        map->knots.push_back(kn);
      }
      put.on = st.on - c.shift;
      put.off = st.off - c.shift;
      map->stamps.push_back(put);
    }
  }
}

std::vector<int> ZoneOfTriangles(const Plan& plan) {
  std::vector<int> out(static_cast<std::size_t>(std::max(plan.meshTris, 0)), -1);
  if (!plan.tiles) return out;
  for (std::size_t zi = 0; zi < plan.tiles->zones.size(); ++zi) {
    for (int t : plan.tiles->zones[zi].tris) {
      if (t >= 0 && static_cast<std::size_t>(t) < out.size()) out[static_cast<std::size_t>(t)] = static_cast<int>(zi);
    }
  }
  return out;
}

void DrawTiledFrame(Frame* out, const TiledPlan& tp, const Settings& s, const FrameRequest& request,
                    const ForParts& threads) {
  DrawFrame(out, tp.detailMesh, tp.detail, s, request, threads);
}

bool TileCounts(const Plan& plan, std::size_t* zones, std::size_t* columns) {
  if (plan.tiles == nullptr) return false;
  *zones = plan.tiles->zones.size();
  *columns = plan.tiles->columns.size();
  return true;
}

}  // namespace drippy
