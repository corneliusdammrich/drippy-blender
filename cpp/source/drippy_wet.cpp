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

#include "drippy_wet.h"

#include "drippy_internal.h"
#include "drippy_tiles.h"

#include <algorithm>
#include <cmath>

namespace drippy {

namespace {

// The flow sources' own widths, negative for none; none at all with no
// streaks, or when no source has a width of its own.
std::vector<double> SourceWidths(const std::vector<SourceStreak>* streaks) {
  std::vector<double> out;
  if (streaks == nullptr) return out;
  bool any = false;
  for (const SourceStreak& l : *streaks) {
    out.push_back(l.width >= 0.0 ? l.width : -1.0);
    any = any || l.width >= 0.0;
  }
  if (!any) out.clear();
  return out;
}

const int kLevels = 24;
// The largest wetMapReach a map can be filed for, which the table holds it to.
const double kMostReach = 2.0;
// Water on a surface facing further away than this wets nothing: cos 70.
const double kFacing = 0.342;

std::uint64_t CellKey(long long x, long long y, long long z) {
  std::uint64_t h = static_cast<std::uint64_t>(x) * 0x9E3779B97F4A7C15ull;
  h ^= static_cast<std::uint64_t>(y) * 0xC2B2AE3D27D4EB4Full + (h << 6) +
       (h >> 2);
  h ^= static_cast<std::uint64_t>(z) * 0x165667B19E3779F9ull + (h << 6) +
       (h >> 2);
  return h;
}

long long CellOf(double v, double cell) {
  return ToInt64(std::floor(v / cell));
}

int LevelOf(const WetMap& map, double reach) {
  int level = 0;
  double c = map.base;
  while (c < reach && level + 1 < kLevels) {
    c *= 2.0;
    ++level;
  }
  return level;
}

Vec3 NormalOf(const Mesh& m, int tri) {
  return tri >= 0 && tri < static_cast<int>(m.normals.size())
             ? m.normals[static_cast<std::size_t>(tri)]
             : Vec3{};
}

// What a visit says to do next.
enum class Go { On, NextCell, Stop };

// Every stamp that can reach within `extra` of `p` and was still there at
// `since` or later, handed to `visit` by its index, each cell's newest
// first; `visit` says whether to go on, to leave the rest of the cell, which
// went earlier still, or to stop. A level's cells are twice as wide as anything on it reaches, so the
// cells to look in are those within half a cell and `extra` of `p`: the two
// nearest along each axis for a point.
template <class Visit>
void Near(const WetMap& map, const Vec3& p, double extra, double since,
          Visit visit) {
  for (int L = 0; L < kLevels; ++L) {
    const WetMap::Table& table = map.tables[static_cast<std::size_t>(L)];
    if (table.key.empty()) continue;
    const std::size_t mask = table.key.size() - 1;
    const std::vector<int>& which = map.which[static_cast<std::size_t>(L)];
    const std::vector<double>& offs = map.offs[static_cast<std::size_t>(L)];
    const double c = map.cell[static_cast<std::size_t>(L)];
    const double span = extra + 0.5 * c;
    const long long x0 = CellOf(p.x - span, c), x1 = CellOf(p.x + span, c);
    const long long y0 = CellOf(p.y - span, c), y1 = CellOf(p.y + span, c);
    const long long z0 = CellOf(p.z - span, c), z1 = CellOf(p.z + span, c);
    for (long long x = x0; x <= x1; ++x) {
      for (long long y = y0; y <= y1; ++y) {
        for (long long z = z0; z <= z1; ++z) {
          const std::uint64_t key = CellKey(x, y, z);
          std::size_t slot = static_cast<std::size_t>(key >> (64 - table.bits));
          while (table.from[slot] != table.to[slot] && table.key[slot] != key) {
            slot = (slot + 1) & mask;
          }
          if (table.from[slot] == table.to[slot]) continue;
          const std::size_t from = table.from[slot];
          const std::size_t to = table.to[slot];
          // In order of when the water went: skip what went before `since`.
          const std::size_t first = static_cast<std::size_t>(
              std::lower_bound(offs.begin() + static_cast<std::ptrdiff_t>(from),
                               offs.begin() + static_cast<std::ptrdiff_t>(to),
                               since) -
              offs.begin());
          for (std::size_t e = to; e-- > first;) {
            const Go go = visit(which[e]);
            if (go == Go::Stop) return;
            if (go == Go::NextCell) break;
          }
        }
      }
    }
  }
}

// How many cells Near looks in for `extra`: its cost, before any stamp.
double CellsNear(const WetMap& map, double extra) {
  double cells = 0.0;
  for (int L = 0; L < kLevels; ++L) {
    if (map.tables[static_cast<std::size_t>(L)].key.empty()) continue;
    const double across =
        std::floor(2.0 * (extra + 0.5 * map.cell[static_cast<std::size_t>(L)]) /
                   map.cell[static_cast<std::size_t>(L)]) +
        2.0;
    cells += across * across * across;
  }
  return cells;
}

// What the settings ask of a question: how far beyond its water a stamp
// wets, held to what the map was filed for, and the drying time in the
// plan's display seconds.
struct Asking {
  double reach;
  double dry;
};

Asking AskingOf(const WetMap& map, const Settings& s) {
  return {std::min(std::max(s.wetMapReach, 0.0), map.reach),
          s.wetMapDry > 0.0 ? s.wetMapDry / map.timeScale : 0.0};
}

// Where a stamp is filed and asked from, and how far from there it can wet.
Vec3 MidOf(const WetMap::Stamp& st) { return (st.p + st.q) * 0.5; }
double ExtentOf(const WetMap::Stamp& st, double reach) {
  return 0.5 * Length(st.q - st.p) + st.widest * (1.0 + reach);
}

// How wet water reaching `r` out leaves a place `d` from it: 1 under it,
// faded out over `reach` of `r` beyond.
double EdgeAt(double d, double r, double reach) {
  if (d <= r) return 1.0;
  if (!(r > 0.0)) return 0.0;
  const double outer = r * (1.0 + reach);
  if (d >= outer) return 0.0;
  return 1.0 - Smoothstep01((d - r) / (outer - r));
}

// How much is left `age` after the water drew back.
double DriedAt(double age, double dry) {
  if (age <= 0.0) return 1.0;
  return dry > 0.0 ? 1.0 - Smoothstep01(age / dry) : 0.0;
}

// How wet one stamp leaves a place `d` from it at `u` along it, at `t`: the
// most, over every moment up to `t`, of how wet the water then left it and
// how far that has dried since. Between two knots the water reaches straight
// from one width to the other, so the moments asked are the knots, `t`
// itself, and the moment the water's edge passed the place; each of those
// moves smoothly with the place and with `t`, and so does the most of them.
double WetAt(const WetMap& map, const WetMap::Stamp& st, double u, double d, double t, const Asking& a) {
  const WetMap::Knot* P = map.knots.data() + st.knot;
  const WetMap::Knot* Q = st.band ? P + st.count : P;
  double best = 0.0, lastT = 0.0, lastR = 0.0;
  for (int i = 0; i < st.count; ++i) {
    const double T = P[i].t + (Q[i].t - P[i].t) * u;
    const double R = P[i].r + (Q[i].r - P[i].r) * u;
    if (T > t) {
      // Between the last knot and this one now: as wide as it reaches at
      // `t`, and the moment its edge passed on the way.
      if (i > 0 && T > lastT) {
        const double now = lastR + (R - lastR) * (t - lastT) / (T - lastT);
        best = std::max(best, EdgeAt(d, now, a.reach));
        if ((lastR > d) != (now > d)) {
          const double edge = lastT + (t - lastT) * (lastR - d) / (lastR - now);
          best = std::max(best, DriedAt(t - edge, a.dry));
        }
      }
      break;
    }
    best = std::max(best, EdgeAt(d, R, a.reach) * DriedAt(t - T, a.dry));
    if (i > 0 && (lastR > d) != (R > d) && lastR != R) {
      const double edge = lastT + (T - lastT) * (lastR - d) / (lastR - R);
      best = std::max(best, DriedAt(t - edge, a.dry));
    }
    if (best >= 1.0) return 1.0;
    lastT = T;
    lastR = R;
  }
  return best;
}

// How wet one stamp leaves `x` at `t`. A band is asked where along it its
// water comes nearest `x`, and also at the two places along it that are as
// far from `x` as it is ever wide, and where its water is being laid now:
// asked only where it comes nearest, the latest water to cover a place on a
// drop's path was the start of the next band, and the fade behind a drop
// came out in steps a band long.
double WetFrom(const WetMap& map, const WetMap::Stamp& st, const Vec3& x, double t, const Asking& a) {
  if (!st.band) {
    const double d = Length(x - st.p);
    if (d > st.widest && d >= st.widest * (1.0 + a.reach)) return 0.0;
    return WetAt(map, st, 0.0, d, t, a);
  }
  const Vec3 along = st.q - st.p;
  const double len2 = Dot(along, along);
  const double raw = len2 > 0.0 ? Dot(x - st.p, along) / len2 : 0.0;
  auto clamp01 = [](double v) { return std::min(std::max(v, 0.0), 1.0); };
  auto at = [&](double u) { return Length(x - (st.p + along * u)); };
  const double u0 = clamp01(raw);
  const double d0 = at(u0);
  if (d0 > st.widest && d0 >= st.widest * (1.0 + a.reach)) return 0.0;
  double best = WetAt(map, st, u0, d0, t, a);
  if (best >= 1.0 || !(len2 > 0.0)) return best;
  const Vec3 off = x - (st.p + along * raw);
  const double side = std::sqrt(std::max(st.widest * st.widest - Dot(off, off), 0.0) / len2);
  const double lo = clamp01(raw - side), hi = clamp01(raw + side);
  double us[3] = {lo, hi, u0};
  const WetMap::Knot* P = map.knots.data() + st.knot;
  const WetMap::Knot* Q = P + st.count;
  if (Q[0].t != P[0].t) us[2] = std::min(std::max((t - P[0].t) / (Q[0].t - P[0].t), lo), hi);
  // At `lo` and `hi` the water is `widest` away by construction, and the
  // distance worked out again lands an ulp either side of it: outside, a
  // band with no margin round it would not reach.
  for (double u : us) {
    if (u == u0) continue;
    best = std::max(best, WetAt(map, st, u, std::min(at(u), st.widest), t, a));
    if (best >= 1.0) return 1.0;
  }
  return best;
}

}  // namespace

WetMap BuildWetMap(const Plan& plan, const Mesh& planned,
                   const Settings& given,
                   const std::vector<SourceStreak>* streaks) {
  const Settings s = SkinSettings(plan, given);
  WetMap map;
  map.width = s.streakWidth;
  map.widthVary = s.streakWidthVary;
  map.sourceWidths = SourceWidths(streaks);
  // As wide as the skin draws the water of the drop in slot `d`; loose
  // water nobody laid as it is.
  auto widthOf = [&](int d) {
    return d >= 0 ? DrawnWidthOf(plan, s, streaks, d) : 1.0;
  };
  auto widen = [](std::vector<WetMap::Knot>* knots, double w) {
    if (w == 1.0) return;
    for (WetMap::Knot& k : *knots) k.r *= w;
  };
  map.timeScale = plan.timeScale > 0.0 ? plan.timeScale : 1.0;
  // A plan made on another mesh names triangles that are not these.
  if (!PlanFitsMesh(plan, planned)) return map;
  map.reach = std::min(std::max(s.wetMapReach, 0.0), kMostReach);
  // A stamp from its knots: a disc at `p`, or with `kq` a band to `q`.
  auto stamp = [&](const Vec3& p, const Vec3& q, int tri, const std::vector<WetMap::Knot>& kp,
                   const std::vector<WetMap::Knot>* kq) {
    if (kp.empty() || tri < 0 || tri >= static_cast<int>(planned.normals.size())) return;
    WetMap::Stamp st;
    for (const WetMap::Knot& k : kp) st.widest = std::max(st.widest, k.r);
    if (kq != nullptr) {
      for (const WetMap::Knot& k : *kq) st.widest = std::max(st.widest, k.r);
    }
    if (!(st.widest > 0.0)) return;
    st.p = p;
    st.q = kq != nullptr ? q : p;
    st.n = NormalOf(planned, tri);
    st.knot = static_cast<int>(map.knots.size());
    st.count = static_cast<int>(kp.size());
    st.band = kq != nullptr;
    map.knots.insert(map.knots.end(), kp.begin(), kp.end());
    st.on = kp.front().t;
    st.off = kp.back().t;
    if (kq != nullptr) {
      map.knots.insert(map.knots.end(), kq->begin(), kq->end());
      st.on = std::min(st.on, kq->front().t);
      st.off = std::max(st.off, kq->back().t);
    }
    map.stamps.push_back(st);
  };
  std::vector<WetMap::Knot> kp, kq;

  // A trail bead or mist droplet at the size it is drawn, from when it was
  // laid until it is gone or flies off: whole, and down to nothing as it
  // dries, is taken or a crown sweeps it away. Asked at every moment one of
  // those begins or ends; between them it goes in a straight line, but for a
  // crown's sweep, which eases and is near enough to one.
  std::vector<double> times;
  auto sizes = [&](std::size_t i, std::vector<WetMap::Knot>* out) {
    const Bead& b = plan.beads[i];
    double end = b.t1;
    if (b.flung >= 0 && b.flung < static_cast<int>(plan.flung.size())) {
      end = std::min(end, plan.flung[static_cast<std::size_t>(b.flung)].at);
    }
    const double dryEnd = b.dryOver > 0.0 ? b.dryEnd : b.t1;
    const double over = b.dryOver > 0.0 ? b.dryOver : plan.beadAbsorb;
    times.assign({b.t0, end, dryEnd - over, dryEnd});
    if (b.takenBy >= 0) times.push_back(b.takenAt);
    const auto swept = std::lower_bound(plan.splashClears.begin(), plan.splashClears.end(), static_cast<int>(i),
                                        [](const SplashClear& c, int bead) { return c.bead < bead; });
    if (swept != plan.splashClears.end() && swept->bead == static_cast<int>(i)) {
      times.push_back(swept->at);
      times.push_back(swept->at + swept->over);
      if (std::isfinite(swept->back)) {
        times.push_back(swept->back);
        times.push_back(swept->back + swept->over);
      }
    }
    std::sort(times.begin(), times.end());
    out->clear();
    for (double t : times) {
      if (t < b.t0 || t > end || (!out->empty() && t == out->back().t)) continue;
      out->push_back({t, BeadSizeAt(plan, b, t) * b.jitter});
    }
  };
  // What every trail bead and mist droplet wets as itself, and a trail's
  // thread between two beads: as wide as the drop that laid it while the two
  // hold together, narrowing to the beads over the pinch before they part,
  // the moments running from one bead's laying to the other's, which is the
  // drop passing between them.
  for (std::size_t i = 0; i < plan.beads.size(); ++i) {
    const Bead& b = plan.beads[i];
    sizes(i, &kp);
    widen(&kp, widthOf(b.mist >= 0 ? -1 : b.drop));
    stamp(b.pos, b.pos, b.tri, kp, nullptr);
    if (b.mist >= 0 || b.prev < 0 || b.prev >= static_cast<int>(plan.beads.size())) continue;
    const Bead& a = plan.beads[static_cast<std::size_t>(b.prev)];
    if (a.tri < 0 || Length(a.pos - b.pos) > JoinReach(plan, a)) continue;
    const double parts = std::min({b.linkUntil, b.t1, a.t1});
    if (!(parts > b.t0) || !(b.t0 >= a.t0)) continue;
    const double pinch = std::min(b.linkUntil - b.t0, plan.beadPinch);
    const double narrows = std::max(b.t0, std::min(parts, b.linkUntil - pinch));
    const double trackA = TrackWidth(a);
    const double trackB = TrackWidth(b);
    kp.assign({{a.t0, trackA}, {narrows, trackA}, {parts, BeadSizeAt(plan, a, parts) * a.jitter}});
    kq.assign({{b.t0, trackB}, {narrows, trackB}, {parts, BeadSizeAt(plan, b, parts) * b.jitter}});
    widen(&kp, widthOf(a.drop));
    widen(&kq, widthOf(b.drop));
    stamp(a.pos, b.pos, b.tri, kp, &kq);
  }
  // Every drop, where it rested and where it ran. A falling drop is off the
  // surface and wets nothing.
  for (int d = 0; d < plan.dropCount; ++d) {
    for (int k = plan.dropOffset[static_cast<std::size_t>(d)];
         k < plan.dropOffset[static_cast<std::size_t>(d) + 1]; ++k) {
      const Segment& g = plan.segs[static_cast<std::size_t>(k)];
      if (g.falling || g.tri < 0) continue;
      const double r = WidestDrawn(g) * widthOf(d);
      if (!(r > 0.0)) continue;
      // Its widest as the readout draws it. A fade in or out is stamped at
      // that whole width, as it always was.
      if (g.resting) {
        // As wide as it is drawn lying there.
        kp.assign({{g.t0, r}, {g.t1, r}});
        stamp(g.p0, g.p0, g.tri, kp, nullptr);
        continue;
      }
      // Running: a band between points a radius apart along the stretch,
      // the moment the drop passed running smoothly along it. The trail it
      // leaves keeps the ground wet for longer; this is what a drop with no
      // visible trail still wets.
      const Motion mo{g.vT, g.tau};
      const double span = (g.t1 - g.t0) * map.timeScale;
      const Vec3 end = PosAt(g.p0, g.v0, mo, span);
      // At most 64 used to be the rule, so a stretch longer than 64 radii,
      // which a drop runs on one big triangle, left a dotted line wherever no
      // trail covered it (the audit of 2026-09-21). A stretch that long is a
      // triangle that big, so the ceiling is only there against the absurd.
      const int pieces = std::min(
          100000, 1 + ToInt(std::ceil(Length(end - g.p0) / r)));
      Vec3 from = g.p0;
      double fromWhen = g.t0;
      for (int i = 1; i <= pieces; ++i) {
        const double u = static_cast<double>(i) / pieces;
        const Vec3 at = PosAt(g.p0, g.v0, mo, span * u);
        const double when = g.t0 + (g.t1 - g.t0) * u;
        kp.assign({{fromWhen, r}});
        kq.assign({{when, r}});
        stamp(from, at, g.tri, kp, &kq);
        from = at;
        fromWhen = when;
      }
    }
  }
  // Big Surface's copies: the strips' water moved onto each column showing
  // it and shifted in time (drippy_tiles.h).
  AppendTileStamps(plan, planned, given, &map);
  if (map.stamps.empty()) return map;

  // Filed by how far each reaches at the reach asked for, the smallest
  // setting the bar and the top level held up to the biggest, or a big body
  // is filed with cells smaller than itself and not found: the trap the
  // skin's cull fell into.
  //
  // The finest level is held to half the middle reach. Stamps that small
  // gain little from cells of their own, and every question pays for a
  // level in cells: on the user's sphere a bead a fiftieth of a millimetre
  // across set the bar, a tile of the texture bake looked in thousands of
  // empty cells, and its wet map took 3.0 s against 84 ms (2026-10-03).
  std::vector<double> reaches;
  reaches.reserve(map.stamps.size());
  for (const WetMap::Stamp& st : map.stamps) reaches.push_back(ExtentOf(st, map.reach));
  std::sort(reaches.begin(), reaches.end());
  const double biggest = reaches.back();
  map.base = std::max({reaches.front(), 0.5 * reaches[reaches.size() / 2],
                       biggest / std::ldexp(1.0, kLevels - 1)});
  map.cell.assign(kLevels, 0.0);
  for (int L = 0; L < kLevels; ++L) {
    map.cell[static_cast<std::size_t>(L)] = 2.0 * map.base * std::ldexp(1.0, L);
  }
  struct Filed {
    std::uint64_t key;
    double off;
    int stamp;
    bool operator<(const Filed& o) const {
      if (key != o.key) return key < o.key;
      if (off != o.off) return off < o.off;
      return stamp < o.stamp;
    }
  };
  std::vector<std::vector<Filed>> filed(kLevels);
  for (std::size_t i = 0; i < map.stamps.size(); ++i) {
    const WetMap::Stamp& st = map.stamps[i];
    const int L = LevelOf(map, ExtentOf(st, map.reach));
    const Vec3 mid = MidOf(st);
    const double c = map.cell[static_cast<std::size_t>(L)];
    filed[static_cast<std::size_t>(L)].push_back(
        {CellKey(CellOf(mid.x, c), CellOf(mid.y, c), CellOf(mid.z, c)),
         st.off, static_cast<int>(i)});
  }
  map.offs.resize(kLevels);
  map.which.resize(kLevels);
  map.tables.resize(kLevels);
  for (int L = 0; L < kLevels; ++L) {
    auto& f = filed[static_cast<std::size_t>(L)];
    if (f.empty()) continue;
    std::sort(f.begin(), f.end());
    std::vector<double>& offs = map.offs[static_cast<std::size_t>(L)];
    std::vector<int>& which = map.which[static_cast<std::size_t>(L)];
    for (const Filed& e : f) {
      offs.push_back(e.off);
      which.push_back(e.stamp);
    }
    // Room for twice as many cells as there are, so a probe is short.
    std::size_t cells = 0;
    for (std::size_t i = 0; i < f.size(); ++i) {
      cells += i == 0 || f[i].key != f[i - 1].key;
    }
    WetMap::Table& table = map.tables[static_cast<std::size_t>(L)];
    table.bits = 1;
    while ((std::size_t{1} << table.bits) < 2 * cells) ++table.bits;
    const std::size_t slots = std::size_t{1} << table.bits;
    table.key.assign(slots, 0);
    table.from.assign(slots, 0);
    table.to.assign(slots, 0);
    for (std::size_t i = 0; i < f.size();) {
      std::size_t j = i;
      while (j < f.size() && f[j].key == f[i].key) ++j;
      std::size_t k = static_cast<std::size_t>(f[i].key >> (64 - table.bits));
      while (table.from[k] != table.to[k]) k = (k + 1) & (slots - 1);
      table.key[k] = f[i].key;
      table.from[k] = static_cast<std::uint32_t>(i);
      table.to[k] = static_cast<std::uint32_t>(j);
      i = j;
    }
  }
  return map;
}

bool WetMapFits(const WetMap& map, const Settings& s,
                const std::vector<SourceStreak>* streaks) {
  return std::min(std::max(s.wetMapReach, 0.0), kMostReach) <= map.reach &&
         s.streakWidth == map.width && s.streakWidthVary == map.widthVary &&
         SourceWidths(streaks) == map.sourceWidths;
}

double WetnessAt(const WetMap& map, const Vec3& p, const Vec3& n, double t,
                 const Settings& s) {
  if (map.stamps.empty()) return 0.0;
  const Asking a = AskingOf(map, s);
  double best = 0.0;
  Near(map, p, 0.0, t - a.dry, [&](int i) {
    const WetMap::Stamp& st = map.stamps[static_cast<std::size_t>(i)];
    // Nothing in the rest of the cell went later, so none of it can be
    // wetter than this has dried to: most of what a question asks, once
    // the ground can dry where water was.
    if (DriedAt(t - st.off, a.dry) <= best) return Go::NextCell;
    if (st.on > t || Dot(st.n, n) < kFacing) return Go::On;
    best = std::max(best, WetFrom(map, st, p, t, a));
    return best < 1.0 ? Go::On : Go::Stop;
  });
  return best;
}

bool WetGatherPays(const WetMap& map, double radius, std::size_t places) {
  return CellsNear(map, radius) < static_cast<double>(places) * CellsNear(map, 0.0);
}

void WetStampsNear(const WetMap& map, const Vec3& centre, double radius, double t, const Settings& s,
                   std::vector<int>* out) {
  out->clear();
  if (map.stamps.empty()) return;
  const Asking a = AskingOf(map, s);
  Near(map, centre, radius, t - a.dry, [&](int i) {
    const WetMap::Stamp& st = map.stamps[static_cast<std::size_t>(i)];
    if (st.on <= t && Length(MidOf(st) - centre) < radius + ExtentOf(st, a.reach)) out->push_back(i);
    return Go::On;
  });
}

double WetnessFrom(const WetMap& map, const std::vector<int>& stamps, const Vec3& p, const Vec3& n, double t,
                   const Settings& s) {
  const Asking a = AskingOf(map, s);
  double best = 0.0;
  for (int i : stamps) {
    const WetMap::Stamp& st = map.stamps[static_cast<std::size_t>(i)];
    if (Dot(st.n, n) < kFacing) continue;
    best = std::max(best, WetFrom(map, st, p, t, a));
    if (best >= 1.0) break;
  }
  return best;
}

void WetnessAtPoints(const WetMap& map, const Mesh& planned, double t,
                     const Settings& s, std::vector<float>* out) {
  out->assign(planned.points.size(), 0.0f);
  WetnessAtPoints(map, planned, t, s, 0, planned.points.size(), out->data());
}

void WetnessAtPoints(const WetMap& map, const Mesh& planned, double t,
                     const Settings& s, std::size_t from, std::size_t to,
                     float* out) {
  to = std::min(to, planned.points.size());
  for (std::size_t i = from; i < to; ++i) {
    out[i] = 0.0f;
    Vec3 n{};
    if (i + 1 < planned.pointAt.size()) {
      for (int k = planned.pointAt[i]; k < planned.pointAt[i + 1]; ++k) {
        n = n + planned.normals[static_cast<std::size_t>(
                    planned.pointTris[static_cast<std::size_t>(k)])];
      }
    }
    const double len = Length(n);
    if (!(len > 0.0)) continue;
    out[i] = static_cast<float>(
        WetnessAt(map, planned.points[i], n * (1.0 / len), t, s));
  }
}

void BakeWetness(const WetMap& map, const Mesh& planned,
                 const std::vector<std::array<float, 6>>& uv, int w, int h,
                 double t, const Settings& s, std::vector<float>* out) {
  const std::size_t size = w > 0 && h > 0 ? static_cast<std::size_t>(w) * h : 0;
  out->assign(size, 0.0f);
  if (size == 0) return;
  std::vector<std::uint8_t> covered(size, 0);
  BakeWetnessRows(map, planned, uv, w, h, t, s, 0, h, out->data(),
                  covered.data());
  WetMargin(w, h, out->data(), covered.data());
}

void BakeWetnessRows(const WetMap& map, const Mesh& planned,
                     const std::vector<std::array<float, 6>>& uv, int w, int h,
                     double t, const Settings& s, int rowFrom, int rowTo,
                     float* out, std::uint8_t* covered) {
  rowFrom = std::max(rowFrom, 0);
  rowTo = std::min(rowTo, h);
  if (w <= 0 || rowFrom >= rowTo) return;
  const Asking a = AskingOf(map, s);
  // The stamps that can wet any part of one triangle, gathered once for all
  // of its texels: neighbouring texels ask about nearly the same water, and
  // asked one at a time a 1024 texture on the skull took 11.6 s.
  std::vector<int> near;
  for (std::size_t f = 0; f < planned.tris.size(); ++f) {
    // By the host's own face number: a face BuildMesh left out shifted every
    // triangle after it onto its neighbour's UVs (the audit of 2026-09-24).
    const std::size_t host = f < planned.hostFace.size()
                                 ? static_cast<std::size_t>(planned.hostFace[f])
                                 : f;
    if (host >= uv.size()) continue;
    const std::array<float, 6>& c = uv[host];
    // The triangle in texel units, where texel (x, y) has its centre at
    // (x + 0.5, y + 0.5).
    const double ax = c[0] * static_cast<float>(w), ay = c[1] * static_cast<float>(h);
    const double bx = c[2] * static_cast<float>(w), by = c[3] * static_cast<float>(h);
    const double cx = c[4] * static_cast<float>(w), cy = c[5] * static_cast<float>(h);
    const double area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
    if (!(std::fabs(area) > 0.0)) continue;
    const int x0 = std::max(0, ToInt(std::floor(std::min({ax, bx, cx}))));
    const int x1 = std::min(w - 1, ToInt(std::ceil(std::max({ax, bx, cx}))));
    const int y0 = std::max(rowFrom, ToInt(std::floor(std::min({ay, by, cy}))));
    const int y1 = std::min(rowTo - 1, ToInt(std::ceil(std::max({ay, by, cy}))));
    if (x0 > x1 || y0 > y1) continue;
    const std::array<int, 3>& v = planned.tris[f];
    const Vec3& pa = planned.points[static_cast<std::size_t>(v[0])];
    const Vec3& pb = planned.points[static_cast<std::size_t>(v[1])];
    const Vec3& pc = planned.points[static_cast<std::size_t>(v[2])];
    const Vec3& n = planned.normals[f];
    // Gathering looks in a box of cells as wide as the triangle, which grows
    // with the cube of it on the finest levels, while asking texel by texel
    // costs the same few cells each. A skull has two texels to a triangle
    // and a pipe sixteen, and each is cheaper one way than the other.
    const Vec3 mid = (pa + pb + pc) * (1.0 / 3.0);
    const double round =
        std::max({Length(pa - mid), Length(pb - mid), Length(pc - mid)});
    int inside = 0;
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double px = x + 0.5, py = y + 0.5;
        const double wa = ((bx - px) * (cy - py) - (cx - px) * (by - py)) / area;
        const double wb = ((cx - px) * (ay - py) - (ax - px) * (cy - py)) / area;
        inside += wa >= -1e-9 && wb >= -1e-9 && 1.0 - wa - wb >= -1e-9;
      }
    }
    if (inside == 0) continue;
    const bool texelByTexel =
        inside * CellsNear(map, 0.0) <= CellsNear(map, round);
    bool gathered = texelByTexel;
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double px = x + 0.5, py = y + 0.5;
        // Barycentric weights of the texel centre.
        const double wa = ((bx - px) * (cy - py) - (cx - px) * (by - py)) / area;
        const double wb = ((cx - px) * (ay - py) - (ax - px) * (cy - py)) / area;
        const double wc = 1.0 - wa - wb;
        const double eps = -1e-9;
        if (wa < eps || wb < eps || wc < eps) continue;
        if (!gathered) {
          gathered = true;
          near.clear();
          Near(map, mid, round, t - a.dry, [&](int i) {
            const WetMap::Stamp& st = map.stamps[static_cast<std::size_t>(i)];
            if (st.on <= t && Dot(st.n, n) >= kFacing &&
                Length(MidOf(st) - mid) < round + ExtentOf(st, a.reach)) {
              near.push_back(i);
            }
            return Go::On;
          });
        }
        const Vec3 p = pa * wa + pb * wb + pc * wc;
        double best = 0.0;
        if (texelByTexel) {
          best = WetnessAt(map, p, n, t, s);
        } else {
          for (int i : near) {
            best = std::max(best,
                            WetFrom(map, map.stamps[static_cast<std::size_t>(i)], p,
                                    t, a));
            if (best >= 1.0) break;
          }
        }
        const std::size_t k = static_cast<std::size_t>(y) * w + x;
        out[k] = static_cast<float>(best);
        covered[k] = 1;
      }
    }
  }
}

void WetMargin(int w, int h, float* out, std::uint8_t* covered) {
  if (w <= 0 || h <= 0) return;
  const std::size_t size = static_cast<std::size_t>(w) * h;
  std::vector<std::uint8_t> now(size);
  // Two texels of margin round every island, each from a covered neighbour.
  for (int pass = 0; pass < 2; ++pass) {
    std::copy(covered, covered + size, now.begin());
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const std::size_t k = static_cast<std::size_t>(y) * w + x;
        if (covered[k]) continue;
        // Straight neighbours before diagonal ones, so a straight edge of an
        // island is carried straight out.
        static const int kAround[8][2] = {{1, 0},  {-1, 0}, {0, 1},  {0, -1},
                                          {1, 1},  {-1, 1}, {1, -1}, {-1, -1}};
        for (int a8 = 0; a8 < 8 && !now[k]; ++a8) {
          const int nx = x + kAround[a8][0], ny = y + kAround[a8][1];
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          const std::size_t j = static_cast<std::size_t>(ny) * w + nx;
          if (!covered[j]) continue;
          out[k] = out[j];
          now[k] = 1;
        }
      }
    }
    std::copy(now.begin(), now.end(), covered);
  }
}

}  // namespace drippy
