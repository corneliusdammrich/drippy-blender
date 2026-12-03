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

// Touching bodies of water drawn as one. See drippy_join.h.
//
// A group of touching bodies is drawn again as the boundary of its union on
// a grid of spacing h fixed to the world, so a group that moves or grows does
// not move its grid under itself:
//
// 1. Every triangle of the group is laid onto the grid's lines along each of
//    the three axes: where a line pierces it, and whether the line enters or
//    leaves the water there. A point exactly on an edge two triangles share
//    is given to exactly one of them (the edge is tested the same way round
//    in both), so a line never counts one crossing twice or not at all.
// 2. Along each line, the crossings of all the group's bodies sorted, the
//    union is inside wherever any body is: its entries and exits are the
//    union's surface on that line.
// 3. Every corner of the grid inside the union is found from the lines along
//    z, and every edge from an inside corner to an outside one crosses the
//    surface, at the union's crossing on that edge's own line.
// 4. Each such edge is a quad between the four grid cells round it, and each
//    cell's point is the mean of the crossings on its edges (surface nets),
//    so the surface lies on the drawing's own surface wherever that is not
//    inside another body. It is closed by construction.
// 5. Where the cells' crossings come from two bodies, the crease is rounded
//    over the meniscus radius by a few rounds of smoothing that fade out with
//    the distance from it.
// 6. Adaptive: the surface thinned where it is flat, staying closed and
//    within a grid step of it.
#include "drippy_join.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace drippy {

namespace {

bool Joins(WaterKind k) {
  // Lying and running water. A pendant, a falling drop, mist, a splash and
  // a raindrop are left as they are.
  return k == WaterKind::Run || k == WaterKind::Drop || k == WaterKind::Running ||
         k == WaterKind::Bead;
}

int Find(std::vector<int>& up, int a) {
  while (up[static_cast<std::size_t>(a)] != a) {
    up[static_cast<std::size_t>(a)] =
        up[static_cast<std::size_t>(up[static_cast<std::size_t>(a)])];
    a = up[static_cast<std::size_t>(a)];
  }
  return a;
}

double Coord(const Vec3& p, int a) { return a == 0 ? p.x : a == 1 ? p.y : p.z; }

// The work of one group is split by fixed numbers, never by the threads, so
// the answer is the same on any number of them: triangles in chunks of
// kChunk, and crossings, lines and cells into kBuckets by a hash of their
// key, each bucket worked through in order.
constexpr std::size_t kBuckets = 256;
constexpr std::size_t kChunk = 4096;
// A group's grid coordinates, counted from its lowest corner, in 21 bits each:
// 600 m at the shipped drop size, and a group wider than that is left as the
// skin drew it.
constexpr long long kSpan = 1LL << 21;
constexpr std::uint64_t kField = static_cast<std::uint64_t>(kSpan - 1);
// A group with this many triangles is drawn on every thread; smaller ones run
// side by side, one thread each.
constexpr std::size_t kBigGroup = 20000;

std::uint64_t Mix(std::uint64_t k) {
  k ^= k >> 33;
  k *= 0xff51afd7ed558ccdULL;
  k ^= k >> 33;
  k *= 0xc4ceb9fe1a85ec53ULL;
  k ^= k >> 33;
  return k;
}

std::size_t BucketOf(std::uint64_t key) { return static_cast<std::size_t>(Mix(key) >> 56); }

std::uint64_t Pack(long long a, long long b, long long c) {
  return (static_cast<std::uint64_t>(a) << 42) | (static_cast<std::uint64_t>(b) << 21) |
         static_cast<std::uint64_t>(c);
}

long long Field(std::uint64_t key, int i) {
  return static_cast<long long>((key >> (42 - 21 * i)) & kField);
}

// Key to index, open addressing; a key is kept plus one, so 0 is empty.
class Table {
 public:
  void Reserve(std::size_t n) {
    std::size_t cap = 16;
    while (cap < 2 * n) cap *= 2;
    keys_.assign(cap, 0);
    values_.assign(cap, 0);
    mask_ = cap - 1;
  }
  void Put(std::uint64_t key, std::uint32_t value) {
    const std::uint64_t k = key + 1;
    for (std::size_t i = static_cast<std::size_t>(Mix(k)) & mask_;; i = (i + 1) & mask_) {
      if (keys_[i] == 0 || keys_[i] == k) {
        keys_[i] = k;
        values_[i] = value;
        return;
      }
    }
  }
  bool Get(std::uint64_t key, std::uint32_t* value) const {
    if (keys_.empty()) return false;
    const std::uint64_t k = key + 1;
    for (std::size_t i = static_cast<std::size_t>(Mix(k)) & mask_;; i = (i + 1) & mask_) {
      if (keys_[i] == k) {
        *value = values_[i];
        return true;
      }
      if (keys_[i] == 0) return false;
    }
  }

 private:
  std::vector<std::uint64_t> keys_;
  std::vector<std::uint32_t> values_;
  std::size_t mask_ = 0;
};

// body(i) for every i below n, on the threads where there are any; each i
// writes only what is its own.
void Each(const ForParts& threads, std::size_t n, std::size_t part,
          const std::function<void(std::size_t)>& body) {
  InParts(threads, n, part, [&](std::size_t a, std::size_t b) {
    for (std::size_t i = a; i < b; ++i) body(i);
  });
}

// Where a line pierces a triangle.
struct Cross {
  std::uint64_t line;
  double t;       // along the line's axis
  int tri;        // in the Surface
  int body;
  int dir;        // +1 the line enters the water here, -1 it leaves
};

// The union's surface on one line: where it enters and leaves, with the
// triangle each crossing is on.
struct Span {
  double t0, t1;
  int tri0, tri1;
};

// The lines of one axis whose key falls in one bucket.
struct Lines {
  Table at;                          // key to its place in `key`
  std::vector<std::uint64_t> key;
  std::vector<std::uint32_t> first, count;   // its spans
  std::vector<Span> spans;
};

// The sum of squared distances to a set of planes, as a symmetric 4x4:
// xx xy xz xd yy yz yd zz zd dd.
struct Quadric {
  double a[10] = {};
  void AddPlane(const Vec3& n, double d) {
    a[0] += n.x * n.x; a[1] += n.x * n.y; a[2] += n.x * n.z; a[3] += n.x * d;
    a[4] += n.y * n.y; a[5] += n.y * n.z; a[6] += n.y * d;
    a[7] += n.z * n.z; a[8] += n.z * d;
    a[9] += d * d;
  }
  void Add(const Quadric& o) {
    for (int i = 0; i < 10; ++i) a[i] += o.a[i];
  }
  double At(const Vec3& p) const {
    return a[0] * p.x * p.x + 2.0 * a[1] * p.x * p.y + 2.0 * a[2] * p.x * p.z + 2.0 * a[3] * p.x +
           a[4] * p.y * p.y + 2.0 * a[5] * p.y * p.z + 2.0 * a[6] * p.y +
           a[7] * p.z * p.z + 2.0 * a[8] * p.z + a[9];
  }
};

// Which triangles each point is in, in the order of the triangles: counted
// and filled on the threads in any order, then each point's list sorted.
struct Fan {
  std::vector<std::uint32_t> start;   // per point, and one past the last
  std::vector<int> tris;
  void Build(std::size_t nv, const std::vector<std::array<int, 3>>& f, const ForParts& threads) {
    std::unique_ptr<std::atomic<std::uint32_t>[]> at(new std::atomic<std::uint32_t>[nv]);
    Each(threads, nv, kChunk, [&](std::size_t v) { at[v].store(0, std::memory_order_relaxed); });
    Each(threads, f.size(), kChunk, [&](std::size_t t) {
      for (int v : f[t]) at[static_cast<std::size_t>(v)].fetch_add(1, std::memory_order_relaxed);
    });
    start.assign(nv + 1, 0);
    for (std::size_t v = 0; v < nv; ++v) start[v + 1] = start[v] + at[v].load(std::memory_order_relaxed);
    tris.resize(start[nv]);
    Each(threads, nv, kChunk, [&](std::size_t v) { at[v].store(start[v], std::memory_order_relaxed); });
    Each(threads, f.size(), kChunk, [&](std::size_t t) {
      for (int v : f[t])
        tris[at[static_cast<std::size_t>(v)].fetch_add(1, std::memory_order_relaxed)] = static_cast<int>(t);
    });
    Each(threads, nv, kChunk, [&](std::size_t v) {
      std::sort(tris.begin() + start[v], tris.begin() + start[v + 1]);
    });
  }
};

// Tiles of the grid for thinning side by side: `T` cells a side, the second
// set shifted by half a tile so that what lay on an edge of the first lies
// inside one of the second. Each holds its points in their order.
const long long kTile = 32;
struct Tiles {
  std::vector<std::uint32_t> of;      // per point
  std::vector<std::uint32_t> start;   // per tile, and one past the last
  std::vector<int> points;
  void Build(const std::vector<std::uint64_t>& cell, long long shift) {
    const std::size_t nv = cell.size();
    // Numbered in the order of their first point.
    Table index;
    index.Reserve(nv);
    of.resize(nv);
    std::uint32_t n = 0;
    for (std::size_t v = 0; v < nv; ++v) {
      const std::uint64_t key = Pack((Field(cell[v], 0) + shift) / kTile, (Field(cell[v], 1) + shift) / kTile,
                                     (Field(cell[v], 2) + shift) / kTile);
      std::uint32_t i = 0;
      if (!index.Get(key, &i)) index.Put(key, i = n++);
      of[v] = i;
    }
    start.assign(static_cast<std::size_t>(n) + 1, 0);
    for (std::uint32_t t : of) ++start[static_cast<std::size_t>(t) + 1];
    for (std::size_t t = 0; t < n; ++t) start[t + 1] += start[t];
    points.resize(nv);
    std::vector<std::uint32_t> at(start.begin(), start.end() - 1);
    for (std::size_t v = 0; v < nv; ++v) points[at[of[v]]++] = static_cast<int>(v);
  }
};

// Adaptive: the group's surface thinned where it is flat. A point is folded
// into a neighbour (it goes, the neighbour stays where it is, so every point
// left is one the grid put on the water) wherever no triangle that merged
// into it moves further than `tol` off its own plane (Garland and Heckbert's
// quadrics) and every point it stands for stays within `tol` of the new
// surface. Three sweeps, each allowing more, each point into its cheapest
// neighbour. A point is never folded where that would tear the surface, open
// it, turn a triangle over, or make a sliver or an edge longer than
// `longest`, and a point on an edge that is not between exactly two
// triangles stays, so the surface is as closed as the grid made it.
//
// Side by side in tiles of the grid, each sweep twice, the second time on
// tiles shifted by half: a fold is made only where the point, its neighbour
// and every point either touches lie in one tile, so no two tiles ever touch
// the same triangle or point, and each tile goes through its points in their
// order. The same on any number of threads.
void Thin(const std::vector<Vec3>& pos, std::vector<std::array<int, 3>>* tris, const Fan& fan,
          const std::vector<std::uint64_t>& cell, double tol, double longest, const ForParts& threads) {
  std::vector<std::array<int, 3>>& f = *tris;
  const std::size_t nv = pos.size(), nf = f.size();
  // Each triangle's plane, then each point's quadric from its triangles in
  // their order.
  std::vector<Vec3> normal(nf);
  std::vector<double> offset(nf);
  std::vector<std::uint8_t> flat(nf, 0);
  Each(threads, nf, kChunk, [&](std::size_t t) {
    const Vec3 p0 = pos[static_cast<std::size_t>(f[t][0])];
    const Vec3 n = drippy::Cross(pos[static_cast<std::size_t>(f[t][1])] - p0, pos[static_cast<std::size_t>(f[t][2])] - p0);
    const double len = Length(n);
    if (len > 0.0) {
      normal[t] = n * (1.0 / len);
      offset[t] = -Dot(normal[t], p0);
      flat[t] = 1;
    }
  });
  std::vector<Quadric> q(nv);
  std::vector<std::uint8_t> frozen(nv, 0);
  InParts(threads, nv, kChunk, [&](std::size_t from, std::size_t to) {
    std::vector<std::pair<int, int>> seen;
    for (std::size_t v = from; v < to; ++v) {
      seen.clear();
      for (std::uint32_t i = fan.start[v]; i < fan.start[v + 1]; ++i) {
        const std::size_t t = static_cast<std::size_t>(fan.tris[i]);
        if (flat[t]) q[v].AddPlane(normal[t], offset[t]);
        for (int w : f[t]) {
          if (static_cast<std::size_t>(w) == v) continue;
          auto it = std::find_if(seen.begin(), seen.end(),
                                 [&](const std::pair<int, int>& e) { return e.first == w; });
          if (it == seen.end()) seen.emplace_back(w, 1);
          else ++it->second;
        }
      }
      // A point on an edge that is not between exactly two triangles.
      for (const auto& e : seen)
        if (e.second != 2) frozen[v] = 1;
    }
  });
  std::vector<std::uint8_t> faceAlive(nf, 1), alive(nv, 1);
  // What a fold adds to a point: the triangles it took over, and the points
  // it now stands for besides itself. Empty for most points.
  std::vector<std::vector<int>> extraTris(nv), carries(nv);
  auto has = [](const std::array<int, 3>& t, int v) { return t[0] == v || t[1] == v || t[2] == v; };
  auto eachTri = [&](int v, const auto& fn) {
    const std::size_t vi = static_cast<std::size_t>(v);
    for (std::uint32_t i = fan.start[vi]; i < fan.start[vi + 1]; ++i)
      if (faceAlive[static_cast<std::size_t>(fan.tris[i])]) fn(fan.tris[i]);
    for (int t : extraTris[vi])
      if (faceAlive[static_cast<std::size_t>(t)]) fn(t);
  };
  // How round a triangle is: 1 for one with equal sides, 0 for a sliver.
  auto round = [](const Vec3& a, const Vec3& b, const Vec3& c) {
    const double s = Dot(b - a, b - a) + Dot(c - b, c - b) + Dot(a - c, a - c);
    return s > 0.0 ? 2.0 * 1.7320508075688772 * Length(drippy::Cross(b - a, c - a)) / s : 0.0;
  };

  Tiles tiles[2];
  tiles[0].Build(cell, 0);
  tiles[1].Build(cell, kTile / 2);
  for (double share : {0.25, 0.5, 1.0}) {
    const double limit = share * share * tol * tol;
    for (const Tiles& tiling : tiles) {
      const std::size_t count = tiling.start.size() - 1;
      Each(threads, count, 1, [&](std::size_t tile) {
        std::vector<int> rFrom, rTo, rOpp;
        std::vector<std::pair<double, int>> cand;
        std::vector<double> near;
        auto ring = [&](int v, std::vector<int>* out) {
          out->clear();
          eachTri(v, [&](int t) {
            for (int w : f[static_cast<std::size_t>(t)])
              if (w != v && std::find(out->begin(), out->end(), w) == out->end()) out->push_back(w);
          });
        };
        auto inTile = [&](const std::vector<int>& r) {
          for (int w : r)
            if (tiling.of[static_cast<std::size_t>(w)] != tile) return false;
          return true;
        };
        // `from` into `to`, where that keeps the surface whole; rFrom holds
        // `from`'s neighbours.
        auto fold = [&](int from, int to) {
          const std::size_t fi = static_cast<std::size_t>(from), ti = static_cast<std::size_t>(to);
          // The edge between exactly two triangles, and the two points
          // across it the only neighbours the two ends share, or the fold
          // would tear.
          int opp[2] = {-1, -1}, shared = 0;
          eachTri(from, [&](int t) {
            const auto& tf = f[static_cast<std::size_t>(t)];
            if (!has(tf, to)) return;
            if (shared < 2)
              for (int w : tf)
                if (w != from && w != to) opp[shared] = w;
            ++shared;
          });
          if (shared != 2) return false;
          ring(to, &rTo);
          if (!inTile(rTo)) return false;
          int common = 0;
          for (int w : rFrom) common += std::find(rTo.begin(), rTo.end(), w) != rTo.end() ? 1 : 0;
          if (common != 2) return false;
          // Never down to a point with three neighbours across the edge,
          // which is where a closed piece folds flat into two triangles
          // back to back.
          for (int o : opp) {
            ring(o, &rOpp);
            if (rOpp.size() <= 3) return false;
          }
          // Every point it stands for stays on the surface: the planes alone
          // let a small body shrink fold by fold, 0.44 mm on the test wall.
          near.assign(1 + carries[fi].size(), std::numeric_limits<double>::infinity());
          bool ok = true;
          eachTri(from, [&](int t) {
            if (!ok) return;
            const auto& tf = f[static_cast<std::size_t>(t)];
            if (has(tf, to)) return;
            Vec3 was[3], now[3];
            for (int k = 0; k < 3; ++k) {
              const int w = tf[static_cast<std::size_t>(k)];
              was[k] = pos[static_cast<std::size_t>(w)];
              now[k] = w == from ? pos[ti] : was[k];
              if (w != from && Length(pos[ti] - was[k]) > longest) ok = false;
            }
            const Vec3 n0 = drippy::Cross(was[1] - was[0], was[2] - was[0]);
            const Vec3 n1 = drippy::Cross(now[1] - now[0], now[2] - now[0]);
            if (Dot(n0, n1) <= 0.7 * Length(n0) * Length(n1)) ok = false;
            const double r1 = round(now[0], now[1], now[2]);
            if (r1 < 0.2 && r1 < round(was[0], was[1], was[2])) ok = false;
            for (std::size_t i = 0; i < near.size() && ok; ++i) {
              if (near[i] <= tol) continue;
              const Vec3& p = pos[i == 0 ? fi : static_cast<std::size_t>(carries[fi][i - 1])];
              near[i] = std::min(near[i], Length(ClosestOnTri(p, now[0], now[1], now[2]) - p));
            }
          });
          if (!ok) return false;
          for (double d : near)
            if (d > tol) return false;
          eachTri(from, [&](int t) {
            auto& tf = f[static_cast<std::size_t>(t)];
            if (has(tf, to)) {
              faceAlive[static_cast<std::size_t>(t)] = 0;
              return;
            }
            for (int& w : tf)
              if (w == from) w = to;
            extraTris[ti].push_back(t);
          });
          auto& own = extraTris[ti];
          own.erase(std::remove_if(own.begin(), own.end(),
                                   [&](int t) { return !faceAlive[static_cast<std::size_t>(t)]; }),
                    own.end());
          alive[fi] = 0;
          q[ti].Add(q[fi]);
          carries[ti].push_back(from);
          carries[ti].insert(carries[ti].end(), carries[fi].begin(), carries[fi].end());
          std::vector<int>().swap(carries[fi]);
          std::vector<int>().swap(extraTris[fi]);
          return true;
        };
        for (std::uint32_t i = tiling.start[tile]; i < tiling.start[tile + 1]; ++i) {
          const int v = tiling.points[i];
          const std::size_t vi = static_cast<std::size_t>(v);
          if (!alive[vi] || frozen[vi]) continue;
          ring(v, &rFrom);
          if (!inTile(rFrom)) continue;
          cand.clear();
          for (int w : rFrom) {
            if (frozen[static_cast<std::size_t>(w)]) continue;
            Quadric sum = q[vi];
            sum.Add(q[static_cast<std::size_t>(w)]);
            const double err = std::max(0.0, sum.At(pos[static_cast<std::size_t>(w)]));
            if (err <= limit) cand.emplace_back(err, w);
          }
          std::sort(cand.begin(), cand.end());
          for (const auto& c : cand)
            if (fold(v, c.second)) break;
        }
      });
    }
  }
  std::size_t kept = 0;
  for (std::size_t t = 0; t < nf; ++t)
    if (faceAlive[t]) f[kept++] = f[t];
  f.resize(kept);
}

// Adaptive at its full amount: how far off the grid's surface a thinned one
// may lie, and how long its edges may grow, in steps of the grid. On the
// user's tilting disc (issue2.c4d, frame 190) the full amount drew 7.9
// million joined triangles as 1.0 million, half of it 1.5 million; on the
// disc standing still, at most 0.11 and 0.05 mm off.
const double kThinTolerance = 1.0;
const double kThinReach = 15.0;

// One group's work, apart, so groups run side by side.
struct Work {
  Surface dst;
  bool drawn = false;   // false for a group too wide for the grid, left as it was
};

class Joiner {
 public:
  Joiner(Surface* out, const Settings& s, const ForParts& threads)
      : out_(out), threads_(threads), k_(s.joinWater), adapt_(s.adaptive) {
    // The grid: a fifth of a drop's radius, 0.3 mm at the shipped Drop
    // size, over Join resolution; it goes with Scale as the drops do. A
    // tenth of a millimetre drew the user's head scene in 25 million
    // triangles against 1.7 without.
    h_ = std::max(s.radiusMean / 5.0 / (s.joinDetail > 0.0 ? s.joinDetail : 1.0), 1e-6);
  }

  void Run();

 private:
  void Pieces();
  std::vector<std::vector<int>> Groups();
  void Draw(const std::vector<int>& bodies, Work* work, const ForParts& threads) const;

  Surface* out_;
  const ForParts& threads_;
  double k_, adapt_, h_;
  std::vector<int> piece_;                // per triangle, -1 where it does not join
  std::vector<std::vector<int>> trisOf_;  // per piece, its triangles
};

void Joiner::Pieces() {
  const std::size_t nt = out_->tris.size();
  std::vector<int> up(out_->points.size());
  for (std::size_t p = 0; p < up.size(); ++p) up[p] = static_cast<int>(p);
  for (std::size_t t = 0; t < nt; ++t) {
    if (!Joins(out_->kind[t])) continue;
    const auto& f = out_->tris[t];
    const int a = Find(up, f[0]);
    up[static_cast<std::size_t>(Find(up, f[1]))] = a;
    up[static_cast<std::size_t>(Find(up, f[2]))] = a;
  }
  // Pieces numbered in the order their first triangle comes.
  std::unordered_map<int, int> index;
  piece_.assign(nt, -1);
  for (std::size_t t = 0; t < nt; ++t) {
    if (!Joins(out_->kind[t])) continue;
    const int root = Find(up, out_->tris[t][0]);
    auto it = index.find(root);
    if (it == index.end()) {
      it = index.emplace(root, static_cast<int>(trisOf_.size())).first;
      trisOf_.emplace_back();
    }
    piece_[t] = it->second;
    trisOf_[static_cast<std::size_t>(it->second)].push_back(static_cast<int>(t));
  }
}

// Whether a segment from p to q passes through the triangle abc.
bool SegmentCrosses(const Vec3& p, const Vec3& q, const Vec3& a, const Vec3& b, const Vec3& c) {
  const Vec3 d = q - p, e1 = b - a, e2 = c - a;
  const Vec3 n = drippy::Cross(d, e2);
  const double det = Dot(e1, n);
  if (det == 0.0) return false;
  const double inv = 1.0 / det;
  const Vec3 s = p - a;
  const double u = Dot(s, n) * inv;
  if (u < 0.0 || u > 1.0) return false;
  const Vec3 m = drippy::Cross(s, e1);
  const double v = Dot(d, m) * inv;
  if (v < 0.0 || u + v > 1.0) return false;
  const double w = Dot(e2, m) * inv;
  return w >= 0.0 && w <= 1.0;
}

// Whether two triangles come within `reach` of each other: a corner of one
// that near the other, or an edge of one through the other, which is every
// way two triangles can cross. Two edges passing within reach of each other
// with every corner further off are not counted; on triangles a fraction of
// the reach across, a corner is near then too.
bool TrianglesMeet(const std::array<Vec3, 3>& a, const std::array<Vec3, 3>& b, double reach) {
  // Their boxes first, grown by the reach: most pairs asked are further.
  for (int axis = 0; axis < 3; ++axis) {
    const auto at = [axis](const Vec3& v) { return axis == 0 ? v.x : axis == 1 ? v.y : v.z; };
    const double alo = std::min({at(a[0]), at(a[1]), at(a[2])}), ahi = std::max({at(a[0]), at(a[1]), at(a[2])});
    const double blo = std::min({at(b[0]), at(b[1]), at(b[2])}), bhi = std::max({at(b[0]), at(b[1]), at(b[2])});
    if (alo > bhi + reach || blo > ahi + reach) return false;
  }
  const double r2 = reach * reach;
  for (std::size_t k = 0; k < 3; ++k) {
    const Vec3 da = a[k] - ClosestOnTri(a[k], b[0], b[1], b[2]);
    if (Dot(da, da) <= r2) return true;
    const Vec3 db = b[k] - ClosestOnTri(b[k], a[0], a[1], a[2]);
    if (Dot(db, db) <= r2) return true;
  }
  for (std::size_t k = 0; k < 3; ++k) {
    const std::size_t j = (k + 1) % 3;
    if (SegmentCrosses(a[k], a[j], b[0], b[1], b[2])) return true;
    if (SegmentCrosses(b[k], b[j], a[0], a[1], a[2])) return true;
  }
  return false;
}

// Bodies that touch: two that overlap, or whose surfaces come within one step
// of the grid of each other, measured on their triangles. Grouped, each group
// in the order of its first body; a body touching nothing is in no group.
//
// How far apart two bodies are decides it, never where the grid lies: until
// 2026-11-18 two bodies touched when the middles of two of their triangles
// fell into one cell of twice the grid, so two streaks a fraction of a
// millimetre apart on a moving face were joined in one frame and not the
// next, the thin one drawn again on the grid with fewer triangles and less
// water for that frame (TestJoiningDoesNotDependOnWhereTheGridLies). Cells
// still find which triangles are near enough to ask: each triangle goes into
// every cell its box reaches, grown by half the reach, so two triangles
// within reach always share one, and only the triangles of bodies whose
// boxes come that near are put in at all. The cells are filled a chunk of
// triangles at a time and asked a bucket of cells at a time, and a group is
// the same whichever order its pairs are joined in, its root always its
// lowest body.
//
// A body lying wholly inside another, further from its surface than the
// reach, is not found; it was not before either.
std::vector<std::vector<int>> Joiner::Groups() {
  const double reach = h_;
  const double c = 4.0 * h_;
  const std::size_t np = trisOf_.size(), nt = piece_.size();
  const Surface& s = *out_;
  auto corners = [&](int t) {
    const auto& f = s.tris[static_cast<std::size_t>(t)];
    return std::array<Vec3, 3>{s.points[static_cast<std::size_t>(f[0])], s.points[static_cast<std::size_t>(f[1])],
                               s.points[static_cast<std::size_t>(f[2])]};
  };
  struct Box {
    Vec3 lo{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity()};
    Vec3 hi{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity()};
    void Add(const Vec3& p) {
      lo = Vec3{std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
      hi = Vec3{std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    void Grow(double by) {
      lo = lo - Vec3{by, by, by};
      hi = hi + Vec3{by, by, by};
    }
    bool Meets(const Box& o) const {
      return lo.x <= o.hi.x && o.lo.x <= hi.x && lo.y <= o.hi.y && o.lo.y <= hi.y && lo.z <= o.hi.z &&
             o.lo.z <= hi.z;
    }
  };
  // Each body's box, grown by half the reach, and the bodies whose boxes it
  // meets, swept along x.
  std::vector<Box> boxes(np);
  Each(threads_, np, 16, [&](std::size_t p) {
    for (int t : trisOf_[p])
      for (const Vec3& q : corners(t)) boxes[p].Add(q);
    boxes[p].Grow(reach / 2.0);
  });
  std::vector<int> byX(np);
  for (std::size_t p = 0; p < np; ++p) byX[p] = static_cast<int>(p);
  std::sort(byX.begin(), byX.end(), [&](int a, int b) {
    const double ax = boxes[static_cast<std::size_t>(a)].lo.x, bx = boxes[static_cast<std::size_t>(b)].lo.x;
    return ax != bx ? ax < bx : a < b;
  });
  std::vector<std::vector<int>> near(np);
  for (std::size_t i = 0; i < np; ++i) {
    const std::size_t pa = static_cast<std::size_t>(byX[i]);
    for (std::size_t j = i + 1; j < np; ++j) {
      const std::size_t pb = static_cast<std::size_t>(byX[j]);
      if (boxes[pb].lo.x > boxes[pa].hi.x) break;
      if (!boxes[pa].Meets(boxes[pb])) continue;
      near[pa].push_back(static_cast<int>(pb));
      near[pb].push_back(static_cast<int>(pa));
    }
  }
  // A cell by its three coordinates in 21 bits each: cells 2^21 apart share
  // a key, which only asks a few more triangles.
  struct Hit {
    std::uint64_t cell;
    int piece, tri;
    bool operator<(const Hit& o) const {
      if (cell != o.cell) return cell < o.cell;
      return piece != o.piece ? piece < o.piece : tri < o.tri;
    }
    bool SameCell(const Hit& o) const { return cell == o.cell; }
  };
  auto bucketOf = [](const Hit& hit) { return BucketOf(hit.cell); };
  const std::size_t chunks = (nt + kChunk - 1) / kChunk;
  std::vector<std::vector<Hit>> found(chunks);
  Each(threads_, chunks, 1, [&](std::size_t ch) {
    for (std::size_t t = ch * kChunk; t < std::min(nt, (ch + 1) * kChunk); ++t) {
      const int p = piece_[t];
      if (p < 0) continue;
      const std::vector<int>& others = near[static_cast<std::size_t>(p)];
      if (others.empty()) continue;
      Box box;
      for (const Vec3& q : corners(static_cast<int>(t))) box.Add(q);
      box.Grow(reach / 2.0);
      bool asked = false;
      for (int o : others) asked = asked || box.Meets(boxes[static_cast<std::size_t>(o)]);
      if (!asked) continue;
      const auto cell = [&](double v) { return static_cast<long long>(std::floor(v / c)); };
      for (long long x = cell(box.lo.x); x <= cell(box.hi.x); ++x)
        for (long long y = cell(box.lo.y); y <= cell(box.hi.y); ++y)
          for (long long z = cell(box.lo.z); z <= cell(box.hi.z); ++z)
            found[ch].push_back(Hit{Pack(x & static_cast<long long>(kField), y & static_cast<long long>(kField),
                                         z & static_cast<long long>(kField)),
                                    p, static_cast<int>(t)});
    }
  });
  // Into buckets, every chunk writing its own stretch of each bucket, in the
  // order of the chunks: the same on any threads.
  std::vector<std::size_t> counts(chunks * kBuckets, 0);
  Each(threads_, chunks, 1, [&](std::size_t ch) {
    for (const Hit& hit : found[ch]) ++counts[ch * kBuckets + bucketOf(hit)];
  });
  std::vector<std::size_t> at(kBuckets + 1, 0);
  std::vector<std::size_t> put(chunks * kBuckets, 0);
  {
    std::size_t sum = 0;
    for (std::size_t k = 0; k < kBuckets; ++k) {
      at[k] = sum;
      for (std::size_t ch = 0; ch < chunks; ++ch) {
        put[ch * kBuckets + k] = sum;
        sum += counts[ch * kBuckets + k];
      }
    }
    at[kBuckets] = sum;
  }
  std::vector<Hit> hits(at[kBuckets]);
  Each(threads_, chunks, 1, [&](std::size_t ch) {
    for (const Hit& hit : found[ch]) hits[put[ch * kBuckets + bucketOf(hit)]++] = hit;
    std::vector<Hit>().swap(found[ch]);
  });
  // In each cell, every two bodies in it asked whether any of their
  // triangles there meet, until one pair does, anywhere: a pair found to meet
  // is asked no more, in this bucket or another. Which bucket finds a pair
  // first goes with the threads, but every pair that meets is found by one,
  // so the groups are the same on any number of them. Asked again in every
  // bucket it reached, one pair of streaks lying along each other was asked
  // in hundreds of cells (2.5 million meetings found on issue2.c4d at frame
  // 190 for 1244 bodies).
  constexpr std::size_t kShards = 64;
  std::array<std::mutex, kShards> shardLock;
  std::array<std::unordered_set<std::uint64_t>, kShards> metAnywhere;
  auto pairKey = [](const std::pair<int, int>& pr) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(pr.first)) << 32) |
           static_cast<std::uint32_t>(pr.second);
  };
  auto hasMet = [&](std::uint64_t key) {
    const std::size_t sh = static_cast<std::size_t>(Mix(key) % kShards);
    std::lock_guard<std::mutex> lock(shardLock[sh]);
    return metAnywhere[sh].count(key) != 0;
  };
  auto markMet = [&](std::uint64_t key) {
    const std::size_t sh = static_cast<std::size_t>(Mix(key) % kShards);
    std::lock_guard<std::mutex> lock(shardLock[sh]);
    return metAnywhere[sh].insert(key).second;
  };
  std::vector<std::vector<std::pair<int, int>>> pairs(kBuckets);
  Each(threads_, kBuckets, 1, [&](std::size_t k) {
    const auto first = hits.begin() + static_cast<std::ptrdiff_t>(at[k]);
    const auto last = hits.begin() + static_cast<std::ptrdiff_t>(at[k + 1]);
    std::sort(first, last);
    std::set<std::pair<int, int>> met;
    std::vector<std::vector<Hit>::iterator> runs;
    for (auto i = first; i != last;) {
      auto j = i + 1;
      while (j != last && j->SameCell(*i)) ++j;
      // The bodies of this cell, each a run of its triangles.
      runs.clear();
      for (auto r = i; r != j; ++r)
        if (r == i || r->piece != (r - 1)->piece) runs.push_back(r);
      runs.push_back(j);
      for (std::size_t a = 0; a + 1 < runs.size(); ++a)
        for (std::size_t b = a + 1; b + 1 < runs.size(); ++b) {
          const std::pair<int, int> key{runs[a]->piece, runs[b]->piece};
          if (met.count(key) || hasMet(pairKey(key))) continue;
          bool meet = false;
          for (auto ta = runs[a]; ta != runs[a + 1] && !meet; ++ta) {
            const std::array<Vec3, 3> ca = corners(ta->tri);
            for (auto tb = runs[b]; tb != runs[b + 1] && !meet; ++tb) meet = TrianglesMeet(ca, corners(tb->tri), reach);
          }
          if (meet) {
            met.insert(key);
            if (markMet(pairKey(key))) pairs[k].push_back(key);
          }
        }
      i = j;
    }
  });
  std::vector<int> up(np);
  for (std::size_t i = 0; i < up.size(); ++i) up[i] = static_cast<int>(i);
  std::vector<std::uint8_t> touches(np, 0);
  for (const auto& ps : pairs)
    for (const auto& pr : ps) {
      const int a = Find(up, pr.first), b = Find(up, pr.second);
      up[static_cast<std::size_t>(std::max(a, b))] = std::min(a, b);
      touches[static_cast<std::size_t>(pr.first)] = 1;
      touches[static_cast<std::size_t>(pr.second)] = 1;
    }
  std::map<int, std::vector<int>> by;
  for (std::size_t p = 0; p < up.size(); ++p) {
    if (touches[p]) by[Find(up, static_cast<int>(p))].push_back(static_cast<int>(p));
  }
  std::vector<std::vector<int>> out;
  for (auto& kv : by) out.push_back(std::move(kv.second));
  return out;
}

void Joiner::Draw(const std::vector<int>& bodies, Work* work, const ForParts& threads) const {
  const Surface& s = *out_;
  const double h = h_;
  auto P = [&](int v) -> const Vec3& { return s.points[static_cast<std::size_t>(v)]; };

  // The group's triangles, and its corner of the grid, which coordinates
  // are counted from.
  std::vector<int> gt, gb;
  for (int b : bodies)
    for (int t : trisOf_[static_cast<std::size_t>(b)]) {
      gt.push_back(t);
      gb.push_back(b);
    }
  double lo[3] = {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
                  std::numeric_limits<double>::infinity()};
  double hi[3] = {-lo[0], -lo[1], -lo[2]};
  for (int t : gt)
    for (int v : s.tris[static_cast<std::size_t>(t)])
      for (int a = 0; a < 3; ++a) {
        lo[a] = std::min(lo[a], Coord(P(v), a));
        hi[a] = std::max(hi[a], Coord(P(v), a));
      }
  long long base[3];
  for (int a = 0; a < 3; ++a) {
    if (!std::isfinite(lo[a]) || !std::isfinite(hi[a])) return;
    base[a] = static_cast<long long>(std::floor(lo[a] / h)) - 2;
    if (static_cast<long long>(std::ceil(hi[a] / h)) + 2 - base[a] >= kSpan) return;
  }
  // 1. The group's triangles on the grid's lines along each axis, a chunk of
  // triangles at a time. Along axis a the other two, u and v, are taken in
  // the cyclic order, so u x v is a and a triangle's winding in (u, v) is the
  // sign of its normal on a.
  const std::size_t nt = gt.size(), chunks = (nt + kChunk - 1) / kChunk;
  std::vector<std::array<std::vector<Cross>, 3>> found(chunks);
  Each(threads, chunks, 1, [&](std::size_t c) {
    for (std::size_t g = c * kChunk; g < std::min(nt, (c + 1) * kChunk); ++g) {
      const int t = gt[g], b = gb[g];
      const std::array<int, 3> id = s.tris[static_cast<std::size_t>(t)];
      for (int a = 0; a < 3; ++a) {
        const int ua = (a + 1) % 3, va = (a + 2) % 3;
        double pu[3], pv[3], pa[3];
        for (int e = 0; e < 3; ++e) {
          const Vec3& p = P(id[static_cast<std::size_t>(e)]);
          pu[e] = Coord(p, ua);
          pv[e] = Coord(p, va);
          pa[e] = Coord(p, a);
        }
        // An edge tested the same way round in both triangles that share
        // it: from its lower point to its higher, then turned.
        auto edge = [&](int e0, int e1, double qu, double qv) {
          const int i0 = id[static_cast<std::size_t>(e0)], i1 = id[static_cast<std::size_t>(e1)];
          if (i0 < i1) return (pu[e1] - pu[e0]) * (qv - pv[e0]) - (pv[e1] - pv[e0]) * (qu - pu[e0]);
          return -((pu[e0] - pu[e1]) * (qv - pv[e1]) - (pv[e0] - pv[e1]) * (qu - pu[e1]));
        };
        const double area = edge(0, 1, pu[2], pv[2]);
        if (area == 0.0) continue;   // edge on to this axis
        // Taken the positive way round in (u, v); a triangle facing +a is
        // where a line along a leaves the water.
        const double sign = area > 0.0 ? 1.0 : -1.0;
        const int dir = area > 0.0 ? -1 : 1;
        const double umin = std::min({pu[0], pu[1], pu[2]}), umax = std::max({pu[0], pu[1], pu[2]});
        const double vmin = std::min({pv[0], pv[1], pv[2]}), vmax = std::max({pv[0], pv[1], pv[2]});
        const long long i0 = static_cast<long long>(std::ceil(umin / h)), i1 = static_cast<long long>(std::floor(umax / h));
        const long long j0 = static_cast<long long>(std::ceil(vmin / h)), j1 = static_cast<long long>(std::floor(vmax / h));
        // On an edge: the triangle that has it from its lower point to its
        // higher, taken the positive way round, takes the point.
        auto in = [&](double w, int e0, int e1) {
          if (w > 0.0) return true;
          if (w < 0.0) return false;
          const int x0 = id[static_cast<std::size_t>(sign > 0.0 ? e0 : e1)];
          const int x1 = id[static_cast<std::size_t>(sign > 0.0 ? e1 : e0)];
          return x0 < x1;
        };
        for (long long i = i0; i <= i1; ++i) {
          const double qu = static_cast<double>(i) * h;
          for (long long j = j0; j <= j1; ++j) {
            const double qv = static_cast<double>(j) * h;
            const double w0 = sign * edge(1, 2, qu, qv), w1 = sign * edge(2, 0, qu, qv),
                         w2 = sign * edge(0, 1, qu, qv);
            if (!in(w0, 1, 2) || !in(w1, 2, 0) || !in(w2, 0, 1)) continue;
            const double sum = w0 + w1 + w2;
            if (!(sum > 0.0)) continue;
            const double where = (w0 * pa[0] + w1 * pa[1] + w2 * pa[2]) / sum;
            found[c][static_cast<std::size_t>(a)].push_back(
                Cross{Pack(0, i - base[ua], j - base[va]), where, t, b, dir});
          }
        }
      }
    }
  });
  // Into buckets by line, in the order of the chunks.
  std::array<std::vector<Cross>, 3> cross;
  std::array<std::vector<std::size_t>, 3> bucketAt;
  Each(threads, 3, 1, [&](std::size_t a) {
    std::vector<std::size_t>& at = bucketAt[a];
    at.assign(kBuckets + 1, 0);
    for (const auto& c : found)
      for (const Cross& x : c[a]) ++at[BucketOf(x.line) + 1];
    for (std::size_t k = 0; k < kBuckets; ++k) at[k + 1] += at[k];
    std::vector<Cross>& xs = cross[a];
    xs.resize(at[kBuckets]);
    std::vector<std::size_t> put(at.begin(), at.end() - 1);
    for (auto& c : found) {
      for (const Cross& x : c[a]) xs[put[BucketOf(x.line)]++] = x;
      std::vector<Cross>().swap(c[a]);
    }
  });
  // 2. The union along each line, a bucket of lines at a time: where it
  // enters and leaves.
  std::array<std::vector<Lines>, 3> lines;
  for (auto& l : lines) l.resize(kBuckets);
  Each(threads, 3 * kBuckets, 1, [&](std::size_t i) {
    const std::size_t a = i / kBuckets, k = i % kBuckets;
    std::vector<Cross>& xs = cross[a];
    const auto first = xs.begin() + static_cast<std::ptrdiff_t>(bucketAt[a][k]);
    const auto last = xs.begin() + static_cast<std::ptrdiff_t>(bucketAt[a][k + 1]);
    std::sort(first, last, [](const Cross& x, const Cross& y) {
      return x.line != y.line ? x.line < y.line : x.t != y.t ? x.t < y.t : x.tri < y.tri;
    });
    Lines& L = lines[a][k];
    std::size_t n = 0;
    for (auto it = first; it != last; ++it) n += (it == first || it->line != (it - 1)->line) ? 1 : 0;
    L.at.Reserve(n);
    std::vector<std::pair<int, int>> wind;   // body, winding
    for (auto it = first; it != last;) {
      auto j = it;
      wind.clear();
      int inside = 0;
      Span open{0, 0, -1, -1};
      const std::size_t spansFrom = L.spans.size();
      while (j != last && j->line == it->line) {
        const Cross& x = *j;
        auto w = std::find_if(wind.begin(), wind.end(),
                              [&](const std::pair<int, int>& q) { return q.first == x.body; });
        if (w == wind.end()) {
          wind.emplace_back(x.body, 0);
          w = wind.end() - 1;
        }
        const bool was = w->second > 0;
        w->second += x.dir;
        const bool is = w->second > 0;
        if (!was && is) {
          if (inside == 0) {
            open.t0 = x.t;
            open.tri0 = x.tri;
          }
          ++inside;
        } else if (was && !is) {
          --inside;
          if (inside == 0) {
            open.t1 = x.t;
            open.tri1 = x.tri;
            if (open.t1 > open.t0) L.spans.push_back(open);
          }
        }
        ++j;
      }
      if (L.spans.size() > spansFrom) {
        L.at.Put(it->line, static_cast<std::uint32_t>(L.key.size()));
        L.key.push_back(it->line);
        L.first.push_back(static_cast<std::uint32_t>(spansFrom));
        L.count.push_back(static_cast<std::uint32_t>(L.spans.size() - spansFrom));
      }
      it = j;
    }
  });
  for (auto& xs : cross) std::vector<Cross>().swap(xs);
  auto spansOf = [&](int a, long long u, long long v, const Span** sp) -> std::uint32_t {
    if (u < 0 || v < 0 || u >= kSpan || v >= kSpan) return 0;
    const std::uint64_t key = Pack(0, u, v);
    const Lines& L = lines[static_cast<std::size_t>(a)][BucketOf(key)];
    std::uint32_t i = 0;
    if (!L.at.Get(key, &i)) return 0;
    *sp = &L.spans[L.first[i]];
    return L.count[i];
  };
  auto insideAt = [&](long long x, long long y, long long z) {
    const Span* sp = nullptr;
    const std::uint32_t n = spansOf(2, x, y, &sp);
    const double t = static_cast<double>(z + base[2]) * h;
    for (std::uint32_t i = 0; i < n; ++i) {
      if (t < sp[i].t0) return false;
      if (t < sp[i].t1) return true;
    }
    return false;
  };

  // 3. Every edge from an inside corner to an outside one, and the union's
  // crossing on it, a bucket of lines along z at a time.
  struct Edge {
    Vec3 p;
    std::uint64_t cell[4];
    int tri;
    int side;   // +1 the outside corner is at +a, -1 at -a
  };
  std::vector<std::vector<Edge>> edgesOf(kBuckets);
  Each(threads, kBuckets, 1, [&](std::size_t k) {
    const Lines& Z = lines[2][k];
    std::vector<Edge>& out = edgesOf[k];
    for (std::size_t li = 0; li < Z.key.size(); ++li) {
      const long long x = Field(Z.key[li], 1), y = Field(Z.key[li], 2);
      for (std::uint32_t si = 0; si < Z.count[li]; ++si) {
        const Span& q = Z.spans[Z.first[li] + si];
        for (long long za = static_cast<long long>(std::ceil(q.t0 / h)); static_cast<double>(za) * h < q.t1; ++za) {
          const long long c[3] = {x, y, za - base[2]};
          for (int a = 0; a < 3; ++a) {
            for (int side = -1; side <= 1; side += 2) {
              long long n[3] = {c[0], c[1], c[2]};
              n[a] += side;
              if (insideAt(n[0], n[1], n[2])) continue;
              const int ua = (a + 1) % 3, va = (a + 2) % 3;
              const long long lo = side > 0 ? c[a] : c[a] - 1;   // the edge from lo to lo + 1 along a
              const double t0 = static_cast<double>(lo + base[a]) * h, t1 = t0 + h;
              double t = 0.5 * (t0 + t1);
              int tri = -1;
              const Span* sp = nullptr;
              const std::uint32_t ns = spansOf(a, c[ua], c[va], &sp);
              for (std::uint32_t i = 0; i < ns; ++i) {
                if (sp[i].t0 >= t0 && sp[i].t0 <= t1) {
                  t = sp[i].t0;
                  tri = sp[i].tri0;
                  break;
                }
                if (sp[i].t1 >= t0 && sp[i].t1 <= t1) {
                  t = sp[i].t1;
                  tri = sp[i].tri1;
                  break;
                }
              }
              double comp[3];
              comp[a] = t;
              comp[ua] = static_cast<double>(c[ua] + base[ua]) * h;
              comp[va] = static_cast<double>(c[va] + base[va]) * h;
              Edge e{Vec3{comp[0], comp[1], comp[2]}, {}, tri, side};
              const long long du[4] = {-1, 0, 0, -1}, dv[4] = {-1, -1, 0, 0};
              for (int m = 0; m < 4; ++m) {
                long long cc[3];
                cc[a] = lo;
                cc[ua] = c[ua] + du[m];
                cc[va] = c[va] + dv[m];
                e.cell[m] = Pack(cc[0], cc[1], cc[2]);
              }
              out.push_back(e);
            }
          }
        }
      }
    }
  });
  std::vector<std::size_t> edgeAt(kBuckets + 1, 0);
  for (std::size_t k = 0; k < kBuckets; ++k) edgeAt[k + 1] = edgeAt[k] + edgesOf[k].size();
  const std::size_t ne = edgeAt[kBuckets];
  if (ne == 0 || ne * 4 >= std::numeric_limits<std::uint32_t>::max()) return;

  // 4. Each cell round an edge, a bucket of cells at a time: its point the
  // mean of the crossings on its edges, taken in the order of the edges.
  struct Rec {
    std::uint64_t cell;
    std::uint32_t slot;   // edge * 4 + which of its four cells
  };
  std::vector<std::vector<std::vector<Rec>>> recs(kBuckets, std::vector<std::vector<Rec>>(kBuckets));
  Each(threads, kBuckets, 1, [&](std::size_t k) {
    for (std::size_t i = 0; i < edgesOf[k].size(); ++i) {
      const std::uint32_t e = static_cast<std::uint32_t>(edgeAt[k] + i);
      for (std::uint32_t m = 0; m < 4; ++m) {
        const std::uint64_t cell = edgesOf[k][i].cell[m];
        recs[k][BucketOf(cell)].push_back(Rec{cell, e * 4 + m});
      }
    }
  });
  auto edgeOf = [&](std::uint32_t e) -> const Edge& {
    const std::size_t k = static_cast<std::size_t>(
        std::upper_bound(edgeAt.begin(), edgeAt.end(), static_cast<std::size_t>(e)) - edgeAt.begin() - 1);
    return edgesOf[k][e - edgeAt[k]];
  };
  struct CellOut {
    Vec3 pos;
    std::uint64_t cell;
    int tri;
    std::uint8_t seam;
  };
  std::vector<std::vector<Rec>> mine(kBuckets);
  std::vector<std::vector<CellOut>> cellsOf(kBuckets);
  auto bodyOf = [&](int tri) { return tri >= 0 ? piece_[static_cast<std::size_t>(tri)] : -1; };
  Each(threads, kBuckets, 1, [&](std::size_t k) {
    std::vector<Rec>& r = mine[k];
    for (std::size_t eb = 0; eb < kBuckets; ++eb) {
      r.insert(r.end(), recs[eb][k].begin(), recs[eb][k].end());
      std::vector<Rec>().swap(recs[eb][k]);
    }
    std::sort(r.begin(), r.end(), [](const Rec& x, const Rec& y) {
      return x.cell != y.cell ? x.cell < y.cell : x.slot < y.slot;
    });
    for (std::size_t i = 0; i < r.size();) {
      std::size_t j = i;
      Vec3 sum{0, 0, 0};
      int tri = -1, body = -1;
      bool seam = false;
      for (; j < r.size() && r[j].cell == r[i].cell; ++j) {
        const Edge& e = edgeOf(r[j].slot / 4);
        sum = sum + e.p;
        if (e.tri >= 0) {
          if (tri < 0) {
            tri = e.tri;
            body = bodyOf(e.tri);
          } else if (bodyOf(e.tri) != body) {
            seam = true;
          }
        }
      }
      cellsOf[k].push_back(CellOut{sum * (1.0 / static_cast<double>(j - i)), r[i].cell, tri, seam ? std::uint8_t{1} : std::uint8_t{0}});
      i = j;
    }
  });
  std::vector<std::size_t> cellAt(kBuckets + 1, 0);
  for (std::size_t k = 0; k < kBuckets; ++k) cellAt[k + 1] = cellAt[k] + cellsOf[k].size();
  const std::size_t nv = cellAt[kBuckets];
  std::vector<Vec3> pos(nv);
  std::vector<int> triOf(nv);
  std::vector<std::uint8_t> seam(nv);
  std::vector<std::uint64_t> cellOf(nv);
  std::vector<int> quadOf(ne * 4);
  // A cell that got no triangle takes one from the group.
  const int anyTri = gt[0];
  Each(threads, kBuckets, 1, [&](std::size_t k) {
    std::size_t id = cellAt[k];
    for (const CellOut& c : cellsOf[k]) {
      pos[id] = c.pos;
      triOf[id] = c.tri >= 0 ? c.tri : anyTri;
      seam[id] = c.seam;
      cellOf[id] = c.cell;
      ++id;
    }
    const std::vector<Rec>& r = mine[k];
    id = cellAt[k];
    for (std::size_t i = 0; i < r.size(); ++i) {
      if (i > 0 && r[i].cell != r[i - 1].cell) ++id;
      quadOf[r[i].slot] = static_cast<int>(id);
    }
    std::vector<Rec>().swap(mine[k]);
    std::vector<CellOut>().swap(cellsOf[k]);
  });
  // Each edge's quad as two triangles, split along the shorter diagonal.
  std::vector<std::array<int, 3>> tris(ne * 2);
  Each(threads, kBuckets, 1, [&](std::size_t k) {
    for (std::size_t i = 0; i < edgesOf[k].size(); ++i) {
      const std::size_t e = edgeAt[k] + i;
      int v[4];
      for (int m = 0; m < 4; ++m) v[m] = quadOf[e * 4 + static_cast<std::size_t>(m)];
      if (edgesOf[k][i].side < 0) std::swap(v[1], v[3]);
      const double d02 = Length(pos[static_cast<std::size_t>(v[0])] - pos[static_cast<std::size_t>(v[2])]);
      const double d13 = Length(pos[static_cast<std::size_t>(v[1])] - pos[static_cast<std::size_t>(v[3])]);
      if (d02 <= d13) {
        tris[2 * e] = {{v[0], v[1], v[2]}};
        tris[2 * e + 1] = {{v[0], v[2], v[3]}};
      } else {
        tris[2 * e] = {{v[1], v[2], v[3]}};
        tris[2 * e + 1] = {{v[1], v[3], v[0]}};
      }
    }
  });
  std::vector<std::vector<Edge>>().swap(edgesOf);
  std::vector<int>().swap(quadOf);
  // Each point's neighbours, from the triangles it is in.
  Fan fan;
  fan.Build(nv, tris, threads);
  std::vector<std::uint32_t> nbStart(nv + 1, 0), nbCount(nv, 0);
  for (std::size_t v = 0; v < nv; ++v) nbStart[v + 1] = nbStart[v] + 2 * (fan.start[v + 1] - fan.start[v]);
  std::vector<int> nb(nbStart[nv]);
  InParts(threads, nv, kChunk, [&](std::size_t from, std::size_t to) {
    for (std::size_t v = from; v < to; ++v) {
      int* out = nb.data() + nbStart[v];
      std::uint32_t n = 0;
      for (std::uint32_t i = fan.start[v]; i < fan.start[v + 1]; ++i)
        for (int w : tris[static_cast<std::size_t>(fan.tris[i])])
          if (static_cast<std::size_t>(w) != v) out[n++] = w;
      std::sort(out, out + n);
      nbCount[v] = static_cast<std::uint32_t>(std::unique(out, out + n) - out);
    }
  });
  // A point moved towards the mean of its neighbours by `weight`.
  auto towards = [&](std::size_t v, double weight) {
    if (nbCount[v] == 0) return pos[v];
    Vec3 m{0, 0, 0};
    for (std::uint32_t i = 0; i < nbCount[v]; ++i) m = m + pos[static_cast<std::size_t>(nb[nbStart[v] + i])];
    m = m * (1.0 / static_cast<double>(nbCount[v]));
    return pos[v] + (m - pos[v]) * weight;
  };
  // The grid's steps smoothed away where the water thins to its rim:
  // Taubin's two-step smoothing, which does not shrink the water. Every
  // point of a round from the same positions.
  {
    std::vector<Vec3> next(nv);
    for (int r = 0; r < 8; ++r) {
      const double lambda = (r % 2 == 0) ? 0.5 : -0.53;
      Each(threads, nv, kChunk, [&](std::size_t v) { next[v] = towards(v, lambda); });
      pos.swap(next);
    }
  }
  // 5. The meniscus: the crease where two bodies meet rounded by smoothing,
  // full at the crease and fading to nothing at the meniscus radius.
  if (k_ > 0.0) {
    // How far each point is from the crease, in steps of the grid, a ring
    // further each round, every point of a round asked at once.
    const int reach = std::max(1, static_cast<int>(k_ / h));
    std::vector<int> hop(nv), next(nv);
    Each(threads, nv, kChunk, [&](std::size_t v) { hop[v] = seam[v] ? 0 : -1; });
    for (int r = 0; r < reach; ++r) {
      Each(threads, nv, kChunk, [&](std::size_t v) {
        next[v] = hop[v];
        if (hop[v] >= 0) return;
        for (std::uint32_t i = 0; i < nbCount[v]; ++i)
          if (hop[static_cast<std::size_t>(nb[nbStart[v] + i])] == r) {
            next[v] = r + 1;
            return;
          }
      });
      hop.swap(next);
    }
    std::vector<int> near;
    for (std::size_t v = 0; v < nv; ++v)
      if (hop[v] >= 0) near.push_back(static_cast<int>(v));
    std::vector<Vec3> moved(near.size());
    const int rounds = std::max(2, reach);
    for (int r = 0; r < rounds; ++r) {
      Each(threads, near.size(), kChunk, [&](std::size_t i) {
        const std::size_t v = static_cast<std::size_t>(near[i]);
        moved[i] = towards(v, 0.5 * (1.0 - static_cast<double>(hop[v]) / (reach + 1)));
      });
      Each(threads, near.size(), kChunk, [&](std::size_t i) { pos[static_cast<std::size_t>(near[i])] = moved[i]; });
    }
  }
  std::vector<int>().swap(nb);
  // 6. Adaptive: thinned where it is flat, to at most a grid step off the
  // surface and edges of sixteen at the full amount.
  std::vector<int> at;   // each point's place in the output, -1 where it went
  if (adapt_ > 0.0) {
    Thin(pos, &tris, fan, cellOf, kThinTolerance * adapt_ * h, h * (1.0 + kThinReach * adapt_), threads);
    at.assign(nv, -1);
    for (const auto& f : tris)
      for (int v : f) at[static_cast<std::size_t>(v)] = 0;
    int n = 0;
    for (int& a : at)
      if (a == 0) a = n++;
    for (auto& f : tris)
      for (int& v : f) v = at[static_cast<std::size_t>(v)];
  }
  // Into the group's own surface, with the channels of the triangle each
  // point was read off.
  Surface& d = work->dst;
  std::vector<int> triOfKept;
  for (std::size_t v = 0; v < pos.size(); ++v) {
    if (!at.empty() && at[v] < 0) continue;
    triOfKept.push_back(triOf[v]);
    d.points.push_back(pos[v]);
    const std::size_t p0 = static_cast<std::size_t>(s.tris[static_cast<std::size_t>(triOf[v])][0]);
    AppendPointChannels(&d, s, p0);
  }
  for (const auto& f : tris) {
    d.tris.push_back(f);
    const std::size_t t = static_cast<std::size_t>(triOfKept[static_cast<std::size_t>(f[0])]);
    AppendTriChannels(&d, s, t);
  }
  work->drawn = true;
}

void Joiner::Run() {
  if (!(k_ > 0.0) || out_->tris.empty() || out_->kind.size() != out_->tris.size()) return;
  Pieces();
  const std::vector<std::vector<int>> groups = Groups();
  if (groups.empty()) return;
  // The small groups side by side, each on one thread and into its own
  // surface; then each big one on every thread. A group draws the same
  // either way.
  std::vector<Work> works(groups.size());
  std::vector<std::size_t> small, big;
  for (std::size_t g = 0; g < groups.size(); ++g) {
    std::size_t n = 0;
    for (int b : groups[g]) n += trisOf_[static_cast<std::size_t>(b)].size();
    (n >= kBigGroup ? big : small).push_back(g);
  }
  const ForParts alone;
  InParts(threads_, small.size(), 1, [&](std::size_t a, std::size_t b) {
    for (std::size_t i = a; i < b; ++i) Draw(groups[small[i]], &works[small[i]], alone);
  });
  for (std::size_t g : big) Draw(groups[g], &works[g], threads_);
  // The groups' bodies out, their new surfaces in, in the order of the
  // groups: the same on any number of threads.
  Surface& s = *out_;
  std::vector<std::uint8_t> gone(trisOf_.size(), 0);
  // A group too wide for the grid is left as the skin drew it.
  for (std::size_t g = 0; g < groups.size(); ++g)
    if (works[g].drawn)
      for (int b : groups[g]) gone[static_cast<std::size_t>(b)] = 1;
  std::size_t kt = 0;
  const std::size_t nt = s.tris.size();
  for (std::size_t t = 0; t < nt; ++t) {
    if (piece_[t] >= 0 && gone[static_cast<std::size_t>(piece_[t])]) continue;
    s.tris[kt] = s.tris[t];
    MoveTriChannels(&s, nt, t, kt);
    ++kt;
  }
  s.tris.resize(kt);
  CutTriChannels(&s, nt, kt);
  // The points nothing uses now.
  std::vector<int> remap(s.points.size(), -1);
  for (const auto& f : s.tris)
    for (int e = 0; e < 3; ++e) remap[static_cast<std::size_t>(f[static_cast<std::size_t>(e)])] = 0;
  std::size_t kp = 0;
  const std::size_t np = s.points.size();
  for (std::size_t p = 0; p < np; ++p) {
    if (remap[p] < 0) continue;
    remap[p] = static_cast<int>(kp);
    s.points[kp] = s.points[p];
    MovePointChannels(&s, np, p, kp);
    ++kp;
  }
  s.points.resize(kp);
  CutPointChannels(&s, np, kp);
  for (auto& f : s.tris)
    for (int e = 0; e < 3; ++e)
      f[static_cast<std::size_t>(e)] = remap[static_cast<std::size_t>(f[static_cast<std::size_t>(e)])];
  // Each channel the surface carries in full carried on into what is added:
  // asked as it stands before each group, so a surface all of whose water
  // went into the groups still carries what it did.
  for (Work& w : works) {
    const int at = static_cast<int>(s.points.size());
    ForPointChannels([&](auto ch, auto, auto) {
      if ((s.*ch).size() == s.points.size()) {
        (s.*ch).insert((s.*ch).end(), (w.dst.*ch).begin(), (w.dst.*ch).end());
      }
    });
    s.points.insert(s.points.end(), w.dst.points.begin(), w.dst.points.end());
    ForTriChannels([&](auto ch, auto, auto) {
      if ((s.*ch).size() == s.tris.size()) {
        (s.*ch).insert((s.*ch).end(), (w.dst.*ch).begin(), (w.dst.*ch).end());
      }
    });
    for (const auto& f : w.dst.tris) s.tris.push_back({{f[0] + at, f[1] + at, f[2] + at}});
  }
}

}  // namespace

void JoinTouchingWater(Surface* out, const Settings& s, const ForParts& threads) {
  Joiner j(out, s, threads);
  j.Run();
}

}  // namespace drippy
