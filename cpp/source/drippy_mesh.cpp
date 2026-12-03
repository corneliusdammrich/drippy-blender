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

#include "drippy_mesh.h"
#include "drippy_internal.h"

#include <algorithm>
#include <map>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <numeric>
#include <queue>
#include <unordered_map>

namespace drippy {

// One coarser version of the mesh: patches of the level below, each the
// pieces of it that fall in one cell of a grid and are joined to each other,
// so the two sides of a thin sheet stay apart as the triangles do.
struct FootprintLevel {
  std::vector<int> parent;         // each piece of the level below: its patch
  std::vector<int> childAt, child; // each patch: its pieces of the level below
  std::vector<Vec3> rep;           // where it is, weighted by area
  std::vector<double> extent;      // how far any of it lies from `rep`
  std::vector<double> area;
  std::vector<Vec3> areaNormal;    // each triangle's normal times its area
  std::vector<double> maxArea;     // its biggest triangle
  std::vector<int> adjAt, adj;     // the patches it touches
  double typical = 0.0;            // the median extent
};

struct FootprintLevels {
  std::once_flag once;
  std::vector<FootprintLevel> levels;  // [0] is the first above the triangles
};

namespace {

// Every level, coarsest last, each cell twice the last across. Built from the
// triangles in index order and grouped without a hash, so it comes out the
// same on every machine.
void BuildFootprintLevels(const Mesh& m, std::vector<FootprintLevel>* out) {
  const int triCount = static_cast<int>(m.tris.size());
  if (triCount < 2) return;
  FootprintLevel below;   // the triangles themselves, as a level
  below.rep = m.centres;
  below.extent.resize(triCount);
  below.area = m.areas;
  below.areaNormal.resize(triCount);
  below.maxArea = m.areas;
  below.adjAt.assign(1, 0);
  for (int t = 0; t < triCount; ++t) {
    double e = 0.0;
    for (int k = 0; k < 3; ++k) {
      e = std::max(e, Length(m.points[static_cast<std::size_t>(m.tris[t][k])] -
                             m.centres[t]));
    }
    below.extent[t] = e;
    below.areaNormal[t] = m.normals[t] * m.areas[t];
    for (int o : m.neighbours[t]) {
      if (o >= 0) below.adj.push_back(o);
    }
    below.adjAt.push_back(static_cast<int>(below.adj.size()));
  }
  std::vector<double> sorted = below.extent;
  std::nth_element(sorted.begin(), sorted.begin() + triCount / 2, sorted.end());
  double h = 4.0 * sorted[static_cast<std::size_t>(triCount / 2)];
  Vec3 lo = m.points.empty() ? Vec3{} : m.points[0];
  Vec3 hi = lo;
  for (const Vec3& p : m.points) {
    lo = Vec3{std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
    hi = Vec3{std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
  }
  const double span = Length(hi - lo);
  if (!(h > 0.0) || !(span > 0.0)) return;

  std::vector<int> root;
  std::vector<std::array<std::int64_t, 3>> cell;
  while (h < 4.0 * span) {
    const int n = static_cast<int>(below.rep.size());
    cell.resize(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
      const Vec3 r = (below.rep[i] - lo) * (1.0 / h);
      cell[i] = {{static_cast<std::int64_t>(std::floor(r.x)),
                 static_cast<std::int64_t>(std::floor(r.y)),
                 static_cast<std::int64_t>(std::floor(r.z))}};
    }
    root.resize(static_cast<std::size_t>(n));
    std::iota(root.begin(), root.end(), 0);
    auto find = [&](int i) {
      while (root[i] != i) i = root[i] = root[root[i]];
      return i;
    };
    for (int i = 0; i < n; ++i) {
      for (int k = below.adjAt[i]; k < below.adjAt[i + 1]; ++k) {
        const int j = below.adj[k];
        if (cell[i] != cell[j]) continue;
        const int a = find(i), b = find(j);
        if (a != b) root[std::max(a, b)] = std::min(a, b);
      }
    }
    FootprintLevel up;
    up.parent.assign(static_cast<std::size_t>(n), -1);
    int count = 0;
    for (int i = 0; i < n; ++i) {
      const int r = find(i);
      if (up.parent[r] < 0) up.parent[r] = count++;
      up.parent[i] = up.parent[r];
    }
    // A grid that joins next to nothing is not a level worth asking: the
    // next cell size is tried instead.
    if (count > n - n / 5 && count > 1) {
      h *= 2.0;
      continue;
    }
    up.childAt.assign(static_cast<std::size_t>(count) + 1, 0);
    for (int i = 0; i < n; ++i) ++up.childAt[up.parent[i] + 1];
    for (int c = 0; c < count; ++c) up.childAt[c + 1] += up.childAt[c];
    up.child.resize(static_cast<std::size_t>(n));
    {
      std::vector<int> at(up.childAt.begin(), up.childAt.end() - 1);
      for (int i = 0; i < n; ++i) up.child[at[up.parent[i]]++] = i;
    }
    up.rep.assign(count, Vec3{});
    up.extent.assign(count, 0.0);
    up.area.assign(count, 0.0);
    up.areaNormal.assign(count, Vec3{});
    up.maxArea.assign(count, 0.0);
    for (int c = 0; c < count; ++c) {
      Vec3 centre{};
      Vec3 plain{};
      double area = 0.0;
      for (int k = up.childAt[c]; k < up.childAt[c + 1]; ++k) {
        const int i = up.child[k];
        centre = centre + below.rep[i] * below.area[i];
        plain = plain + below.rep[i];
        area += below.area[i];
        up.areaNormal[c] = up.areaNormal[c] + below.areaNormal[i];
        up.maxArea[c] = std::max(up.maxArea[c], below.maxArea[i]);
      }
      const int pieces = up.childAt[c + 1] - up.childAt[c];
      up.rep[c] = area > 0.0 ? centre * (1.0 / area)
                             : plain * (1.0 / static_cast<double>(pieces));
      up.area[c] = area;
      for (int k = up.childAt[c]; k < up.childAt[c + 1]; ++k) {
        const int i = up.child[k];
        up.extent[c] = std::max(
            up.extent[c], Length(below.rep[i] - up.rep[c]) + below.extent[i]);
      }
    }
    std::vector<std::pair<int, int>> links;
    for (int i = 0; i < n; ++i) {
      for (int k = below.adjAt[i]; k < below.adjAt[i + 1]; ++k) {
        const int a = up.parent[i], b = up.parent[below.adj[k]];
        if (a != b) links.emplace_back(a, b);
      }
    }
    std::sort(links.begin(), links.end());
    links.erase(std::unique(links.begin(), links.end()), links.end());
    up.adjAt.assign(static_cast<std::size_t>(count) + 1, 0);
    for (const std::pair<int, int>& l : links) ++up.adjAt[l.first + 1];
    for (int c = 0; c < count; ++c) up.adjAt[c + 1] += up.adjAt[c];
    up.adj.reserve(links.size());
    for (const std::pair<int, int>& l : links) up.adj.push_back(l.second);
    sorted = up.extent;
    std::nth_element(sorted.begin(), sorted.begin() + count / 2, sorted.end());
    up.typical = sorted[static_cast<std::size_t>(count / 2)];
    out->push_back(up);
    if (count == 1) break;
    below = std::move(up);
    h *= 2.0;
  }
}

std::uint64_t EdgeKey(int a, int b) {
  const std::uint32_t lo = static_cast<std::uint32_t>(a < b ? a : b);
  const std::uint32_t hi = static_cast<std::uint32_t>(a < b ? b : a);
  return (static_cast<std::uint64_t>(hi) << 32) | lo;
}

// Everything about a mesh that comes from where its points are: normals,
// areas, centres, the borrowed normals of faces of no area and the
// curvature. The triangles, the neighbours and which triangles meet at a
// point are the caller's, and have to be there first.
void Shape(Mesh* mesh) {
  Mesh& m = *mesh;
  const int triCount = static_cast<int>(m.tris.size());
  m.normals.resize(triCount);
  m.areas.resize(triCount);
  m.areaPrefix.assign(triCount + 1, 0.0);
  m.centres.resize(triCount);

  for (int t = 0; t < triCount; ++t) {
    const std::array<int, 3>& v = m.tris[t];
    const Vec3 e0 = m.points[v[1]] - m.points[v[0]];
    const Vec3 e1 = m.points[v[2]] - m.points[v[0]];
    const Vec3 c = Cross(e0, e1);
    const double len = Length(c);
    // A face of no area has no direction of its own; it is given its
    // neighbours' once they are known, below.
    m.normals[t] = len > 0.0 ? c * (1.0 / len) : Vec3{};
    m.areas[t] = 0.5 * len;
    m.areaPrefix[t + 1] = m.areaPrefix[t] + m.areas[t];
    m.centres[t] =
        (m.points[v[0]] + m.points[v[1]] + m.points[v[2]]) * (1.0 / 3.0);
  }

  // A face of no area takes the direction of the faces around it, weighted
  // by their area, so water crossing it sees the surface it lies in. Made up
  // as +Z, as it was, a sliver in a floor read as a wall and one in a wall
  // as a floor.
  for (int t = 0; t < triCount; ++t) {
    if (m.areas[t] > 0.0) continue;
    Vec3 sum{};
    for (int e = 0; e < 3; ++e) {
      const int ot = m.neighbours[t][e];
      if (ot >= 0) sum = sum + m.normals[ot] * m.areas[ot];
    }
    const double len = Length(sum);
    m.normals[t] = len > 0.0 ? sum * (1.0 / len) : Vec3{0.0, 0.0, 1.0};
  }

  // Curvature, once the neighbours are wired. Every interior edge is seen
  // from both of its triangles and gives the same answer either way: swapping
  // the two negates the difference of the normals and the direction across at
  // the same time.
  m.curvature.assign(m.points.size(), 0.0);
  std::vector<double> spread(m.points.size(), 0.0);
  for (int t = 0; t < triCount; ++t) {
    for (int e = 0; e < 3; ++e) {
      const int ot = m.neighbours[t][e];
      if (ot < 0) continue;
      const Vec3 across = m.centres[ot] - m.centres[t];
      const double span = Length(across);
      if (span <= 0.0) continue;
      // Concave is positive: in a valley the two normals lean towards each
      // other, so their difference points the way the far triangle lies.
      // Divided by the span once more to make it a curvature rather than an
      // angle, so it goes with Scale like every other length does.
      const double lean =
          Dot(m.normals[t] - m.normals[ot], across * (1.0 / span)) / span;
      const double w = m.areas[t];
      for (int k = 0; k < 2; ++k) {
        const std::size_t v =
            static_cast<std::size_t>(m.tris[t][(e + k) % 3]);
        m.curvature[v] += lean * w;
        spread[v] += w;
      }
    }
  }
  for (std::size_t v = 0; v < m.curvature.size(); ++v) {
    if (spread[v] > 0.0) m.curvature[v] /= spread[v];
  }

  m.footprint = std::make_shared<FootprintLevels>();
}

}  // namespace

Mesh BuildMesh(std::vector<Vec3> points, std::vector<std::array<int, 3>> tris) {
  Mesh m;
  m.points = std::move(points);

  // The mesh is taken as it is. Nothing is welded, merged or removed that a
  // host could use: a seam the modeller left open is an edge water runs off,
  // because that is what the mesh says. The one thing left out is a face
  // naming a corner that does not exist, or one at no finite place, which
  // nothing can be built on and which used to be read past the end of the
  // points.
  {
    const int count = static_cast<int>(m.points.size());
    m.tris.reserve(tris.size());
    m.hostFace.reserve(tris.size());
    int face = 0;
    for (const std::array<int, 3>& t : tris) {
      bool ok = true;
      for (int v : t) {
        if (v < 0 || v >= count) { ok = false; break; }
        const Vec3& p = m.points[static_cast<std::size_t>(v)];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          ok = false;
          break;
        }
      }
      if (ok) {
        m.tris.push_back(t);
        m.hostFace.push_back(face);
      } else {
        ++m.report.droppedFaces;
      }
      ++face;
    }
  }

  const int triCount = static_cast<int>(m.tris.size());
  m.neighbours.assign(triCount, std::array<int, 3>{{-1, -1, -1}});

  // Which triangles meet at each point. Counted first, then filled, so the
  // whole table is two passes and two allocations rather than one per point.
  m.pointAt.assign(m.points.size() + 1, 0);
  for (int t = 0; t < triCount; ++t) {
    for (int e = 0; e < 3; ++e) {
      ++m.pointAt[static_cast<std::size_t>(m.tris[t][e]) + 1];
    }
  }
  for (std::size_t p = 1; p < m.pointAt.size(); ++p) {
    m.pointAt[p] += m.pointAt[p - 1];
  }
  m.pointTris.assign(static_cast<std::size_t>(triCount) * 3, -1);
  {
    // A cursor per point, walked forward as each triangle is placed. It is
    // the prefix table again, so it is thrown away rather than kept.
    std::vector<int> at(m.pointAt.begin(), m.pointAt.end() - 1);
    for (int t = 0; t < triCount; ++t) {
      for (int e = 0; e < 3; ++e) {
        const std::size_t p = static_cast<std::size_t>(m.tris[t][e]);
        m.pointTris[static_cast<std::size_t>(at[p]++)] = t;
      }
    }
  }

  // First sighting of an edge records it, the second wires both sides, and
  // a third finds it taken. It used to wire itself to the first and
  // overwrite the first's link to the second, so the neighbours no longer
  // agreed which way round they were.
  std::unordered_map<std::uint64_t, std::pair<int, int>> seen;
  seen.reserve(static_cast<std::size_t>(triCount) * 3);
  for (int t = 0; t < triCount; ++t) {
    // A face naming one point twice has no edges: it took the edge between
    // its two points as its own, twice, and cut the real faces either side
    // of it apart (the audit of 2026-11-24, F26). It is kept as it is, with
    // no neighbours, and the mesh is not changed.
    const std::array<int, 3>& f = m.tris[t];
    if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) continue;
    for (int e = 0; e < 3; ++e) {
      const int a = m.tris[t][e];
      const int b = m.tris[t][(e + 1) % 3];
      const std::uint64_t key = EdgeKey(a, b);
      auto it = seen.find(key);
      if (it == seen.end()) {
        seen.emplace(key, std::make_pair(t, e));
      } else if (it->second.first < 0) {
        ++m.report.nonManifoldEdges;
      } else {
        const int ot = it->second.first;
        const int oe = it->second.second;
        m.neighbours[t][e] = ot;
        m.neighbours[ot][oe] = t;
        it->second.first = -1;
      }
    }
  }

  Shape(&m);
  for (int t = 0; t < triCount; ++t) {
    if (m.areas[static_cast<std::size_t>(t)] <= 0.0) ++m.report.flatFaces;
  }
  return m;
}

std::vector<Vec3> OffsetPoints(const std::vector<Vec3>& points, const std::vector<std::array<int, 3>>& tris,
                               double distance) {
  std::vector<Vec3> out = points;
  if (distance == 0.0 || !std::isfinite(distance)) return out;
  const int n = static_cast<int>(points.size());
  std::vector<Vec3> sum(points.size(), Vec3{});
  for (const std::array<int, 3>& t : tris) {
    if (t[0] < 0 || t[1] < 0 || t[2] < 0 || t[0] >= n || t[1] >= n || t[2] >= n) continue;
    // Cross of the edges is the normal times twice the area, as BuildMesh
    // works it out, so the same side is out.
    const Vec3 c = Cross(points[t[1]] - points[t[0]], points[t[2]] - points[t[0]]);
    if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z)) continue;
    for (int k : t) sum[k] = sum[k] + c;
  }
  // Points at the same place share one normal. Grouped by sorting on the
  // place, ties broken by the index, so the order the sums are added in is
  // the same on every platform.
  // Only points that are numbers: one that is not made the comparison below
  // no order, and a seam either side of it opened (the audit of 2026-11-24,
  // F83). It gets no move anyway.
  std::vector<int> order;
  order.reserve(points.size());
  for (int i = 0; i < n; ++i) {
    const Vec3& p = points[static_cast<std::size_t>(i)];
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) order.push_back(i);
  }
  const int m = static_cast<int>(order.size());
  auto less = [&](int a, int b) {
    const Vec3& p = points[a];
    const Vec3& q = points[b];
    if (p.x != q.x) return p.x < q.x;
    if (p.y != q.y) return p.y < q.y;
    if (p.z != q.z) return p.z < q.z;
    return a < b;
  };
  std::sort(order.begin(), order.end(), less);
  auto same = [&](int a, int b) {
    return points[a].x == points[b].x && points[a].y == points[b].y && points[a].z == points[b].z;
  };
  for (int i = 0; i < m;) {
    int j = i + 1;
    while (j < m && same(order[i], order[j])) ++j;
    Vec3 s{};
    for (int k = i; k < j; ++k) s = s + sum[order[k]];
    const double len = Length(s);
    if (len > 0.0 && std::isfinite(len)) {
      const Vec3 move = s * (distance / len);
      for (int k = i; k < j; ++k) out[order[k]] = out[order[k]] + move;
    }
    i = j;
  }
  return out;
}

std::uint64_t TrianglesKey(const Mesh& m) {
  std::uint64_t h = 14695981039346656037ull;
  for (const std::array<int, 3>& t : m.tris) {
    for (int c : t) {
      for (int b = 0; b < 4; ++b) {
        h ^= static_cast<std::uint64_t>((static_cast<unsigned>(c) >> (8 * b)) & 0xffu);
        h *= 1099511628211ull;
      }
    }
  }
  return h == 0 ? 1 : h;
}

Mesh PosedMesh(const Mesh& planned, std::vector<Vec3> points) {
  Mesh m;
  m.points = std::move(points);
  m.tris = planned.tris;
  m.neighbours = planned.neighbours;
  m.pointTris = planned.pointTris;
  m.pointAt = planned.pointAt;
  m.report = planned.report;
  // The host's faces too: a reader of the pose names them as on the planned
  // mesh, and without them a moving texture bake read the next face's object
  // after a refused face (the audit of 2026-10-04).
  m.hostFace = planned.hostFace;
  Shape(&m);
  // The faces of no area are this pose's, counted as BuildMesh counts them:
  // a host poses a deforming child rather than building it again, and its
  // report must be the one building would give (the audit of 2026-10-07, H7).
  m.report.flatFaces = 0;
  for (std::size_t t = 0; t < m.areas.size(); ++t) {
    if (m.areas[t] <= 0.0) ++m.report.flatFaces;
  }
  return m;
}

std::vector<double> SpreadCurvature(const Mesh& m, double reach) {
  std::vector<double> field = m.curvature;
  const int triCount = static_cast<int>(m.tris.size());
  if (field.empty() || triCount == 0 || reach <= 0.0) return field;

  // How far one round of averaging carries, which is one edge. Rounds spread
  // like a diffusion, so the distance covered goes as the square root of the
  // count. Capped, because a mesh far finer than the reach would otherwise
  // cost more to prepare than the pass it feeds.
  double edge = 0.0;
  for (int t = 0; t < triCount; ++t) {
    for (int e = 0; e < 3; ++e) {
      edge += Length(m.points[static_cast<std::size_t>(m.tris[t][e])] -
                     m.points[static_cast<std::size_t>(
                         m.tris[t][(e + 1) % 3])]);
    }
  }
  edge /= 3.0 * triCount;
  if (edge <= 0.0) return field;
  const double want = reach / edge;
  int rounds = ToInt(want * want);   // edges of next to nothing
  if (rounds > 32) rounds = 32;

  std::vector<double> sum(field.size());
  std::vector<double> share(field.size());
  for (int r = 0; r < rounds; ++r) {
    std::fill(sum.begin(), sum.end(), 0.0);
    std::fill(share.begin(), share.end(), 0.0);
    for (int t = 0; t < triCount; ++t) {
      for (int e = 0; e < 3; ++e) {
        const std::size_t a = static_cast<std::size_t>(m.tris[t][e]);
        const std::size_t b = static_cast<std::size_t>(m.tris[t][(e + 1) % 3]);
        sum[a] += field[b];
        share[a] += 1.0;
        sum[b] += field[a];
        share[b] += 1.0;
      }
    }
    for (std::size_t v = 0; v < field.size(); ++v) {
      if (share[v] > 0.0) field[v] = 0.5 * field[v] + 0.5 * sum[v] / share[v];
    }
  }
  return field;
}

double CurvatureAt(const Mesh& m, const std::vector<double>& curve, int tri) {
  if (tri < 0 || tri >= static_cast<int>(m.tris.size())) return 0.0;
  if (curve.size() != m.points.size()) return 0.0;
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  return (curve[static_cast<std::size_t>(v[0])] +
          curve[static_cast<std::size_t>(v[1])] +
          curve[static_cast<std::size_t>(v[2])]) /
         3.0;
}

namespace {

// How far p is from the nearest point of a triangle, anywhere on it.
double DistanceToTri(const Mesh& m, int tri, const Vec3& p) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  return Length(ClosestOnTri(p, m.points[static_cast<std::size_t>(v[0])],
                             m.points[static_cast<std::size_t>(v[1])],
                             m.points[static_cast<std::size_t>(v[2])]) -
                p);
}

}  // namespace

Vec3 FootprintNormal(const Mesh& m, int tri, const Vec3& at, double radius,
                     bool keepFolds) {
  if (tri < 0 || tri >= static_cast<int>(m.tris.size())) {
    return Vec3{0.0, 0.0, 1.0};
  }
  const Vec3& own = m.normals[static_cast<std::size_t>(tri)];
  if (radius <= 0.0) return own;
  // Visited marks by stamp, so no call ever clears a table the size of the
  // mesh.
  static thread_local Marks seen;
  static thread_local Scratch<std::vector<int>> queue;
  static thread_local Scratch<std::vector<std::pair<double, int>>> nearby;
  auto fresh = [&]() {
    seen.Begin(m.tris.size());
  };
  const double disc = kPi * radius * radius;
  Vec3 sum{};
  bool others = false;
  // One triangle within reach, `d` of the way out to the rim.
  auto add = [&](int t, double d) {
    const double area = m.areas[static_cast<std::size_t>(t)];
    double fade = (1.0 - d) * (1.0 - d);
    // Only detail finer than the water: at least eight of this triangle
    // fit under it, fading out by four.
    if (keepFolds && t != tri) {
      const double small = 2.0 - 8.0 * area / disc;
      if (small <= 0.0) return;
      if (small < 1.0) fade *= small;
    }
    if (t != tri) others = true;
    sum = sum + m.normals[static_cast<std::size_t>(t)] *
                    ((area < disc ? area : disc) * fade);
  };

  // Beyond this many triangles within reach the water is asked of the
  // coarser levels instead.
  const std::size_t most = 4096;

  // A walk out from the named triangle over everything within reach. In the
  // ordinary case that is all of it, and the order does not matter.
  fresh();
  queue.clear();
  queue.push_back(tri);
  seen.Set(static_cast<std::size_t>(tri));
  nearby.clear();   // what is within reach, as met
  std::size_t q = 0;
  auto walk = [&](std::size_t cap) {
    for (; q < queue.size() && nearby.size() <= cap; ++q) {
      const int t = queue[q];
      const double d = DistanceToTri(m, t, at) / radius;
      if (d >= 1.0) continue;
      nearby.emplace_back(d, t);
      for (int e = 0; e < 3; ++e) {
        const int o = m.neighbours[static_cast<std::size_t>(t)][e];
        if (o < 0 || seen[static_cast<std::size_t>(o)]) continue;
        seen.Set(static_cast<std::size_t>(o));
        queue.push_back(o);
      }
    }
  };
  // Whether the water is far bigger than the triangles is seen long before
  // the count: where the first 256 cover under a thirty-second of it, there
  // are more than eight thousand, and walking the rest only to be told so
  // was nine tenths of the plan.
  const std::size_t glance = 256;
  walk(glance);
  bool coarse = false;
  if (nearby.size() > glance) {
    double covered = 0.0;
    for (const std::pair<double, int>& h : nearby) {
      covered += m.areas[static_cast<std::size_t>(h.second)];
    }
    coarse = 32.0 * covered < disc;
    if (!coarse) {
      walk(most);
      coarse = nearby.size() > most;
    }
  }
  if (coarse && m.footprint) {
    FootprintLevels& f = *m.footprint;
    std::call_once(f.once, [&]() { BuildFootprintLevels(m, &f.levels); });
    // The coarsest level whose patches are an eighth of the water across.
    const double fine = radius / 8.0;
    int top = -1;
    for (int L = 0; L < static_cast<int>(f.levels.size()); ++L) {
      if (f.levels[L].typical <= fine) top = L;
    }
    if (top >= 0) {
      static thread_local Marks met;
      static thread_local Scratch<std::vector<std::pair<int, int>>> open;
      const FootprintLevel& lv = f.levels[top];
      met.Begin(lv.rep.size());
      auto within = [&](const FootprintLevel& l, int c) {
        return Length(at - l.rep[c]) - l.extent[c] < radius;
      };
      // One patch within reach: counted whole where it is fine enough and
      // holds no triangle the plan would leave out, opened otherwise, down
      // to the triangles themselves.
      auto gather = [&](int level, int patch) {
        open.clear();
        open.emplace_back(level, patch);
        while (!open.empty()) {
          const int L = open.back().first;
          const int c = open.back().second;
          open.pop_back();
          const FootprintLevel& l = f.levels[L];
          if (!within(l, c)) continue;
          if (l.extent[c] <= fine && !(keepFolds && 8.0 * l.maxArea[c] > disc)) {
            const double d = Length(at - l.rep[c]) / radius;
            if (d < 1.0) {
              sum = sum + l.areaNormal[c] * ((1.0 - d) * (1.0 - d));
              others = true;
            }
            continue;
          }
          for (int k = l.childAt[c]; k < l.childAt[c + 1]; ++k) {
            const int i = l.child[k];
            if (L > 0) {
              open.emplace_back(L - 1, i);
            } else {
              const double d = DistanceToTri(m, i, at) / radius;
              if (d < 1.0) add(i, d);
            }
          }
        }
      };
      int start = tri;
      for (int L = 0; L <= top; ++L) start = f.levels[L].parent[start];
      queue.clear();
      queue.push_back(start);
      met.Set(start);
      for (std::size_t k = 0; k < queue.size(); ++k) {
        const int c = queue[k];
        if (!within(lv, c)) continue;
        gather(top, c);
        for (int a = lv.adjAt[c]; a < lv.adjAt[c + 1]; ++a) {
          const int o = lv.adj[a];
          if (met[o]) continue;
          met.Set(o);
          queue.push_back(o);
        }
      }
      if (keepFolds && !others) return own;
      const double len = Length(sum);
      return len > 1e-30 ? sum * (1.0 / len) : own;
    }
  }
  walk(static_cast<std::size_t>(-1));
  for (const std::pair<double, int>& h : nearby) add(h.second, h.first);
  if (keepFolds && !others) return own;
  const double len = Length(sum);
  return len > 1e-30 ? sum * (1.0 / len) : own;
}

bool InsideTri(const Mesh& m, int tri, const Vec3& p, double eps) {
  const std::array<int, 3>& v = m.tris[tri];
  const Vec3& n = m.normals[tri];
  for (int e = 0; e < 3; ++e) {
    const Vec3& a = m.points[v[e]];
    const Vec3& b = m.points[v[(e + 1) % 3]];
    if (Dot(Cross(b - a, p - a), n) < -eps) return false;
  }
  return true;
}

Mesh MakeGridWall(int cells, double size) {
  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;
  const double step = size / static_cast<double>(cells);
  points.reserve(static_cast<std::size_t>(cells + 1) * (cells + 1));
  for (int j = 0; j <= cells; ++j) {
    for (int i = 0; i <= cells; ++i) {
      points.push_back(Vec3{static_cast<double>(i) * step,
                            static_cast<double>(j) * step, 0.0});
    }
  }
  const int stride = cells + 1;
  for (int j = 0; j < cells; ++j) {
    for (int i = 0; i < cells; ++i) {
      const int a = j * stride + i;
      const int b = a + 1;
      const int c = a + stride;
      const int d = c + 1;
      tris.push_back({{a, b, d}});
      tris.push_back({{a, d, c}});
    }
  }
  return BuildMesh(std::move(points), std::move(tris));
}

Mesh MakeIcosahedron(double across) {
  const double phi = (1.0 + std::sqrt(5.0)) * 0.5;
  const double r = std::sqrt(1.0 + phi * phi);
  const double k = 0.5 * across / r;
  std::vector<Vec3> pts;
  for (int sy = -1; sy <= 1; sy += 2) {
    for (int sz = -1; sz <= 1; sz += 2) {
      pts.push_back(Vec3{0.0, sy * k, sz * phi * k});
    }
  }
  for (int sx = -1; sx <= 1; sx += 2) {
    for (int sy = -1; sy <= 1; sy += 2) {
      pts.push_back(Vec3{sx * k, sy * phi * k, 0.0});
    }
  }
  for (int sx = -1; sx <= 1; sx += 2) {
    for (int sz = -1; sz <= 1; sz += 2) {
      pts.push_back(Vec3{sx * phi * k, 0.0, sz * k});
    }
  }

  // Every triple whose three points are all one edge length apart is a face.
  // Found rather than written out, because a hand-typed list of twenty
  // triples is a list of twenty chances to transpose two digits, and the
  // shortest distance between two of these points is the edge by definition.
  double shortest = 1e30;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    for (std::size_t j = i + 1; j < pts.size(); ++j) {
      const double d = Length(pts[i] - pts[j]);
      if (d < shortest) shortest = d;
    }
  }
  const double edge = shortest * 1.01;
  std::vector<std::array<int, 3>> tris;
  for (int a = 0; a < 12; ++a) {
    for (int b = a + 1; b < 12; ++b) {
      if (Length(pts[static_cast<std::size_t>(a)] -
                 pts[static_cast<std::size_t>(b)]) > edge) {
        continue;
      }
      for (int c = b + 1; c < 12; ++c) {
        if (Length(pts[static_cast<std::size_t>(a)] -
                   pts[static_cast<std::size_t>(c)]) > edge) {
          continue;
        }
        if (Length(pts[static_cast<std::size_t>(b)] -
                   pts[static_cast<std::size_t>(c)]) > edge) {
          continue;
        }
        // Wound so the face points away from the centre, which is the origin
        // here, rather than trusting the order the three were found in.
        const Vec3& pa = pts[static_cast<std::size_t>(a)];
        const Vec3& pb = pts[static_cast<std::size_t>(b)];
        const Vec3& pc = pts[static_cast<std::size_t>(c)];
        const Vec3 n = Cross(pb - pa, pc - pa);
        if (Dot(n, pa + pb + pc) >= 0.0) {
          tris.push_back({{a, b, c}});
        } else {
          tris.push_back({{a, c, b}});
        }
      }
    }
  }
  return BuildMesh(std::move(pts), std::move(tris));
}

Mesh MakeTower(double width, double height, double capHeight, double cell) {
  std::vector<Vec3> pts;
  std::vector<std::array<int, 3>> tris;
  // Points shared by the faces that meet there, found by place to a
  // nanometre, so the tower is one welded body as the user's object is.
  std::map<std::array<long long, 3>, int> at;
  auto point = [&](const Vec3& p) {
    const std::array<long long, 3> key{std::llround(p.x * 1e9),
                                       std::llround(p.y * 1e9),
                                       std::llround(p.z * 1e9)};
    const auto it = at.find(key);
    if (it != at.end()) return it->second;
    const int n = static_cast<int>(pts.size());
    pts.push_back(p);
    at.emplace(key, n);
    return n;
  };
  const int across = std::max(1, static_cast<int>(std::lround(width / cell)));
  const int up = std::max(1, static_cast<int>(std::lround(height / cell)));
  const double h = 0.5 * width;
  // One quad grid from corner `o` along `a` and `b`, wound so its normal is
  // Cross(a, b).
  auto grid = [&](const Vec3& o, const Vec3& a, const Vec3& b, int na, int nb) {
    std::vector<int> id;
    for (int j = 0; j <= nb; ++j) {
      for (int i = 0; i <= na; ++i) {
        id.push_back(point(o + a * (static_cast<double>(i) / na) +
                           b * (static_cast<double>(j) / nb)));
      }
    }
    const int row = na + 1;
    for (int j = 0; j < nb; ++j) {
      for (int i = 0; i < na; ++i) {
        const int p = j * row + i;
        tris.push_back({{id[p], id[p + 1], id[p + row + 1]}});
        tris.push_back({{id[p], id[p + row + 1], id[p + row]}});
      }
    }
  };
  const Vec3 rise{0.0, height, 0.0};
  grid(Vec3{-h, 0, h}, Vec3{width, 0, 0}, rise, across, up);    // +z
  grid(Vec3{h, 0, h}, Vec3{0, 0, -width}, rise, across, up);    // +x
  grid(Vec3{h, 0, -h}, Vec3{-width, 0, 0}, rise, across, up);   // -z
  grid(Vec3{-h, 0, -h}, Vec3{0, 0, width}, rise, across, up);   // -x
  grid(Vec3{-h, 0, -h}, Vec3{width, 0, 0}, Vec3{0, 0, width}, across, across);  // underside
  // The cap: each side a fan from the wall's top points to the apex, so it
  // is welded to every point along the wall's top edge.
  const int apex = point(Vec3{0.0, height + capHeight, 0.0});
  const Vec3 c[4] = {Vec3{-h, height, h}, Vec3{h, height, h},
                     Vec3{h, height, -h}, Vec3{-h, height, -h}};
  for (int k = 0; k < 4; ++k) {
    const Vec3 a = c[k], b = c[(k + 1) % 4];
    for (int i = 0; i < across; ++i) {
      const int p = point(a + (b - a) * (static_cast<double>(i) / across));
      const int q = point(a + (b - a) * (static_cast<double>(i + 1) / across));
      tris.push_back({{p, q, apex}});
    }
  }
  return BuildMesh(std::move(pts), std::move(tris));
}

Mesh MakeWallWithLip(int cells, double size) {
  std::vector<Vec3> pts;
  std::vector<std::array<int, 3>> tris;
  const double step = size / cells;
  const int stride = cells + 1;

  // The face, in XY at z = 0.
  for (int j = 0; j <= cells; ++j) {
    for (int i = 0; i <= cells; ++i) {
      pts.push_back(Vec3{i * step, j * step, 0.0});
    }
  }
  for (int j = 0; j < cells; ++j) {
    for (int i = 0; i < cells; ++i) {
      const int a = j * stride + i;
      tris.push_back({{a, a + 1, a + stride + 1}});
      tris.push_back({{a, a + stride + 1, a + stride}});
    }
  }

  // The underside, turning back in -z along the bottom edge at y = 0.
  const int base = static_cast<int>(pts.size());
  for (int k = 1; k <= cells; ++k) {
    for (int i = 0; i <= cells; ++i) {
      pts.push_back(Vec3{i * step, 0.0, -k * step});
    }
  }
  for (int k = 0; k < cells; ++k) {
    for (int i = 0; i < cells; ++i) {
      const int a = k == 0 ? i : base + (k - 1) * stride + i;
      const int b = k == 0 ? i + 1 : base + (k - 1) * stride + i + 1;
      const int c = base + k * stride + i;
      const int dd = base + k * stride + i + 1;
      tris.push_back({{a, c, dd}});
      tris.push_back({{a, dd, b}});
    }
  }
  return BuildMesh(std::move(pts), std::move(tris));
}

SurfacePoint ScatterPoint(const Mesh& m, Rng& rng) {
  return ScatterPointBy(m, RainPrefix(m), rng);
}

SurfacePoint ScatterPointBy(const Mesh& m, const std::vector<double>& prefix,
                            Rng& rng) {
  const double total = prefix.back();
  const double target = rng.Uniform() * total;
  // First index whose running sum exceeds target.
  const auto it = std::upper_bound(prefix.begin() + 1, prefix.end(), target);
  int tri = static_cast<int>(it - prefix.begin()) - 1;
  if (tri < 0) tri = 0;
  const int last = static_cast<int>(m.tris.size()) - 1;
  if (tri > last) tri = last;

  // Uniform barycentric sample. The square root is what keeps it uniform
  // over the area rather than bunched towards one corner.
  const double r1 = rng.Uniform();
  const double r2 = rng.Uniform();
  const double su = std::sqrt(r1);
  const double wa = 1.0 - su;
  const double wb = su * (1.0 - r2);
  const double wc = su * r2;

  const std::array<int, 3>& v = m.tris[tri];
  SurfacePoint sp;
  sp.tri = tri;
  sp.pos = m.points[v[0]] * wa + m.points[v[1]] * wb + m.points[v[2]] * wc;
  return sp;
}

Mesh RainOnlyOn(const Mesh& m, const std::vector<std::uint8_t>& rained) {
  Mesh out = m;
  out.rainPrefix.assign(m.areaPrefix.size(), 0.0);
  for (std::size_t t = 0; t < m.tris.size(); ++t) {
    const bool on = t < rained.size() && rained[t] != 0;
    out.rainPrefix[t + 1] = out.rainPrefix[t] + (on ? m.areas[t] : 0.0);
  }
  // BuildMesh sums the areas exactly this way, so where every triangle that
  // counts is marked the two sums are equal to the bit and the mesh is one
  // rained on by area, its key the key it always was.
  if (out.rainPrefix == m.areaPrefix) out.rainPrefix.clear();
  return out;
}

bool RainedAreas(const Mesh& m) { return !m.rainPrefix.empty(); }

namespace {

void Grow(Vec3* lo, Vec3* hi, const Vec3& p) {
  lo->x = std::min(lo->x, p.x); lo->y = std::min(lo->y, p.y);
  lo->z = std::min(lo->z, p.z);
  hi->x = std::max(hi->x, p.x); hi->y = std::max(hi->y, p.y);
  hi->z = std::max(hi->z, p.z);
}

double Axis(const Vec3& p, int axis) {
  return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
}

}  // namespace

// Halved at the middle triangle along the box's longest side, down to four a
// leaf. Built with an explicit stack, since a sliver of a mesh would otherwise
// recurse as deep as it has triangles.
TriangleTree BuildTriangleTree(const std::vector<Vec3>& points,
                               const std::vector<std::array<int, 3>>& tris,
                               const std::vector<Vec3>& centres) {
  TriangleTree tree;
  const int n = static_cast<int>(tris.size());
  tree.order.resize(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) tree.order[static_cast<std::size_t>(i)] = i;
  if (n == 0) return tree;
  tree.nodes.reserve(static_cast<std::size_t>(2 * n));

  struct Job { int node, first, count; };
  std::vector<Job> jobs;
  tree.nodes.push_back(TriangleTree::Node());
  jobs.push_back({0, 0, n});
  while (!jobs.empty()) {
    const Job job = jobs.back();
    jobs.pop_back();
    Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    Vec3 clo = lo, chi = hi;
    for (int k = job.first; k < job.first + job.count; ++k) {
      const int t = tree.order[static_cast<std::size_t>(k)];
      for (int c : tris[static_cast<std::size_t>(t)]) {
        Grow(&lo, &hi, points[static_cast<std::size_t>(c)]);
      }
      Grow(&clo, &chi, centres[static_cast<std::size_t>(t)]);
    }
    tree.nodes[static_cast<std::size_t>(job.node)].lo = lo;
    tree.nodes[static_cast<std::size_t>(job.node)].hi = hi;
    if (job.count <= 4) {
      // Which half a triangle falls in is the same everywhere, the order is
      // ties broken by the triangle, but the order within a half is each
      // standard library's own, and a line through a shared edge meets two
      // triangles at once and takes the first it asks.
      std::sort(tree.order.begin() + job.first,
                tree.order.begin() + job.first + job.count);
      tree.nodes[static_cast<std::size_t>(job.node)].first = job.first;
      tree.nodes[static_cast<std::size_t>(job.node)].count = job.count;
      continue;
    }
    const Vec3 size = chi - clo;
    const int axis = size.x >= size.y && size.x >= size.z ? 0
                                                          : (size.y >= size.z ? 1 : 2);
    const int half = job.count / 2;
    const auto begin = tree.order.begin() + job.first;
    std::nth_element(begin, begin + half, begin + job.count,
                     [&](int a, int b) {
                       const double x = Axis(centres[static_cast<std::size_t>(a)], axis);
                       const double y = Axis(centres[static_cast<std::size_t>(b)], axis);
                       return x < y || (x == y && a < b);
                     });
    const int left = static_cast<int>(tree.nodes.size());
    tree.nodes.push_back(TriangleTree::Node());
    tree.nodes.push_back(TriangleTree::Node());
    tree.nodes[static_cast<std::size_t>(job.node)].first = left;
    jobs.push_back({left, job.first, half});
    jobs.push_back({left + 1, job.first + half, job.count - half});
  }
  return tree;
}

TriangleTree BuildTriangleTree(const std::vector<Vec3>& points,
                               const std::vector<std::array<int, 3>>& tris,
                               const std::vector<Vec3>& centres,
                               const TreeThreads& threads) {
  TriangleTree tree;
  const int n = static_cast<int>(tris.size());
  tree.order.resize(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) tree.order[static_cast<std::size_t>(i)] = i;
  if (n == 0) return tree;
  tree.nodes.reserve(static_cast<std::size_t>(2 * n));
  struct Job { int node, first, count; };
  std::vector<Job> level{{0, 0, n}};
  tree.nodes.push_back(TriangleTree::Node());
  std::vector<char> split;
  while (!level.empty()) {
    split.assign(level.size(), 0);
    // Each node of the level on its own, as BuildTriangleTree does it; they
    // touch disjoint runs of `order` and their own node only.
    auto work = [&](std::size_t from, std::size_t to) {
      for (std::size_t j = from; j < to; ++j) {
        const Job& job = level[j];
        Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
        Vec3 clo = lo, chi = hi;
        for (int k = job.first; k < job.first + job.count; ++k) {
          const int t = tree.order[static_cast<std::size_t>(k)];
          for (int c : tris[static_cast<std::size_t>(t)]) {
            Grow(&lo, &hi, points[static_cast<std::size_t>(c)]);
          }
          Grow(&clo, &chi, centres[static_cast<std::size_t>(t)]);
        }
        TriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(job.node)];
        node.lo = lo;
        node.hi = hi;
        if (job.count <= 4) {
          std::sort(tree.order.begin() + job.first, tree.order.begin() + job.first + job.count);
          node.first = job.first;
          node.count = job.count;
          continue;
        }
        const Vec3 size = chi - clo;
        const int axis = size.x >= size.y && size.x >= size.z ? 0 : (size.y >= size.z ? 1 : 2);
        const int half = job.count / 2;
        const auto begin = tree.order.begin() + job.first;
        std::nth_element(begin, begin + half, begin + job.count, [&](int a, int b) {
          const double x = Axis(centres[static_cast<std::size_t>(a)], axis);
          const double y = Axis(centres[static_cast<std::size_t>(b)], axis);
          return x < y || (x == y && a < b);
        });
        split[j] = 1;
      }
    };
    if (threads) {
      threads(level.size(), 1, work);
    } else {
      work(0, level.size());
    }
    // The children, numbered in the order of the level.
    std::vector<Job> next;
    for (std::size_t j = 0; j < level.size(); ++j) {
      if (!split[j]) continue;
      const Job& job = level[j];
      const int half = job.count / 2;
      const int left = static_cast<int>(tree.nodes.size());
      tree.nodes.push_back(TriangleTree::Node());
      tree.nodes.push_back(TriangleTree::Node());
      tree.nodes[static_cast<std::size_t>(job.node)].first = left;
      next.push_back({left, job.first, half});
      next.push_back({left + 1, job.first + half, job.count - half});
    }
    level.swap(next);
  }
  return tree;
}

void RefitTriangleTree(const std::vector<Vec3>& points,
                       const std::vector<std::array<int, 3>>& tris, TriangleTree* tree) {
  // A child always comes after its parent, so walking the nodes backwards
  // finishes every child before the box that holds it.
  for (std::size_t k = tree->nodes.size(); k-- > 0;) {
    TriangleTree::Node& node = tree->nodes[k];
    Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    if (node.count > 0) {
      for (int i = node.first; i < node.first + node.count; ++i) {
        const int t = tree->order[static_cast<std::size_t>(i)];
        for (int c : tris[static_cast<std::size_t>(t)]) {
          Grow(&lo, &hi, points[static_cast<std::size_t>(c)]);
        }
      }
    } else {
      for (int child : {node.first, node.first + 1}) {
        Grow(&lo, &hi, tree->nodes[static_cast<std::size_t>(child)].lo);
        Grow(&lo, &hi, tree->nodes[static_cast<std::size_t>(child)].hi);
      }
    }
    node.lo = lo;
    node.hi = hi;
  }
}

namespace {

// How far along the line from `from` along `dir` it meets triangle `t`, both
// sides counted (Moller-Trumbore), or -1 where it does not.
double LineMeetsTri(const std::vector<Vec3>& points, const std::vector<std::array<int, 3>>& tris,
                    int t, const Vec3& from, const Vec3& dir) {
  const std::array<int, 3>& v = tris[static_cast<std::size_t>(t)];
  const Vec3& a = points[static_cast<std::size_t>(v[0])];
  const Vec3 e1 = points[static_cast<std::size_t>(v[1])] - a;
  const Vec3 e2 = points[static_cast<std::size_t>(v[2])] - a;
  const Vec3 p = Cross(dir, e2);
  const double det = Dot(e1, p);
  if (std::fabs(det) < 1e-18) return -1.0;
  const double id = 1.0 / det;
  const Vec3 s = from - a;
  const double u = Dot(s, p) * id;
  if (u < 0.0 || u > 1.0) return -1.0;
  const Vec3 q = Cross(s, e1);
  const double w = Dot(dir, q) * id;
  if (w < 0.0 || u + w > 1.0) return -1.0;
  return Dot(e2, q) * id;
}

// Every triangle in the boxes of `tree` the line enters before `reach()`
// along it, handed to `leaf`, which returns true to stop the walk; true if
// it did. Both line tests walk this one way: it was written out twice
// (the audit of 2026-09-24).
template <class Reach, class Leaf>
bool WalkLine(const TriangleTree& tree, const Vec3& from, const Vec3& dir,
              const Reach& reach, const Leaf& leaf) {
  if (tree.nodes.empty()) return false;
  const double inv[3] = {1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z};
  // Grows as it must. A fixed 128 could not fill on a balanced tree, and
  // had it ever filled it answered "no hit" without a word, which puts mist
  // under a roof.
  static thread_local Scratch<std::vector<int>> stack;
  stack.clear();
  stack.push_back(0);
  while (!stack.empty()) {
    const int at = stack.back();
    stack.pop_back();
    const TriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(at)];
    // Slab test: where the line is inside the box on all three axes at once.
    double enter = 0.0, leave = reach();
    for (int a = 0; a < 3 && enter <= leave; ++a) {
      double t0 = (Axis(node.lo, a) - Axis(from, a)) * inv[a];
      double t1 = (Axis(node.hi, a) - Axis(from, a)) * inv[a];
      if (t0 > t1) std::swap(t0, t1);
      // A line parallel to a slab and inside it gives NaN here, and NaN
      // compares false, so it leaves the interval alone as it should.
      if (t0 > enter) enter = t0;
      if (t1 < leave) leave = t1;
    }
    if (enter > leave) continue;
    if (node.count == 0) {
      stack.push_back(node.first);
      stack.push_back(node.first + 1);
      continue;
    }
    for (int k = node.first; k < node.first + node.count; ++k) {
      if (leaf(tree.order[static_cast<std::size_t>(k)])) return true;
    }
  }
  return false;
}

}  // namespace

bool LineHitsMesh(const Mesh& m, const TriangleTree& tree, const Vec3& from,
                  const Vec3& dir, double length) {
  return WalkLine(tree, from, dir, [&]() { return length; }, [&](int t) {
    const double d = LineMeetsTri(m.points, m.tris, t, from, dir);
    return d > 0.0 && d <= length;
  });
}

SurfacePoint NearestOnMesh(const Mesh& m, const TriangleTree& tree, const Vec3& p) {
  SurfacePoint best;
  if (tree.nodes.empty()) return best;
  // How far `p` is from a box, squared: nothing inside it.
  auto boxGap = [&p](const TriangleTree::Node& node) {
    double d = 0.0;
    for (int a = 0; a < 3; ++a) {
      const double v = Axis(p, a);
      const double out = v < Axis(node.lo, a) ? Axis(node.lo, a) - v
                         : v > Axis(node.hi, a) ? v - Axis(node.hi, a) : 0.0;
      d += out * out;
    }
    return d;
  };
  double bestGap = 1e300;
  static thread_local Scratch<std::vector<int>> stack;
  stack.clear();
  stack.push_back(0);
  while (!stack.empty()) {
    const int at = stack.back();
    stack.pop_back();
    const TriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(at)];
    if (boxGap(node) >= bestGap) continue;
    if (node.count == 0) {
      // The nearer child last, so it is opened first and bounds the other.
      const int a = node.first, b = node.first + 1;
      const bool aNearer = boxGap(tree.nodes[static_cast<std::size_t>(a)]) <=
                           boxGap(tree.nodes[static_cast<std::size_t>(b)]);
      stack.push_back(aNearer ? b : a);
      stack.push_back(aNearer ? a : b);
      continue;
    }
    for (int k = node.first; k < node.first + node.count; ++k) {
      const int t = tree.order[static_cast<std::size_t>(k)];
      const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(t)];
      const Vec3 q = ClosestOnTri(p, m.points[static_cast<std::size_t>(v[0])],
                                  m.points[static_cast<std::size_t>(v[1])],
                                  m.points[static_cast<std::size_t>(v[2])]);
      const Vec3 d = q - p;
      const double gap = Dot(d, d);
      if (gap < bestGap) {
        bestGap = gap;
        best.tri = t;
        best.pos = q;
      }
    }
  }
  return best;
}

bool LineFirstHit(const std::vector<Vec3>& points,
                  const std::vector<std::array<int, 3>>& tris,
                  const TriangleTree& tree, const Vec3& from, const Vec3& dir,
                  double length, double* at, int* tri) {
  // The best so far bounds every box still to look in, so once one hit is
  // found only nearer boxes are opened.
  double best = length;
  int bestTri = -1;
  WalkLine(tree, from, dir, [&]() { return best; }, [&](int t) {
    const double d = LineMeetsTri(points, tris, t, from, dir);
    if (d > 0.0 && d <= best) {
      best = d;
      bestTri = t;
    }
    return false;
  });
  if (bestTri < 0) return false;
  *at = best;
  *tri = bestTri;
  return true;
}

Ground BuildGround(const Mesh& m, const Vec3& gravity) {
  Ground g;
  const std::size_t n = m.points.size();
  g.height.resize(n);
  g.area.assign(n, 0.0);
  g.lift.assign(n, 0.0);
  g.border.assign(n, 0);
  // A point with a face round it facing down: the underside meets it, so it
  // is a corner water runs round and drips from, never the bottom of a
  // hollow, however low it is.
  std::vector<char> overhang(n, 0);
  const double pull = Length(gravity);
  const Vec3 up = pull > 0.0 ? gravity * (-1.0 / pull) : Vec3{0.0, 1.0, 0.0};
  for (std::size_t p = 0; p < n; ++p) g.height[p] = Dot(m.points[p], up);
  for (std::size_t t = 0; t < m.tris.size(); ++t) {
    const std::array<int, 3>& v = m.tris[t];
    const double facing = Dot(m.normals[t], up);
    const double share = facing > 0.0 ? m.areas[t] * facing / 3.0 : 0.0;
    const double middle = (g.height[static_cast<std::size_t>(v[0])] +
                           g.height[static_cast<std::size_t>(v[1])] +
                           g.height[static_cast<std::size_t>(v[2])]) / 3.0;
    for (int e = 0; e < 3; ++e) {
      if (facing < -1e-6) overhang[static_cast<std::size_t>(v[e])] = 1;
      g.area[static_cast<std::size_t>(v[e])] += share;
      g.lift[static_cast<std::size_t>(v[e])] += share * middle;
      if (m.neighbours[t][e] < 0) {
        g.border[static_cast<std::size_t>(v[e])] = 1;
        g.border[static_cast<std::size_t>(v[(e + 1) % 3])] = 1;
      }
    }
  }
  // Downhill from every point, the steepest way, to where it can go no
  // lower, over ground facing up only: water that reaches a wall runs down
  // it and off, and is no hollow's. Strictly downhill, so rain on dead level
  // ground stays where it fell. Each point is walked once and the answer
  // handed back down the path it took; -1 is water that ran off.
  // Walked across walls as well, every drop on the sides of a box drained
  // to one point under it and shared its rain, and the pool in the bowl got
  // none.
  // ponytail: steepest descent point to point, so a scanned surface's dents
  // each keep their own rain; filling the dents first would pool it, if a
  // scan ever needs it.
  const int unknown = -2;
  g.sink.assign(n, unknown);
  g.catchment.assign(n, 0.0);
  g.next.assign(n, -1);
  std::vector<int> path;
  for (std::size_t p0 = 0; p0 < n; ++p0) {
    int p = static_cast<int>(p0);
    path.clear();
    int end = unknown;
    while (end == unknown) {
      const std::size_t i = static_cast<std::size_t>(p);
      if (g.sink[i] != unknown) {
        end = g.sink[i];
        break;
      }
      path.push_back(p);
      if (!(g.area[i] > 0.0)) {
        end = -1;
        break;
      }
      int lower = p;
      for (int k = m.pointAt[i]; k < m.pointAt[i + 1]; ++k) {
        const int t = m.pointTris[static_cast<std::size_t>(k)];
        for (int q : m.tris[static_cast<std::size_t>(t)]) {
          const double hq = g.height[static_cast<std::size_t>(q)];
          const double hl = g.height[static_cast<std::size_t>(lower)];
          if (hq < hl || (hq == hl && lower != p && q < lower)) lower = q;
        }
      }
      if (lower != p) g.next[i] = lower;
      if (lower == p) {
        // A low point on an open border is where water runs off the mesh,
        // not a hollow: a plane tilted 6 degrees drained each column of its
        // rain into the bottom border point, and Fill grew 148 pools there.
        // Nor is the lowest corner of a closed body: the whole top of the
        // user's tilted plank drained into its bottom corner, Fill shared
        // that rain among the 250 drops lying on it, and one running drop
        // swept them up into 5.5 ml (platonic_test_006, slot 688, frame 140;
        // 2026-09-29).
        end = g.border[i] || overhang[i] ? -1 : p;
      } else {
        p = lower;
      }
    }
    for (int q : path) g.sink[static_cast<std::size_t>(q)] = end;
  }
  for (std::size_t p = 0; p < n; ++p) {
    if (g.sink[p] >= 0) {
      g.catchment[static_cast<std::size_t>(g.sink[p])] += g.area[p];
    }
  }
  // Level tops, walked from their edges inwards, nearest first: a point of
  // ground facing up with a neighbour lower than it, from which water runs
  // off the object, is an edge; from there the walk goes on only over
  // neighbours at the same height that have none lower, which is the top
  // itself. Ties go to the lower point number, so the walk is the same on
  // every machine.
  const double level = kLevelTop;
  g.drains.assign(n, 0);
  g.toEdge.assign(n, -1);
  auto hasLower = [&](std::size_t i) {
    for (int k = m.pointAt[i]; k < m.pointAt[i + 1]; ++k) {
      const int t = m.pointTris[static_cast<std::size_t>(k)];
      for (int q : m.tris[static_cast<std::size_t>(t)]) {
        if (g.height[static_cast<std::size_t>(q)] < g.height[i] - level) {
          return true;
        }
      }
    }
    return false;
  };
  std::vector<double> far(n, 1e300);
  using Reach = std::pair<double, int>;
  std::priority_queue<Reach, std::vector<Reach>, std::greater<Reach>> open;
  for (std::size_t p = 0; p < n; ++p) {
    if (g.area[p] > 0.0 && g.sink[p] == -1 && hasLower(p)) {
      far[p] = 0.0;
      g.drains[p] = 1;
      open.push({0.0, static_cast<int>(p)});
    }
  }
  while (!open.empty()) {
    const Reach at = open.top();
    open.pop();
    const std::size_t i = static_cast<std::size_t>(at.second);
    if (at.first > far[i]) continue;
    for (int k = m.pointAt[i]; k < m.pointAt[i + 1]; ++k) {
      const int t = m.pointTris[static_cast<std::size_t>(k)];
      for (int q : m.tris[static_cast<std::size_t>(t)]) {
        const std::size_t j = static_cast<std::size_t>(q);
        if (j == i || !(g.area[j] > 0.0) ||
            std::fabs(g.height[j] - g.height[i]) > level || hasLower(j)) {
          continue;
        }
        const double d = at.first + Length(m.points[j] - m.points[i]);
        if (d < far[j] || (d == far[j] && at.second < g.toEdge[j])) {
          far[j] = d;
          g.toEdge[j] = at.second;
          g.drains[j] = 1;
          open.push({d, q});
        }
      }
    }
  }
  return g;
}

namespace {

// Calls `f` with every point sharing a triangle with point `p`, some of them
// more than once.
template <class F>
void EachNeighbour(const Mesh& m, int p, F f) {
  const std::size_t i = static_cast<std::size_t>(p);
  for (int k = m.pointAt[i]; k < m.pointAt[i + 1]; ++k) {
    const int t = m.pointTris[static_cast<std::size_t>(k)];
    for (int q : m.tris[static_cast<std::size_t>(t)]) {
      if (q != p) f(q);
    }
  }
}

// ponytail: a body whose flood passes this many points is taken as held, which
// a puddle a metre across on a fine mesh would reach; raise it if one does.
const int kMostFlooded = 1 << 16;

}  // namespace

Spill SpillFrom(const Mesh& m, const Ground& g, int tri, const Vec3& at,
                double reach, double volume, double stand) {
  Spill out;
  if (tri < 0 || tri >= static_cast<int>(m.tris.size()) || volume <= 0.0) {
    return out;
  }
  const std::vector<double>& h = g.height;

  // Visited marks by stamp, so no call clears a table the size of the mesh.
  static thread_local Marks seen;
  static thread_local Scratch<std::vector<int>> queue;
  struct Entry {
    double height, far;
    int point;
    bool operator>(const Entry& o) const {
      if (height != o.height) return height > o.height;
      if (far != o.far) return far > o.far;
      return point > o.point;
    }
  };
  static thread_local Scratch<std::vector<Entry>> heap;
  auto fresh = [&]() {
    seen.Begin(m.points.size());
  };

  // The lowest ground anywhere under the body, which is where its water
  // goes first. Not the lowest a walk downhill from its middle finds: a body
  // straddling a lip has a dent under one side and a fall under the other,
  // and the walk went into the dent and found the water held there while the
  // body was drawn reaching out over the fall.
  int start = -1;
  double best = 0.0;
  for (int v : m.tris[static_cast<std::size_t>(tri)]) {
    const Vec3 off = m.points[static_cast<std::size_t>(v)] - at;
    if (start < 0 || Dot(off, off) < best) {
      start = v;
      best = Dot(off, off);
    }
  }
  {
    fresh();
    const double reach2 = reach * reach;
    queue.clear();
    queue.push_back(start);
    seen.Set(static_cast<std::size_t>(start));
    // Level ground is a tie everywhere, and the nearest of the lowest is the
    // one that stays under the body. Taken by the mesh's numbering instead,
    // it was a point on the body's rim, and the flood from there reached the
    // open border of a table the body was nowhere near.
    int lowest = start;
    double nearest = best;
    for (std::size_t k = 0; k < queue.size(); ++k) {
      const int p = queue[k];
      const std::size_t pi = static_cast<std::size_t>(p);
      const std::size_t li = static_cast<std::size_t>(lowest);
      const Vec3 off = m.points[pi] - at;
      const double far = Dot(off, off);
      const bool nearer = far < nearest || (far == nearest && p < lowest);
      if (h[pi] < h[li] || (h[pi] == h[li] && nearer)) {
        lowest = p;
        nearest = far;
      }
      EachNeighbour(m, p, [&](int q) {
        const std::size_t qi = static_cast<std::size_t>(q);
        if (seen[qi]) return;
        const Vec3 to = m.points[qi] - at;
        if (Dot(to, to) > reach2) return;
        seen.Set(qi);
        queue.push_back(q);
      });
    }
    start = lowest;
  }

  fresh();
  heap.clear();
  const Vec3 from = m.points[static_cast<std::size_t>(start)];
  auto push = [&](int p) {
    const std::size_t i = static_cast<std::size_t>(p);
    if (seen[i]) return;
    seen.Set(i);
    heap.push_back(Entry{h[i], Dot(m.points[i] - from, m.points[i] - from), p});
    std::push_heap(heap.begin(), heap.end(), std::greater<Entry>());
  };
  push(start);

  const double bottom = h[static_cast<std::size_t>(start)];
  double top = bottom;   // the highest ground flooded so far
  int lip = start;
  double covered = 0.0, moment = 0.0, lift = 0.0, held = 0.0;
  // The lowest open border point flooded so far. A border is a lip at its own
  // height with nothing beyond, so the water runs off there once the flood
  // has to stand higher than that. Taken as a fall the moment the flood
  // touched one, every drop on a level plate whose nearest point was on the
  // rim poured towards it at the whole of gravity: three quarters of the
  // user's plate of 16 triangles, 757 streaks at frame 60 on ground that is
  // dead level (issue.c4d, 2026-10-02).
  int openLip = -1;
  for (int flooded = 0; !heap.empty() && flooded < kMostFlooded; ++flooded) {
    std::pop_heap(heap.begin(), heap.end(), std::greater<Entry>());
    const int v = heap.back().point;
    heap.pop_back();
    const std::size_t vi = static_cast<std::size_t>(v);
    if (openLip >= 0 &&
        h[vi] > h[static_cast<std::size_t>(openLip)] + stand) {
      out.spills = true;
      out.past = openLip;
      out.grade = 1.0;
      return out;
    }
    if (g.border[vi] && !(h[vi] < top - stand) &&
        (openLip < 0 || h[vi] < h[static_cast<std::size_t>(openLip)])) {
      openLip = v;
    }
    if (h[vi] < top - stand) {
      out.spills = true;
      out.past = v;
      const double run = Length(m.points[vi] -
                                m.points[static_cast<std::size_t>(lip)]);
      const double fall = h[static_cast<std::size_t>(lip)] - h[vi];
      out.grade = g.border[vi] ? 1.0 : (run > 0.0 ? fall / run : 1.0);
      if (out.grade > 1.0) out.grade = 1.0;
      if (out.grade < 0.0) out.grade = 0.0;
      return out;
    }
    // Below the highest ground flooded so far is beyond a lip: a dent the
    // water fills on its way, or the start of ground falling away, and which
    // it is only shows further on. So nothing there counts as holding the
    // body yet. Counted, a slope flooded sideways along its own contour and
    // called the water on it held.
    const bool beyond = h[vi] < top;
    if (h[vi] > top) {
      top = h[vi];
      lip = v;
    }
    covered += g.area[vi];
    moment += g.area[vi] * h[vi];
    lift += g.lift[vi];
    // The water stands at least its own height over the lowest ground, and
    // over the highest ground it has had to climb to get this far.
    const double level = top > bottom + stand ? top : bottom + stand;
    EachNeighbour(m, v, push);
    if (!beyond) {
      held = level * covered - moment;
      // Where something next to it falls away, held only by the ground as it
      // really stands. A point takes a third of every face round it as level
      // at its own height, which on a coarse slope is a lie: the user's
      // wedge, two triangles 27 cm across at 27 degrees, held 45 ml at its
      // low corner. Refused outright instead, next to ANY fall, the top of
      // the user's cube, two level triangles 25 cm across above four walls,
      // held no drop, and every one ran to a corner (cube_test_001).
      const bool falls =
          !heap.empty() &&
          (g.border[static_cast<std::size_t>(heap.front().point)] ||
           heap.front().height < top - stand);
      if (held >= volume && (!falls || level * covered - lift >= volume)) {
        return out;
      }
    }
  }
  // Ground with an open border that cannot hold it all: the rest runs off
  // there.
  if (openLip >= 0 && heap.empty()) {
    out.spills = true;
    out.past = openLip;
    out.grade = 1.0;
  }
  return out;
}

}  // namespace drippy
