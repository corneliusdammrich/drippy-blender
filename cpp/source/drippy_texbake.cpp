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

#include "drippy_texbake.h"

#include "drippy_fmath.h"
#include "drippy_pose.h"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace drippy {

// The texture bake's own steps, which BakeTexFrame runs; inside the engine, not
// a host's to call (the audit of 2026-11-24, F101).
// The rows of a texture in bands this tall: a band is the unit a host's
// threads take, and each lists the triangles reaching into it.
constexpr int kTexBand = 16;

// `out` sized for `layout` and `maps` and set to each map's empty value:
// dry, 0, and the flat normal.
void StartTexImages(const TexLayout& layout, const TexMaps& maps, TexImages* out);

// The rows from `rowFrom` up to `rowTo` of a frame into `out`, made ready by
// StartTexImages: every texel an island reaches asked at its samples, each
// sample where it lies on the mesh, and the samples inside averaged. A
// host's threads take bands of kTexBand rows, each writing only its own.
//   Wet: the wet map at that place on the planned mesh.
//   Height: where the water over that place on the pose ends, out along
//     the object's normal from the skin, over Max Height and at most 1;
//     looked for up to max(4 Max Height, 1 cm) out. Water across a gap,
//     on another surface, is not this place's (WaterOver in the .cpp).
//   Normal: that water's normal there in the object's tangent space.
void BakeTexRows(const TexLayout& layout, const TexFrameIn& in, const Settings& s,
                 const TexBakeOptions& o, const TexMaps& maps, int rowFrom, int rowTo, TexImages* out);

// Once every row is done: every island carried `border` texels outward a
// ring at a time, each new texel taking a neighbour's value (straight ones
// before diagonal ones), so filtering across a seam finds no empty value.
void TexMargin(int border, TexImages* out);

namespace {

// Barycentric weights of (px, py) in the triangle of texel corners `c`, and
// whether it lies inside, edges included.
bool InsideUv(const std::array<double, 6>& c, double px, double py, double w[3]) {
  const double area = (c[2] - c[0]) * (c[5] - c[1]) - (c[4] - c[0]) * (c[3] - c[1]);
  w[0] = ((c[2] - px) * (c[5] - py) - (c[4] - px) * (c[3] - py)) / area;
  w[1] = ((c[4] - px) * (c[1] - py) - (c[0] - px) * (c[5] - py)) / area;
  w[2] = 1.0 - w[0] - w[1];
  const double eps = -1e-9;
  return w[0] >= eps && w[1] >= eps && w[2] >= eps;
}

// The angle of triangle `t` at its corner `k`, for weighting what meets at a
// point as MikkTSpace does.
double CornerAngle(const Mesh& m, std::size_t t, int k) {
  const std::array<int, 3>& v = m.tris[t];
  const Vec3& p = m.points[static_cast<std::size_t>(v[static_cast<std::size_t>(k)])];
  const Vec3 a = m.points[static_cast<std::size_t>(v[static_cast<std::size_t>((k + 1) % 3)])] - p;
  const Vec3 b = m.points[static_cast<std::size_t>(v[static_cast<std::size_t>((k + 2) % 3)])] - p;
  const double la = Length(a), lb = Length(b);
  if (!(la > 0.0) || !(lb > 0.0)) return 0.0;
  return Acos(std::clamp(Dot(a, b) / (la * lb), -1.0, 1.0));
}

// Which corner of triangle `t` is point `p`.
int CornerOf(const Mesh& m, std::size_t t, int p) {
  for (int k = 0; k < 3; ++k) {
    if (m.tris[t][static_cast<std::size_t>(k)] == p) return k;
  }
  return 0;
}

// Any direction in the face, for a face whose UVs say none.
Vec3 AnyInFace(const Vec3& n) { return Normalized(AlongSurface(AnyAcross(n), n)); }

// What one sample says: how wet, how high the water over Max Height, and
// its normal in the tangent space, flat where there is none.
struct Answer {
  double wet = 0.0;
  double height = 0.0;
  double mask = 0.0;   // 1 under water, 0 dry
  Vec3 normal{0.0, 0.0, 1.0};
};

// Water this far above the skin at most is looked for: past a hanging
// drop's belly and well past any Max Height that makes sense.
double LookFrom(const TexBakeOptions& o) { return std::max(4.0 * o.maxHeight, 0.01); }

// The most faces of water a line out of one place crosses that are counted.
constexpr int kMostFaces = 16;

// How far above `p` the water over it ends, along the unit `n`, looking
// `reach` out: 0 where `p` is dry, with the triangle of the face it ends at
// in `tri` (-1 when none).
//
// The line goes out from the skin and counts the faces of the water it
// crosses: one whose outside faces back down the line is water entered, one
// facing along it water left; the water is wound with its outside out
// (every first hit from above on a floor of drops, mist and splashes faced
// up, 2026-10-03). `p` lies in as few bodies as the faces allow:
// - In water, the water over it ends where the count first falls to none,
//   the higher top of two bodies overlapping.
// - Out of it, the first body met is still this place's when it begins
//   nearer this place than the object's skin across the gap: the drawn
//   bodies stand off the surface under most of their water, up to a
//   millimetre on a 1.5 mm drop (measured 2026-10-03), and that gap is not
//   seen from outside. A body beginning nearer the skin across the gap is
//   that surface's: a ceiling over a wet floor baked the floor's water when
//   the line came from above (the review of 2026-10-03). Whether the body
//   is left before that skin does not decide it: water filling a narrow
//   groove reaches into the far wall and is still the near wall's (the
//   second review of 2026-10-03, TestWaterInAGrooveIsTheGrooves).
// Either way the water over it ends at the skin across the gap at most, and
// a top past that skin, inside the other wall, gives no face (`tri` -1).
double WaterOver(const TexWater& water, const Vec3& p, const Vec3& n, double reach, int* tri) {
  *tri = -1;
  double dist[kMostFaces];
  int hit[kMostFaces];
  bool leaving[kMostFaces];
  int count = 0;
  double gone = 0.0;
  while (count < kMostFaces) {
    double at = 0.0;
    int t = -1;
    if (!LineFirstHit(water.points, water.tris, water.tree, p + n * gone, n, reach - gone, &at, &t)) break;
    gone += at;
    const std::array<int, 3>& v = water.tris[static_cast<std::size_t>(t)];
    const Vec3& a = water.points[static_cast<std::size_t>(v[0])];
    const Vec3 outside = Cross(water.points[static_cast<std::size_t>(v[1])] - a,
                               water.points[static_cast<std::size_t>(v[2])] - a);
    dist[count] = gone;
    hit[count] = t;
    leaving[count] = Dot(outside, n) > 0.0;
    ++count;
    gone += 1e-9 + 1e-9 * reach;   // past this face
    if (gone >= reach) break;
  }
  if (count == 0) return 0.0;   // dry, and nothing over it
  // The object across the gap, if it is within reach: asked only now, since
  // most lines meet no water at all. A face meeting this one at a fold may
  // be met at once; only one further off counts.
  double across = reach;
  if (water.skin != nullptr) {
    double at = 0.0;
    int t = -1;
    const double off = 1e-6;
    if (LineFirstHit(*water.skin, *water.skinTree, p + n * off, n, reach - off, &at, &t) && at + off > 1e-5) {
      across = at + off;
    }
  }
  int sum = 0, low = 0;
  for (int i = 0; i < count; ++i) {
    sum += leaving[i] ? -1 : 1;
    low = std::min(low, sum);
  }
  const int start = -low;
  // Dry here, and the first water begins nearer the surface across the gap.
  if (start == 0 && dist[0] >= 0.5 * across) return 0.0;
  int inside = start;
  for (int i = 0; i < count; ++i) {
    inside += leaving[i] ? -1 : 1;
    if (inside != 0) continue;
    if (dist[i] <= across) *tri = hit[i];
    return std::min(dist[i], across);
  }
  return start > 0 ? std::min(reach, across) : 0.0;
}

// The sample at weights `w` of triangle `f`. `stamps`, where given, are the
// wet map's stamps gathered for a patch around it (WetStampsNear), which
// answer as the map does.
Answer Ask(const TexFrameIn& in, const Settings& s, const TexBakeOptions& o, const TexMaps& maps,
           std::size_t f, const double w[3], const std::vector<int>* stamps = nullptr) {
  Answer a;
  auto mix = [&](const Mesh& m) {
    const std::array<int, 3>& v = m.tris[f];
    return m.points[static_cast<std::size_t>(v[0])] * w[0] + m.points[static_cast<std::size_t>(v[1])] * w[1] +
           m.points[static_cast<std::size_t>(v[2])] * w[2];
  };
  if (maps.wet && in.wet != nullptr) {
    a.wet = stamps != nullptr ? WetnessFrom(*in.wet, *stamps, mix(*in.planned), in.planned->normals[f], in.t, s)
                              : WetnessAt(*in.wet, mix(*in.planned), in.planned->normals[f], in.t, s);
  }
  if ((maps.height || maps.normal || maps.mask) && in.water != nullptr && in.frames != nullptr &&
      !in.water->tris.empty()) {
    const std::array<Vec3, 3>& cn = in.frames->normal[f];
    const std::array<Vec3, 3>& ct = in.frames->tangent[f];
    const Vec3 N = Normalized(cn[0] * w[0] + cn[1] * w[1] + cn[2] * w[2]);
    const Vec3 T = ct[0] * w[0] + ct[1] * w[1] + ct[2] * w[2];
    const std::size_t heaviest = w[0] >= w[1] && w[0] >= w[2] ? 0 : (w[1] >= w[2] ? 1 : 2);
    const Vec3 B = Cross(N, T) * in.frames->sign[f][heaviest];
    const Vec3 P = mix(*in.pose);
    int tri = -1;
    const double h = WaterOver(*in.water, P, N, LookFrom(o), &tri);
    if (h > 0.0) {
      a.height = std::min(h / std::max(o.maxHeight, 1e-12), 1.0);
      a.mask = 1.0;
      if (tri >= 0) {
        const std::array<int, 3>& v = in.water->tris[static_cast<std::size_t>(tri)];
        double b[3];
        Barycentric(in.water->points[static_cast<std::size_t>(v[0])],
                    in.water->points[static_cast<std::size_t>(v[1])],
                    in.water->points[static_cast<std::size_t>(v[2])], P + N * h, b);
        Vec3 W = in.water->normals[static_cast<std::size_t>(v[0])] * b[0] +
                 in.water->normals[static_cast<std::size_t>(v[1])] * b[1] +
                 in.water->normals[static_cast<std::size_t>(v[2])] * b[2];
        // The top the water is left by faces out along N; a point normal
        // bent past the face by a sharp neighbour is turned back.
        if (Dot(W, N) < 0.0) W = W * -1.0;
        const Vec3 ts{Dot(W, T), Dot(W, B), Dot(W, N)};
        if (Length(ts) > 0.0) a.normal = Normalized(ts);
      }
    }
  }
  return a;
}

}  // namespace

TexLayout BuildTexLayout(const Mesh& m, const std::vector<std::array<float, 6>>& uv,
                         const std::vector<int>& group, int which, int size, bool antialias) {
  TexLayout L;
  L.size = std::max(size, 1);
  L.antialias = antialias;
  L.uv.assign(m.tris.size(), std::array<double, 6>{});
  L.baked.assign(m.tris.size(), 0);
  L.texel.assign(m.tris.size(), 0.0);
  L.bands.assign(static_cast<std::size_t>((L.size + kTexBand - 1) / kTexBand), {});
  for (std::size_t f = 0; f < m.tris.size(); ++f) {
    const std::size_t host = f < m.hostFace.size() ? static_cast<std::size_t>(m.hostFace[f]) : f;
    if (host >= uv.size()) continue;
    if (!group.empty() && (host >= group.size() || group[host] != which)) continue;
    std::array<double, 6> c{};
    bool finite = true;
    for (std::size_t k = 0; k < 6; ++k) {
      c[k] = static_cast<double>(uv[host][k]) * L.size;
      finite = finite && std::isfinite(c[k]);
    }
    const double area = (c[2] - c[0]) * (c[5] - c[1]) - (c[4] - c[0]) * (c[3] - c[1]);
    if (!finite || !(std::fabs(area) > 1e-12)) continue;
    const double lo = std::min({c[1], c[3], c[5]}), hi = std::max({c[1], c[3], c[5]});
    const double left = std::min({c[0], c[2], c[4]}), right = std::max({c[0], c[2], c[4]});
    if (hi < 0.0 || lo >= L.size || right < 0.0 || left >= L.size) continue;
    L.uv[f] = c;
    L.baked[f] = 1;
    L.texel[f] = f < m.areas.size() ? std::sqrt(m.areas[f] / (0.5 * std::fabs(area))) : 0.0;
    // The rows it reaches, and the row of texel corners above its lowest,
    // which the band below shares: with antialiasing a texel is asked at its
    // corners.
    // Held to the image before the conversion: a corner at 1e12 overflowed
    // it and the face reached no row (the audit of 2026-11-24, F84).
    const double rows = static_cast<double>(L.size);
    const int y0 = std::max(0, ToInt(std::ceil(std::clamp(lo, -1.0, rows + 1.0))) - 1);
    const int y1 = std::min(L.size - 1, ToInt(std::floor(std::clamp(hi, -1.0, rows + 1.0))));
    for (int b = y0 / kTexBand; b <= y1 / kTexBand; ++b) {
      L.bands[static_cast<std::size_t>(b)].push_back(static_cast<int>(f));
    }
  }
  return L;
}

TexFrames BuildTexFrames(const Mesh& m, const TexLayout& L, const std::vector<int>& group,
                         const std::vector<double>& smoothDegrees) {
  const std::size_t n = m.tris.size();
  TexFrames out;
  out.normal.assign(n, {});
  out.tangent.assign(n, {});
  out.sign.assign(n, {{1.0, 1.0, 1.0}});
  auto groupOf = [&](std::size_t t) {
    const std::size_t host = t < m.hostFace.size() ? static_cast<std::size_t>(m.hostFace[t]) : t;
    return group.empty() || host >= group.size() ? 0 : group[host];
  };
  // Past this cosine two faces are smoothed together: none at 0 degrees,
  // all at 180.
  auto within = [&](int g) {
    double deg = 180.0;
    if (!smoothDegrees.empty()) {
      deg = smoothDegrees[static_cast<std::size_t>(
          std::clamp(g, 0, static_cast<int>(smoothDegrees.size()) - 1))];
    }
    return deg <= 0.0 ? 2.0 : (deg >= 180.0 ? -2.0 : Cos(Radians(deg)));
  };
  // Each face's own tangent and sign from its UVs: along u in the face's
  // plane, and which way v runs against cross(normal, tangent).
  std::vector<Vec3> faceT(n, Vec3{1.0, 0.0, 0.0});
  std::vector<double> faceSign(n, 1.0);
  for (std::size_t t = 0; t < n; ++t) {
    if (!L.baked[t]) continue;
    const std::array<int, 3>& v = m.tris[t];
    const Vec3& p0 = m.points[static_cast<std::size_t>(v[0])];
    const Vec3 e1 = m.points[static_cast<std::size_t>(v[1])] - p0;
    const Vec3 e2 = m.points[static_cast<std::size_t>(v[2])] - p0;
    const std::array<double, 6>& c = L.uv[t];
    const double du1 = c[2] - c[0], dv1 = c[3] - c[1], du2 = c[4] - c[0], dv2 = c[5] - c[1];
    const double r = du1 * dv2 - du2 * dv1;
    const Vec3& nf = m.normals[t];
    faceT[t] = AnyInFace(nf);
    if (!(std::fabs(r) > 1e-20)) continue;
    const Vec3 T = (e1 * dv2 - e2 * dv1) * (1.0 / r);
    const Vec3 B = (e2 * du1 - e1 * du2) * (1.0 / r);
    const Vec3 inPlane = T - nf * Dot(nf, T);
    if (Length(inPlane) > 0.0) faceT[t] = Normalized(inPlane);
    faceSign[t] = Dot(Cross(nf, faceT[t]), B) < 0.0 ? -1.0 : 1.0;
  }
  // Corner normals: the faces of the same object at the point within the
  // smoothing angle of this one, weighted by their angle there.
  for (std::size_t t = 0; t < n; ++t) {
    if (!L.baked[t]) continue;
    const int g = groupOf(t);
    const double least = within(g);
    for (std::size_t k = 0; k < 3; ++k) {
      const int p = m.tris[t][k];
      Vec3 sum{};
      for (int i = m.pointAt[static_cast<std::size_t>(p)]; i < m.pointAt[static_cast<std::size_t>(p) + 1]; ++i) {
        const std::size_t o = static_cast<std::size_t>(m.pointTris[static_cast<std::size_t>(i)]);
        if (groupOf(o) != g) continue;
        if (o != t && Dot(m.normals[o], m.normals[t]) < least) continue;
        sum = sum + m.normals[o] * CornerAngle(m, o, CornerOf(m, o, p));
      }
      out.normal[t][k] = Length(sum) > 0.0 ? Normalized(sum) : m.normals[t];
    }
  }
  // Corner tangents: the faces sharing this corner's point, UV, sign and
  // normal, weighted by angle, then made square to the corner's normal.
  for (std::size_t t = 0; t < n; ++t) {
    if (!L.baked[t]) continue;
    const int g = groupOf(t);
    for (std::size_t k = 0; k < 3; ++k) {
      const int p = m.tris[t][k];
      const Vec3& nc = out.normal[t][k];
      const double u = L.uv[t][2 * k], w = L.uv[t][2 * k + 1];
      Vec3 sum{};
      for (int i = m.pointAt[static_cast<std::size_t>(p)]; i < m.pointAt[static_cast<std::size_t>(p) + 1]; ++i) {
        const std::size_t o = static_cast<std::size_t>(m.pointTris[static_cast<std::size_t>(i)]);
        if (!L.baked[o] || groupOf(o) != g || faceSign[o] != faceSign[t]) continue;
        const std::size_t ko = static_cast<std::size_t>(CornerOf(m, o, p));
        if (L.uv[o][2 * ko] != u || L.uv[o][2 * ko + 1] != w) continue;
        if (Length(out.normal[o][ko] - nc) > 1e-6) continue;
        sum = sum + faceT[o] * CornerAngle(m, o, static_cast<int>(ko));
      }
      Vec3 tc = sum - nc * Dot(nc, sum);
      if (!(Length(tc) > 1e-12)) tc = faceT[t] - nc * Dot(nc, faceT[t]);
      if (!(Length(tc) > 1e-12)) tc = AnyInFace(nc);
      out.tangent[t][k] = Normalized(tc);
      out.sign[t][k] = faceSign[t];
    }
  }
  return out;
}

TexWater BuildTexWater(const Surface& lying, const Mesh* skin, const ForParts& threads,
                       std::shared_ptr<const TriangleTree> skinTree) {
  TexWater w;
  if (skin != nullptr && !skin->tris.empty()) {
    w.skin = skin;
    w.skinTree = skinTree != nullptr ? std::move(skinTree)
                                     : std::make_shared<const TriangleTree>(BuildTriangleTree(*skin, threads));
  }
  w.points = lying.points;
  w.tris = lying.tris;
  w.centres.resize(lying.tris.size());
  w.normals.assign(lying.points.size(), Vec3{});
  for (std::size_t t = 0; t < lying.tris.size(); ++t) {
    const std::array<int, 3>& v = lying.tris[t];
    const Vec3& a = lying.points[static_cast<std::size_t>(v[0])];
    const Vec3& b = lying.points[static_cast<std::size_t>(v[1])];
    const Vec3& c = lying.points[static_cast<std::size_t>(v[2])];
    w.centres[t] = (a + b + c) * (1.0 / 3.0);
    const Vec3 area = Cross(b - a, c - a);   // twice the area, along the face
    for (int k : v) w.normals[static_cast<std::size_t>(k)] = w.normals[static_cast<std::size_t>(k)] + area;
  }
  for (Vec3& n : w.normals) n = Length(n) > 0.0 ? Normalized(n) : Vec3{};
  w.tree = BuildTriangleTree(w.points, w.tris, w.centres, threads);
  return w;
}

void StartTexImages(const TexLayout& L, const TexMaps& maps, TexImages* out) {
  const std::size_t n = static_cast<std::size_t>(L.size) * static_cast<std::size_t>(L.size);
  out->size = L.size;
  out->wet.assign(maps.wet ? n : 0, 0.0f);
  out->height.assign(maps.height ? n : 0, 0.0f);
  out->mask.assign(maps.mask ? n : 0, 0.0f);
  out->normal.clear();
  if (maps.normal) {
    out->normal.resize(3 * n);
    for (std::size_t i = 0; i < n; ++i) {
      out->normal[3 * i] = 0.5f;
      out->normal[3 * i + 1] = 0.5f;
      out->normal[3 * i + 2] = 1.0f;
    }
  }
  out->covered.assign(n, 0);
}

namespace {

// One texel's answers summed, `count` of them, onto `out` at texel `k`.
void PutTexel(const TexMaps& maps, const TexBakeOptions& o, double wet, double height, double mask,
              const Vec3& normal, int count, std::size_t k, TexImages* out) {
  out->covered[k] = 1;
  if (maps.wet) out->wet[k] = static_cast<float>(wet / count);
  if (maps.height) out->height[k] = static_cast<float>(height / count);
  if (maps.mask) out->mask[k] = 2.0 * mask >= count ? 1.0f : 0.0f;   // half the texel or more
  if (maps.normal) {
    const Vec3 n = Length(normal) > 0.0 ? Normalized(normal) : Vec3{0.0, 0.0, 1.0};
    const double g = 0.5 + 0.5 * n.y;
    out->normal[3 * k] = static_cast<float>(0.5 + 0.5 * n.x);
    out->normal[3 * k + 1] = static_cast<float>(o.directX ? 1.0 - g : g);
    out->normal[3 * k + 2] = static_cast<float>(0.5 + 0.5 * n.z);
  }
}

// The triangle's texel corners (x, y), with x and y whole numbers, inside
// the rectangle [x0, x1] by [y0, y1] and inside the triangle `c`, handed to
// `visit` with their weights; and the texel centres (x + 0.5, y + 0.5) the
// same way when `centres`.
template <class Visit>
void EachPoint(const std::array<double, 6>& c, bool centres, int x0, int x1, int y0, int y1, Visit visit) {
  const double off = centres ? 0.5 : 0.0;
  // Each bound held to the rectangle before it becomes an int, which a UV far
  // outside the square overflowed (F84).
  const auto in = [](double v, int a, int b) { return std::clamp(v, a - 1.0, b + 1.0); };
  const int px0 = std::max(x0, ToInt(std::ceil(in(std::min({c[0], c[2], c[4]}) - off, x0, x1))));
  const int px1 = std::min(x1, ToInt(std::floor(in(std::max({c[0], c[2], c[4]}) - off, x0, x1))));
  const int py0 = std::max(y0, ToInt(std::ceil(in(std::min({c[1], c[3], c[5]}) - off, y0, y1))));
  const int py1 = std::min(y1, ToInt(std::floor(in(std::max({c[1], c[3], c[5]}) - off, y0, y1))));
  for (int y = py0; y <= py1; ++y) {
    for (int x = px0; x <= px1; ++x) {
      double b[3];
      if (InsideUv(c, x + off, y + off, b)) visit(x, y, b);
    }
  }
}

}  // namespace

void BakeTexRows(const TexLayout& L, const TexFrameIn& in, const Settings& s, const TexBakeOptions& o,
                 const TexMaps& maps, int rowFrom, int rowTo, TexImages* out) {
  rowFrom = std::max(rowFrom, 0);
  rowTo = std::min(rowTo, L.size);
  const int w = L.size;
  const std::size_t uw = static_cast<std::size_t>(w);
  // With antialiasing a texel is the mean of its four corners, each corner
  // shared by the four texels meeting there, so a texel's whole area is
  // asked at about one question a texel; asking four places of its own, as
  // this was first written, asked four times as many. Without it a texel is
  // asked at its centre. Either way the points of a band are asked in tiles,
  // the wet map's stamps gathered once a tile (the speed round of
  // 2026-10-03).
  const bool corners = L.antialias;
  const int across = corners ? w + 1 : w;
  constexpr int kTile = 6;
  struct Point {
    int face = -1;
    double b[3] = {0.0, 0.0, 0.0};
  };
  for (int band0 = rowFrom - rowFrom % kTexBand; band0 < rowTo; band0 += kTexBand) {
    const int y0 = std::max(band0, rowFrom), y1 = std::min(band0 + kTexBand, rowTo);
    const int rows = corners ? y1 - y0 + 1 : y1 - y0;
    const std::size_t ua = static_cast<std::size_t>(across);
    // Where each point lies: the first face to reach it.
    std::vector<Point> point(static_cast<std::size_t>(rows) * ua);
    for (int f : L.bands[static_cast<std::size_t>(band0 / kTexBand)]) {
      EachPoint(L.uv[static_cast<std::size_t>(f)], !corners, 0, across - 1, y0, y0 + rows - 1,
                [&](int x, int y, const double b[3]) {
                  Point& q = point[static_cast<std::size_t>(y - y0) * ua + static_cast<std::size_t>(x)];
                  if (q.face >= 0) return;
                  q.face = f;
                  q.b[0] = b[0];
                  q.b[1] = b[1];
                  q.b[2] = b[2];
                });
    }
    // The points asked, a tile at a time.
    std::vector<Answer> answer(point.size());
    std::vector<int> stamps;
    std::vector<std::size_t> inTile;
    for (int ty = 0; ty < rows; ty += kTile) {
    for (int tx = 0; tx < across; tx += kTile) {
      inTile.clear();
      Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
      double texel = 0.0;   // the most a texel spans on the object, of the faces in the tile
      for (int y = ty; y < std::min(ty + kTile, rows); ++y) {
        for (int x = tx; x < std::min(tx + kTile, across); ++x) {
          const std::size_t i = static_cast<std::size_t>(y) * ua + static_cast<std::size_t>(x);
          const Point& q = point[i];
          if (q.face < 0) continue;
          inTile.push_back(i);
          if (maps.wet && in.wet != nullptr) {
            texel = std::max(texel, L.texel[static_cast<std::size_t>(q.face)]);
            const std::array<int, 3>& v = in.planned->tris[static_cast<std::size_t>(q.face)];
            const Vec3 at = in.planned->points[static_cast<std::size_t>(v[0])] * q.b[0] +
                            in.planned->points[static_cast<std::size_t>(v[1])] * q.b[1] +
                            in.planned->points[static_cast<std::size_t>(v[2])] * q.b[2];
            lo = Vec3{std::min(lo.x, at.x), std::min(lo.y, at.y), std::min(lo.z, at.z)};
            hi = Vec3{std::max(hi.x, at.x), std::max(hi.y, at.y), std::max(hi.z, at.z)};
          }
        }
      }
      if (inTile.empty()) continue;
      // Gathered for the tile, unless its points lie further apart than a
      // tile can span on one face: a tile across two UV islands, whose
      // points lie anywhere on the object, gathered half the shower and a
      // 2048 bake took 17 times as long (measured); such a tile is asked
      // point by point. So is one where gathering costs more than asking:
      // on a big object or a small texture a tile spans centimetres, and an
      // 8 m wall baked slower at 256 than at 1024 (the audit of 2026-10-04).
      const std::vector<int>* gathered = nullptr;
      const double radius = Length(hi - lo) * 0.5;
      if (maps.wet && in.wet != nullptr && radius <= kTile * texel &&
          WetGatherPays(*in.wet, radius, inTile.size())) {
        WetStampsNear(*in.wet, (lo + hi) * 0.5, radius, in.t, s, &stamps);
        gathered = &stamps;
      }
      for (std::size_t i : inTile) {
        answer[i] = Ask(in, s, o, maps, static_cast<std::size_t>(point[i].face), point[i].b, gathered);
      }
    }
    }
    // The texels.
    for (int y = y0; y < y1; ++y) {
      for (int x = 0; x < w; ++x) {
        double wet = 0.0, height = 0.0, mask = 0.0;
        Vec3 normal{};
        int count = 0;
        const int reach = corners ? 2 : 1;
        for (int dy = 0; dy < reach; ++dy) {
          for (int dx = 0; dx < reach; ++dx) {
            const std::size_t i = static_cast<std::size_t>(y + dy - y0) * ua + static_cast<std::size_t>(x + dx);
            if (point[i].face < 0) continue;
            wet += answer[i].wet;
            height += answer[i].height;
            mask += answer[i].mask;
            normal = normal + answer[i].normal;
            ++count;
          }
        }
        if (count > 0) {
          PutTexel(maps, o, wet, height, mask, normal, count, static_cast<std::size_t>(y) * uw + static_cast<std::size_t>(x),
                   out);
        }
      }
    }
  }
}

void TexMargin(int border, TexImages* out) {
  const int w = out->size;
  if (w <= 0 || border <= 0) return;
  const std::size_t uw = static_cast<std::size_t>(w);
  static const int kAround[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
  std::vector<std::uint8_t> done(out->covered);
  std::vector<std::uint8_t> claimed(done.size(), 0);
  // Only covered texels with an empty one beside them start the rings: the
  // others claim nothing, and listing every covered texel took 537 MB at
  // 8192 (the audit of 2026-10-04). Four bytes a texel: 8192 squared fits.
  std::vector<std::uint32_t> front;
  for (std::size_t k = 0; k < done.size(); ++k) {
    if (!done[k]) continue;
    const int x = static_cast<int>(k % uw), y = static_cast<int>(k / uw);
    for (const auto& d : kAround) {
      const int nx = x + d[0], ny = y + d[1];
      if (nx < 0 || ny < 0 || nx >= w || ny >= w) continue;
      if (!done[static_cast<std::size_t>(ny) * uw + static_cast<std::size_t>(nx)]) {
        front.push_back(static_cast<std::uint32_t>(k));
        break;
      }
    }
  }
  for (int ring = 0; ring < border && !front.empty(); ++ring) {
    std::vector<std::uint32_t> next;
    for (std::size_t k : front) {
      const int x = static_cast<int>(k % uw), y = static_cast<int>(k / uw);
      for (const auto& d : kAround) {
        const int nx = x + d[0], ny = y + d[1];
        if (nx < 0 || ny < 0 || nx >= w || ny >= w) continue;
        const std::size_t j = static_cast<std::size_t>(ny) * uw + static_cast<std::size_t>(nx);
        if (done[j] || claimed[j]) continue;
        claimed[j] = 1;
        next.push_back(static_cast<std::uint32_t>(j));
      }
    }
    // Each new texel from its first neighbour done before this ring, in the
    // order of kAround, so its value does not hang on the order of `next`.
    for (std::size_t j : next) {
      const int x = static_cast<int>(j % uw), y = static_cast<int>(j / uw);
      for (const auto& d : kAround) {
        const int nx = x + d[0], ny = y + d[1];
        if (nx < 0 || ny < 0 || nx >= w || ny >= w) continue;
        const std::size_t from = static_cast<std::size_t>(ny) * uw + static_cast<std::size_t>(nx);
        if (!done[from]) continue;
        if (!out->wet.empty()) out->wet[j] = out->wet[from];
        if (!out->height.empty()) out->height[j] = out->height[from];
        if (!out->mask.empty()) out->mask[j] = out->mask[from];
        if (!out->normal.empty()) {
          for (std::size_t c = 0; c < 3; ++c) out->normal[3 * j + c] = out->normal[3 * from + c];
        }
        break;
      }
    }
    for (std::size_t j : next) done[j] = 1;
    front.swap(next);
  }
}

bool BakeTexFrame(const TexLayout& L, const TexFrameIn& in, const Settings& s, const TexBakeOptions& o,
                  const TexMaps& maps, TexImages* out, const ForParts& threads,
                  const std::function<bool()>& stop) {
  StartTexImages(L, maps, out);
  std::atomic<bool> stopped{false};
  InParts(threads, L.bands.size(), 1, [&](std::size_t a, std::size_t b) {
    for (std::size_t band = a; band < b; ++band) {
      if (stopped.load() || (stop && stop())) {
        stopped = true;
        return;
      }
      BakeTexRows(L, in, s, o, maps, static_cast<int>(band) * kTexBand, static_cast<int>(band + 1) * kTexBand, out);
    }
  });
  if (stopped.load()) return false;
  TexMargin(o.border, out);
  return true;
}

double TexOverlap(const TexLayout& L, int cells) {
  if (L.size <= 0 || cells <= 0) return 0.0;
  std::vector<std::uint8_t> count(static_cast<std::size_t>(cells) * static_cast<std::size_t>(cells), 0);
  const double scale = static_cast<double>(cells) / L.size;
  for (std::size_t f = 0; f < L.uv.size(); ++f) {
    if (!L.baked[f]) continue;
    std::array<double, 6> c = L.uv[f];
    for (double& v : c) v *= scale;
    const int x0 = std::max(0, ToInt(std::floor(std::min({c[0], c[2], c[4]}))));
    const int x1 = std::min(cells - 1, ToInt(std::floor(std::max({c[0], c[2], c[4]}))));
    const int y0 = std::max(0, ToInt(std::floor(std::min({c[1], c[3], c[5]}))));
    const int y1 = std::min(cells - 1, ToInt(std::floor(std::max({c[1], c[3], c[5]}))));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        double w[3];
        // Strictly inside, so a centre on an edge two faces share counts once.
        if (InsideUv(c, x + 0.5, y + 0.5, w) && w[0] > 1e-9 && w[1] > 1e-9 && w[2] > 1e-9) {
          std::uint8_t& n = count[static_cast<std::size_t>(y) * static_cast<std::size_t>(cells) +
                                  static_cast<std::size_t>(x)];
          if (n < 2) ++n;
        }
      }
    }
  }
  std::size_t covered = 0, twice = 0;
  for (std::uint8_t n : count) {
    covered += n >= 1;
    twice += n >= 2;
  }
  return covered == 0 ? 0.0 : static_cast<double>(twice) / static_cast<double>(covered);
}

}  // namespace drippy
