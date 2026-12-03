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

// Where a moving mesh stands at any moment, where a falling drop comes down
// on it, and how much rain reaches a place on it: what the planning of the
// water and the planning of the splashes both ask. Internal: a host never
// includes it.
//
// These lived inside drippy_core.cpp, so the two splash passes that ask them
// lived there too, and splash planning reached the pose through untyped
// callbacks (the audit of 2026-09-24).
#pragma once

#include "drippy_core.h"
#include "drippy_internal.h"
#include "drippy_mesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <vector>

namespace drippy {

// Where p lies in the triangle a, b, c, as weights on its corners, measured
// in the triangle's plane. A triangle of no area gives its middle.
inline void Barycentric(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& p,
                 double w[3]) {
  const Vec3 v0 = b - a, v1 = c - a, v2 = p - a;
  const double d00 = Dot(v0, v0), d01 = Dot(v0, v1), d11 = Dot(v1, v1);
  const double d20 = Dot(v2, v0), d21 = Dot(v2, v1);
  const double den = d00 * d11 - d01 * d01;
  if (!(den > 0.0)) {
    w[0] = w[1] = w[2] = 1.0 / 3.0;
    return;
  }
  w[1] = (d11 * d20 - d01 * d21) / den;
  w[2] = (d00 * d21 - d01 * d20) / den;
  w[0] = 1.0 - w[1] - w[2];
}

// Three unit directions fixed to a triangle: along its first edge, across
// it, and out of it along `n`. False where it has no edge or no normal.
struct TriFrame {
  Vec3 u, w, n;
};

inline bool FrameOf(const Vec3& a, const Vec3& b, const Vec3& n, TriFrame* f) {
  Vec3 u = b - a;
  u = AlongSurface(u, n);
  const double len = Length(u);
  if (!(len > 0.0) || !(Length(n) > 0.0)) return false;
  f->n = n;
  f->u = u * (1.0 / len);
  f->w = Cross(n, f->u);
  return true;
}

// A direction on one frame, the same on another: how a triangle turned
// between the plan and the pose carries what lies on it.
inline Vec3 Carry(const TriFrame& from, const TriFrame& to, const Vec3& v) {
  return to.u * Dot(from.u, v) + to.w * Dot(from.w, v) + to.n * Dot(from.n, v);
}

// The face normal of three corners, or nothing where they have no area.
inline Vec3 FaceNormal(const Vec3& a, const Vec3& b, const Vec3& c) {
  const Vec3 x = Cross(b - a, c - a);
  const double len = Length(x);
  return len > 0.0 ? x * (1.0 / len) : Vec3{};
}

inline bool SamePoint(const Vec3& a, const Vec3& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z;
}


// `v` turned by `angle` about the unit `axis`.
inline Vec3 Turn(const Vec3& v, const Vec3& axis, double angle) {
  const double c = Cos(angle), sn = Sin(angle);
  return v * c + Cross(axis, v) * sn + axis * (Dot(axis, v) * (1.0 - c));
}



// Where a moving mesh stands, for the plan: the samples the host hands, what
// each triangle's water feels in them, and where water leaving the surface
// leaves from. docs/superpowers/specs/2026-09-19-moving-meshes-design.md.
//
// Everything here counts in SAMPLES of the motion, `subframes` to a frame,
// numbered from 0 at the first frame of the range. With one subframe a
// sample is a frame.
//
// A few samples are kept, since a step asks for three around its own and
// mist landing ahead asks for others. None of it is used without a motion.
class PoseSource {
 public:
  PoseSource(const Mesh& planned, const Settings& s, const MeshMotion& motion,
             double t0)
      : m_(planned), s_(s), motion_(motion), t0_(t0),
        n_(motion.Subframes()),
        last_((s.frameEnd - s.frameStart) * motion.Subframes()) {}

  int Subframes() const { return n_; }

  // The sample a moment on the display clock sees: the nearest, within the
  // range.
  int SampleAt(double displayT) const {
    const double j =
        std::floor((displayT * s_.fps - s_.frameStart) * n_ + 0.5);
    if (j <= 0.0) return 0;
    if (j >= last_) return last_;
    return static_cast<int>(j);
  }

  // Before the range, where the object stands still in its first pose.
  bool Warming(double displayT) const { return displayT < t0_ - 1e-9; }

  const std::vector<Vec3>& Points(int sample) { return Keep(sample).points; }

  const Mesh& Posed(int sample) {
    Kept& k = Keep(sample);
    if (!k.posed) k.posed.reset(new Mesh(PosedMesh(m_, k.points)));
    return *k.posed;
  }

  // What water on `tri` at `pos` feels at `sample`: world gravity less the
  // skin's acceleration there, turned into the triangle's planned space, per
  // simulated second squared. World gravity itself, to the bit, where the
  // triangle stands exactly where it was planned and nothing accelerates.
  Vec3 Felt(int sample, bool warming, int tri, const Vec3& pos) {
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    Vec3 acc[3];
    bool still = true;
    if (!warming) Accelerations(sample, tri, acc, &still);
    const std::vector<Vec3>& here = Points(sample);
    for (int k = 0; k < 3 && still; ++k) {
      const std::size_t i = static_cast<std::size_t>(v[k]);
      still = SamePoint(here[i], m_.points[i]);
    }
    if (still) return s_.gravity;
    const Vec3& a = m_.points[static_cast<std::size_t>(v[0])];
    const Vec3& b = m_.points[static_cast<std::size_t>(v[1])];
    const Vec3& c = m_.points[static_cast<std::size_t>(v[2])];
    double w[3];
    Barycentric(a, b, c, pos, w);
    Vec3 x = s_.gravity;
    if (!warming) x = x - (acc[0] * w[0] + acc[1] * w[1] + acc[2] * w[2]);
    TriFrame planned, posed;
    const Vec3 pa = here[static_cast<std::size_t>(v[0])];
    const Vec3 pb = here[static_cast<std::size_t>(v[1])];
    const Vec3 pc = here[static_cast<std::size_t>(v[2])];
    if (!FrameOf(a, b, m_.normals[static_cast<std::size_t>(tri)], &planned) ||
        !FrameOf(pa, pb, FaceNormal(pa, pb, pc), &posed)) {
      return x;
    }
    return Carry(posed, planned, x);
  }

  // Whether anything anywhere on the object accelerates at `sample`.
  //
  // For the pass that asks which lying water a surface throws off: where
  // nothing accelerates, every bead feels exactly what it would feel on an
  // object standing in that pose for ever, so nothing there can be thrown
  // and the whole sample is skipped for one walk over the points. That is
  // what makes the feature free on a mesh that does not move, and it is
  // exact rather than a bound, so it can never skip a sample that would
  // have thrown something.
  bool Accelerates(int sample) {
    if (last_ <= 0) return false;
    const int j0 = sample > 0 ? sample - 1 : sample;
    const int j2 = sample < last_ ? sample + 1 : sample;
    if (j0 == j2) return false;
    // Safe as references: eight samples are kept and the least recently
    // used is the one evicted, so asking for three in a row cannot throw
    // away one of those three.
    const std::vector<Vec3>& was = Points(j0);
    const std::vector<Vec3>& at = Points(sample);
    const std::vector<Vec3>& now = Points(j2);
    for (std::size_t i = 0; i < now.size(); ++i) {
      if (!SamePoint(was[i] + now[i], at[i] * 2.0)) return true;
    }
    return false;
  }

  // How fast the skin at `pos` on `tri` moves at `sample`, in metres per
  // display second: the speed the triangle's own turn and slide give it
  // there (`ScrewOf`), taken on the steps either side and met in the middle,
  // one-sided at the ends of the range, and nothing while warming. Exactly
  // nothing where it stands still. The chord between the samples either
  // side read a wheel turning 48 degrees a frame 11 per cent slow.
  Vec3 SkinSpeed(int sample, bool warming, int tri, const Vec3& pos) {
    if (warming || last_ <= 0) return Vec3{};
    const int j0 = sample > 0 ? sample - 1 : sample;
    const int j1 = sample < last_ ? sample + 1 : sample;
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    Vec3 before[3], here[3], after[3];
    for (int k = 0; k < 3; ++k) {
      const std::size_t i = static_cast<std::size_t>(v[k]);
      before[k] = Points(j0)[i];
      here[k] = Points(sample)[i];
      after[k] = Points(j1)[i];
    }
    if (SamePoint(before[0], after[0]) && SamePoint(before[1], after[1]) &&
        SamePoint(before[2], after[2]) && SamePoint(before[0], here[0]) &&
        SamePoint(before[1], here[1]) && SamePoint(before[2], here[2])) {
      return Vec3{};
    }
    double w[3];
    Barycentric(m_.points[static_cast<std::size_t>(v[0])],
                m_.points[static_cast<std::size_t>(v[1])],
                m_.points[static_cast<std::size_t>(v[2])], pos, w);
    Vec3 speed{};
    int sides = 0;
    if (j0 < sample) {
      const TriangleScrew in = ScrewOf(before, here);
      for (int k = 0; k < 3; ++k) {
        Vec3 r;
        ScrewCorner(in, k, 1.0, &r);
        speed = speed + r * w[k];
      }
      ++sides;
    }
    if (j1 > sample) {
      const TriangleScrew out = ScrewOf(here, after);
      for (int k = 0; k < 3; ++k) {
        Vec3 r;
        ScrewCorner(out, k, 0.0, &r);
        speed = speed + r * w[k];
      }
      ++sides;
    }
    if (sides == 0) return Vec3{};
    return speed * (s_.fps * n_ / sides);
  }

  // What rain landing at `pos` on `tri` at `displayT` meets, turned into the
  // triangle's planned space: `up`, handed in as world up, comes back as
  // that direction on the planned triangle, and `skin` is how fast the skin
  // there moves, per simulated second. On the pose of the sample nearest,
  // as the rain exposure asks it. Left exactly as they are, world up and
  // nothing, where the triangle stands where it was planned and is still.
  void RainFrame(double displayT, int tri, const Vec3& pos, Vec3* up,
                 Vec3* skin) {
    *skin = Vec3{};
    const int sample = SampleAt(displayT);
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    const std::vector<Vec3>& here = Points(sample);
    const Vec3 pa = here[static_cast<std::size_t>(v[0])];
    const Vec3 pb = here[static_cast<std::size_t>(v[1])];
    const Vec3 pc = here[static_cast<std::size_t>(v[2])];
    const Vec3& a = m_.points[static_cast<std::size_t>(v[0])];
    const Vec3& b = m_.points[static_cast<std::size_t>(v[1])];
    const Vec3& c = m_.points[static_cast<std::size_t>(v[2])];
    const Vec3 moving = SkinSpeed(sample, Warming(displayT), tri, pos);
    const bool still = moving.x == 0.0 && moving.y == 0.0 && moving.z == 0.0;
    if (still && SamePoint(pa, a) && SamePoint(pb, b) && SamePoint(pc, c)) {
      return;
    }
    TriFrame planned, posed;
    if (!FrameOf(a, b, m_.normals[static_cast<std::size_t>(tri)], &planned) ||
        !FrameOf(pa, pb, FaceNormal(pa, pb, pc), &posed)) {
      return;
    }
    *up = Carry(posed, planned, *up);
    if (!still) *skin = Carry(posed, planned, moving * (1.0 / s_.timeScale));
  }

  // The frame of `tri` on the pose at `sample`.
  bool Frame(int sample, int tri, TriFrame* f) {
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    const std::vector<Vec3>& p = Points(sample);
    const Vec3& a = p[static_cast<std::size_t>(v[0])];
    const Vec3& b = p[static_cast<std::size_t>(v[1])];
    const Vec3& c = p[static_cast<std::size_t>(v[2])];
    return FrameOf(a, b, FaceNormal(a, b, c), f);
  }

  // Where `pos` on `tri` of the planned mesh is on the pose at `sample`: the
  // same place on the triangle, the same height off it. Exactly `pos` where
  // the triangle stands where it was planned.
  Vec3 PlaceAt(int sample, int tri, const Vec3& pos) {
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    const std::vector<Vec3>& here = Points(sample);
    const Vec3 pa = here[static_cast<std::size_t>(v[0])];
    const Vec3 pb = here[static_cast<std::size_t>(v[1])];
    const Vec3 pc = here[static_cast<std::size_t>(v[2])];
    const Vec3& a = m_.points[static_cast<std::size_t>(v[0])];
    const Vec3& b = m_.points[static_cast<std::size_t>(v[1])];
    const Vec3& c = m_.points[static_cast<std::size_t>(v[2])];
    if (SamePoint(pa, a) && SamePoint(pb, b) && SamePoint(pc, c)) return pos;
    double w[3];
    Barycentric(a, b, c, pos, w);
    const double h = Dot(pos - a, m_.normals[static_cast<std::size_t>(tri)]);
    return pa * w[0] + pb * w[1] + pc * w[2] + FaceNormal(pa, pb, pc) * h;
  }

  // Water at `pos` on `tri`, moving at `vel` over the planned surface,
  // leaving it at `displayT`: moved onto the pose of that moment, and its
  // speed turned into world space with the skin's own speed there added.
  // Between two samples the triangle is carried as it moved, turned and
  // slid (`ScrewOf`): at 12 fps a wheel turning as the test tire does turns
  // 52 degrees a frame, and along a straight line a droplet leaving between
  // two frames was thrown up to 26 degrees off the way the tread goes and
  // 3.5 per cent short (docs/research/research-splash-moving.md). Left
  // exactly as it is where the triangle stands where it was planned in both.
  void Launch(double displayT, int tri, Vec3* pos, Vec3* vel) {
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    int j0 = 0, j1 = 0;
    double frac = 0.0;
    if (!Warming(displayT)) {
      const double ft = (displayT * s_.fps - s_.frameStart) * n_;
      const double below = std::floor(ft);
      j0 = below <= 0.0 ? 0 : (below >= last_ ? last_ : static_cast<int>(below));
      j1 = j0 < last_ ? j0 + 1 : j0;
      frac = j1 > j0 ? ft - j0 : 0.0;
      if (frac < 0.0) frac = 0.0;
      if (frac > 1.0) frac = 1.0;
    }
    Vec3 was[3], now[3], at[3], rate[3];
    bool still = true;
    for (int k = 0; k < 3; ++k) {
      const std::size_t i = static_cast<std::size_t>(v[k]);
      was[k] = Points(j0)[i];
      now[k] = Points(j1)[i];
      still = still && SamePoint(was[k], m_.points[i]) &&
              SamePoint(now[k], m_.points[i]);
    }
    const TriangleScrew screw = ScrewOf(was, now);
    for (int k = 0; k < 3; ++k) at[k] = ScrewCorner(screw, k, frac, &rate[k]);
    if (still) return;
    const Vec3& a = m_.points[static_cast<std::size_t>(v[0])];
    const Vec3& b = m_.points[static_cast<std::size_t>(v[1])];
    const Vec3& c = m_.points[static_cast<std::size_t>(v[2])];
    const Vec3& n0 = m_.normals[static_cast<std::size_t>(tri)];
    double w[3];
    Barycentric(a, b, c, *pos, w);
    const double h = Dot(*pos - a, n0);
    const Vec3 n1 = FaceNormal(at[0], at[1], at[2]);
    const Vec3 skin =
        j1 > j0 ? (rate[0] * w[0] + rate[1] * w[1] + rate[2] * w[2]) *
                      (s_.fps * n_ / s_.timeScale)
                : Vec3{};
    TriFrame planned, posed;
    if (FrameOf(a, b, n0, &planned) && FrameOf(at[0], at[1], n1, &posed)) {
      *vel = Carry(planned, posed, *vel);
    }
    *vel = *vel + skin;
    *pos = at[0] * w[0] + at[1] * w[1] + at[2] * w[2] + n1 * h;
  }

  // Where the world point `p` is in the planned space of `tri`, the
  // triangle as it stands at `displayT`: what the triangle would see of `p`
  // had it never moved.
  Vec3 ToPlanned(double displayT, int tri, const Vec3& p) {
    Vec3 at[3];
    CornersAt(displayT, tri, at);
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    const Vec3& a = m_.points[static_cast<std::size_t>(v[0])];
    TriFrame planned, posed;
    if (!FrameOf(a, m_.points[static_cast<std::size_t>(v[1])],
                 m_.normals[static_cast<std::size_t>(tri)], &planned) ||
        !FrameOf(at[0], at[1], FaceNormal(at[0], at[1], at[2]), &posed)) {
      return p;
    }
    return a + Carry(posed, planned, p - at[0]);
  }

  // The corners of `tri` at `displayT`, carried between two samples as the
  // triangle moved (`ScrewOf`). The screw of a triangle and a step is kept,
  // since a droplet asks of the triangle it left at every piece of its
  // flight: worked out afresh each time, it cost the dancer's plan a third.
  void CornersAt(double displayT, int tri, Vec3 at[3]) {
    int j0 = 0;
    double frac = 0.0;
    if (!Warming(displayT)) {
      const double ft = (displayT * s_.fps - s_.frameStart) * n_;
      const double below = std::floor(ft);
      j0 = below <= 0.0 ? 0 : (below >= last_ ? last_ : static_cast<int>(below));
      frac = j0 < last_ ? std::clamp(ft - j0, 0.0, 1.0) : 0.0;
    }
    if (screwAt_.size() != m_.tris.size()) {
      screwAt_.assign(m_.tris.size(), -1);
      screws_.resize(m_.tris.size());
    }
    const std::size_t t = static_cast<std::size_t>(tri);
    if (screwAt_[t] != j0) {
      const int j1 = j0 < last_ ? j0 + 1 : j0;
      const std::array<int, 3>& v = m_.tris[t];
      Vec3 was[3], now[3];
      for (int k = 0; k < 3; ++k) {
        const std::size_t i = static_cast<std::size_t>(v[k]);
        was[k] = Points(j0)[i];
        now[k] = Points(j1)[i];
      }
      screws_[t] = ScrewOf(was, now);
      screwAt_[t] = j0;
    }
    for (int k = 0; k < 3; ++k) at[k] = ScrewCorner(screws_[t], k, frac, nullptr);
  }

  // Where the place `pos` on the planned `tri` stands at `displayT`, the
  // triangle carried between two samples as it moved.
  Vec3 FromPlanned(double displayT, int tri, const Vec3& pos) {
    Vec3 at[3];
    CornersAt(displayT, tri, at);
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    double w[3];
    Barycentric(m_.points[static_cast<std::size_t>(v[0])],
                m_.points[static_cast<std::size_t>(v[1])],
                m_.points[static_cast<std::size_t>(v[2])], pos, w);
    return at[0] * w[0] + at[1] * w[1] + at[2] * w[2];
  }

  // Whether the object stands anywhere but where it was planned at any
  // sample: asked once, then kept.
  bool EverMoves() {
    if (everMoves_ < 0) {
      everMoves_ = 0;
      for (int j = 0; j <= last_ && everMoves_ == 0; ++j) {
        const std::vector<Vec3>& here = Points(j);
        for (std::size_t i = 0; i < here.size(); ++i) {
          if (!SamePoint(here[i], m_.points[i])) {
            everMoves_ = 1;
            break;
          }
        }
      }
    }
    return everMoves_ == 1;
  }

  int LastSample() const { return last_; }

  // What the skin does to a crown landing at `pos` on `tri` at `displayT`,
  // in the triangle's planned space: the pull its acceleration adds to what
  // the same pose standing still would give, per simulated second squared,
  // and how fast it turns, in radians per simulated second, read off the
  // triangle's turn between the samples either side. Both nothing where the
  // triangle does nothing, and while warming.
  void CrownPull(double displayT, int tri, const Vec3& pos, Vec3* pull,
                 Vec3* spin) {
    *pull = Vec3{};
    *spin = Vec3{};
    if (Warming(displayT) || last_ <= 0) return;
    const int sample = SampleAt(displayT);
    *pull = Felt(sample, false, tri, pos) - Felt(sample, true, tri, pos);
    const int j0 = sample > 0 ? sample - 1 : sample;
    const int j1 = sample < last_ ? sample + 1 : sample;
    if (j1 == j0) return;
    TriFrame here, planned;
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    if (!Frame(sample, tri, &here) ||
        !FrameOf(m_.points[static_cast<std::size_t>(v[0])],
                 m_.points[static_cast<std::size_t>(v[1])],
                 m_.normals[static_cast<std::size_t>(tri)], &planned)) {
      return;
    }
    // The turn of each step either side, read as a turn, so a skin turning
    // most of a half turn a frame is still read right; and averaged.
    Vec3 corners[3][3];
    const int js[3] = {j0, sample, j1};
    for (int q = 0; q < 3; ++q) {
      for (int k = 0; k < 3; ++k) {
        corners[q][k] = Points(js[q])[static_cast<std::size_t>(v[k])];
      }
    }
    Vec3 turn{};
    if (j0 < sample) turn = turn + ScrewSpin(ScrewOf(corners[0], corners[1]));
    if (j1 > sample) turn = turn + ScrewSpin(ScrewOf(corners[1], corners[2]));
    const double seconds =
        (j1 - j0) / (s_.fps * n_) * s_.timeScale;   // simulated
    *spin = Carry(here, planned, turn * (1.0 / seconds));
  }

  // The next moment after `displayT` at which the object starts or stops
  // moving for good, the ends of the range, or for ever after them. A moment
  // within a millionth of a sample of one counts as on it, so a piece that
  // ends there is never followed by one of no length.
  double NextEndOfRange(double displayT) const {
    const double ft = (displayT * s_.fps - s_.frameStart) * n_;
    if (ft < -1e-6) return SampleTime(0);
    if (ft < last_ - 1e-6) return SampleTime(last_);
    return 1e300;
  }

  // The display moment sample `j` stands for.
  double SampleTime(int j) const {
    return (static_cast<double>(j) / n_ + s_.frameStart) / s_.fps;
  }

  // The first display moment that sees sample `j + 1` rather than `j`.
  double SampleEnds(int j) const {
    return ((j + 0.5) / n_ + s_.frameStart) / s_.fps;
  }

 private:
  struct Kept {
    int sample = -1;
    std::uint64_t used = 0;
    std::vector<Vec3> points;
    std::unique_ptr<Mesh> posed;
    // PointPull, for the points asked.
    std::vector<Vec3> pulls;
    std::vector<char> pulled;
  };

  Kept& Keep(int sample) {
    ++clock_;
    Kept* oldest = &kept_[0];
    for (Kept& k : kept_) {
      if (k.sample == sample) {
        k.used = clock_;
        return k;
      }
      if (k.used < oldest->used) oldest = &k;
    }
    oldest->sample = sample;
    oldest->used = clock_;
    oldest->posed.reset();
    oldest->points.clear();
    oldest->pulls.clear();
    oldest->pulled.clear();
    // Every sample was read and checked before planning began, so this only
    // fails on a host that answers differently the second time. The planned
    // points stand in, which is the object standing still.
    if (!motion_.pointsAt(s_.frameStart + sample / n_, sample % n_,
                          &oldest->points) ||
        oldest->points.size() != m_.points.size()) {
      oldest->points = m_.points;
    }
    return *oldest;
  }

  // Each corner's acceleration at `sample`, per simulated second squared,
  // moved inwards at the ends of the range so a mesh already moving at its
  // first frame does not jolt there (`PointPull`). `still` stays true only
  // where all three are exactly nothing.
  void Accelerations(int sample, int tri, Vec3 acc[3], bool* still) {
    for (int k = 0; k < 3; ++k) acc[k] = Vec3{};
    if (last_ < 2) return;
    int mid = sample;
    if (mid <= 0) mid = 1;
    if (mid >= last_) mid = last_ - 1;
    const double rate = s_.fps * n_;
    const double scale = rate * rate / (s_.timeScale * s_.timeScale);
    const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(tri)];
    for (int k = 0; k < 3; ++k) {
      acc[k] = PointPull(mid, v[k]) * scale;
      if (acc[k].x != 0.0 || acc[k].y != 0.0 || acc[k].z != 0.0) {
        *still = false;
      }
    }
  }

  // How point `i` accelerates at `mid`, per sample squared, read off the
  // circle through where it is at the samples either side and at `mid`
  // (`CirclePull`): what going round it takes at the speed it turns, and how
  // that speed changes from the one step to the other; along a straight
  // line, the second difference. Each step is read as a turn of less than
  // half a circle, so a tread turning 143 degrees a frame is still read
  // right. The second difference alone, which this was, read the pull of
  // the test tire 7 per cent short at 12 fps and that tread 42 per cent
  // short. Worked out once for a point and a sample and kept with the
  // sample, since every drop, bead and crown near it asks; worked out for
  // the whole mesh every sample it cost the dancing character's plan a
  // tenth, and worked out afresh on every question, from the turn of each
  // triangle, six tenths.
  Vec3 PointPull(int mid, int i) {
    Kept& k = Keep(mid);
    const std::size_t at = static_cast<std::size_t>(i);
    if (k.pulled.size() != k.points.size()) {
      k.pulled.assign(k.points.size(), 0);
      k.pulls.assign(k.points.size(), Vec3{});
    }
    if (k.pulled[at]) return k.pulls[at];
    // Safe as references: eight samples are kept and the least recently
    // used is the one evicted, so asking for three in a row cannot throw
    // away one of those three.
    const Vec3& a = Points(mid - 1)[at];
    const Vec3& c = Points(mid + 1)[at];
    Kept& here = Keep(mid);
    const Vec3 pull = CirclePull(a, here.points[at], c);
    here.pulls[at] = pull;
    here.pulled[at] = 1;
    return pull;
  }

  const Mesh& m_;
  const Settings& s_;
  const MeshMotion& motion_;
  double t0_;
  int n_;
  int last_;   // the last sample of the range
  int everMoves_ = -1;
  // CornersAt's screws, by triangle, and the step each is of.
  std::vector<int> screwAt_;
  std::vector<TriangleScrew> screws_;
  std::uint64_t clock_ = 0;
  std::array<Kept, 8> kept_;
};

// A piece of a fall asked at once for where it lands, in simulated seconds:
// the arc of a fall and its chord differ by g t^2 / 8, 0.02 mm at this.
constexpr double kFallPiece = 1.0 / 240.0;
// The longest a drop falls looking for somewhere to land before it fades
// anyway, in simulated seconds. A drop that is still above the object after
// this has been thrown clear of it, and 3 s is a fall of some 12 m.
constexpr double kLongestFall = 3.0;

// What a falling drop can come down on: the object as it stands at the
// moment asked.
//
// A drop that lets go used to fall through everything below it and fade out,
// so a skull standing over a second object dripped straight through it. Now
// its fall is asked, piece by piece as it happens, where it first meets the
// surface from the outside, and it lands there and carries on as water on
// that surface.
//
// On an object that moves, a landing is taken only where the surface really
// is at that moment and the drop is closing on it, which is what keeps a drop
// thrown off a tire from landing again on the tread it has just left. See
// `HitMoving`.
class Catcher {
 public:
  // `pose` only where the object moves at all, so a motion that never moves
  // is the still plan to the bit.
  Catcher(const Mesh& m, const Vec3& gravity, PoseSource* pose,
          double landsNear)
      : landsNear_(landsNear), m_(m) {
    const double pull = Length(gravity);
    up_ = pull > 0.0 ? gravity * (-1.0 / pull) : Vec3{0.0, 1.0, 0.0};
    floor_ = Lowest(m.points);
    if (pose != nullptr && pose->EverMoves()) pose_ = pose;
  }

  bool Moving() const { return pose_ != nullptr; }

  // How high `p` stands, and how low the object reaches at `displayT`, along
  // up. Water below the object and falling can never come back up to it,
  // unless the object comes down onto it faster than it falls, which is
  // let go.
  double Up(const Vec3& p) const { return Dot(p, up_); }
  double Floor(double displayT) {
    return pose_ != nullptr ? At(pose_->SampleAt(displayT)).floor : floor_;
  }

  // The object standing still: the first place the line from `a` to `b`
  // meets the surface from its own side, how far along, the triangle and
  // the place on it. Hits within `skip` of `from`, the place the drop let go
  // of, are the surface it has just left and are passed over.
  bool Hit(const Vec3& a, const Vec3& b, const Vec3& from, double skip,
           double* along, int* tri, Vec3* on) {
    Build();
    return First(m_, tree_, a, b, [&](int, const Vec3& p) {
      return Length(p - from) > skip;
    }, along, tri, on);
  }

  // The object moving: the piece of fall from `a` at display time `w0` to `b`
  // at `w1`, in the world, of a drop that let go of `home` at the planned
  // place `from`. `fly(w, &pos, &vel)` says where the drop is at any moment
  // of the piece and how fast it goes, per simulated second. What comes back
  // is the place on the PLANNED triangle, which is what water on the surface
  // is recorded in.
  //
  // Asked twice, as `LandSplashDrops` asks a droplet: against the pose of
  // the sample the piece starts in, and in the frame of the triangle it
  // left, where a rigid object stands still and a surface turning onto the
  // drop between two samples is a surface it falls into. Either answer is
  // taken only where the surface really is at that moment, within the
  // drop's reach, and only where the drop is closing on it: a drop thrown
  // off a spinning tread is still touching the tread beside it for the
  // first millimetres, and asked of one pose alone it landed there again
  // 2160 times in 2272 and flew off once more.
  template <class Fly>
  bool HitMoving(double w0, double w1, const Vec3& a, const Vec3& b, int home,
                 const Vec3& from, double skip, double radius,
                 double timeScale, const Fly& fly, double* along, int* tri,
                 Vec3* lies) {
    Build();
    const double reach = landsNear_ + radius + 0.5 * Length(b - a);
    // Whether the surface found at `u` along the piece on triangle `t`, at
    // the planned `place`, is really there at that moment and the drop is
    // closing on it; and if so, the place on `t` right under the drop then,
    // in `put`, so it lands where it is rather than where the pose asked
    // said the triangle was.
    auto real = [&](double u, int t, const Vec3& place, Vec3* put) {
      if (!(Length(place - from) > skip)) return false;
      const double when = w0 + (w1 - w0) * u;
      Vec3 corners[3];
      pose_->CornersAt(when, t, corners);
      Vec3 pos, vel;
      fly(when, &pos, &vel);
      double w[3];
      Barycentric(corners[0], corners[1], corners[2], pos, w);
      double sum = 0.0;
      for (double& k : w) {
        k = std::max(k, 0.0);
        sum += k;
      }
      if (!(sum > 0.0)) return false;
      for (double& k : w) k /= sum;
      const Vec3 there =
          corners[0] * w[0] + corners[1] * w[1] + corners[2] * w[2];
      if (Length(there - pos) > reach) return false;
      const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(t)];
      const Vec3 under = m_.points[static_cast<std::size_t>(v[0])] * w[0] +
                         m_.points[static_cast<std::size_t>(v[1])] * w[1] +
                         m_.points[static_cast<std::size_t>(v[2])] * w[2];
      if (!(Length(under - from) > skip)) return false;
      const int sample = pose_->SampleAt(when);
      const Vec3 skin =
          pose_->SkinSpeed(sample, pose_->Warming(when), t, under) *
          (1.0 / timeScale);
      const Vec3 closing = vel - skin;
      if (!(Dot(closing, FaceNormal(corners[0], corners[1], corners[2])) <
            -kGraze * Length(closing))) {
        return false;
      }
      *put = under;
      return true;
    };
    // The place on the planned triangle `k` a point `p` of its plane is.
    auto onPlanned = [&](int k, const Vec3& p) {
      const Vec3& n = m_.normals[static_cast<std::size_t>(k)];
      const Vec3& c0 = m_.points[static_cast<std::size_t>(
          m_.tris[static_cast<std::size_t>(k)][0])];
      return p - n * Dot(p - c0, n);
    };
    double best = 2.0;
    Vec3 put;
    // In the frame of the triangle it left, on the planned mesh.
    {
      const Vec3 ra = pose_->ToPlanned(w0, home, a);
      const Vec3 rb = pose_->ToPlanned(w1, home, b);
      const double len = std::max(Length(rb - ra), 1e-300);
      double u = 0.0;
      int t = -1;
      Vec3 q;
      if (First(m_, tree_, ra, rb, [&](int k, const Vec3& p) {
            return real(Length(p - ra) / len, k, onPlanned(k, p), &put);
          }, &u, &t, &q)) {
        best = u;
        *tri = t;
        *lies = put;
      }
    }
    // Against the pose of the sample the piece starts in.
    {
      Stand& st = At(pose_->SampleAt(w0));
      auto planned = [&](int k, const Vec3& p) {
        const std::array<int, 3>& v = m_.tris[static_cast<std::size_t>(k)];
        double w[3];
        Barycentric(st.posed.points[static_cast<std::size_t>(v[0])],
                    st.posed.points[static_cast<std::size_t>(v[1])],
                    st.posed.points[static_cast<std::size_t>(v[2])], p, w);
        return m_.points[static_cast<std::size_t>(v[0])] * w[0] +
               m_.points[static_cast<std::size_t>(v[1])] * w[1] +
               m_.points[static_cast<std::size_t>(v[2])] * w[2];
      };
      const double len = std::max(Length(b - a), 1e-300);
      double u = 0.0;
      int t = -1;
      Vec3 q;
      if (First(st.posed, st.tree, a, b, [&](int k, const Vec3& p) {
            return real(Length(p - a) / len, k, planned(k, p), &put);
          }, &u, &t, &q) &&
          u < best) {
        best = u;
        *tri = t;
        *lies = put;
      }
    }
    if (best > 1.0) return false;
    *along = best;
    return true;
  }

  int landed = 0;

 private:
  // How far the surface may be from a drop it is found to meet, beyond the
  // drop's own size and half the piece, which is a straight line where the
  // fall is not: LandsNear.
  double landsNear_;
  // How steeply a drop has to come at a face to land on it, as the sine of
  // the angle, about a degree. Water falling along a face is not landing on
  // it: a drop running off the inner edge of the tire's sidewall falls in
  // the sidewall's own plane, and rounding alone met that plane so often
  // that the tire landed 1022 drops where it lands 130 with this.
  static constexpr double kGraze = 0.017;

  struct Stand {
    int sample = -1;
    std::uint64_t used = 0;
    Mesh posed;
    TriangleTree tree;
    bool built = false;
    double floor = 0.0;
  };

  double Lowest(const std::vector<Vec3>& points) const {
    double low = 1e300;
    for (const Vec3& p : points) low = std::min(low, Dot(p, up_));
    return low;
  }

  // Built the first time a drop is in the air, so an object nothing drips
  // from pays nothing for it.
  void Build() {
    if (!built_) {
      tree_ = BuildTriangleTree(m_);
      built_ = true;
    }
  }

  // The pose of `sample`, its own copy and a tree fitted to it. Two are
  // kept: the pieces of one step start in at most two samples, and every
  // drop in the air asks the same ones, so each sample is posed once.
  Stand& At(int sample) {
    ++clock_;
    Stand* keep = &stands_[0];
    for (Stand& st : stands_) {
      if (st.sample == sample) {
        st.used = clock_;
        return st;
      }
      if (st.used < keep->used) keep = &st;
    }
    keep->sample = sample;
    keep->used = clock_;
    keep->posed = PosedMesh(m_, pose_->Points(sample));
    if (keep->built) {
      RefitTriangleTree(keep->posed, &keep->tree);
    } else {
      keep->tree = BuildTriangleTree(keep->posed);
      keep->built = true;
    }
    keep->floor = Lowest(keep->posed.points);
    return *keep;
  }

  // The first face along the line from `a` to `b` met from its own side and
  // that `takes` accepts; a face met from behind or refused is passed and
  // the line asked on beyond it, a few times over.
  template <class Takes>
  static bool First(const Mesh& m, const TriangleTree& tree, const Vec3& a,
                    const Vec3& b, const Takes& takes, double* along,
                    int* tri, Vec3* on) {
    const Vec3 seg = b - a;
    const double len = Length(seg);
    if (!(len > 0.0)) return false;
    const Vec3 dir = seg * (1.0 / len);
    double gone = 0.0;
    for (int tries = 0; tries < 8 && gone < len; ++tries) {
      double at = 0.0;
      int t = -1;
      if (!LineFirstHit(m, tree, a + dir * gone, dir, len - gone, &at, &t)) {
        return false;
      }
      gone += at;
      const Vec3 p = a + dir * gone;
      if (Dot(m.normals[static_cast<std::size_t>(t)], dir) < -kGraze &&
          takes(t, p)) {
        *along = gone / len;
        *tri = t;
        *on = p;
        return true;
      }
      gone += 1e-9 * len + 1e-12;
    }
    return false;
  }

  const Mesh& m_;
  PoseSource* pose_ = nullptr;
  TriangleTree tree_;
  bool built_ = false;
  Vec3 up_;
  double floor_ = 0.0;
  std::array<Stand, 2> stands_;
  std::uint64_t clock_ = 0;
};

// How much rain reaches a point of the surface, as the chance that a mist
// droplet may land there. See `Settings::mistFalloff`.
//
// Two things multiplied. Which way the surface faces, taken straight rather
// than as a cosine: all of it facing up, half on a vertical wall, nothing
// underneath. And how much of the sky above it is open, looked for along a
// cone of lines round straight up, counting only the lines that leave the
// surface on its own side.
class RainExposure {
 public:
  // With `pose`, the rain is asked of the pose of the moment each droplet
  // lands, and comes at the skin as it moves: see Weight.
  RainExposure(const Mesh& m, const Settings& s, double falloff,
               PoseSource* pose = nullptr)
      : m_(m), falloff_(falloff),
        timeScale_(s.timeScale > 0.0 ? s.timeScale : 1.0), pose_(pose),
        dryTops_(s.dryTops > 0.0) {
    const double g = Length(s.gravity);
    up_ = g > 0.0 ? s.gravity * (-1.0 / g) : Vec3{0.0, 1.0, 0.0};
    if (falloff <= 0.0 || m.tris.empty()) return;
    tree_ = BuildTriangleTree(m);
    Measure();
    Cone(up_, cone_);
  }

  // The chance that a droplet landing at `sp` at `when`, on the display
  // clock, stays.
  //
  // On a moving mesh it is asked of the pose at `when`, which may be seconds
  // after the droplet was scheduled, with the tree refitted to that pose. And
  // the sky is looked for along the way the rain comes at the skin there:
  // rain falling at the speed of a two millimetre raindrop less the skin's
  // own speed, so a face running into the rain gets more of it.
  double Weight(const SurfacePoint& sp, double when) {
    if (pose_ == nullptr) return Weight(m_, sp.pos, sp.tri, cone_);
    if (falloff_ <= 0.0) {
      return DryTop(pose_->Posed(pose_->SampleAt(when)), sp.tri) ? 0.0 : 1.0;
    }
    const int sample = pose_->SampleAt(when);
    const Mesh& posed = pose_->Posed(sample);
    if (sample != refitted_) {
      RefitTriangleTree(posed, &tree_);
      refitted_ = sample;
      Measure();
    }
    const Vec3 skin =
        pose_->SkinSpeed(sample, pose_->Warming(when), sp.tri, sp.pos);
    const Vec3 at = pose_->PlaceAt(sample, sp.tri, sp.pos);
    if (skin.x == 0.0 && skin.y == 0.0 && skin.z == 0.0) {
      return Weight(posed, at, sp.tri, cone_);
    }
    // The skin's speed is per display second and the rain's per simulated
    // one; set against each other unconverted, the Speed control moved how
    // much rain a moving face caught (the audit of 2026-09-21).
    //
    // How often rain meets a face goes with how fast the two close on each
    // other along the face's normal and with nothing else, the flux of the
    // walk-or-run-in-the-rain problem (Bocci 2012): a face running into the
    // rain gets more of it, one running away less or none, and one moving
    // along itself, a wheel's tread, exactly what it gets standing still.
    // The share of the sky it sees is still looked for along the way the
    // rain comes at it. The whole sky tilted used to set the facing too,
    // which gave the top of a turning tire 9 per cent less rain and could
    // never give a face more than it gets standing still
    // (docs/research/research-splash-moving.md).
    const Vec3 moving = skin * (1.0 / timeScale_);
    const Vec3 sky = Normalized(up_ * kRainSpeed + moving);
    Vec3 cone[9];
    Cone(sky, cone);
    const Vec3& n = posed.normals[static_cast<std::size_t>(sp.tri)];
    return Weight(posed, at, sp.tri, cone, Dot(n, moving) / kRainSpeed);
  }

  // The same, asking `pose` instead, with a tree of its own: for a part of
  // the work on another thread, since asking refits the tree.
  RainExposure For(PoseSource* pose) const {
    RainExposure e(*this);
    e.pose_ = pose;
    return e;
  }

  // The tree over the mesh as handed in, or null on a moving mesh, where it
  // is refitted to the pose of the moment last asked.
  const TriangleTree* Tree() const {
    return pose_ == nullptr && !tree_.nodes.empty() ? &tree_ : nullptr;
  }

 private:
  // How fast rain falls, in metres a second: a two millimetre raindrop.
  // Only what the skin's own speed is set against.
  static constexpr double kRainSpeed = 6.5;

  // With Settings::dryTops, a face looking up within this of straight up,
  // as Runs off level tops calls a top gentle (kRunoffSteepest), a first
  // value to judge.
  static constexpr double kDryTopCos = 0.98480775301220806;   // cos 10 degrees
  bool DryTop(const Mesh& m, int tri) const {
    return dryTops_ && tri >= 0 && Dot(m.normals[static_cast<std::size_t>(tri)], up_) >= kDryTopCos;
  }

  // Far enough to leave the whole object from anywhere on it, and off the
  // surface by a millionth of the object, so a line never finds the very
  // triangle it starts on.
  void Measure() {
    const TriangleTree::Node& root = tree_.nodes[0];
    reach_ = Length(root.hi - root.lo) * 1.01 + 1e-9;
    lift_ = reach_ * 1e-6;
  }

  // Straight at the sky, and a ring of eight 15 degrees out from it. The
  // angle is how soft the edge of an overhang's shelter is: its width is the
  // height of the overhang times tan 15, a quarter of that height.
  static void Cone(const Vec3& up, Vec3 cone[9]) {
    const Vec3 any = AnyAcross(up);
    const Vec3 u = Normalized(AlongSurface(any, up));
    const Vec3 v = Cross(up, u);
    const double tilt = Radians(15.0);
    cone[0] = up;
    for (int k = 0; k < 8; ++k) {
      const double a = 2.0 * kPi * k / 8.0;
      cone[1 + k] = Normalized(
          up * Cos(tilt) +
          (u * Cos(a) + v * Sin(a)) * Sin(tilt));
    }
  }

  // `into` is how fast the face runs into the rain along its own normal,
  // as a share of the rain's speed: 0 on an object standing still.
  double Weight(const Mesh& m, const Vec3& pos, int tri, const Vec3 cone[9],
                double into = 0.0) const {
    if (DryTop(m, tri)) return 0.0;
    if (falloff_ <= 0.0) return 1.0;
    const Vec3& n = m.normals[static_cast<std::size_t>(tri)];
    double facing = 0.5 * (1.0 + Dot(n, up_));
    if (into != 0.0) facing = std::max(facing + into, 0.0);
    double reached = 0.0;
    if (facing > 0.0) {
      const Vec3 from = pos + n * lift_;
      int looked = 0, open = 0;
      for (int k = 0; k < 9; ++k) {
        const Vec3& d = cone[k];
        if (Dot(d, n) <= 0.0) continue;  // into its own surface
        ++looked;
        if (!LineHitsMesh(m, tree_, from, d, reach_)) ++open;
      }
      if (looked > 0) reached = facing * open / looked;
    }
    return (1.0 - falloff_) + falloff_ * reached;
  }

  const Mesh& m_;
  double falloff_;
  double timeScale_ = 1.0;
  PoseSource* pose_;
  int refitted_ = -1;
  bool dryTops_ = false;
  Vec3 up_{0.0, 1.0, 0.0};
  TriangleTree tree_;
  double reach_ = 0.0;
  double lift_ = 0.0;
  Vec3 cone_[9];
};

}  // namespace drippy
