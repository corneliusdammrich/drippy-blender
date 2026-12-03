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

#include "drippy_host_input.h"

#include "drippy_fields.h"

#include <cmath>

namespace drippy::host {

std::uint64_t Fnv(std::uint64_t h, const void* data, std::size_t n) {
  const unsigned char* p = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < n; ++i) {
    h ^= p[i];
    h *= 1099511628211ull;
  }
  return h;
}

void Fingerprint(Input* in) {
  const Mesh& m = in->mesh;
  std::uint64_t h = kFnvBasis;
  h = Fnv(h, m.points.data(), m.points.size() * sizeof(Vec3));
  h = Fnv(h, m.tris.data(), m.tris.size() * sizeof(std::array<int, 3>));
  in->form = h;
  h = Fnv(h, &in->gravity, sizeof(in->gravity));
  in->shape = h;
  std::uint64_t t = kFnvBasis;
  const std::size_t pointCount = m.points.size();
  t = Fnv(t, &pointCount, sizeof(pointCount));
  t = Fnv(t, m.tris.data(), m.tris.size() * sizeof(std::array<int, 3>));
  // And the scale it is planned at, where it has one: a moving bake is
  // the same object by its triangles alone, and one kept through a change
  // of the object's scale was drawn at the wrong size (the review of
  // 2026-09-29). Unscaled, the hash is what it always was.
  if (in->scale.x != 1.0 || in->scale.y != 1.0 || in->scale.z != 1.0)
    t = Fnv(t, &in->scale, sizeof(in->scale));
  in->topo = t;
  in->meshKey = MeshKeyPart(m);
}

bool SameSources(const SourceList* a, const SourceList* b) {
  if (a == nullptr || b == nullptr) return a == b;
  // Every member of a source compared below: one added stops the build here.
  static_assert(FieldCount<Source>() == 13, "a Source field was added or removed: compare it in SameSources");
  if (a->sources.size() != b->sources.size() || !a->arrivals.empty() || !b->arrivals.empty()) return false;
  for (std::size_t i = 0; i < a->sources.size(); ++i) {
    const Source& x = a->sources[i];
    const Source& y = b->sources[i];
    if (x.strength != y.strength || x.mode != y.mode || x.flow != y.flow || x.followsTrack != y.followsTrack ||
        x.startFrame != y.startFrame || x.endFrame != y.endFrame || x.seed != y.seed || x.runSpeed != y.runSpeed ||
        x.streakLength != y.streakLength || x.streaksStay != y.streaksStay || x.spread != y.spread ||
        x.dropSize != y.dropSize || x.cling != y.cling) {
      return false;
    }
  }
  return true;
}

bool AddSource(Input* in, const std::string& name, const SourceControls& c, std::vector<float> strength) {
  bool some = false;
  for (float v : strength) some = some || v > 0.0f;
  if (!some) return false;
  if (in->sources == nullptr) in->sources = std::make_shared<SourceList>();
  in->sources->sources.push_back(MakeSource(c, std::move(strength)));
  in->sourceNames.push_back(name);
  in->sourceStreaks.push_back(SourceStreakOf(c));
  return true;
}

Vec3 ScaleAlong(const Vec3& axisLengths) {
  auto one = [](double v) { return std::abs(v - 1.0) < 1e-9 || !(v > 0.0) ? 1.0 : v; };
  return {one(axisLengths.x), one(axisLengths.y), one(axisLengths.z)};
}

std::uint64_t GuardTopo(const Input& in) {
  return in.surfaceOffset != 0.0 ? Fnv(in.topo, &in.surfaceOffset, sizeof(in.surfaceOffset)) : in.topo;
}

Mesh MeshFor(const Mesh* last, const std::vector<std::array<int, 3>>* lastHanded, std::vector<Vec3> points,
             const std::vector<std::array<int, 3>>& handed) {
  bool same = last != nullptr && lastHanded != nullptr && last->report.droppedFaces == 0 &&
              points.size() == last->points.size() && *lastHanded == handed;
  for (std::size_t i = 0; same && i < points.size(); ++i)
    same = std::isfinite(points[i].x) && std::isfinite(points[i].y) && std::isfinite(points[i].z);
  return same ? PosedMesh(*last, std::move(points)) : BuildMesh(std::move(points), handed);
}

std::size_t MotionBytes(const Input& in) {
  std::size_t n = 0;
  if (in.samples != nullptr) {
    for (const std::vector<Vec3>& p : *in.samples) n += p.size() * sizeof(Vec3);
  }
  return n;
}

std::shared_ptr<MeshMotion> MotionOf(std::shared_ptr<const std::vector<std::vector<Vec3>>> samples,
                                     int start, int subs) {
  auto motion = std::make_shared<MeshMotion>();
  motion->subframes = subs < 1 ? 1 : subs;
  const int n = motion->subframes;
  motion->pointsAt = [samples, start, n](int frame, int sub, std::vector<Vec3>* points) {
    const long long k = (long long)(frame - start) * n + sub;
    if (k < 0 || k >= (long long)samples->size()) return false;
    *points = (*samples)[(std::size_t)k];
    return true;
  };
  // The key stands in for every point of every sample (MeshMotion::key),
  // so asking whether the plan still fits reads none of them.
  std::uint64_t h = kFnvBasis;
  for (const std::vector<Vec3>& s : *samples) h = Fnv(h, s.data(), s.size() * sizeof(Vec3));
  motion->key = h ^ ((std::uint64_t)n << 56);
  return motion;
}

SampleAt PoseAt(const Input& on, int frame, double past) {
  SampleAt at;
  if (on.samples == nullptr || on.samples->empty()) return at;
  const int f = frame < on.motionStart ? on.motionStart : frame;
  const std::size_t last = on.samples->size() - 1;
  // Between two samples, the skin of that moment: on the nearest sample the
  // water lagged the skin by up to half a frame and then led it, which a
  // renderer's deformation blur drew in two steps (the audit of
  // 2026-10-07, L4).
  const double into = f == frame ? past * (double)on.motionSubs : 0.0;
  const double whole = std::floor(into);
  at.k = (std::size_t)(f - on.motionStart) * (std::size_t)on.motionSubs + (std::size_t)whole;
  if (at.k > last) at.k = last;
  at.w = at.k < last ? into - whole : 0.0;
  return at;
}

Mesh PosedAt(const Input& on, const SampleAt& at) {
  const std::vector<Vec3>& a = (*on.samples)[at.k];
  if (!(at.w > 0.0)) return PosedMesh(on.mesh, a);
  const std::vector<Vec3>& b = (*on.samples)[at.k + 1];
  std::vector<Vec3> between(a.size());
  for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) between[i] = a[i] + (b[i] - a[i]) * at.w;
  return PosedMesh(on.mesh, std::move(between));
}

}  // namespace drippy::host
