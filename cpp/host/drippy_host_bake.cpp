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

#include "drippy_host_bake.h"

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>

namespace drippy::host {

namespace {

constexpr char kMagic[8] = {'D', 'R', 'I', 'P', 'B', 'A', 'K', 'E'};
// SaveBakeParts' bytes: a bake whose samples a host keeps apart. Not
// kMagic, so LoadBake never takes them for a still bake.
constexpr char kPartsMagic[8] = {'D', 'R', 'I', 'P', 'B', 'K', 'P', 'T'};
constexpr char kHeldMagic[8] = {'D', 'R', 'I', 'P', 'H', 'E', 'L', 'D'};
constexpr std::uint32_t kHeldFormat = 1;
// Raise it whenever the parts below change. 2: the host's face of every
// triangle and the mesh's report (the audit of 2026-10-07, L3). 3: the plan
// version of the Drippy that made it, after the format (the final review of
// 2026-11-25); a bake of 2 is still read, its version unknown (0).
constexpr std::uint32_t kBakeFormat = 3;
constexpr std::uint32_t kUnversionedFormat = 2;

using Samples = std::vector<std::vector<Vec3>>;

struct Out {
  std::vector<unsigned char> b;
  void Raw(const void* p, std::size_t n) {
    const unsigned char* c = static_cast<const unsigned char*>(p);
    b.insert(b.end(), c, c + n);
  }
  template <class T>
  void Put(const T& v) {
    Raw(&v, sizeof(T));
  }
  template <class T>
  void Block(const std::vector<T>& v) {
    Put<std::uint64_t>(v.size());
    Raw(v.data(), v.size() * sizeof(T));
  }
};

struct In {
  const unsigned char* p;
  std::size_t left;
  bool Raw(void* to, std::size_t n) {
    if (n > left) return false;
    std::memcpy(to, p, n);
    p += n;
    left -= n;
    return true;
  }
  template <class T>
  bool Get(T* v) {
    return Raw(v, sizeof(T));
  }
  template <class T>
  bool Block(std::vector<T>* v) {
    std::uint64_t n = 0;
    if (!Get(&n) || n > left / sizeof(T)) return false;
    v->resize((std::size_t)n);
    return Raw(v->data(), (std::size_t)n * sizeof(T));
  }
};

// Every sample's points summed, so samples kept apart are checked as the
// bytes of a whole bake are.
std::uint64_t SamplesSum(const Samples& samples) {
  std::uint64_t h = kFnvBasis;
  for (const std::vector<Vec3>& pose : samples) h = Fnv(h, pose.data(), pose.size() * sizeof(Vec3));
  return h;
}

// SaveBake, or with `apart` SaveBakeParts: the samples' sum in place of
// their points.
std::vector<unsigned char> Save(const Kept& kept, bool apart) {
  Out o;
  if (!kept) return o.b;
  const Input& in = *kept.mesh;
  o.Raw(apart ? kPartsMagic : kMagic, 8);
  o.Put(kBakeFormat);
  o.Put(kept.planVersion);
  o.Block(SavePlan(*kept.plan));
  o.Block(in.mesh.points);
  o.Block(in.mesh.tris);
  // Which face the host handed each triangle came from, and what BuildMesh
  // left out: saved after BuildMesh, the triangles alone came back as if no
  // face was refused, and Texture Bake, which counts the host's UVs per
  // face, said the child had changed (the audit of 2026-10-07, L3).
  o.Block(in.mesh.hostFace);
  o.Put<std::int32_t>(in.mesh.report.droppedFaces);
  o.Put<std::int32_t>(in.mesh.report.flatFaces);
  o.Put<std::int32_t>(in.mesh.report.nonManifoldEdges);
  for (const Vec3& v : {in.gravity, in.offset, in.scale}) o.Put(v);
  o.Put(in.surfaceOffset);
  const std::uint64_t samples = in.samples != nullptr ? in.samples->size() : 0;
  o.Put(samples);
  if (apart)
    o.Put(samples > 0 ? SamplesSum(*in.samples) : kFnvBasis);
  else
    for (std::uint64_t k = 0; k < samples; ++k) o.Block((*in.samples)[(std::size_t)k]);
  o.Put<std::int32_t>(in.motionStart);
  o.Put<std::int32_t>(in.motionSubs);
  o.Put(in.guardTopo);
  o.Block(in.rain != nullptr ? in.rain->share : std::vector<double>());
  o.Put(in.rainControl);
  o.Put(Fnv(kFnvBasis, o.b.data(), o.b.size()));
  return o.b;
}

// LoadBake, or with `apart` set LoadBakeParts, the samples taken from it.
bool Load(const unsigned char* data, std::size_t size, Samples* apart, Kept* out) {
  if (data == nullptr || size < 8 + 4 + 8 || std::memcmp(data, apart != nullptr ? kPartsMagic : kMagic, 8) != 0)
    return false;
  std::uint64_t sum = 0;
  std::memcpy(&sum, data + size - 8, 8);
  if (sum != Fnv(kFnvBasis, data, size - 8)) return false;
  In r{data + 8, size - 8 - 8};
  std::uint32_t format = 0, version = 0;
  // Parts came with format 3; a whole bake of format 2 has no version.
  if (!r.Get(&format) || !(format == kBakeFormat || (apart == nullptr && format == kUnversionedFormat))) return false;
  if (format >= kBakeFormat && !r.Get(&version)) return false;
  std::vector<unsigned char> planBytes;
  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;
  std::vector<int> hostFace;
  std::int32_t dropped = 0, flat = 0, unjoined = 0;
  if (!r.Block(&planBytes) || !r.Block(&points) || !r.Block(&tris) || !r.Block(&hostFace) || !r.Get(&dropped) ||
      !r.Get(&flat) || !r.Get(&unjoined) || hostFace.size() != tris.size())
    return false;
  auto in = std::make_shared<Input>();
  if (!r.Get(&in->gravity) || !r.Get(&in->offset) || !r.Get(&in->scale) || !r.Get(&in->surfaceOffset)) return false;
  std::uint64_t sampleCount = 0;
  if (!r.Get(&sampleCount)) return false;
  auto samples = std::make_shared<Samples>();
  if (apart != nullptr) {
    std::uint64_t samplesSum = 0;
    if (!r.Get(&samplesSum) || apart->size() != sampleCount) return false;
    for (const std::vector<Vec3>& pose : *apart)
      if (pose.size() != points.size()) return false;
    if (SamplesSum(*apart) != samplesSum) return false;
    *samples = std::move(*apart);
  } else {
    for (std::uint64_t k = 0; k < sampleCount; ++k) {
      std::vector<Vec3> pose;
      if (!r.Block(&pose) || pose.size() != points.size()) return false;
      samples->push_back(std::move(pose));
    }
  }
  std::int32_t start = 0, subs = 1;
  std::uint64_t guard = 0;
  std::vector<double> rain;
  double rainControl = -1.0;
  if (!r.Get(&start) || !r.Get(&subs) || !r.Get(&guard) || !r.Block(&rain) || !r.Get(&rainControl) || r.left != 0)
    return false;
  // The plan's triangles are its object's: a plan drawn on a mesh with fewer
  // triangles reads past its end.
  for (const std::array<int, 3>& t : tris)
    for (int c : t)
      if (c < 0 || c >= (int)points.size()) return false;
  auto plan = std::make_shared<Plan>();
  if (!LoadPlan(planBytes.data(), planBytes.size(), plan.get())) return false;
  for (const Segment& g : plan->segs)
    if (g.tri >= (int)tris.size()) return false;
  for (const Bead& b : plan->beads)
    if (b.tri >= (int)tris.size()) return false;
  in->mesh = BuildMesh(std::move(points), std::move(tris));
  if (in->mesh.tris.size() != hostFace.size()) return false;
  in->mesh.hostFace = std::move(hostFace);
  in->mesh.report.droppedFaces = dropped;
  in->mesh.report.flatFaces = flat;
  in->mesh.report.nonManifoldEdges = unjoined;
  Fingerprint(in.get());
  if (sampleCount > 0) {
    std::shared_ptr<const Samples> kept = samples;
    in->samples = kept;
    in->motion = MotionOf(kept, start, subs);
    in->motionStart = start;
    in->motionSubs = subs < 1 ? 1 : subs;
    in->guardTopo = guard;
  }
  if (!rain.empty()) {
    in->rain = std::make_shared<RainOverTime>();
    in->rain->share = std::move(rain);
    in->rainControl = rainControl;
  }
  *out = Kept(std::move(plan), std::move(in), version);
  return true;
}

}  // namespace

std::vector<unsigned char> SaveBake(const Kept& kept) { return Save(kept, false); }

bool LoadBake(const unsigned char* data, std::size_t size, Kept* out) { return Load(data, size, nullptr, out); }

std::vector<unsigned char> SaveBakeParts(const Kept& kept) { return Save(kept, true); }

bool LoadBakeParts(const unsigned char* data, std::size_t size, std::vector<std::vector<Vec3>> samples, Kept* out) {
  return Load(data, size, &samples, out);
}

std::vector<unsigned char> SaveHeld(const Held& held) {
  Out o;
  o.Raw(kHeldMagic, 8);
  o.Put(kHeldFormat);
  o.Put<std::int32_t>(held.frame);
  o.Put(held.topo);
  o.Put<std::uint8_t>(held.onSamples ? 1 : 0);
  o.Block(held.wet);
  o.Put<std::uint64_t>(held.sourceNames.size());
  for (const std::string& name : held.sourceNames) o.Block(std::vector<char>(name.begin(), name.end()));
  o.Block(SaveFrozen(held.frozen));
  o.Put(Fnv(kFnvBasis, o.b.data(), o.b.size()));
  return o.b;
}

bool LoadHeld(const unsigned char* data, std::size_t size, Held* out) {
  if (data == nullptr || size < 8 + 4 + 8 || std::memcmp(data, kHeldMagic, 8) != 0) return false;
  std::uint64_t sum = 0;
  std::memcpy(&sum, data + size - 8, 8);
  if (sum != Fnv(kFnvBasis, data, size - 8)) return false;
  In r{data + 8, size - 8 - 8};
  std::uint32_t format = 0;
  Held h;
  std::int32_t frame = 0;
  std::uint8_t onSamples = 0;
  std::uint64_t names = 0;
  if (!r.Get(&format) || format != kHeldFormat || !r.Get(&frame) || !r.Get(&h.topo) || !r.Get(&onSamples) ||
      !r.Block(&h.wet) || !r.Get(&names) || names > r.left)
    return false;
  for (std::uint64_t k = 0; k < names; ++k) {
    std::vector<char> name;
    if (!r.Block(&name)) return false;
    h.sourceNames.emplace_back(name.begin(), name.end());
  }
  std::vector<unsigned char> frozen;
  if (!r.Block(&frozen) || r.left != 0 || !LoadFrozen(frozen.data(), frozen.size(), &h.frozen)) return false;
  h.frame = frame;
  h.onSamples = onSamples != 0;
  *out = std::move(h);
  return true;
}

}  // namespace drippy::host
