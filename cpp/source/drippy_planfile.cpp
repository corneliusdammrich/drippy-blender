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

#include "drippy_planfile.h"
#include "drippy_fields.h"
#include "drippy_internal.h"
#include "drippy_planio.h"
#include "drippy_settings.h"
#include "drippy_tiles.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>

namespace drippy {

// Big Surface's tiles (Plan::tiles), written after the settings by
// WriteTiles and read back by ReadTiles: a zone, a column, and per strip set
// its shape, its mesh and each plan's own bytes, read back by LoadPlan.
// Beside the other records' lists (drippy_planio.h), where the Writer and
// the Reader find them.
namespace planio {
template <class IO> void Fields(IO& io, Zone& z) {
  io(z.tris); io(z.normal); io(z.down); io(z.across); io(z.origin);
  io(z.uMin); io(z.uMax); io(z.vMin); io(z.vMax); io(z.slope); io(z.footAway);
  io(z.strip);
}
template <class IO> constexpr void Fields(IO& io, Column& c) {
  io(c.zone); io(c.strip); io(c.variant); io(c.mirror); io(c.shift); io(c.u0);
}
}  // namespace planio

namespace {

using planio::Listed;
using planio::Reader;
using planio::Writer;

// "DRIPPLAN", the format, a marker that says the bytes are little-endian
// doubles as written, the length of what follows and a checksum over it.
// The format's number and the first one read are kPlanFormat and
// kFirstPlanFormat (drippy_planio.h).
const char kMagic[8] = {'D', 'R', 'I', 'P', 'P', 'L', 'A', 'N'};
const std::size_t kHeader = 8 + 4 + 8 + 8 + 8;

std::uint64_t Fnv(const unsigned char* p, std::size_t n) {
  return Fnv1a(kFnvStart, p, n);
}

static_assert(Listed<Segment>() == FieldCount<Segment>(),
              "a Segment member is missing from its Fields");
static_assert(Listed<Bead>() == FieldCount<Bead>(),
              "a Bead member is missing from its Fields");
static_assert(Listed<FlungWater>() == FieldCount<FlungWater>(),
              "a FlungWater member is missing from its Fields");
static_assert(Listed<SplashImpact>() == FieldCount<SplashImpact>(),
              "a SplashImpact member is missing from its Fields");
static_assert(Listed<SplashFootPlace>() == FieldCount<SplashFootPlace>(),
              "a SplashFootPlace member is missing from its Fields");
static_assert(Listed<SplashDrop>() == FieldCount<SplashDrop>(),
              "a SplashDrop member is missing from its Fields");
static_assert(Listed<Plan::BreakUpTally>() == FieldCount<Plan::BreakUpTally>(),
              "a BreakUpTally member is missing from its Fields");

// Plan holds vectors, so it is counted here rather than listed at compile
// time: each io above and the settings, which go by name. When this fails a
// member was added to Plan: list it in its Fields (drippy_planio.h) as a
// field arriving at a raised kPlanFormat, and set
// the count to what the compiler now says. `splashLandings` is the one member
// not written: it is an index over `splashes`, made again on reading, so a
// plan with no splashes has the bytes it always had.
static_assert(FieldCount<Plan::Stats>() == 8,
              "a Plan::Stats member was added: list it in Fields(IO&, Plan&)");
static_assert(Listed<SplashClear>() == FieldCount<SplashClear>(),
              "a SplashClear member is missing from its Fields");
static_assert(FieldCount<Plan>() == 35,
              "a Plan member was added: list it in Fields(IO&, Plan&)");

static_assert(FieldCount<Zone>() == 12, "a Zone member was added: list it in its Fields");
static_assert(Listed<Column>() == FieldCount<Column>(), "a Column member is missing from its Fields");

// Nothing at all without tiles, so a plan without them has the bytes it
// always had; with them, a mark first. Without `settings` (a plan's content,
// PlanContent) the strips' and splashes' plans go in as their content too,
// naming no setting: whole, they carried the table into the content of every
// Big Surface plan (the final review of 2026-11-25, F05).
void WriteTiles(Writer& w, const PlanTiles* tiles, bool settings) {
  if (tiles == nullptr) return;
  w(true);
  w(tiles->zones);
  w(static_cast<std::uint64_t>(tiles->strips.size()));
  for (const StripSet& set : tiles->strips) {
    w(set.slope);
    w(set.strip.length);
    w(set.strip.width);
    w(set.strip.foot);
    w(set.strip.mesh.points);
    w(set.strip.mesh.tris);
    w(static_cast<std::uint64_t>(set.plans.size()));
    for (const Plan& plan : set.plans) {
      const std::vector<unsigned char> bytes = settings ? SavePlan(plan) : PlanContent(plan);
      w(static_cast<std::uint64_t>(bytes.size()));
      w.Raw(bytes.data(), bytes.size());
    }
  }
  w(tiles->columns);
  // Its splashes (TileSplashes), each a plan of its own on the patch.
  const TileSplashes& sp = tiles->splashes;
  w(static_cast<std::uint64_t>(sp.plans.size()));
  for (const Plan& plan : sp.plans) {
    const std::vector<unsigned char> bytes = settings ? SavePlan(plan) : PlanContent(plan);
    w(static_cast<std::uint64_t>(bytes.size()));
    w.Raw(bytes.data(), bytes.size());
  }
  w(sp.life);
  w(sp.weight);
  w(sp.share);
  w(sp.perSecond);
}

bool ReadTiles(Reader& r, std::shared_ptr<const PlanTiles>* out) {
  if (!r.ok || r.p == r.end) return r.ok;   // a plan without tiles ends here
  bool has = false;
  r(has);
  if (!r.ok || !has) return false;
  auto tiles = std::make_shared<PlanTiles>();
  r(tiles->zones);
  const std::size_t sets = r.Count(64);
  tiles->strips.resize(sets);
  for (StripSet& set : tiles->strips) {
    r(set.slope);
    r(set.strip.length);
    r(set.strip.width);
    r(set.strip.foot);
    std::vector<Vec3> points;
    std::vector<std::array<int, 3>> tris;
    r(points);
    r(tris);
    if (!r.ok) return false;
    for (const std::array<int, 3>& t : tris) {
      for (int v : t) {
        if (v < 0 || static_cast<std::size_t>(v) >= points.size()) return false;
      }
    }
    set.strip.mesh = BuildMesh(std::move(points), std::move(tris));
    const std::size_t plans = r.Count(8);
    set.plans.resize(plans);
    for (Plan& plan : set.plans) {
      const std::size_t n = r.Count(1);
      if (!r.ok || static_cast<std::size_t>(r.end - r.p) < n) return false;
      if (!LoadPlan(r.p, n, &plan) || !PlanFitsMesh(plan, set.strip.mesh)) return false;
      r.p += n;
    }
  }
  r(tiles->columns);
  TileSplashes& sp = tiles->splashes;
  sp.plans.resize(r.Count(8));
  if (!sp.plans.empty()) {
    const Mesh patch = SplashPatch();
    for (Plan& plan : sp.plans) {
      const std::size_t n = r.Count(1);
      if (!r.ok || static_cast<std::size_t>(r.end - r.p) < n) return false;
      if (!LoadPlan(r.p, n, &plan) || !PlanFitsMesh(plan, patch) || plan.splashes.size() != 1) return false;
      r.p += n;
    }
  }
  r(sp.life);
  r(sp.weight);
  r(sp.share);
  r(sp.perSecond);
  if (!r.ok) return false;
  *out = std::move(tiles);
  return true;
}

// Every index the tiles hold names something they or the mesh have.
bool TilesAreWhole(const PlanTiles& t, int meshTris) {
  for (const Zone& z : t.zones) {
    if (z.strip < 0 || static_cast<std::size_t>(z.strip) >= t.strips.size()) return false;
    for (int tri : z.tris) {
      if (tri < 0 || tri >= meshTris) return false;
    }
  }
  for (const StripSet& set : t.strips) {
    if (set.plans.empty()) return false;
  }
  for (const Column& c : t.columns) {
    if (c.zone < 0 || static_cast<std::size_t>(c.zone) >= t.zones.size()) return false;
    if (c.strip < 0 || static_cast<std::size_t>(c.strip) >= t.strips.size()) return false;
    if (c.variant < 0 ||
        static_cast<std::size_t>(c.variant) >= t.strips[static_cast<std::size_t>(c.strip)].plans.size()) {
      return false;
    }
  }
  // Its splashes: a life each, and where the rain lands on every triangle.
  const TileSplashes& sp = t.splashes;
  if (sp.life.size() != sp.plans.size()) return false;
  if (!sp.plans.empty() && sp.weight.size() != static_cast<std::size_t>(meshTris) + 1) return false;
  if (!std::isfinite(sp.perSecond) || sp.perSecond < 0.0) return false;
  return true;
}

}  // namespace

namespace {

// The plan's bytes after the header: its fields, its settings by name (unless
// settings is false), its tiles.
void WriteBody(std::vector<unsigned char>& out, const Plan& plan, bool settings) {
  Writer w{out, kPlanFormat};
  Fields(w, const_cast<Plan&>(plan));
  // The settings by name, so a plan outlives a setting being added: one it
  // does not name keeps its default, one no longer there is passed over.
  // The seed whole, as the key takes it, since above 2^53 it is no double.
  if (settings) {
    const std::vector<SettingSpec>& table = SettingsTable();
    w(static_cast<std::uint64_t>(table.size()));
    for (const SettingSpec& e : table) {
      w(std::string(e.name));
      w(e.get(plan.settings));
    }
    w(plan.settings.seed);
  }
  WriteTiles(w, plan.tiles.get(), settings);
}

}  // namespace

namespace {

// The 36 bytes in front of a plan and of a held frame: the format's magic, its
// number, a 1.0 to tell the byte order, the length after the header and its
// checksum. Written and checked by one pair, where the two formats had a copy
// each (the audit of 2026-11-24, F102).
void Seal(std::vector<unsigned char>* out, const char magic[8], std::uint32_t format) {
  const std::uint64_t length = out->size() - kHeader;
  const std::uint64_t sum = Fnv(out->data() + kHeader, out->size() - kHeader);
  const double one = 1.0;
  unsigned char* h = out->data();
  std::memcpy(h, magic, 8);
  std::memcpy(h + 8, &format, 4);
  std::memcpy(h + 12, &one, 8);
  std::memcpy(h + 20, &length, 8);
  std::memcpy(h + 28, &sum, 8);
}

// Whether the bytes are sealed whole as `magic` of a format from `first` to
// `last`, and which (`format`).
bool Sealed(const unsigned char* data, std::size_t size, const char magic[8], std::uint32_t first,
            std::uint32_t last, std::uint32_t* format) {
  if (size < kHeader) return false;
  std::uint32_t got = 0;
  double one = 0.0;
  std::uint64_t length = 0, sum = 0;
  std::memcpy(&got, data + 8, 4);
  std::memcpy(&one, data + 12, 8);
  std::memcpy(&length, data + 20, 8);
  std::memcpy(&sum, data + 28, 8);
  *format = got;
  return std::memcmp(data, magic, 8) == 0 && got >= first && got <= last && one == 1.0 &&
         length == size - kHeader && Fnv(data + kHeader, size - kHeader) == sum;
}

}  // namespace

std::vector<unsigned char> SavePlan(const Plan& plan) {
  std::vector<unsigned char> out(kHeader, 0);
  WriteBody(out, plan, true);

  Seal(&out, kMagic, kPlanFormat);
  return out;
}

std::vector<unsigned char> PlanContent(const Plan& plan) {
  Plan bare = plan;
  bare.key = 0;
  bare.waterKey = 0;
  bare.splashKey = 0;
  // Whether it was made on a motion says what built it too: a motion that
  // never moves plans the still plan's water to the bit.
  bare.moving = false;
  // And the mesh's size, which only says which mesh it was made on.
  bare.meshTris = 0;
  // And no settings: the key says what built it, and with the table of
  // settings in the content every setting added moved every plan's
  // fingerprint, which forced kWaterVersion up and planned every kept bake
  // again (the audit of 2026-11-24, F05).
  std::vector<unsigned char> out;
  WriteBody(out, bare, false);
  return out;
}

bool PlanIsWhole(const Plan& p) {
  const auto in = [](long long i, std::size_t n) {
    return i >= 0 && static_cast<unsigned long long>(i) < n;
  };
  const auto inOrNone = [&](long long i, std::size_t n) {
    return i == -1 || in(i, n);
  };
  // Every record names a triangle of the mesh the plan was made on, which
  // is not in the file but whose size is: none may name one past it.
  if (p.meshTris < 0) return false;
  const std::size_t tris = static_cast<std::size_t>(p.meshTris);
  for (const Segment& g : p.segs) {
    if (!inOrNone(g.tri, tris)) return false;
  }
  for (const Bead& b : p.beads) {
    if (!inOrNone(b.tri, tris)) return false;
  }
  for (const SplashImpact& im : p.splashes) {
    if (!inOrNone(im.tri, tris)) return false;
  }
  const std::size_t drops = static_cast<std::size_t>(std::max(p.dropCount, 0));
  if (p.dropCount < 0 || p.dropOffset.size() != drops + 1) return false;
  if (p.dropOffset[0] < 0) return false;
  for (std::size_t d = 0; d < drops; ++d) {
    if (p.dropOffset[d] > p.dropOffset[d + 1]) return false;
  }
  if (static_cast<std::size_t>(p.dropOffset.back()) > p.segs.size()) {
    return false;
  }
  // The sources' slots: a run of the last slots, in order, none past the end.
  if (p.sourceFrom < 0 || p.sourceFrom > p.dropCount) return false;
  if (!p.sourceOffset.empty()) {
    if (p.sourceOffset[0] != 0) return false;
    for (std::size_t k = 0; k + 1 < p.sourceOffset.size(); ++k) {
      if (p.sourceOffset[k] > p.sourceOffset[k + 1]) return false;
    }
    if (p.sourceFrom + p.sourceOffset.back() != p.dropCount) return false;
    if (p.sourceStays.size() + 1 != p.sourceOffset.size()) return false;
  } else if (p.sourceFrom != p.dropCount || !p.sourceStays.empty()) {
    return false;
  }
  // The side table of source water: one entry each, stretches in order.
  if (p.shareOf.size() != p.shareSeg.size() ||
      p.shareSource.size() != p.shareSeg.size()) {
    return false;
  }
  for (std::size_t k = 0; k < p.shareSeg.size(); ++k) {
    if (!in(p.shareSeg[k], p.segs.size())) return false;
    if (k > 0 && p.shareSeg[k] <= p.shareSeg[k - 1]) return false;
    if (!(p.shareOf[k] >= 0.0f && p.shareOf[k] <= 1.0f)) return false;
  }
  for (const Segment& g : p.segs) {
    if (g.tri < -1 || g.edge < -1 || g.edge > 2) return false;
  }
  const std::size_t beads = p.beads.size();
  const std::size_t slots = p.mistOffset.empty() ? 0 : p.mistOffset.size() - 1;
  for (const Bead& b : p.beads) {
    if (b.tri < -1 || !inOrNone(b.prev, beads) || !inOrNone(b.next, beads) ||
        !inOrNone(b.takenBy, drops) || !inOrNone(b.drop, drops) ||
        !inOrNone(b.flung, p.flung.size())) {
      return false;
    }
    if (b.mist < -1 || (slots > 0 && b.mist >= static_cast<int>(slots))) {
      return false;
    }
  }
  if (!p.mistOffset.empty()) {
    if (p.mistOffset[0] < 0) return false;
    for (std::size_t k = 0; k + 1 < p.mistOffset.size(); ++k) {
      if (p.mistOffset[k] > p.mistOffset[k + 1]) return false;
    }
    if (static_cast<std::size_t>(p.mistOffset.back()) > p.mistBeads.size()) {
      return false;
    }
  }
  for (int i : p.mistBeads) {
    if (!in(i, beads)) return false;
  }
  const std::size_t feet =
      static_cast<std::size_t>(kSplashFootAround) * kSplashFootRings;
  for (const SplashImpact& im : p.splashes) {
    if (im.tri < -1 || im.firstDrop < 0 || im.dropCount < 0) return false;
    if (im.seg < -1 || im.seg >= static_cast<int>(p.segs.size())) return false;
    if (static_cast<std::size_t>(im.firstDrop) +
            static_cast<std::size_t>(im.dropCount) > p.splashDrops.size()) {
      return false;
    }
    if (im.firstFoot != -1 &&
        (im.firstFoot < 0 ||
         static_cast<std::size_t>(im.firstFoot) + feet > p.splashFeet.size())) {
      return false;
    }
  }
  for (const SplashDrop& d : p.splashDrops) {
    if (!inOrNone(d.tri, tris) || d.spike < -1) return false;
  }
  for (const SplashFootPlace& f : p.splashFeet) {
    if (!inOrNone(f.tri, tris)) return false;
  }
  // By bead, each once, each a bead there is: the readout looks them up by
  // halving.
  for (std::size_t i = 0; i < p.splashClears.size(); ++i) {
    if (!in(p.splashClears[i].bead, p.beads.size())) return false;
    if (i > 0 && !(p.splashClears[i - 1].bead < p.splashClears[i].bead)) return false;
  }
  return true;
}

bool LoadPlan(const unsigned char* data, std::size_t size, Plan* plan) {
  std::uint32_t format = 0;
  if (data == nullptr || plan == nullptr ||
      !Sealed(data, size, kMagic, kFirstPlanFormat, kPlanFormat, &format)) {
    return false;
  }
  // Allocation failure on bytes that ask for more than there is is a
  // refusal, as the function promises, never an exception.
  try {
    Plan got;
    Reader r{data + kHeader, data + size, format};
    Fields(r, got);
    const std::size_t named = r.Count(9);
    for (std::size_t i = 0; i < named && r.ok; ++i) {
      std::string name;
      double v = 0.0;
      r(name);
      r(v);
      const SettingSpec* e = FindSetting(name.c_str());
      // The seed is read whole below; through a double it is undefined
      // past what a double holds (the audit of 2026-09-24).
      if (e != nullptr && r.ok && name != "seed") e->set(got.settings, v);
    }
    r(got.settings.seed);
    if (!ReadTiles(r, &got.tiles)) return false;
    if (!r.ok || r.p != r.end) return false;
    if (got.tiles && !TilesAreWhole(*got.tiles, got.meshTris)) return false;
    got.settings = Validated(got.settings);
    if (!PlanIsWhole(got)) return false;
    IndexSplashLandings(&got);
    *plan = std::move(got);
    return true;
  } catch (const std::bad_alloc&) {
    return false;
  } catch (const std::length_error&) {
    return false;
  }
}

namespace {

// "DRIPFROZ", then as a plan's header: the format, the endianness marker,
// the length and the checksum. Raise kFrozenFormat (drippy_planio.h) when a
// field below is added, and list it as arriving there; raise
// kFirstFrozenFormat with it when one is taken out or changes its meaning.
// The counts under it stop the build when a member is added and not listed.
const char kFrozenMagic[8] = {'D', 'R', 'I', 'P', 'F', 'R', 'O', 'Z'};

}  // namespace

namespace planio {
template <class IO> void Fields(IO& io, Surface& s) {
  io(s.points); io(s.tris); io(s.velocity); io(s.body); io(s.kind); io(s.age);
  io(s.source); io(s.sourceOf);
}
template <class IO> void Fields(IO& io, MistInstances& m) {
  io(m.droplets); io(m.id); io(m.velocity);
}
template <class IO> void Fields(IO& io, SplashInstances& m) {
  io(m.droplets); io(m.id); io(m.velocity);
}
template <class IO> void Fields(IO& io, FrozenFrame& f) {
  Fields(io, f.frame.surface);
  Fields(io, f.frame.mist);
  Fields(io, f.frame.splashDroplets);
  io(f.triCount); io(f.triKey); io(f.tri); io(f.at); io(f.mistTri); io(f.mistAt);
  io(f.splashTri); io(f.splashAt); io(f.mistAxes); io(f.splashAxes);
}
}  // namespace planio

namespace {

static_assert(FieldCount<Instance>() == 4, "an Instance member was added: list it and raise kFrozenFormat");
static_assert(FieldCount<Surface>() == 8, "a Surface member was added: list it here and raise kFrozenFormat, and list it in ForPointChannels or ForTriChannels (drippy_shape.h)");
static_assert(FieldCount<MistInstances>() == 3, "a MistInstances member was added: list it and raise kFrozenFormat");
static_assert(FieldCount<SplashInstances>() == 3, "a SplashInstances member was added: list it and raise kFrozenFormat");
// Frame::tiles is not held: FreezeFrame turns Big Surface's instances into
// the triangles they stand for. Nor Frame::skeleton: a held frame is its
// skin, and has no plan to read one from.
static_assert(FieldCount<Frame>() == 5, "a Frame member was added: list it and raise kFrozenFormat");
static_assert(FieldCount<FrozenFrame>() == 11, "a FrozenFrame member was added: list it and raise kFrozenFormat");

}  // namespace

std::vector<unsigned char> SaveFrozen(const FrozenFrame& frozen) {
  std::vector<unsigned char> out(kHeader, 0);
  Writer w{out, kFrozenFormat};
  Fields(w, const_cast<FrozenFrame&>(frozen));
  Seal(&out, kFrozenMagic, kFrozenFormat);
  return out;
}

bool LoadFrozen(const unsigned char* data, std::size_t size, FrozenFrame* out) {
  std::uint32_t format = 0;
  if (data == nullptr || out == nullptr ||
      !Sealed(data, size, kFrozenMagic, kFirstFrozenFormat, kFrozenFormat, &format)) {
    return false;
  }
  try {
    FrozenFrame got;
    Reader r{data + kHeader, data + size, format};
    Fields(r, got);
    if (!r.ok || r.p != r.end || !FrozenIsWhole(got)) return false;
    *out = std::move(got);
    return true;
  } catch (const std::bad_alloc&) {
    return false;
  } catch (const std::length_error&) {
    return false;
  }
}

}  // namespace drippy
