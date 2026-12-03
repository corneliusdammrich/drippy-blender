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

// How a plan and a held frame go into bytes and come back, field by field:
// the one list of each record's fields (Fields) that both directions walk,
// and the format each field arrived at.
//
// For drippy_planfile.cpp and its tests only; a host reads and writes
// through SavePlan, LoadPlan, SaveFrozen and LoadFrozen (drippy_planfile.h).
//
// THE FORMAT A FIELD ARRIVED AT (the audit of 2026-11-24, F28). A file names
// the format it was written in, and a reader reads every format from the
// first it knows (kFirstPlanFormat, kFirstFrozenFormat) to its own. A field
// added to a record goes at the END of its Fields as `io.Since(N, field)`,
// N being the format raised for it: a file of a format before N has no bytes
// for it, and the reader leaves it at the default the record is made with,
// so every bake and every held frame of an older format still reads. The
// fields there were at the first format are listed plainly. Taking a field
// out, or changing what one means, cannot be read that way: raise the first
// format to the new one, which refuses every file before it.
#pragma once

#include "drippy_core.h"
#include "drippy_fields.h"
#include "drippy_shape.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace drippy {

// A plan's format, and the first a reader still reads. 5 and 6 held the wet
// spot, taken out; 10 added the break-up tally. 15 added which sources'
// streaks stay; 16 took out the hollow tally and the count of water out of
// a full hollow, with the pools (2026-10-02). The raises after 16 are not
// listed here: docs/history.md records them where they were made (17 and 18
// there so far), and git has the rest (the audit of 2026-11-24, F105). 19 is
// the first written with the fields' formats, so the first read.
constexpr std::uint32_t kPlanFormat = 19;
constexpr std::uint32_t kFirstPlanFormat = 19;
// A held frame's (SaveFrozen), the same way.
constexpr std::uint32_t kFrozenFormat = 1;
constexpr std::uint32_t kFirstFrozenFormat = 1;

namespace planio {

template <class IO> constexpr void Fields(IO& io, int& v);
template <class IO> constexpr void Fields(IO& io, Segment& s);
template <class IO> constexpr void Fields(IO& io, Bead& b);
template <class IO> constexpr void Fields(IO& io, FlungWater& f);
template <class IO> constexpr void Fields(IO& io, SplashImpact& s);
template <class IO> constexpr void Fields(IO& io, SplashFootPlace& f);
template <class IO> constexpr void Fields(IO& io, SplashDrop& d);
template <class IO> constexpr void Fields(IO& io, Plan::BreakUpTally& b);
template <class IO> constexpr void Fields(IO& io, SplashClear& c);

// Every record's Fields names each of its members once. Counted rather than
// sized, so a member added where a struct had padding stops the build too,
// which the size checks that stood here let through (the audit of
// 2026-09-24): add it at the end of its Fields list as arriving at a raised
// format (Since).
struct Counter {
  std::size_t n = 0;
  template <class T>
  constexpr void operator()(const T&) { ++n; }
  template <class T>
  constexpr void Since(std::uint32_t, const T&) { ++n; }
};

template <class T>
constexpr std::size_t Listed() {
  T record{};
  Counter c;
  Fields(c, record);
  return c.n;
}

// The fewest bytes one record of T takes in the file, so a count read from
// damaged bytes can ask for no more records than the bytes left could hold.
// It allowed one per byte, and a 16 MB file claiming a long table reached
// 2 GB before it was refused (the audit of 2026-09-24). Of the format the
// bytes are in: a record of an older one is shorter.
struct Sizer {
  std::uint32_t format;
  std::size_t n = 0;
  constexpr void operator()(const double&) { n += 8; }
  constexpr void operator()(const std::uint64_t&) { n += 8; }
  constexpr void operator()(const long long&) { n += 8; }
  constexpr void operator()(const int&) { n += 4; }
  constexpr void operator()(const float&) { n += 4; }
  constexpr void operator()(const bool&) { n += 1; }
  constexpr void operator()(const std::uint8_t&) { n += 1; }
  constexpr void operator()(const Vec3&) { n += 24; }
  // A list within a record (a zone's triangles): its count at the least.
  template <class T>
  void operator()(const std::vector<T>&) { n += 8; }
  template <class T>
  void Since(std::uint32_t arrived, const T& v) {
    if (format >= arrived) (*this)(v);
  }
};
template <class T>
std::size_t OnDisk(std::uint32_t format) {
  T record{};
  Sizer s{format};
  Fields(s, record);
  return s.n > 0 ? s.n : 1;
}

// Both ends see every field through the same list, so what is written and
// what is read cannot drift apart. Each writes and reads as format `format`:
// a field that arrived after it (Since) has no bytes there. SavePlan and
// SaveFrozen write their own format, so every field.
struct Writer {
  std::vector<unsigned char>& out;
  std::uint32_t format;
  void Raw(const void* p, std::size_t n) {
    const unsigned char* b = static_cast<const unsigned char*>(p);
    out.insert(out.end(), b, b + n);
  }
  void operator()(const double& v) { Raw(&v, 8); }
  void operator()(const std::uint64_t& v) { Raw(&v, 8); }
  void operator()(const long long& v) { Raw(&v, 8); }
  void operator()(const int& v) { Raw(&v, 4); }
  void operator()(const float& v) { Raw(&v, 4); }
  void operator()(const bool& v) {
    const unsigned char b = v ? 1 : 0;
    Raw(&b, 1);
  }
  void operator()(const std::uint8_t& v) { Raw(&v, 1); }
  void operator()(const Vec3& v) {
    (*this)(v.x);
    (*this)(v.y);
    (*this)(v.z);
  }
  void operator()(const std::string& s) {
    (*this)(static_cast<std::uint64_t>(s.size()));
    Raw(s.data(), s.size());
  }
  template <class T>
  void operator()(const std::vector<T>& list) {
    (*this)(static_cast<std::uint64_t>(list.size()));
    for (const T& e : list) Fields(*this, const_cast<T&>(e));
  }
  // A field that arrived at format `arrived`.
  template <class T>
  void Since(std::uint32_t arrived, const T& v) {
    if (format >= arrived) (*this)(v);
  }
};

struct Reader {
  const unsigned char* p;
  const unsigned char* end;
  std::uint32_t format;   // the one the bytes say they are in
  bool ok = true;
  void Raw(void* to, std::size_t n) {
    if (!ok || static_cast<std::size_t>(end - p) < n) {
      ok = false;
      std::memset(to, 0, n);
      return;
    }
    std::memcpy(to, p, n);
    p += n;
  }
  void operator()(double& v) { Raw(&v, 8); }
  void operator()(std::uint64_t& v) { Raw(&v, 8); }
  void operator()(long long& v) { Raw(&v, 8); }
  void operator()(int& v) { Raw(&v, 4); }
  void operator()(float& v) { Raw(&v, 4); }
  void operator()(bool& v) {
    unsigned char b = 0;
    Raw(&b, 1);
    v = b != 0;
  }
  void operator()(std::uint8_t& v) { Raw(&v, 1); }
  void operator()(Vec3& v) {
    (*this)(v.x);
    (*this)(v.y);
    (*this)(v.z);
  }
  // A count no longer than the bytes left could hold, `least` to an entry,
  // so damaged bytes cannot ask for a vector the size of the address space.
  std::size_t Count(std::size_t least) {
    std::uint64_t n = 0;
    (*this)(n);
    if (ok && n > static_cast<std::uint64_t>(end - p) / least) ok = false;
    return ok ? static_cast<std::size_t>(n) : 0;
  }
  void operator()(std::string& s) {
    s.resize(Count(1));
    if (!s.empty()) Raw(&s[0], s.size());
  }
  template <class T>
  void operator()(std::vector<T>& list) {
    list.resize(Count(OnDisk<T>(format)));
    for (T& e : list) Fields(*this, e);
  }
  // A field that arrived at format `arrived`: read from bytes of that format
  // or a later one, and from older bytes, which have none for it, left at
  // the default the record was made with.
  template <class T>
  void Since(std::uint32_t arrived, T& v) {
    if (format >= arrived) (*this)(v);
  }
};


// The scalars are all a record is: an int is itself.
template <class IO> constexpr void Fields(IO& io, int& v) { io(v); }
template <class IO> constexpr void Fields(IO& io, float& v) { io(v); }
template <class IO> constexpr void Fields(IO& io, double& v) { io(v); }
template <class IO> constexpr void Fields(IO& io, Vec3& v) { io(v); }
template <class IO> constexpr void Fields(IO& io, std::array<int, 3>& t) {
  io(t[0]); io(t[1]); io(t[2]);
}
template <class IO> constexpr void Fields(IO& io, std::array<Vec3, 3>& a) {
  io(a[0]); io(a[1]); io(a[2]);
}
// A kind of water as its number, which WaterKind keeps for each kind.
template <class IO> void Fields(IO& io, WaterKind& k) {
  std::uint8_t v = static_cast<std::uint8_t>(k);
  io(v);
  k = static_cast<WaterKind>(v);
}
template <class IO> constexpr void Fields(IO& io, Instance& d) {
  io(d.pos); io(d.x); io(d.y); io(d.z);
}

template <class IO> constexpr void Fields(IO& io, Segment& s) {
  io(s.tri); io(s.edge); io(s.t0); io(s.t1); io(s.p0); io(s.v0); io(s.vT);
  io(s.tau); io(s.radius); io(s.radius1); io(s.cubeRamp); io(s.volumeRamp);
  io(s.fading); io(s.falling); io(s.resting); io(s.replaced); io(s.onEdge);
  io(s.letGo);
}

template <class IO> constexpr void Fields(IO& io, Bead& b) {
  io(b.tri); io(b.takenBy); io(b.pos); io(b.t0); io(b.t1); io(b.radius);
  io(b.track); io(b.prev); io(b.next); io(b.linkUntil); io(b.dryOver);
  io(b.dryEnd); io(b.takenAt); io(b.jitter); io(b.drop); io(b.mist);
  io(b.flung); io(b.share); io(b.source);
}

template <class IO> constexpr void Fields(IO& io, FlungWater& f) {
  io(f.at); io(f.from); io(f.vel);
}

template <class IO> constexpr void Fields(IO& io, SplashImpact& s) {
  io(s.at); io(s.tri); io(s.firstDrop); io(s.dropCount); io(s.place);
  io(s.normal); io(s.along); io(s.rain); io(s.diameter); io(s.keep);
  io(s.seed); io(s.firstFoot); io(s.pull); io(s.spin);
  io(s.seg); io(s.fall);
}

template <class IO> constexpr void Fields(IO& io, SplashFootPlace& f) {
  io(f.tri); io(f.pos);
}

template <class IO> constexpr void Fields(IO& io, SplashDrop& d) {
  io(d.at); io(d.grow); io(d.land); io(d.from); io(d.vel); io(d.radius);
  io(d.drag); io(d.spike); io(d.tri); io(d.lies); io(d.world); io(d.thrown);
  io(d.thrownFrom); io(d.thrownVel); io(d.thrownDrag); io(d.smear);
  io(d.rim); io(d.taken); io(d.swept); io(d.sweepOver);
}

template <class IO> constexpr void Fields(IO& io, Plan::BreakUpTally& b) {
  io(b.shed); io(b.noRoom); io(b.noSpare); io(b.mergedBack);
}

// Every value of Plan but the settings, which go by name.
template <class IO> void Fields(IO& io, Plan& p) {
  io(p.segs); io(p.dropOffset); io(p.t0); io(p.t1); io(p.timeScale);
  io(p.dropCount); io(p.meshTris); io(p.stats.mergeCount); io(p.stats.detachCount); io(p.stats.landCount);
  io(p.stats.creaseCount); io(p.stats.strandedCount); io(p.stats.retakes);
  io(p.stats.edgeReturnCount);
  Fields(io, p.stats.breakUp);
  io(p.cancelled); io(p.badFrame); io(p.moving); io(p.key); io(p.waterKey);
  io(p.splashKey); io(p.beads); io(p.beadLife);
  io(p.mistOffset); io(p.mistBeads); io(p.flung); io(p.splashes);
  io(p.splashDrops); io(p.splashFeet); io(p.splashSpan); io(p.beadAbsorb);
  io(p.beadPinch); io(p.splashClears); io(p.sourceFrom); io(p.sourceOffset);
  io(p.sourceStays);
  io(p.shareSeg); io(p.shareOf); io(p.shareSource);
}

template <class IO> constexpr void Fields(IO& io, SplashClear& c) {
  io(c.bead); io(c.at); io(c.over); io(c.back);
}

}  // namespace planio
}  // namespace drippy
