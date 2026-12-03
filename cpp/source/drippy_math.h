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

// Small vector math and the project's own random number generator.
// The core must never use a standard library distribution: their results are
// implementation-defined and would differ between compilers, which would make
// two machines place drops differently.
#pragma once

#include "drippy_fmath.h"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace drippy {

constexpr double kPi = 3.14159265358979323846;

inline double Radians(double degrees) { return degrees * kPi / 180.0; }
inline double Degrees(double radians) { return radians * 180.0 / kPi; }

// 0 at and below 0, 1 at and above 1, and the smooth cubic between. Anything
// that is not a number counts as past the end.
inline double Smoothstep01(double u) {
  const double c = u < 1.0 ? (u > 0.0 ? u : 0.0) : 1.0;
  return c * c * (3.0 - 2.0 * c);
}

// The same between `e0` and `e1`, either way round. The skin and the splash
// each had a copy of it.
inline double Smooth(double e0, double e1, double x) {
  return Smoothstep01((x - e0) / (e1 - e0));
}

// Water's density, kg/m^3. The splash had its own copy of it too.
constexpr double kWaterDensity = 1000.0;
// Water against air at 20 degrees, N/m.
constexpr double kSurfaceTension = 0.072;

// A double turned into an integer out of its range, or not a number, is
// undefined in C++, and the platforms part there: MSVC x64 gives the lowest
// value, Apple Silicon saturates and makes not a number 0, and clang may
// assume it never happens. A slug of 1e-19 m on bowl-viewer asked for a count
// past an int, and a Mac drew six streaks with 10 sections where Windows drew
// 20 to 40 (2026-10-07). These give what MSVC x64 gives, on every platform, so
// Windows moves by no bit: for a division by a length that can be next to
// nothing, a host's number, or a setting with no ceiling.
inline int ToInt(double x) {
  return x > -2147483649.0 && x < 2147483648.0 ? static_cast<int>(x)
                                                : -2147483647 - 1;
}
inline long long ToInt64(double x) {
  return x >= -9223372036854775808.0 && x < 9223372036854775808.0
             ? static_cast<long long>(x)
             : -9223372036854775807LL - 1;
}
// static_cast<int>(std::lround(x)) as MSVC x64 has it: its long is 32 bits
// and an lround past it is 0, where a Mac's long is 64 bits and the cast to
// an int wrapped.
inline int RoundToInt(double x) {
  return x > -2147483648.5 && x < 2147483647.5
             ? static_cast<int>(std::lround(x))
             : 0;
}

// The one spatial hash every grid in the engine files its cells under: three
// odd constants, mixed and folded into a table of `mask + 1` slots.
inline std::uint64_t CellHash(long long x, long long y, long long z,
                              std::uint64_t mask) {
  std::uint64_t h = static_cast<std::uint64_t>(x) * 0x9E3779B97F4A7C15ull ^
                    static_cast<std::uint64_t>(y) * 0xC2B2AE3D27D4EB4Full ^
                    static_cast<std::uint64_t>(z) * 0x165667B19E3779F9ull;
  h ^= h >> 29;
  return h & mask;
}

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
  return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Vec3 operator-(const Vec3& a, const Vec3& b) {
  return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Vec3 operator*(const Vec3& a, double s) {
  return Vec3{a.x * s, a.y * s, a.z * s};
}
inline double Dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 Cross(const Vec3& a, const Vec3& b) {
  return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
              a.x * b.y - a.y * b.x};
}
inline double Length(const Vec3& a) { return std::sqrt(Dot(a, a)); }
inline Vec3 Normalized(const Vec3& a) {
  const double len = Length(a);
  return len > 0.0 ? a * (1.0 / len) : Vec3{};
}

// The closest point of one triangle to p. Ericson, Real-Time Collision
// Detection, 5.1.5.
// Any direction not along the unit `n`: x unless `n` is nearly along x,
// then z. Written out eight times before (the audit of 2026-09-24).
inline Vec3 AnyAcross(const Vec3& n) {
  return std::fabs(n.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 0.0, 1.0};
}

// `v` with its part along the unit `n` taken out: what lies along a surface.
inline Vec3 AlongSurface(const Vec3& v, const Vec3& n) {
  return v - n * Dot(v, n);
}

// The volume of a ball of radius `r`.
inline double BallVolume(double r) { return (4.0 / 3.0) * kPi * r * r * r; }

inline Vec3 ClosestOnTri(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
  const Vec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = Dot(ab, ap), d2 = Dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) return a;
  const Vec3 bp = p - b;
  const double d3 = Dot(ab, bp), d4 = Dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) return b;
  const double vc = d1 * d4 - d3 * d2;
  // Each division is by an edge's length squared (d1 - d3 is |ab|^2), so a
  // triangle with two corners at one place skips that edge rather than
  // dividing nothing by nothing (the audit of 2026-09-29).
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 && d1 - d3 > 0.0) {
    return a + ab * (d1 / (d1 - d3));
  }
  const Vec3 cp = p - c;
  const double d5 = Dot(ab, cp), d6 = Dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 && d2 - d6 > 0.0) {
    return a + ac * (d2 / (d2 - d6));
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 &&
      (d4 - d3) + (d5 - d6) > 0.0) {
    return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  }
  const double sum = va + vb + vc;
  if (!(sum > 0.0)) {
    // No area: the nearest corner.
    const double la = Dot(ap, ap), lb = Dot(bp, bp), lc = Dot(cp, cp);
    return la <= lb && la <= lc ? a : (lb <= lc ? b : c);
  }
  const double denom = 1.0 / sum;
  return a + ab * (vb * denom) + ac * (vc * denom);
}

// SplitMix64. Chosen because it is four lines, has no state beyond one
// integer, and produces identical output on every compiler and platform.
// FNV-1a over `size` bytes, on from `h`, which is kFnvStart for a new hash.
// Written four times before (the audit of 2026-09-24).
constexpr std::uint64_t kFnvStart = 1469598103934665603ull;
inline std::uint64_t Fnv1a(std::uint64_t h, const void* data,
                           std::size_t size) {
  const unsigned char* p = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < size; ++i) h = (h ^ p[i]) * 1099511628211ull;
  return h;
}

class Rng {
 public:
  explicit Rng(std::uint64_t seed)
      : state_(seed ? seed : 0x9E3779B97F4A7C15ull) {}

  std::uint64_t Next() {
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }

  // Uniform in [0, 1). Built from the top 53 bits so the mapping is exact.
  double Uniform() {
    return static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0);
  }

 private:
  std::uint64_t state_;
};

// Gives one item of a set its own decorrelated seed. Two purposes: a drop's
// dice stay its own, so changing the drop count or the frame range does not
// reshuffle every other drop, and the whole pass becomes parallelisable
// because no drop depends on the stream position another one left behind.
inline std::uint64_t MixSeed(std::uint64_t seed, std::uint64_t index) {
  std::uint64_t z = seed + 0x9E3779B97F4A7C15ull * (index + 1);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}

}  // namespace drippy
