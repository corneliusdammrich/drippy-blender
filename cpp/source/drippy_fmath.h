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

// The engine's own sine, cosine, exponential, logarithm, power, cube root and
// arc functions, so the same scene plans the same water to the bit on every
// machine this builds for.
//
// Addition, subtraction, multiplication, division and the square root are
// rounded the same way everywhere, which IEEE 754 requires. Everything above
// them is each standard library's own: MSVC's `std::exp` and Apple's differ
// in a last bit now and then, the meander amplifies it, and a Mac planned
// another shower of the same rain than Windows did, measured on 2026-09-23.
// These are built from those five operations alone, and the engine calls
// nothing else; `TestTheEngineCallsNoPlatformMath` holds it.
//
// The algorithms and their coefficients are those of Sun's fdlibm, which is
// what most standard libraries descend from, written out again here:
// within one or two units in the last place of the true value, measured by
// `TestOurMathIsTheLibrarysToAnUlpOrTwo`. They are not the library's to the
// bit, and are not meant to be; they are the same on every machine.
//
// fdlibm: Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
// Developed at SunSoft, a Sun Microsystems, Inc. business. Permission to use,
// copy, modify, and distribute this software is freely granted, provided that
// this notice is preserved.
#pragma once

// A build that lets the compiler reorder or fuse floating point plans other
// water than one that does not, and a Mac and Windows would no longer agree:
// the engine is built with /fp:precise, or -ffp-contract=off and no
// -ffast-math, which cpp/CMakeLists.txt sets. A plugin that compiles these
// files in a project of its own is stopped here rather than silently
// planning another shower (the audit of 2026-09-24).
#if defined(__FAST_MATH__) || defined(_M_FP_FAST)
#error "the engine must not be built with fast floating point"
#endif

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace drippy {
namespace fm {

inline std::uint64_t Bits(double x) {
  std::uint64_t u;
  std::memcpy(&u, &x, 8);
  return u;
}

inline double FromBits(std::uint64_t u) {
  double x;
  std::memcpy(&x, &u, 8);
  return x;
}

inline double Nan() { return std::numeric_limits<double>::quiet_NaN(); }
inline double Inf() { return std::numeric_limits<double>::infinity(); }

// x times 2^k, exactly wherever the answer is a normal number.
inline double Scale(double x, int k) {
  while (k > 1023) {
    x *= FromBits(0x7FE0000000000000ull);   // 2^1023
    k -= 1023;
  }
  while (k < -1022) {
    x *= FromBits(0x0010000000000000ull);   // 2^-1022
    k += 1022;
  }
  return x * FromBits(static_cast<std::uint64_t>(k + 1023) << 52);
}

// sin and cos of x + y, |x + y| <= pi/4, y the tail of a reduced argument.
inline double KernelSin(double x, double y, bool tail) {
  const double S1 = -1.66666666666666324348e-01, S2 = 8.33333333332248946124e-03,
               S3 = -1.98412698298579493134e-04, S4 = 2.75573137070700676789e-06,
               S5 = -2.50507602534068634195e-08, S6 = 1.58969099521155010221e-10;
  const double z = x * x;
  const double v = z * x;
  const double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
  if (!tail) return x + v * (S1 + z * r);
  return x - ((z * (0.5 * y - v * r) - y) - v * S1);
}

inline double KernelCos(double x, double y) {
  const double C1 = 4.16666666666666019037e-02, C2 = -1.38888888888741095749e-03,
               C3 = 2.48015872894767294178e-05, C4 = -2.75573143513906633035e-07,
               C5 = 2.08757232129817482790e-09, C6 = -1.13596475577881948265e-11;
  const double z = x * x;
  const double w = z * z;
  const double r = z * (C1 + z * (C2 + z * C3)) + w * w * (C4 + z * (C5 + z * C6));
  const double hz = 0.5 * z;
  const double one = 1.0 - hz;
  return one + (((1.0 - one) - hz) + (z * r - x * y));
}

// x less the nearest multiple n of pi/2, as y0 + y1, and n. Exact to about
// 118 bits for |x| up to about a million, which is every angle the engine
// asks; beyond that it is as inaccurate as it is anywhere, and the same.
inline int Reduce(double x, double* y0, double* y1) {
  const double invpio2 = 6.36619772367581382433e-01;
  const double pio2_1 = 1.57079632673412561417e+00;
  const double pio2_2 = 6.07710050630396597660e-11;
  const double pio2_2t = 2.02226624879595063154e-21;
  const double pio2_3 = 2.02226624871116645580e-21;
  const double pio2_3t = 8.47842766036889956997e-32;
  const double fn = std::floor(x * invpio2 + 0.5);
  double r = x - fn * pio2_1;
  double t = r;
  double w = fn * pio2_2;
  r = t - w;
  w = fn * pio2_2t - ((t - r) - w);
  t = r;
  w = fn * pio2_3;
  r = t - w;
  w = fn * pio2_3t - ((t - r) - w);
  *y0 = r - w;
  *y1 = (r - *y0) - w;
  const double m = std::fmod(fn, 4.0);
  return static_cast<int>(m < 0.0 ? m + 4.0 : m);
}

inline double AtanOfAbs(double x) {
  static const double hi[4] = {4.63647609000806093515e-01,
                               7.85398163397448278999e-01,
                               9.82793723247329054082e-01,
                               1.57079632679489655800e+00};
  static const double lo[4] = {2.26987774529616870924e-17,
                               3.06161699786838301793e-17,
                               1.39033110312309984516e-17,
                               6.12323399573676603587e-17};
  static const double aT[11] = {
      3.33333333333329318027e-01, -1.99999999998764832476e-01,
      1.42857142725034663711e-01, -1.11111104054623557880e-01,
      9.09088713343650656196e-02, -7.69187620504482999495e-02,
      6.66107313738753120669e-02, -5.83357013379057348645e-02,
      4.97687799461593236017e-02, -3.65315727442169155270e-02,
      1.62858201153657823623e-02};
  if (x >= 7.378697629483821e19) return hi[3] + lo[3];   // 2^66
  int id;
  if (x < 0.4375) {
    if (x < 7.450580596923828e-09) return x;              // 2^-27
    id = -1;
  } else if (x < 1.1875) {
    if (x < 0.6875) {
      id = 0;
      x = (2.0 * x - 1.0) / (2.0 + x);
    } else {
      id = 1;
      x = (x - 1.0) / (x + 1.0);
    }
  } else if (x < 2.4375) {
    id = 2;
    x = (x - 1.5) / (1.0 + 1.5 * x);
  } else {
    id = 3;
    x = -1.0 / x;
  }
  const double z = x * x;
  const double w = z * z;
  const double s1 =
      z * (aT[0] + w * (aT[2] + w * (aT[4] + w * (aT[6] + w * (aT[8] + w * aT[10])))));
  const double s2 = w * (aT[1] + w * (aT[3] + w * (aT[5] + w * (aT[7] + w * aT[9]))));
  if (id < 0) return x - x * (s1 + s2);
  return hi[id] - ((x * (s1 + s2) - lo[id]) - x);
}

// The rational part of asin and acos near their ends.
inline double AsinR(double z) {
  const double pS0 = 1.66666666666666657415e-01, pS1 = -3.25565818622400915405e-01,
               pS2 = 2.01212532134862925881e-01, pS3 = -4.00555345006794114027e-02,
               pS4 = 7.91534994289814532176e-04, pS5 = 3.47933107596021167570e-05,
               qS1 = -2.40339491173441421878e+00, qS2 = 2.02094576023350569471e+00,
               qS3 = -6.88283971605453293030e-01, qS4 = 7.70381505559019352791e-02;
  const double p = z * (pS0 + z * (pS1 + z * (pS2 + z * (pS3 + z * (pS4 + z * pS5)))));
  const double q = 1.0 + z * (qS1 + z * (qS2 + z * (qS3 + z * qS4)));
  return p / q;
}

}  // namespace fm

inline double Exp(double x) {
  if (x != x) return x;
  if (x > 709.782712893383973096) return fm::Inf();
  if (x < -745.13321910194110842) return 0.0;
  const double ln2hi = 6.93147180369123816490e-01;
  const double ln2lo = 1.90821492927058770002e-10;
  const double invln2 = 1.44269504088896338700e+00;
  const double P1 = 1.66666666666666019037e-01, P2 = -2.77777777770155933842e-03,
               P3 = 6.61375632143793436117e-05, P4 = -1.65339022054652515390e-06,
               P5 = 4.13813679705723846039e-08;
  const double fk = std::floor(x * invln2 + 0.5);
  const double hi = x - fk * ln2hi;
  const double lo = fk * ln2lo;
  const double r = hi - lo;
  const double t = r * r;
  const double c = r - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
  const double y = 1.0 - ((lo - (r * c) / (2.0 - c)) - hi);
  return fm::Scale(y, static_cast<int>(fk));
}

inline double Log(double x) {
  const double ln2_hi = 6.93147180369123816490e-01;
  const double ln2_lo = 1.90821492927058770002e-10;
  const double Lg1 = 6.666666666666735130e-01, Lg2 = 3.999999999940941908e-01,
               Lg3 = 2.857142874366239149e-01, Lg4 = 2.222219843214978396e-01,
               Lg5 = 1.818357216161805012e-01, Lg6 = 1.531383769920937332e-01,
               Lg7 = 1.479819860511658591e-01;
  if (x != x) return x;
  if (x < 0.0) return fm::Nan();
  if (x == 0.0) return -fm::Inf();
  if (x == fm::Inf()) return x;
  int k = 0;
  if (x < 2.2250738585072014e-308) {        // subnormal
    x *= 18014398509481984.0;               // 2^54
    k = -54;
  }
  const std::uint64_t bits = fm::Bits(x);
  std::int32_t hx = static_cast<std::int32_t>(bits >> 32);
  const std::uint32_t low = static_cast<std::uint32_t>(bits);
  k += (hx >> 20) - 1023;
  hx &= 0x000fffff;
  const std::int32_t i = (hx + 0x95f64) & 0x100000;
  // x or x/2 in [sqrt(2)/2, sqrt(2)].
  x = fm::FromBits(
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(hx | (i ^ 0x3ff00000)))
       << 32) | low);
  k += i >> 20;
  const double f = x - 1.0;
  const double dk = static_cast<double>(k);
  if ((0x000fffff & (2 + hx)) < 3) {        // |f| < 2^-20
    if (f == 0.0) return k == 0 ? 0.0 : dk * ln2_hi + dk * ln2_lo;
    const double R = f * f * (0.5 - 0.33333333333333333 * f);
    return k == 0 ? f - R : dk * ln2_hi - ((R - dk * ln2_lo) - f);
  }
  const double s = f / (2.0 + f);
  const double z = s * s;
  const double w = z * z;
  const double t1 = w * (Lg2 + w * (Lg4 + w * Lg6));
  const double t2 = z * (Lg1 + w * (Lg3 + w * (Lg5 + w * Lg7)));
  const double R = t2 + t1;
  if (((hx - 0x6147a) | (0x6b851 - hx)) > 0) {
    const double hfsq = 0.5 * f * f;
    if (k == 0) return f - (hfsq - s * (hfsq + R));
    return dk * ln2_hi - ((hfsq - (s * (hfsq + R) + dk * ln2_lo)) - f);
  }
  if (k == 0) return f - s * (f - R);
  return dk * ln2_hi - ((s * (f - R) - dk * ln2_lo) - f);
}

// x to the y. A whole power up to 64 is multiplied out, which is both exact
// where the library's is and cheaper; the rest is exp(y log x), within a
// few units in the last place for the powers the engine takes.
inline double Pow(double x, double y) {
  if (y == 0.0 || x == 1.0) return 1.0;
  if (x != x || y != y) return fm::Nan();
  const bool whole = std::floor(y) == y;
  if (whole && std::fabs(y) <= 64.0) {
    long long n = static_cast<long long>(std::fabs(y));
    double base = x, r = 1.0;
    while (n > 0) {
      if (n & 1) r *= base;
      base *= base;
      n >>= 1;
    }
    return y < 0.0 ? 1.0 / r : r;
  }
  if (x == 0.0) return y > 0.0 ? 0.0 : fm::Inf();
  if (x < 0.0) {
    if (!whole) return fm::Nan();
    const double odd = std::fmod(std::fabs(y), 2.0);
    const double r = Exp(y * Log(-x));
    return odd == 1.0 ? -r : r;
  }
  if (x == fm::Inf()) return y > 0.0 ? x : 0.0;
  return Exp(y * Log(x));
}

inline double Cbrt(double x) {
  if (x != x || x == 0.0 || x == fm::Inf() || x == -fm::Inf()) return x;
  const double P0 = 1.87595182427177009643, P1 = -1.88497979543377169875,
               P2 = 1.621429720105354466140, P3 = -0.758397934778766047437,
               P4 = 0.145996192886612446982;
  const bool negative = x < 0.0;
  double a = negative ? -x : x;
  // A first guess to 5 bits off the exponent, then a polynomial to 23 bits,
  // rounded to 23 bits so that one Newton step lands within an ulp.
  std::uint64_t bits = fm::Bits(a);
  std::uint32_t hx = static_cast<std::uint32_t>(bits >> 32);
  double t;
  if (hx < 0x00100000) {                     // subnormal
    t = a * 18014398509481984.0;             // 2^54
    const std::uint32_t ht =
        static_cast<std::uint32_t>(fm::Bits(t) >> 32) / 3 + 696219795u;
    t = fm::FromBits(static_cast<std::uint64_t>(ht) << 32);
  } else {
    t = fm::FromBits(static_cast<std::uint64_t>(hx / 3 + 715094163u) << 32);
  }
  double r = (t * t) * (t / a);
  t = t * ((P0 + r * (P1 + r * P2)) + ((r * r) * r) * (P3 + r * P4));
  t = fm::FromBits((fm::Bits(t) + 0x80000000ull) & 0xffffffffc0000000ull);
  const double s = t * t;
  r = a / s;
  const double w = t + t;
  r = (r - t) / (w + r);
  t = t + t * r;
  return negative ? -t : t;
}

inline double Sin(double x) {
  if (x != x || x == fm::Inf() || x == -fm::Inf()) return fm::Nan();
  if (std::fabs(x) < 0.7853981633974483) return fm::KernelSin(x, 0.0, false);
  double y0, y1;
  switch (fm::Reduce(x, &y0, &y1)) {
    case 0: return fm::KernelSin(y0, y1, true);
    case 1: return fm::KernelCos(y0, y1);
    case 2: return -fm::KernelSin(y0, y1, true);
    default: return -fm::KernelCos(y0, y1);
  }
}

inline double Cos(double x) {
  if (x != x || x == fm::Inf() || x == -fm::Inf()) return fm::Nan();
  if (std::fabs(x) < 0.7853981633974483) return fm::KernelCos(x, 0.0);
  double y0, y1;
  switch (fm::Reduce(x, &y0, &y1)) {
    case 0: return fm::KernelCos(y0, y1);
    case 1: return -fm::KernelSin(y0, y1, true);
    case 2: return -fm::KernelCos(y0, y1);
    default: return fm::KernelSin(y0, y1, true);
  }
}

// A quotient of Sin and Cos, not fdlibm's own tan, so near its poles it is
// several ulps out; the accuracy test allows it 4.
inline double Tan(double x) { return Sin(x) / Cos(x); }

inline double Atan2(double y, double x) {
  const double pi = 3.1415926535897931160e+00;
  const double pi_lo = 1.2246467991473531772e-16;
  const double pio2 = 1.57079632679489655800e+00;
  if (x != x || y != y) return fm::Nan();
  const bool ny = std::signbit(y);
  if (y == 0.0) {
    if (std::signbit(x)) return ny ? -pi : pi;
    return y;
  }
  if (x == 0.0) return ny ? -pio2 : pio2;
  const double inf = fm::Inf();
  if (x == inf || x == -inf) {
    if (y == inf || y == -inf) {
      const double a = x > 0.0 ? 0.25 * pi : 0.75 * pi;
      return ny ? -a : a;
    }
    if (x > 0.0) return ny ? -0.0 : 0.0;
    return ny ? -pi : pi;
  }
  if (y == inf || y == -inf) return ny ? -pio2 : pio2;
  const double q = std::fabs(y / x);
  double z;
  if (q > 1.152921504606846976e18) {         // 2^60
    z = pio2 + 0.5 * pi_lo;
  } else if (x < 0.0 && q < 8.673617379884035e-19) {   // 2^-60
    z = 0.0;
  } else {
    z = fm::AtanOfAbs(q);
  }
  if (x > 0.0) return ny ? -z : z;
  return ny ? (z - pi_lo) - pi : pi - (z - pi_lo);
}

inline double Acos(double x) {
  const double pi = 3.14159265358979311600e+00;
  const double pio2_hi = 1.57079632679489655800e+00;
  const double pio2_lo = 6.12323399573676603587e-17;
  if (x != x || x > 1.0 || x < -1.0) return fm::Nan();
  if (x == 1.0) return 0.0;
  if (x == -1.0) return pi;
  if (std::fabs(x) < 0.5) {
    if (std::fabs(x) <= 6.938893903907228e-18) return pio2_hi + pio2_lo;
    return pio2_hi - (x - (pio2_lo - x * fm::AsinR(x * x)));
  }
  if (x < 0.0) {
    const double z = (1.0 + x) * 0.5;
    const double s = std::sqrt(z);
    const double w = fm::AsinR(z) * s - pio2_lo;
    return pi - 2.0 * (s + w);
  }
  const double z = (1.0 - x) * 0.5;
  const double s = std::sqrt(z);
  const double df = fm::FromBits(fm::Bits(s) & 0xffffffff00000000ull);
  const double c = (z - df * df) / (s + df);
  const double w = fm::AsinR(z) * s + c;
  return 2.0 * (df + w);
}

inline double Asin(double x) {
  const double pio2_hi = 1.57079632679489655800e+00;
  const double pio2_lo = 6.12323399573676603587e-17;
  const double pio4_hi = 7.85398163397448278999e-01;
  if (x != x || x > 1.0 || x < -1.0) return fm::Nan();
  const double a = std::fabs(x);
  double r;
  if (a == 1.0) {
    r = pio2_hi + pio2_lo;
  } else if (a < 0.5) {
    if (a < 7.450580596923828e-09) return x;   // 2^-27
    r = a + a * fm::AsinR(a * a);
  } else {
    const double z = (1.0 - a) * 0.5;
    const double s = std::sqrt(z);
    const double rr = fm::AsinR(z);
    if (a >= 0.975) {
      r = pio2_hi - (2.0 * (s + s * rr) - pio2_lo);
    } else {
      const double w = fm::FromBits(fm::Bits(s) & 0xffffffff00000000ull);
      const double c = (z - w * w) / (s + w);
      const double p = 2.0 * s * rr - (pio2_lo - 2.0 * c);
      const double q = pio4_hi - 2.0 * w;
      r = pio4_hi - (p - q);
    }
  }
  return x < 0.0 ? -r : r;
}

}  // namespace drippy
