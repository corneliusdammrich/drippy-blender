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

#include "drippy_splash.h"

#include "drippy_internal.h"
#include "drippy_pose.h"

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <functional>
#include <cmath>

namespace drippy {

namespace {

// How long splash bead `j` of the impact seeded `seed` lies, Beads stay `stay`
// differing by as much as Beads vary, each from its own die so they dry one by
// one (2026-09-27): what the drawing draws and the triangle ceiling counts,
// rolled in one place, as the two must agree to the bit (the audit of
// 2026-11-24, F90).
double SplashBeadLife(std::uint64_t seed, int j, double stay, const Settings& s) {
  if (!(s.splashStayVaries > 0.0)) return stay;
  Rng die(MixSeed(seed, 0xD1E5ull + static_cast<std::uint64_t>(j)));
  return stay * (1.0 + s.splashStayVaries * (2.0 * die.Uniform() - 1.0));
}

// How long a droplet takes to settle, to swell in and to round out, in
// simulated seconds: the same 1.5 ms in each of the three places it is read.
constexpr double kSettle = 0.0015;

// How much of a full splash a raindrop of diameter `d` makes, 0 below a
// millimetre and all of it from 4 mm: the crown's flare and its floor.
double SizeShare(double d) { return Smooth(0.001, 0.004, d); }

// Water at 20 degrees: its density is kWaterDensity, its surface tension
// kSurfaceTension (drippy_math.h), which this file had a second copy of (the
// audit of 2026-11-24, F96).
constexpr double kViscosity = 0.001;
// The splash stage's clock: rain is seeded and thinned per bucket of this many
// display seconds (PlanSplashes, NextSplashShares), from a profile of how
// many triangles stand, sampled this often (SplashStandingProfile). Three
// functions index each other by them (F91).
constexpr double kSplashBucket = 0.1;
constexpr double kProfileStep = 1.0 / 30.0;
// Where splashing begins, as K = We Oh^-0.4 on a thin film: recalled, around
// 2100 at the thinnest films. A side ramps in from 0.7 of it to 1.5, never
// switching.
constexpr double kSplashK = 2100.0;
// How much of the part along the surface a side of the crown feels: the
// shape from Bird, Tsai and Stone 2009, recalled; the strength guessed.
constexpr double kLean = 0.5;
// The crown's life at the large end, measured off the 960 fps rain clip.
constexpr double kLife4mm = 0.017;
// Every droplet has left its spike by this share of the crown's life.
constexpr double kLastDroplet = 0.75;

struct Impact {
  double we = 0.0;
  double splash = 0.0;
};

// What a drop of `d` hitting at `u` into the surface does.
Impact ImpactAt(double d, double u) {
  Impact i;
  i.we = kWaterDensity * u * u * d / kSurfaceTension;
  const double oh = kViscosity / std::sqrt(kWaterDensity * kSurfaceTension * d);
  const double k = i.we * Pow(oh, -0.4);
  i.splash = Smooth(0.7 * kSplashK, 1.5 * kSplashK, k);
  return i;
}

// The speed a side of the crown feels, `c` the cosine of its angle from
// downhill.
double SideSpeed(const Crown& cr, double c) {
  return std::max(cr.vn + kLean * cr.vt * c, 0.0);
}

double HeightAt(const Crown& cr, double c) {
  const double u = SideSpeed(cr, c);
  const Impact i = ImpactAt(cr.d, u);
  const double ring = cr.vn > 0.0 ? std::min(1.0, u / cr.vn) : 0.0;
  return cr.d * (0.3 * ring + 0.045 * std::sqrt(i.we) * i.splash);
}

double Wobble(const Crown& c, double th) {
  return 1.0 + 0.07 * Sin(3.0 * th + c.wob) +
         0.04 * Sin(7.0 * th + 2.0 * c.wob);
}

double Tau(const Crown& c) { return c.vn > 0.0 ? c.d / c.vn : 1e30; }

// The wall's radius `h` up it, where the rim stands `H` high: it leans out
// more the higher it goes, and straight on up a spike.
double RadiusAt(const Crown& c, double rb, double h, double H) {
  return rb +
         h * c.tanFlare * (0.5 + 0.5 * std::min(h / std::max(H, 1e-12), 1.0));
}

// ---- The natural crown (Settings::splashNatural), from
// viewer/prototype_crown_shape.html, where the user chose it on 2026-09-26.

// How far apart two angles round the crown are, 0 to pi.
double AngleApart(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), 2.0 * kPi);
  return d > kPi ? 2.0 * kPi - d : d;
}

// How much of its height the side `th` keeps: all of it, but for one side
// that barely rises.
double WeakAt(const Crown& c, double th) {
  const double x = AngleApart(th, c.weakTh) / c.weakW;
  return 1.0 - c.weakDepth * Exp(-x * x);
}

// The rim's height round it, seven harmonics of falling strength, in place
// of the ideal crown's two gentle ones.
double RimNoise(const Crown& c, double th) {
  double sum = 0.0;
  for (const Crown::Harmonic& h : c.harm) sum += h.a * Sin(h.n * th + h.p);
  return 1.0 + 0.22 * sum;
}

// How thick the bead along the rim is at `th`, as a share of the ideal
// crown's: it breaks into beads of uneven size and spacing as the crown
// grows.
double BeadMod(const Crown& c, double th, double t) {
  const double amp = 0.45 * Smooth(0.1, 0.5, t / c.life);
  return 1.0 + amp * (0.7 + 0.3 * Sin(3.0 * th + c.beadP2)) *
                   Sin(c.beads * th + c.beadP + 0.8 * Sin(2.0 * th + c.beadP2));
}

// The longest finger `k` grows, and how long it is at `t`: each is born,
// grows and goes back at its own time.
double FingerLongest(const Crown& c, int k) {
  const Crown::Finger& f = c.finger[static_cast<std::size_t>(k)];
  return c.keep * c.d * 0.45 * f.len * f.splash;
}
double FingerLength(const Crown& c, int k, double t) {
  const Crown::Finger& f = c.finger[static_cast<std::size_t>(k)];
  const double u = t / c.life;
  return FingerLongest(c, k) * Smooth(f.u0, f.u0 + f.rise, u) *
         (1.0 - Smooth(f.u1, 1.0, u)) * WeakAt(c, f.th);
}

// How close `th` is to a finger, 1 beside a long one: the rim sags between
// them.
double NearFinger(const Crown& c, double th) {
  const double w = 0.35 * 2.0 * kPi / c.spikes;
  double near = 0.0;
  for (const Crown::Finger& f : c.finger) {
    const double x = AngleApart(th, f.th) / w;
    near = std::max(near, (0.3 + 0.7 * f.strength) * Exp(-x * x));
  }
  return near;
}

// The foot's radius at `th`: a natural crown's is not quite round.
double BaseAt(const Crown& c, double th, double t) {
  const double rb = CrownBase(c, t);
  if (!c.natural) return rb;
  return rb * (1.0 + 0.07 *
                         (Sin(2.0 * th + c.footP2) +
                          0.6 * Sin(3.0 * th + c.footP3)) /
                         1.6);
}

// A finger's radius `z` over the rim: its foot flares out to F, its shaft
// is a.
double FingerRho(const Crown::Finger& f, double z) {
  return f.a + (f.F - f.a) * Exp(-z / f.lam);
}

// How far over the rim finger `f` of length `L` reaches `s` from its middle
// line: all of its length within the shaft, and outside it the height at
// which its flaring foot is `s` wide.
double FingerExt(const Crown::Finger& f, double s, double L) {
  if (s >= f.F || L <= 0.0) return 0.0;
  if (s <= f.a) return L;
  return std::min(L, -f.lam * Log((s - f.a) / (f.F - f.a)));
}

// Everything about one side of a natural crown at a moment that does not
// depend on the height up it: the rim's height there, how far the fingers
// rise over it, and every finger near enough to shape or lean it. Every
// finger near a side is taken, never only the nearest: two fingers standing
// close handed a side from one to the other, and its lean jumped between two
// neighbouring points (the test floor, 2026-09-26).
struct SideNow {
  double H = 0.0, ext = 0.0;
  struct Near {
    int k = 0;
    double s = 0.0;        // how far from the finger's middle line
    double L = 0.0;        // how long the finger is now
    double longest = 0.0;  // and at the longest
    double out = 0.0;      // how much of its lean out this side takes
  };
  std::vector<Near> near;
};

// Half the thickness of a natural crown's wall `h` up the side `S`: the
// ideal crown's, and a finger's own round body where it rises over the rim.
// A wall thinning towards the rim was built and taken out: down to half it
// was 0.09 mm thick at a 3.5 mm drop, too thin to lean a finger out of
// without its two sides crossing, and the user let it go (2026-09-26).
double HalfAt(const Crown& c, const SideNow& S, double half0, double h) {
  const double wall = half0;
  if (h <= S.H) return wall;
  double half = wall;
  for (const SideNow::Near& n : S.near) {
    const Crown::Finger& f = c.finger[static_cast<std::size_t>(n.k)];
    if (n.s >= f.F) continue;
    const double grow = Smooth(0.0, 2.0 * f.a, n.L);
    const double rho = f.a + (FingerRho(f, h - S.H) - f.a) * grow;
    half = std::max(half, std::sqrt(std::max(rho * rho - n.s * n.s, 0.0)));
  }
  return half;
}

// Where the fingers lean the point `y` up the side `S` facing `u`: out,
// curling out the longer they get, each by how near it is. Out along the
// side's own radius moves the inside and the outside of the wall alike, so
// it cannot fold it. A turn to one side as well was built and taken out: a
// finger turned over its neighbours drew the crown through itself, 149 pairs
// of triangles on the test floor even as a smooth field (2026-09-26).
// A finger leans no higher than it ever grows: on the uphill side of a
// slanted impact a finger splashes next to nothing, and its curl, the height
// over the rim squared over its length, threw a neighbour standing over it
// 35 km across the user's scene (frame 149 of the platonic object).
Vec3 LeanOf(const Crown& c, const SideNow& S, const Vec3& u, double y) {
  const double z = y - S.H;
  if (z <= 0.0) return Vec3{0.0, 0.0, 0.0};
  double out = 0.0;
  for (const SideNow::Near& n : S.near) {
    const Crown::Finger& f = c.finger[static_cast<std::size_t>(n.k)];
    if (!(n.longest > 0.0)) continue;
    const double up = std::min(z, n.longest);
    out += n.out * (f.out * up + f.curl * up * up / n.longest);
  }
  return u * out;
}

// Capillary waves running up a natural crown's wall, four of them whatever
// its height, so its rows can draw them.
double RippleAt(const Crown& c, double th, double h, double H, double t) {
  const double u = t / c.life;
  const double amp =
      0.025 * c.d * Smooth(0.1, 0.3, u) * (1.0 - Smooth(0.7, 1.0, u));
  const double fade =
      Smooth(0.0, 0.25 * H, h) * (1.0 - Smooth(0.75 * H, H, h));
  const double ph = 2.0 * kPi * 4.0 * h / std::max(H, 1e-12) -
                    2.0 * kPi * t / (0.25 * c.life) +
                    0.8 * Sin(3.0 * th + c.rippleP);
  return amp * fade * Sin(ph);
}

}  // namespace

double RaindropSpeed(double d) {
  static const double table[][2] = {
      {0.5, 2.06}, {1.0, 4.03}, {1.5, 5.4}, {2.0, 6.49}, {2.5, 7.4},
      {3.0, 8.06}, {3.5, 8.53}, {4.0, 8.83}, {4.5, 9.0},  {5.0, 9.09}};
  const double mm = d * 1000.0;
  const int n = static_cast<int>(sizeof(table) / sizeof(table[0]));
  if (mm <= table[0][0]) return table[0][1] * mm / table[0][0];
  for (int i = 1; i < n; ++i) {
    if (mm <= table[i][0]) {
      const double t =
          (mm - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
      return table[i - 1][1] + t * (table[i][1] - table[i - 1][1]);
    }
  }
  return table[n - 1][1];
}

double CrownLife(double d) { return kLife4mm * Pow(d / 0.004, 0.8); }

Crown MakeCrown(double d, double vn, double vt, Rng& rng, bool natural) {
  Crown c;
  c.d = d;
  c.vn = std::max(vn, 0.0);
  c.vt = std::max(vt, 0.0);
  c.we = ImpactAt(d, c.vn).we;
  c.life = CrownLife(d);
  c.hmax = HeightAt(c, 1.0);
  c.splash = ImpactAt(d, SideSpeed(c, 1.0)).splash;
  c.back = ImpactAt(d, SideSpeed(c, -1.0)).splash;
  const double size = SizeShare(d);
  c.tanFlare = Tan(Radians(10.0 + 28.0 * size));
  // The prototype's own number, a little short of a turn; 2 pi would move
  // every crown's wobble and every splash with it.
  c.wob = rng.Uniform() * 6.283;
  const double front = ImpactAt(d, SideSpeed(c, 1.0)).we;
  c.spikes = static_cast<int>(
      std::lround(std::clamp(0.5 * std::sqrt(front), 10.0, 40.0)));
  for (int i = 0; i < c.spikes; ++i) {
    Crown::Spike s;
    s.th = (i + (rng.Uniform() - 0.5) * 0.6) / c.spikes * 2.0 * kPi;
    s.len = 0.5 + 0.9 * rng.Uniform();
    s.wide = 0.6 + 0.6 * rng.Uniform();
    s.splash = ImpactAt(d, SideSpeed(c, Cos(s.th))).splash;
    c.spike.push_back(s);
  }
  if (!natural) return c;
  // Drawn after the spikes, so an ideal crown is drawn as it always was.
  c.natural = true;
  c.rRef = CrownBase(c, 0.4 * c.life) + 0.5 * c.hmax * c.tanFlare;
  double sum = 0.0;
  for (int n = 2; n <= 8; ++n) {
    Crown::Harmonic h;
    h.n = n;
    h.a = (0.3 + rng.Uniform()) / n;
    h.p = rng.Uniform() * 2.0 * kPi;
    sum += h.a;
    c.harm.push_back(h);
  }
  for (Crown::Harmonic& h : c.harm) h.a /= sum;
  // The bead along the rim breaks into beads about nine of its radii apart
  // (Rayleigh-Plateau).
  c.beads = std::max(
      6, static_cast<int>(std::lround(2.0 * kPi * c.rRef / (9.0 * 0.07 * d))));
  c.beadP = rng.Uniform() * 2.0 * kPi;
  c.beadP2 = rng.Uniform() * 2.0 * kPi;
  c.weakTh = rng.Uniform() * 2.0 * kPi;
  c.weakW = 0.35 + 0.4 * rng.Uniform();
  c.weakDepth = 0.45 + 0.4 * rng.Uniform();
  c.footP2 = rng.Uniform() * 2.0 * kPi;
  c.footP3 = rng.Uniform() * 2.0 * kPi;
  c.rippleP = rng.Uniform() * 2.0 * kPi;
  // As many fingers as spikes, spaced far more unevenly, most short and a
  // few long.
  for (int j = 0; j < c.spikes; ++j) {
    Crown::Finger f;
    f.strength = Pow(rng.Uniform(), 1.6);
    f.th = (j + (rng.Uniform() - 0.5) * 0.9) / c.spikes * 2.0 * kPi;
    f.len = 0.25 + 1.45 * f.strength;
    f.a = d * (0.05 + 0.04 * f.strength);
    f.out = Tan(Radians(6.0 + 24.0 * rng.Uniform()));
    f.curl = 0.6 * rng.Uniform();
    f.u0 = 0.06 + 0.18 * rng.Uniform();
    f.rise = 0.22 + 0.16 * rng.Uniform();
    f.u1 = 0.6 + 0.2 * rng.Uniform();
    f.F = f.a * (1.8 + 1.0 * rng.Uniform());
    f.lam = 1.5 * f.a;
    f.splash = ImpactAt(d, SideSpeed(c, Cos(f.th))).splash;
    c.finger.push_back(f);
  }
  return c;
}

double CrownHeight(const Crown& c, double t) {
  if (t <= 0.0 || t >= c.life) return 0.0;
  return c.keep * c.hmax * Sin(kPi * Pow(t / c.life, 0.8));
}

double CrownSide(const Crown& c, double th) {
  return c.hmax > 0.0 ? HeightAt(c, Cos(th)) / c.hmax : 0.0;
}

double CrownBase(const Crown& c, double t) {
  return c.d / 2.0 + 0.6 * c.d * std::sqrt(std::max(t, 0.0) / Tau(c));
}

double CrownDrift(const Crown& c, double t) {
  if (c.vn <= 0.0) return 0.0;
  return 0.25 * c.d * std::min(c.vt / c.vn, 4.0) *
         std::sqrt(std::max(t, 0.0) / Tau(c));
}

double CrownReach(const Crown& c) {
  // A natural crown reaches as the ideal one it was drawn from, whose spikes
  // it still carries: the ground under a crown is asked whether it has room
  // for the crown, and counted with its fingers' lean and its uneven rim it
  // was cut back on the fine sphere, four crowns drawn where the ideal crown
  // drew seven (2026-09-26). The feet it is glued by reach past its foot
  // either way.
  double longest = 0.0;
  for (const Crown::Spike& sk : c.spike) longest = std::max(longest, sk.len);
  return CrownBase(c, c.life) + CrownDrift(c, c.life) + c.hmax * c.tanFlare +
         0.45 * c.d * longest;
}

double CrownPace(const Crown& c) {
  // A natural crown goes as the ideal one it was drawn from: counted with
  // its fingers' lean its pace was 2.14 m/s against 1.70 over the test
  // floor's crowns, and a crown caught as it is born or falls in, when every
  // point is held to the pace, was drawn 26 per cent further by any
  // renderer's velocity blur (2026-09-26).
  double longest = 0.0;
  for (const Crown::Spike& sk : c.spike) longest = std::max(longest, sk.len);
  const double out = CrownBase(c, c.life) + CrownDrift(c, c.life) +
                     c.hmax * c.tanFlare;
  const double up = c.hmax + 0.45 * c.d * longest;
  return c.life > 0.0 ? std::sqrt(out * out + up * up) / c.life : 0.0;
}

double SpikeLength(const Crown& c, int k, double t) {
  if (c.natural) return FingerLength(c, k, t);
  const Crown::Spike& s = c.spike[static_cast<std::size_t>(k)];
  const double u = t / c.life;
  return c.keep * c.d * 0.45 * s.len * s.splash * Smooth(0.12, 0.4, u) *
         (1.0 - Smooth(0.7, 1.0, u));
}

namespace {

// The side `th` of a natural crown at `t`.
SideNow SideOf(const Crown& c, double th, double t) {
  SideNow S;
  S.H = CrownRim(c, th, t);
  const double rRim = RadiusAt(c, BaseAt(c, th, t), S.H, S.H);
  for (int k = 0; k < c.spikes; ++k) {
    const Crown::Finger& f = c.finger[static_cast<std::size_t>(k)];
    const double s = AngleApart(th, f.th) * rRim;
    if (s >= f.F) continue;
    SideNow::Near n;
    n.k = k;
    n.s = s;
    n.L = FingerLength(c, k, t);
    n.longest = FingerLongest(c, k);
    n.out = 1.0 - Smooth(f.a, f.F, s);
    S.near.push_back(n);
    S.ext = std::max(S.ext, FingerExt(f, s, n.L));
  }
  return S;
}

}  // namespace

double CrownEdge(const Crown& c, double th, double t) {
  if (c.natural) return SideOf(c, th, t).ext;
  if (c.spikes == 0) return 0.0;
  double e = 0.0;
  const double half = kPi / c.spikes;
  for (int k = 0; k < c.spikes; ++k) {
    const Crown::Spike& s = c.spike[static_cast<std::size_t>(k)];
    double d = std::fabs(th - s.th);
    d = std::min(d, 2.0 * kPi - d);
    const double w = 1.0 - d / (half * s.wide);
    if (w > 0.0) e += SpikeLength(c, k, t) * w * w;
  }
  return e;
}

Vec3 CrownPoint(const Crown& c, double th, double h, double H, double t) {
  const double r = RadiusAt(c, BaseAt(c, th, t), h, H);
  return Vec3{CrownDrift(c, t) + Cos(th) * r, h, Sin(th) * r};
}

double CrownRim(const Crown& c, double th, double t) {
  if (c.natural) {
    return CrownHeight(c, t) * RimNoise(c, th) * CrownSide(c, th) *
           (1.0 - 0.18 * Smooth(0.15, 0.45, t / c.life) *
                      (1.0 - NearFinger(c, th))) *
           WeakAt(c, th);
  }
  return CrownHeight(c, t) * Wobble(c, th) * CrownSide(c, th);
}

Vec3 SpikeTip(const Crown& c, int k, double t) {
  if (c.natural) {
    // The top of the finger's shaft, leaned as the wall there leans.
    const Crown::Finger& f = c.finger[static_cast<std::size_t>(k)];
    const SideNow S = SideOf(c, f.th, t);
    const double h = S.H + FingerLength(c, k, t);
    return CrownPoint(c, f.th, h, S.H, t) +
           LeanOf(c, S, Vec3{Cos(f.th), 0.0, Sin(f.th)}, h);
  }
  const double th = c.spike[static_cast<std::size_t>(k)].th;
  const double H = CrownRim(c, th, t);
  return CrownPoint(c, th, H + SpikeLength(c, k, t), H, t);
}

Crown CrownOf(const SplashImpact& i, bool natural, double stretch) {
  const double into = -Dot(i.rain, i.normal);
  const double along = Length(AlongSurface(i.rain, i.normal));
  Rng rng(i.seed);
  Crown c = MakeCrown(i.diameter, into, along, rng, natural);
  c.keep = i.keep;
  c.stretch = stretch;
  return c;
}

namespace {

// The third axis of a crown's frame.
Vec3 Across(const SplashImpact& i) { return Cross(i.along, i.normal); }

// A direction in a crown's frame, turned into the plan's space.
Vec3 TurnFromCrown(const SplashImpact& i, const Vec3& v) {
  return i.along * v.x + i.normal * v.y + Across(i) * v.z;
}

// Droplet radius drawn from N(r) ~ r^-5/2 between rmin and rmax, as published
// for raindrop splashes.
double PowerLawRadius(double u, double rmin, double rmax) {
  const double a = Pow(rmin / rmax, 1.5);
  return rmin * Pow(1.0 - u * (1.0 - a), -1.0 / 1.5);
}

// The air's time constant on a sphere of `radius` going at `speed`: its
// momentum over the drag it feels there, with the drag of a sphere at its own
// Reynolds number (Schiller and Naumann), which holds to a Reynolds number of
// about a thousand.
double TauAt(double radius, double speed) {
  const double air = 1.8e-5, airDensity = 1.2;
  const double d = 2.0 * radius;
  const double v = std::max(speed, 1e-6);
  const double re = airDensity * v * d / air;
  const double cd = 24.0 / re * (1.0 + 0.15 * Pow(re, 0.687));
  const double mass = kWaterDensity * kPi / 6.0 * d * d * d;
  return mass / (0.5 * airDensity * cd * kPi * 0.25 * d * d * v);
}

// How much of a crown the surface around its impact has room for: 1 where
// every triangle within its reach faces the way the impact's does, falling to
// 0 where one has turned 30 degrees away. Looked for by walking out from the
// impact's triangle over every triangle within the reach, which bounds the
// walk by itself. It stopped at 300 triangles, which on the skull is 4 mm of
// a crown reaching 15 to 20, so how much a crown was cut back near an edge
// went with how finely the object was cut (the audit of 2026-09-21).
double RoomFor(const Mesh& m, int tri, const Vec3& at, const Vec3& n,
               double reach) {
  static thread_local Marks stamp;
  stamp.Begin(m.tris.size());
  static thread_local Scratch<std::vector<int>> queue;
  queue.assign(1, tri);
  stamp.Set(static_cast<std::size_t>(tri));
  double least = 1.0;
  for (std::size_t q = 0; q < queue.size(); ++q) {
    const int t = queue[q];
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(t)];
    const Vec3 close = ClosestOnTri(at, m.points[static_cast<std::size_t>(v[0])],
                                    m.points[static_cast<std::size_t>(v[1])],
                                    m.points[static_cast<std::size_t>(v[2])]);
    if (Length(close - at) > reach) continue;
    least = std::min(least, Dot(m.normals[static_cast<std::size_t>(t)], n));
    for (int nb : m.neighbours[static_cast<std::size_t>(t)]) {
      if (nb < 0 || stamp[static_cast<std::size_t>(nb)]) continue;
      stamp.Set(static_cast<std::size_t>(nb));
      queue.push_back(nb);
    }
  }
  const double turned = Acos(std::clamp(least, -1.0, 1.0));
  return 1.0 - Smooth(Radians(5.0), Radians(30.0), turned);
}

// The place on the mesh nearest `q`, walked to from `tri` for as long as a
// triangle touching the current one at a corner comes nearer. Touching at an
// edge is not enough: where the nearest place is a corner, every triangle
// across an edge has that same corner as its nearest place and none comes
// nearer, so a walk by edges stopped there, all three rings of one direction
// on one corner of the test ball. Greedy still, so on ground that folds back
// on itself it can stop short; a crown there is already cut back by RoomFor.
SplashFootPlace WalkTowards(const Mesh& m, int tri, const Vec3& q) {
  auto nearest = [&](int t) {
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(t)];
    return ClosestOnTri(q, m.points[static_cast<std::size_t>(v[0])],
                        m.points[static_cast<std::size_t>(v[1])],
                        m.points[static_cast<std::size_t>(v[2])]);
  };
  SplashFootPlace best{tri, nearest(tri)};
  double gap = Length(best.pos - q);
  for (int steps = 0; steps < 100000; ++steps) {
    int next = -1;
    for (int corner : m.tris[static_cast<std::size_t>(best.tri)]) {
      const std::size_t i = static_cast<std::size_t>(corner);
      for (int k = m.pointAt[i]; k < m.pointAt[i + 1]; ++k) {
        const int nb = m.pointTris[static_cast<std::size_t>(k)];
        const Vec3 c = nearest(nb);
        const double d = Length(c - q);
        if (d < gap) {
          gap = d;
          next = nb;
          best.pos = c;
        }
      }
    }
    if (next < 0) break;
    best.tri = next;
  }
  return best;
}

// How far from `at` on triangle `tri` a splash streak may run along `dir`,
// up to `far`, before the ground folds away: walked over the ground
// averaged over half a `step` round each place, so a scan's noisy triangles
// are no fold, it stops where that averaged ground has turned more than
// `edge` degrees from the ground it set out on, or where the mesh ends.
// Asked of a wet spot first (2026-09-26), where from one step to the next a
// fold the averaging spread over two steps slipped through.
double FoldReach(const Mesh& m, int tri, const Vec3& at, Vec3 dir, double far,
                 double edge, double step) {
  if (!(edge > 0.0) || tri < 0 || !(far > 0.0) || !(step > 0.0)) return far;
  const double limit = Cos(Radians(edge));
  int t = tri;
  Vec3 p = at;
  const Vec3 setOut = SurfaceUnder(m, t, p, 0.5 * step);
  double gone = 0.0;
  while (gone < far) {
    const SplashFootPlace next = WalkTowards(m, t, p + dir * step);
    const double moved = next.tri >= 0 ? Length(next.pos - p) : 0.0;
    if (!(moved > 0.25 * step)) return gone;   // the mesh ends there
    const Vec3 n = SurfaceUnder(m, next.tri, next.pos, 0.5 * step);
    if (Dot(n, setOut) < limit) return std::max(gone - 0.5 * step, 0.0);
    const Vec3 on = AlongSurface(next.pos - p, n);
    if (Length(on) > 0.0) dir = Normalized(on);
    p = next.pos;
    t = next.tri;
    gone += moved;
  }
  return far;
}

// Records the places `im`'s crown foot is glued to, out to `reach`: rings of
// them round the impact in the crown's own frame, each walked to from the
// one inside it, and says whether every one lies in the crown's plane. Where
// they do and the object does not move, none are kept, so the crown is drawn
// as it always was; on a moving object they are kept, since it may bend.
bool PlaceFeet(const Mesh& m, double reach, bool moving,
               std::vector<SplashFootPlace>* feet, SplashImpact* im) {
  im->firstFoot = -1;
  if (!(reach > 0.0)) return true;
  const std::size_t first = feet->size();
  const Vec3 across = Across(*im);
  bool flat = true;
  for (int k = 0; k < kSplashFootAround; ++k) {
    const double th = 2.0 * kPi * k / kSplashFootAround;
    const Vec3 dir = im->along * Cos(th) + across * Sin(th);
    int tri = im->tri;
    for (int j = 1; j <= kSplashFootRings; ++j) {
      const SplashFootPlace f = WalkTowards(
          m, tri, im->place + dir * (reach * j / kSplashFootRings));
      tri = f.tri;
      if (std::fabs(Dot(f.pos - im->place, im->normal)) > 1e-9 * reach) {
        flat = false;
      }
      feet->push_back(f);
    }
  }
  if (flat && !moving) {
    feet->resize(first);
    return true;
  }
  im->firstFoot = static_cast<int>(first);
  return flat;
}

// How high the skin stands over or under a crown's own plane round it, read
// off the places its foot is glued to, wherever they are now: all of it
// measured on the pose drawn, in the crown's frame there.
struct FootLift {
  bool on = false;
  Vec3 origin;   // the impact, and the crown's frame, on the pose drawn
  Vec3 normal;
  Vec3 along;
  Vec3 across;
  // Each place's height over the crown's plane, and the square of how far
  // out from the impact it stands in that plane: its own, not the ring's,
  // because on a surface that curves away the nearest place to a point of
  // the ring lies further in, and on one that stretches it moves.
  double h[kSplashFootRings][kSplashFootAround] = {};
  double out2[kSplashFootRings][kSplashFootAround] = {};
  // Which way each direction's places lie round the impact, from its last.
  double angle[kSplashFootAround] = {};
};

// The heights round `im`, with `where` saying where a place on the planned
// mesh is now and `turn` how a direction on the crown's triangle is now.
template <class Where, class Turn>
FootLift LiftOf(const Plan& plan, const SplashImpact& im, const Where& where,
                const Turn& turn) {
  FootLift L;
  if (im.firstFoot < 0) return L;
  L.on = true;
  L.origin = where(im.tri, im.place);
  L.normal = Normalized(turn(im.normal));
  const Vec3 a = turn(im.along);
  L.along = Normalized(AlongSurface(a, L.normal));
  L.across = Cross(L.along, L.normal);
  for (int k = 0; k < kSplashFootAround; ++k) {
    double inner = 0.0;
    for (int j = 0; j < kSplashFootRings; ++j) {
      const SplashFootPlace& f = plan.splashFeet[static_cast<std::size_t>(
          im.firstFoot + k * kSplashFootRings + j)];
      const Vec3 rel = where(f.tri, f.pos) - L.origin;
      L.h[j][k] = Dot(rel, L.normal);
      const double x = Dot(rel, L.along), z = Dot(rel, L.across);
      // Never nearer than the ring inside it, which a greedy walk that
      // stopped short could make it.
      inner = std::max(x * x + z * z, inner * (1.0 + 1e-9) + 1e-18);
      L.out2[j][k] = inner;
      if (j == kSplashFootRings - 1) L.angle[k] = Atan2(z, x);
    }
  }
  return L;
}

// How far to lift the point of the crown drawn at `p` along the crown's
// normal, so it stands on the skin rather than on the crown's plane. Along
// each direction the height is read against the square of the distance out,
// in which a dome or a hollow is a straight line, from nothing at the impact
// through each place, and on past the last along the last piece; between the
// two directions either side of it, in a straight line by angle.
double LiftAt(const FootLift& L, const Vec3& p) {
  if (!L.on) return 0.0;
  const Vec3 rel = p - L.origin;
  const double x = Dot(rel, L.along), z = Dot(rel, L.across);
  const double rho2 = x * x + z * z;
  if (!(rho2 > 0.0)) return 0.0;
  const double phi = Atan2(z, x);
  // The directions go round in order; find the two either side of `phi`.
  int k0 = kSplashFootAround - 1;
  double gap = 2.0 * kPi, fa = 0.0;
  for (int k = 0; k < kSplashFootAround; ++k) {
    const int k1 = (k + 1) % kSplashFootAround;
    double span = L.angle[k1] - L.angle[k];
    while (span <= 0.0) span += 2.0 * kPi;
    double off = phi - L.angle[k];
    while (off < 0.0) off += 2.0 * kPi;
    if (off <= span && span < gap + 1e-12) {
      k0 = k;
      gap = span;
      fa = off / span;
    }
  }
  const int k1 = (k0 + 1) % kSplashFootAround;
  auto along = [&](int k) {
    double out2[kSplashFootRings], h[kSplashFootRings];
    for (int j = 0; j < kSplashFootRings; ++j) {
      out2[j] = L.out2[j][k];
      h[j] = L.h[j][k];
    }
    return FootHeightAt(out2, h, rho2);
  };
  return along(k0) * (1.0 - fa) + along(k1) * fa;
}

// The point `planned` of `im`'s crown, drawn at `p`, set along the crown's
// normal at its own height over the skin under it: `p` itself, to the bit,
// where the ground is flat. Set rather than lifted, because where the skin
// stretches or bends, carrying the crown by its one triangle already moves a
// point off the crown's plane, and a lift added to that was off by as much:
// 0.58 mm on a ball squashed by a third, 0.27 after the lift was read where
// the point is drawn, and nothing more to be had from twice the places.
Vec3 OnSkin(const FootLift& lift, const SplashImpact& im, const Vec3& planned,
            const Vec3& p) {
  if (!lift.on) return p;
  const double over = Dot(planned - im.place, im.normal);
  const double now = Dot(p - lift.origin, lift.normal);
  return p + lift.normal * (LiftAt(lift, p) + over - now);
}


// Flies `d` from where it left and fills in where it lands, if anywhere: the
// first place its path meets the object, asked along it in short pieces.
void Land(const Mesh& m, const TriangleTree& tree, const Vec3& gravity,
          double timeScale, SplashDrop* d) {
  double t = 0.0;
  Vec3 a = d->from;
  while (t < kSplashFlight) {
    // Short pieces near the surface, where a flight turns and lands, and long
    // ones once it is away: a straight piece of 8 ms strays 0.08 mm from the
    // curve, and one of 40 ms 2 mm, which is far from anything by then.
    const double step = t < 0.08 ? 0.008 : 0.04;
    const double tn = std::min(t + step, kSplashFlight);
    const Vec3 b = SplashDropAt(*d, gravity, tn);
    const Vec3 seg = b - a;
    const double len = Length(seg);
    if (len > 0.0) {
      double hit = 0.0;
      int tri = -1;
      const Vec3 dir = seg * (1.0 / len);
      if (LineFirstHit(m, tree, a, dir, len, &hit, &tri)) {
        const double when = t + (tn - t) * hit / len;
        d->land = d->at + when / timeScale;
        d->tri = tri;
        // Onto the triangle's own plane, so a bead lies on the surface.
        const Vec3 p = a + dir * hit;
        const Vec3& n = m.normals[static_cast<std::size_t>(tri)];
        const Vec3& c0 =
            m.points[static_cast<std::size_t>(m.tris[static_cast<std::size_t>(tri)][0])];
        d->lies = p - n * Dot(p - c0, n);
        return;
      }
    }
    a = b;
    t = tn;
  }
}

}  // namespace

Vec3 FromCrown(const SplashImpact& i, const Vec3& local) {
  return i.place + TurnFromCrown(i, local);
}

double FootHeightAt(const double out2[kSplashFootRings], const double h[kSplashFootRings], double rho2) {
  // A piece is one the walk could not lengthen when it reaches no further
  // out than the ring inside it, but for the nudge LiftOf keeps it in order
  // by. Read as a slope, the height it changed over that nothing grew without
  // bound: on the skull at what ships a crown's spike past its last ring was
  // set 12 km down its normal, and its droplets left from there (2026-10-04).
  const double outer = out2[kSplashFootRings - 1];
  double lo = 0.0, hlo = 0.0;
  // The last piece with a length, to go on past the last ring along.
  double sLo = 0.0, sHi = 0.0, sHlo = 0.0, sHhi = 0.0;
  bool sloped = false;
  for (int j = 0; j < kSplashFootRings; ++j) {
    const double hi = out2[j], hhi = h[j];
    const bool real = hi - lo > 1e-6 * outer;
    if (real) {
      sLo = lo;
      sHi = hi;
      sHlo = hlo;
      sHhi = hhi;
      sloped = true;
    }
    if (rho2 <= hi || j == kSplashFootRings - 1) {
      if (real) return hlo + (hhi - hlo) * (rho2 - lo) / (hi - lo);
      if (rho2 <= hi || !sloped) return hhi;
      return hhi + (sHhi - sHlo) * (rho2 - hi) / (sHi - sLo);
    }
    lo = hi;
    hlo = hhi;
  }
  return hlo;
}

namespace {

// Whether the skin does anything to `im`'s crown: never on an object
// standing still, where it is drawn exactly as it always was.
bool Bends(const SplashImpact& im) {
  return im.pull.x != 0.0 || im.pull.y != 0.0 || im.pull.z != 0.0 ||
         im.spin.x != 0.0 || im.spin.y != 0.0 || im.spin.z != 0.0;
}

}  // namespace

Vec3 CrownBend(const SplashImpact& im, const Crown& c, const Vec3& local,
               double since) {
  const double tall = c.keep * c.hmax;   // as tall as it is let stand
  if (!(tall > 0.0) || !(since > 0.0)) return Vec3{};
  // How free this part of the crown is to be moved: the foot is held in the
  // film, the rim and the spikes are not. Guessed; it also takes the bend
  // down with the crown as it falls back, so nothing is left in the air.
  // Against the crown's height as the ground lets it stand, since one cut
  // down near a fold is no less free: against its full height, the top of a
  // 4.5 mm crown on a tread 0.15 m round moved half as far as it should.
  const double w = std::clamp(local.y / tall, 0.0, 1.5);
  if (!(w > 0.0)) return Vec3{};
  // The pull held for the crown's life moves it by half the pull times the
  // time squared, and the turning skin swings what moves out across its own
  // way, the Coriolis pull, which for a point moving at a steady speed from
  // the impact moves it by the turn times where it is times the time.
  //
  // On the crown's own clock, not the world's: a crown Crown duration draws
  // ten times as long is the same crown in slow motion, and bent over the
  // world's time a hundred times as far, it stood as a spike 48 mm off a
  // turning blade (the user's platonic_test_004, frame 84, 2026-09-28).
  const Vec3 off = TurnFromCrown(im, local);
  return (im.pull * (0.5 * since * since) - Cross(im.spin, off) * since) * w;
}

// The engine's own fall, PosAt and VelAt, with the droplet's time constant:
// it was the same formula written out again, without their guard against a
// time constant of 0 (the audit of 2026-09-24).
Vec3 SplashDropAt(const SplashDrop& d, const Vec3& gravity, double dt) {
  return PosAt(d.from, d.vel, Motion{gravity * d.drag, d.drag}, dt);
}

double SplashAirTime(double radius, double speed, double pull) {
  // Its real falling speed, where the drag holds its weight, to a few
  // hundredths of a micrometre a second.
  double lo = 0.0, hi = 50.0;
  for (int it = 0; it < 30; ++it) {
    const double v = 0.5 * (lo + hi);
    (v < pull * TauAt(radius, v) ? lo : hi) = v;
  }
  // A closed form has one time constant for the whole flight, while real air
  // brakes harder the faster the droplet goes. Taken at the geometric mean
  // of the speed it leaves at and the speed it falls at, the flight lands
  // within about a tenth of one flown through real air; taken at the speed
  // it falls at it flies a third too far, and at the speed it leaves at a
  // fifth too short. Stokes drag, which this used to be, holds only while
  // the air flows smoothly round the droplet, and flew the spray twice as
  // far as real air: measured with `--splashdrops` on the eaves, 359 mm
  // against 181 for droplets 0.2 to 0.4 mm across.
  return TauAt(radius, std::sqrt(std::max(speed, 1e-6) * std::max(lo, 1e-6)));
}

Vec3 SplashDropVel(const SplashDrop& d, const Vec3& gravity, double dt) {
  return VelAt(d.vel, Motion{gravity * d.drag, d.drag}, dt);
}

namespace {

// The most a face running into the rain meets, against what it meets
// standing still: a face lifted into the rain at the rain's own speed meets
// twice as much.
constexpr double kMore = 3.0;

// A raindrop that may land in a bucket, with every number it will ever ask
// for drawn up front: one turned away then moves no other.
// Whether a drop of diameter `d` meeting a surface at `into` m/s splashes:
// K = We^1/2 Re^1/4, with We = rho v^2 d / sigma and Re = rho v d / mu, above
// 57.7 on a dry smooth surface (Mundo, Sommerfeld and Tropea 1995).
constexpr double kSplashThreshold = 57.7;
double SplashNumber(double into, double d) {
  const double we = kWaterDensity * into * into * d / kSurfaceTension;
  const double re = kWaterDensity * into * d / kViscosity;
  return std::sqrt(we) * std::sqrt(std::sqrt(re));
}

struct SplashCandidate {
  int k;
  double at;
  SurfacePoint sp;
  double rank, open, size, tilt, spin;
  bool extra = false;
  // A raindrop the water landed: its size is its water's, and `seg` the
  // segment it lands with; -1 for a candidate of the rain alone.
  double diameter = -1.0;
  int seg = -1;
  // A falling drop of the water, not rain, and how fast it came
  // (Settings::splashLanding).
  bool fall = false;
  Vec3 fell;
};

// One candidate's numbers, from `r`, in the one order both streams draw
// them.
SplashCandidate DrawCandidate(Rng& r, const Mesh& m, long long bucketIndex,
                              double bucket, int k, bool extra) {
  SplashCandidate cd;
  cd.k = k;
  cd.at = (static_cast<double>(bucketIndex) + r.Uniform()) * bucket;
  cd.sp = ScatterPoint(m, r);
  cd.rank = r.Uniform();
  cd.open = r.Uniform();
  cd.size = r.Uniform();
  cd.tilt = r.Uniform();
  cd.spin = r.Uniform();
  cd.extra = extra;
  return cd;
}

// The droplets a crown's spikes shed, from `dr`: each spike pinches one off
// at a time, the next swelling on it first. `fromCrown` puts a point of the
// crown on the skin and `launch` sends a droplet into the world where the
// object moves.
template <class FromCrown, class Launch>
void SpikeDroplets(const SplashImpact& im, const Crown& c, double d, double at,
                   double ts, double amount, double size, double pull, Rng& dr,
                   const FromCrown& fromCrown, const Launch& launch,
                   std::vector<SplashDrop>* out) {
  for (int sk = 0; sk < c.spikes; ++sk) {
    const Crown::Spike& spike = c.spike[static_cast<std::size_t>(sk)];
    // A natural crown's fingers in place of the spikes: a long one throws
    // bigger droplets, and none before it has grown.
    const Crown::Finger* finger =
        c.natural ? &c.finger[static_cast<std::size_t>(sk)] : nullptr;
    const double splash = finger ? finger->splash : spike.splash;
    const double len = finger ? 0.5 + 0.9 * finger->strength : spike.len;
    const double th = finger ? finger->th : spike.th;
    // As many as the crown is big (SizeShare): a drop of a millimetre or
    // two stood a crown one to three millimetres tall that no one sees and
    // threw as many droplets as a big one, landing close round it, so rings
    // of beads came up where no splash was seen and not round the big
    // crowns (the user's report of 2026-09-26, measured at 24 fps).
    const int count = static_cast<int>(std::lround(
        (1.0 + dr.Uniform() * 2.2) * amount * splash * SizeShare(d)));
    std::vector<double> when;
    for (int j = 0; j < count; ++j) when.push_back(0.3 + 0.45 * dr.Uniform());
    std::sort(when.begin(), when.end());
    // A spike pinches off one droplet at a time, and the next swells on
    // it first: never sooner than this share of the crown's life after
    // the last. Two leaving together had the second fly off at its full
    // size from nothing. What no longer fits before the last droplet
    // leaves is not thrown.
    const double swell = 0.08;
    double last = (finger ? finger->u0 + 0.6 * finger->rise : 0.1) - swell;
    for (double& u : when) {
      u = std::max(u, last + swell);
      last = u;
    }
    while (!when.empty() && when.back() > kLastDroplet) when.pop_back();
    double grow = 0.1 * c.life;
    for (double u : when) {
      SplashDrop dd;
      dd.spike = sk;
      const double td = u * c.life;
      dd.radius = PowerLawRadius(dr.Uniform(), 0.04 * d, 0.16 * d) *
                  (0.6 + 0.4 * len) * size;
      const Vec3 p0 = SpikeTip(c, sk, td);
      const Vec3 p1 = SpikeTip(c, sk, td + 1e-5);
      const double kick = 0.08 * c.vn * (0.5 + dr.Uniform());
      const Vec3 outward{Cos(th), 0.0, Sin(th)};
      const Vec3 local = (p1 - p0) * (1e5 / c.stretch) + outward * kick +
                         Vec3{0.2 * c.vt * dr.Uniform(), 0.6 * kick, 0.0};
      dd.at = at + td * c.stretch / ts;
      dd.grow = at + grow * c.stretch / ts;
      grow = td;
      dd.from = fromCrown(p0);
      dd.vel = TurnFromCrown(im, local);
      if (Bends(im)) {
        // From the tip as the skin has moved it, and with the speed
        // that moving gives it.
        const Vec3 bent = CrownBend(im, c, p0, td);
        dd.from = dd.from + bent;
        dd.vel = dd.vel +
                 (CrownBend(im, c, p1, td + 1e-5) - bent) * (1e5 / c.stretch);
      }
      launch(&dd);
      dd.drag = SplashAirTime(dd.radius, Length(dd.vel), pull);
      out->push_back(dd);
    }
  }
}

// A fine spray thrown out flat at the moment of contact, where that side
// of the impact splashes, from `dr` after the spikes' droplets.
template <class FromCrown, class Launch>
void ContactSpray(const SplashImpact& im, const Crown& c, double d, double at,
                  double ts, double amount, double size, double pull, Rng& dr,
                  const FromCrown& fromCrown, const Launch& launch,
                  std::vector<SplashDrop>* out) {
  // As many as the crown is big, as the spikes' droplets (SpikeDroplets).
  const int spray = static_cast<int>(
      std::lround(30.0 * amount * c.splash * SizeShare(d)));
  for (int j = 0; j < spray; ++j) {
    double th = dr.Uniform() * 2.0 * kPi;
    for (int tries = 0; tries < 20 && dr.Uniform() > CrownSide(c, th);
         ++tries) {
      th = dr.Uniform() * 2.0 * kPi;
    }
    const double el = Radians(5.0 + 18.0 * dr.Uniform());
    const double sp2 = c.vn * (0.25 + 0.5 * dr.Uniform());
    const double rr = d * (0.5 + 0.3 * dr.Uniform());
    SplashDrop dd;
    dd.radius = d * (0.012 + 0.025 * dr.Uniform()) * size;
    const double t0 = dr.Uniform() * 0.5 * Tau(c);
    dd.at = at + t0 * c.stretch / ts;
    dd.grow = dd.at;
    dd.from = fromCrown(Vec3{Cos(th) * rr, 0.04 * d, Sin(th) * rr});
    dd.vel = TurnFromCrown(
        im, Vec3{Cos(th) * Cos(el) * sp2 + 0.4 * c.vt, Sin(el) * sp2,
                 Sin(th) * Cos(el) * sp2});
    launch(&dd);
    dd.drag = SplashAirTime(dd.radius, Length(dd.vel), pull);
    out->push_back(dd);
  }
}

}  // namespace

// The water a crown must not stand through (Settings::splashAvoidsWater):
// every bead of a trail, and every drop, over the moments of a crown's life.
// Asked of the finished water plan only, which nothing here changes, so the
// buckets may ask it at once from their own threads.
// How many other places a raindrop that would splash through water tries
// before it is not made. At 16 a wetting object lost a third of its free
// impacts over the shot (the platonic object without warmup 57 a second at
// its start, 35 at its end), so fewer splash streaks lay than at frame 0;
// at 256 it keeps 57 to 61 (the user's report of 2026-09-27).
constexpr int kDryTries = 256;

// How long a streak is fresh water a crown keeps clear of, in simulated
// seconds, so the same at every Speed: as long as a streak holds together as it ships (Breaks up after).
// Older, a crown may stand on it (the user, 2026-09-28): with Streaks stay no
// streak ever went, and the cube's free impacts fell from 85 a second to 46
// over 20 s as the dry places ran out.
// Never longer than Breaks up after, when that is shorter: fresh as long as
// the streak holds together at all (the review of 2026-09-28).
constexpr double kFreshStreak = 2.0;

class WaterNear {
 public:
  WaterNear(const Plan& plan, const Mesh& mesh)
      : plan_(plan), mesh_(mesh),
        fresh_(std::min(kFreshStreak, plan.settings.filamentLife) /
               (plan.timeScale > 0.0 ? plan.timeScale : 1.0)) {
    for (const Bead& b : plan.beads) {
      if (b.mist < 0) widest_ = std::max(widest_, Width(b));
    }
    cell_ = std::max(4.0 * widest_, 2e-3);
    for (std::size_t i = 0; i < plan.beads.size(); ++i) {
      const Bead& b = plan.beads[i];
      if (b.mist >= 0 || !(b.t1 > b.t0)) continue;   // mist lies under crowns
      grid_[Key(b.pos, 0, 0, 0)].push_back(static_cast<int>(i));
    }
  }

  // Whether water is drawn where a crown at `at` would stand, at any moment
  // from `from` to `to`, leaving out the drop `own` (a coupled crown's own,
  // which grows out of its floor). Water lies low, so the crown needs room at
  // its foot, `foot` across at most, and as far again as its wall leans out
  // (`flare`, per height) up to how tall that water stands above the impact
  // along its normal `n`, which on ground curving up round the crown, in a
  // bowl, is more than the water's own height; its rim and fingers stand
  // above the water and lean over it. Asked with the crown's
  // whole reach, rim and fingers counted as if they lay on the ground, 3 to
  // 5 mm raindrops found no room and all but vanished (the user, 2026-09-27).
  // On a moving object a falling drop is in world space and `at` is a place
  // on the planned mesh: the drop is measured against where `at` stands on
  // `tri` at that moment (pose, the asking thread's own), and a thrown
  // trail bead counts only until it left (the audit of 2026-11-24, F88).
  bool Any(const Vec3& at, const Vec3& n, double from, double to, double foot,
           double flare, double height, int own, PoseSource* pose, int tri) const {
    const auto above = [&](const Vec3& p) { return std::clamp(Dot(p - at, n), 0.0, height); };
    const double reach = foot * kCrown;
    // A drop, at five moments of the crown's life, and as far again as it
    // goes between two of them: a crown lives milliseconds, a stretched one
    // a tenth of a second, and a drop falling past goes metres a second.
    // Lying, it is as wide as it is drawn there.
    const double between = (to - from) * 0.25 * plan_.timeScale;
    for (int d = 0; d < plan_.dropCount; ++d) {
      if (d == own) continue;
      for (int k = 0; k < 5; ++k) {
        const double t = from + (to - from) * 0.25 * k;
        const Sample s = EvaluateOne(plan_, d, t);
        if (!(s.radius > 0.0)) continue;
        double wide = kDropReach * s.radius;
        if (!s.falling && s.tri >= 0 && s.tri < static_cast<int>(mesh_.normals.size())) {
          wide = std::max(wide, s.radius);
        }
        // A falling drop's height above the impact too is taken where the
        // impact stands at that moment (the final review of 2026-11-25, F88).
        const bool posed = s.falling && pose != nullptr && tri >= 0;
        const Vec3 there = posed ? pose->FromPlanned(t, tri, at) : at;
        const double up = posed ? std::clamp(Dot(s.pos - there, n), 0.0, height) : above(s.pos);
        wide += Length(s.vel) * between + flare * (up + s.radius);
        if (Length(s.pos - there) < reach + wide) return true;
      }
    }
    // A trail: each bead lying then, with the piece of thread to the bead
    // before it while the two are one.
    // Water standing higher up than the crown is tall is past its wall.
    const int span = ToInt((reach + flare * height + (kBeadReach + flare) * widest_) / cell_) + 1;
    for (int dx = -span; dx <= span; ++dx) {
      for (int dy = -span; dy <= span; ++dy) {
        for (int dz = -span; dz <= span; ++dz) {
          const auto it = grid_.find(Key(at, dx, dy, dz));
          if (it == grid_.end()) continue;
          for (int bi : it->second) {
            const Bead& b = plan_.beads[static_cast<std::size_t>(bi)];
            const double lies = b.flung >= 0 ? std::min(b.t1, plan_.flung[static_cast<std::size_t>(b.flung)].at) : b.t1;
            if (!(b.t0 < to) || !(lies > from)) continue;
            if (from - b.t0 > fresh_) continue;   // old water
            // The trail its own drop lays as it leaves the crown's floor.
            if (b.drop == own && own >= 0 && b.t0 >= from) continue;
            Vec3 a = b.pos, e = b.pos;
            if (b.prev >= 0 && b.linkUntil > from) {
              const Bead& p = plan_.beads[static_cast<std::size_t>(b.prev)];
              if (p.t1 > from) e = p.pos;
            }
            const Vec3 ae = e - a;
            const double len2 = Dot(ae, ae);
            const double u = len2 > 0.0 ? std::clamp(Dot(at - a, ae) / len2, 0.0, 1.0) : 0.0;
            const Vec3 near = a + ae * u;
            if (Length(at - near) < reach + flare * above(near) + (kBeadReach + flare) * Width(b)) {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

 private:
  // How much wider than its size water is drawn, besides: a lying drop is a
  // lens, a running head is drawn longer the faster it goes, and a trail is
  // a track as wide as the drop that laid it, its size varied. Without it
  // one crown in 122 on the platonic object crossed a drop.
  static constexpr double kDropReach = 1.0;
  static constexpr double kBeadReach = 1.0;
  // Margin on the crown's foot, which a natural crown's uneven wall and its
  // feet glued to the skin reach past.
  static constexpr double kCrown = 1.15;
  static double Width(const Bead& b) { return std::max(b.radius, b.track) * std::max(b.jitter, 1.0); }
  std::uint64_t Key(const Vec3& p, int dx, int dy, int dz) const {
    const auto c = [this](double v) { return static_cast<std::int64_t>(std::floor(v / cell_)); };
    return (static_cast<std::uint64_t>(c(p.x) + dx) * 73856093ull) ^
           (static_cast<std::uint64_t>(c(p.y) + dy) * 19349663ull) ^
           (static_cast<std::uint64_t>(c(p.z) + dz) * 83492791ull);
  }
  const Plan& plan_;
  const Mesh& mesh_;
  // How long a streak is fresh water to a crown, in display seconds.
  double fresh_ = 0.0;
  double widest_ = 0.0;
  double cell_ = 1e-3;
  std::unordered_map<std::uint64_t, std::vector<int>> grid_;
};

bool PlanSplashes(const Mesh& m, const Settings& s, const RainOverTime* rain,
                  const std::function<std::unique_ptr<SplashAsk>()>& ask,
                  const TriangleTree* shared, Plan* into,
                  const std::vector<SplashLanding>& landings,
                  const ForParts& threads, const StageProgress& progress,
                  const SplashShares& shares) {
  into->splashes.clear();
  into->splashDrops.clear();
  into->splashFeet.clear();
  into->splashLandings.clear();
  into->splashClears.clear();
  into->splashSpan = 0.0;
  // A range of one frame is a still and is planned over the lead before it,
  // as the water is: it gave up here and a still had no splashes (the audit
  // of 2026-11-24, F19).
  if (!(s.splashAmount > 0.0) || m.tris.empty() || !(into->t1 >= into->t0)) {
    return true;
  }
  const double area = RainPrefix(m).back();
  if (!(area > 0.0)) return true;
  const double ts = into->timeScale;
  const double pull = Length(s.gravity);
  const Vec3 up = pull > 0.0 ? s.gravity * (-1.0 / pull) : Vec3{0.0, 1.0, 0.0};
  const double smallest = std::min(s.splashSmallest, s.splashBiggest);
  const double biggest = std::max(s.splashSmallest, s.splashBiggest);
  TriangleTree own;
  if (shared == nullptr) own = BuildTriangleTree(m);
  const TriangleTree& tree = shared != nullptr ? *shared : own;
  std::unique_ptr<WaterNear> water;
  if (s.splashAvoidsWater > 0.0) water = std::make_unique<WaterNear>(*into, m);

  // Buckets of a tenth of a second on the display clock, each seeded by its
  // own number, so the same seconds land the same rain whatever the range and
  // the frame rate. They start early enough that the beads of the splashes
  // before the first frame already lie there: 3 s, or as long as a bead lies
  // where that is longer. At 3 s alone, beads that lie 6 s grew in over the
  // first three seconds of the shot (the audit of 2026-09-24).
  const double bucket = kSplashBucket;
  const double from = into->t0 - std::max(3.0, s.splashStay), to = into->t1;
  const long long b0 = static_cast<long long>(std::floor(from / bucket));
  const long long b1 = static_cast<long long>(std::ceil(to / bucket));
  // Amount is impacts a square metre, held to a ceiling for the whole object:
  // on a ground plane or a car it grew with the area, and a floor 3 m across
  // planned 323 MB for one second of shot, 386 ms a frame (the audit of
  // 2026-09-29). At what ships the ceiling is 4 square metres of rain.
  constexpr double kMostImpactsPerSecond = kSplashMostPerSecond;
  // With Whole Surface off no rain falls, so no crown of its own; crowns
  // where the water lands a drop are planned apart and stay.
  const double freeAmount = s.wholeSurface > 0.0 ? s.splashAmount : 0.0;
  // Fewer where the splashes would stand too many triangles, each tenth of
  // a second by its own share (NextSplashShares).
  const double perSecond = std::min(freeAmount * area, kMostImpactsPerSecond);
  auto perBucketAt = [&](long long b) { return perSecond * std::clamp(shares.At(b), 0.0, 1.0) * bucket * ts; };
  auto SeedOf = [&](long long b) {
    return MixSeed(s.seed + 0x5B1A5E5ull, static_cast<std::uint64_t>(b + (1ll << 40)));
  };
  // Where a candidate's raindrop comes from and how it meets the face:
  // false where it grazes it or comes from behind, which no crown is made
  // for. Asked once of a coupled candidate before Amount thins the free
  // ones, so a landing refused here takes no free impact's place.
  struct Aim {
    double d = 0.0;
    Vec3 n0, side, flatU, meets;
  };
  auto AimOf = [&](SplashAsk& asked, const SplashCandidate& cd, Aim* a) {
    PoseSource* pose = asked.pose;
    const double at = cd.at;
    const SurfacePoint& sp = cd.sp;
    const double d = cd.seg >= 0
                         ? cd.diameter
                         : smallest + (biggest - smallest) * Pow(cd.size, 1.5);
    const Vec3 n0 = FootprintNormal(m, sp.tri, sp.pos, d);
    // Up and the skin's own speed as the triangle stands when the raindrop
    // lands, in its planned space: world up and nothing on a mesh standing
    // still. The crown was aimed with the planned pose before, so a face
    // turned upside down since the plan was made turned its rain away.
    Vec3 upHere = up, skin{};
    if (pose != nullptr) pose->RainFrame(at, sp.tri, sp.pos, &upHere, &skin);
    // A falling drop of the water comes as it fell, which RainFrame turns
    // into the triangle's planned space as it does up, and splashes only
    // where it meets the surface fast enough for its size
    // (Settings::splashLanding).
    if (cd.fall) {
      Vec3 fell = cd.fell, again{};
      if (pose != nullptr) pose->RainFrame(at, sp.tri, sp.pos, &fell, &again);
      const Vec3 meets = fell - skin;
      const double into = -Dot(meets, n0);
      if (!(into > 0.05 * Length(meets))) return false;
      if (!(SplashNumber(into, d) > kSplashThreshold)) return false;
      Vec3 side = AlongSurface(meets, n0);
      if (!(Length(side) > 1e-9)) side = AnyAcross(n0);
      a->d = d;
      a->n0 = n0;
      a->side = Normalized(side);
      a->flatU = Normalized(AlongSurface(AnyAcross(upHere), upHere));
      a->meets = meets;
      return true;
    }
    const Vec3 anyA = AnyAcross(upHere);
    const Vec3 flatU = Normalized(AlongSurface(anyA, upHere));
    const Vec3 flatV = Cross(upHere, flatU);
    // Rain comes in 10 to 35 degrees off vertical, towards the face.
    Vec3 side = AlongSurface(n0, upHere);
    const double sideLen = Length(side);
    if (sideLen > 1e-6) {
      side = side * (1.0 / sideLen);
    } else {
      const double turn = cd.spin * 2.0 * kPi;
      side = flatU * Cos(turn) + flatV * Sin(turn);
    }
    const double w = Radians(10.0 + 25.0 * cd.tilt);
    const Vec3 dir = upHere * (-Cos(w)) + side * (-Sin(w));
    const double speed = RaindropSpeed(d);
    // The raindrop as the skin meets it: its fall less the skin's own
    // speed, which is what a moving surface splashes by, exactly as a
    // slope does for the same speeds into and along it (Bird, Tsai and
    // Stone 2009). A face running away from the rain faster than it falls
    // is never reached.
    const Vec3 meets = dir * speed - skin;
    const bool still = skin.x == 0.0 && skin.y == 0.0 && skin.z == 0.0;
    const Vec3 comes = still ? dir : Normalized(meets);
    if (-Dot(comes, n0) < 0.05) return false;
    a->d = d;
    a->n0 = n0;
    a->side = side;
    a->flatU = flatU;
    a->meets = meets;
    return true;
  };
  // The impact a candidate makes, before its crown.
  auto ImpactOf = [&](SplashAsk& asked, std::uint64_t bseed, const SplashCandidate& cd,
                      const Aim& a) {
    SplashImpact im;
    im.at = cd.at;
    im.tri = cd.sp.tri;
    im.place = cd.sp.pos;
    im.normal = a.n0;
    im.rain = a.meets;
    Vec3 tang = AlongSurface(im.rain, a.n0);
    if (Length(tang) < 1e-9 * Length(im.rain)) {
      tang = AlongSurface(a.side, a.n0);
    }
    if (Length(tang) < 1e-12) tang = Cross(a.n0, a.flatU);
    im.along = Normalized(tang);
    im.diameter = a.d;
    im.seed = MixSeed(bseed, static_cast<std::uint64_t>(cd.k) + 1);
    im.seg = cd.seg;
    im.fall = cd.fall;
    if (asked.everMoves) {
      asked.pose->CrownPull(cd.at, cd.sp.tri, cd.sp.pos, &im.pull, &im.spin);
    }
    return im;
  };
  // Whether a candidate's crown would stand through water at any moment
  // of its life (Settings::splashAvoidsWater). A drop the water lands has
  // its own drop grow out of the crown's floor, which is left out.
  auto ThroughWater = [&](SplashAsk& asked, std::uint64_t bseed, const SplashCandidate& cd,
                          const Aim& a) {
    const SplashImpact im = ImpactOf(asked, bseed, cd, a);
    const Crown c = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
    const double life = c.life * c.stretch / ts;
    int ownDrop = -1;
    if (cd.seg >= 0) {
      ownDrop = static_cast<int>(std::upper_bound(into->dropOffset.begin(),
                                                  into->dropOffset.end(), cd.seg) -
                                 into->dropOffset.begin()) - 1;
    }
    return water->Any(cd.sp.pos, im.normal, cd.at, cd.at + life,
                      CrownBase(c, c.life) + CrownDrift(c, c.life), c.tanFlare, c.hmax,
                      ownDrop, asked.everMoves ? asked.pose : nullptr, cd.sp.tri);
  };
  // Whether the rain reaches a candidate's place.
  auto Reached = [&](SplashAsk& asked, const SplashCandidate& cd) {
    const double reached = asked.exposure(cd.sp, cd.at);
    return cd.extra ? cd.open * (kMore - 1.0) < reached - 1.0
                    : cd.open < reached;
  };
  // A candidate as it is kept from one pass to the next, with its aim, so
  // the aim is worked out once.
  struct Aimed {
    SplashCandidate cd;
    Aim a;
  };
  // A raindrop of the rain alone that cannot splash where it fell, moved to
  // another place of its own dice (salted by the pass that asks): the first
  // of kDryTries that the rain reaches, that it can be aimed at, where
  // `fits` holds and where its crown stands through no water. Both retries
  // ask through here, so a new rule for where a free crown may stand is
  // asked by both.
  auto FreeCrownFits = [&](SplashAsk& asked, std::uint64_t bseed, std::uint64_t salt,
                           const SplashCandidate& cd,
                           const std::function<bool(const SplashCandidate&, const Aim&)>& fits,
                           Aimed* moved) {
    Rng again(MixSeed(bseed, salt + static_cast<std::uint64_t>(cd.k)));
    for (int tries = 0; tries < kDryTries; ++tries) {
      SplashCandidate here = cd;
      here.sp = ScatterPoint(m, again);
      Aim a;
      if (!Reached(asked, here) || !AimOf(asked, here, &a)) continue;
      if (!fits(here, a) || ThroughWater(asked, bseed, here, a)) continue;
      moved->cd = here;
      moved->a = a;
      return true;
    }
    return false;
  };
  // The impacts one bucket keeps, in the order they land, before any crown
  // is built: the rain's and the water's, turned away from water.
  auto chooseIn = [&](long long b, SplashAsk& asked) {
    const std::uint64_t bseed = SeedOf(b);
    Rng rng(bseed);
    const double perBucket = perBucketAt(b);
    const double whole = std::floor(perBucket);
    const int n =
        static_cast<int>(whole) + (rng.Uniform() < perBucket - whole ? 1 : 0);
    // Every candidate draws the same numbers whatever becomes of it, so one
    // turned away moves no other. All of a bucket's are drawn first and then
    // asked in the order they land: on a moving mesh the exposure fits its
    // tree to the pose of the moment asked, and asked out of order it was
    // fitted back and forth, 284 ms of a plan on the tire.
    std::vector<SplashCandidate> cands;
    cands.reserve(static_cast<std::size_t>(n));
    for (int k = 0; k < n; ++k) {
      cands.push_back(DrawCandidate(rng, m, b, bucket, k, false));
    }
    // On an object that moves, a face running into the rain meets more of
    // it than it would standing still, up to `kMore` times as much: a second
    // stream of candidates, from dice of its own so the first is drawn
    // exactly as on an object standing still, fills what is above that.
    if (asked.everMoves) {
      Rng more(MixSeed(bseed, 0xE7C4A5ull));
      const double wanted = perBucket * (kMore - 1.0);
      const double whole2 = std::floor(wanted);
      const int n2 = static_cast<int>(whole2) +
                     (more.Uniform() < wanted - whole2 ? 1 : 0);
      for (int k = 0; k < n2; ++k) {
        cands.push_back(DrawCandidate(more, m, b, bucket, n + k, true));
      }
    }
    // The raindrops the water lands in this bucket, each a candidate of its
    // own whose when, where and how big are the landing's. Their direction
    // and crown come from dice of their own, seeded by the slot and the how
    // many-th landing of the bucket it is, so the free candidates are drawn
    // exactly as they were (2026-09-25).
    const int freeCount = static_cast<int>(cands.size());
    const double bFrom = static_cast<double>(b) * bucket;
    const double bTo = static_cast<double>(b + 1) * bucket;
    int nth = 0;
    for (auto it = std::lower_bound(
             landings.begin(), landings.end(), bFrom,
             [](const SplashLanding& l, double t) { return l.at < t; });
         it != landings.end() && it->at < bTo; ++it, ++nth) {
      Rng own(MixSeed(bseed, 0xC0FFEE00ull +
                                 static_cast<std::uint64_t>(it->drop) * 64 +
                                 static_cast<std::uint64_t>(nth & 63)));
      SplashCandidate cd;
      cd.k = freeCount + nth;
      cd.at = it->at;
      cd.sp.tri = it->tri;
      cd.sp.pos = it->place;
      cd.rank = -1.0;   // it rained, or the water would not have landed it
      cd.open = 0.0;    // kept wherever any rain reaches
      cd.size = 0.0;
      cd.tilt = own.Uniform();
      cd.spin = own.Uniform();
      cd.diameter = it->diameter;
      cd.seg = it->seg;
      cd.fall = it->fall;
      cd.fell = it->fell;
      cands.push_back(cd);
    }
    std::sort(cands.begin(), cands.end(),
              [](const SplashCandidate& a, const SplashCandidate& b2) {
                return a.at < b2.at || (a.at == b2.at && a.k < b2.k);
              });
    std::vector<char> kept(cands.size(), 0);
    // The aim of each candidate kept, where it has been worked out already.
    std::vector<Aim> aims(cands.size());
    std::vector<char> aimed(cands.size(), 0);
    int coupledKept = 0;
    for (std::size_t j = 0; j < cands.size(); ++j) {
      const SplashCandidate& cd = cands[j];
      if (cd.at < from || cd.at > to) continue;
      if (cd.seg < 0 && !(cd.rank < RainShareAt(rain, s, cd.at))) continue;
      if (!cd.fall && !Reached(asked, cd)) continue;
      if (water != nullptr) {
        // Every candidate aimed and asked here, before Amount thins the free
        // ones, so a crown turned away takes no other's place.
        Aim a;
        bool dry = AimOf(asked, cd, &a) && !ThroughWater(asked, bseed, cd, a);
        // A raindrop of the rain alone that would splash through water
        // falls on another place of its own dice instead, one the rain
        // reaches and no water lies on, so Amount stays what it says where
        // the object is wet (the user, 2026-09-27). One the water landed is
        // where the water put it, and lands silently.
        if (!dry && cd.seg < 0) {
          Aimed moved{};
          dry = FreeCrownFits(asked, bseed, 0xD2A1ull, cd,
                              [](const SplashCandidate&, const Aim&) { return true; }, &moved);
          if (dry) {
            cands[j] = moved.cd;
            a = moved.a;
          }
        }
        if (!dry) continue;
        aims[j] = a;
        aimed[j] = 1;
        if (cands[j].seg >= 0 && !cands[j].fall) ++coupledKept;
      } else if (cd.seg >= 0) {
        Aim a;
        if (!AimOf(asked, cd, &a)) continue;
        aims[j] = a;
        aimed[j] = 1;
        if (!cd.fall) ++coupledKept;
      }
      kept[j] = 1;
    }
    // Amount is the total (the user's decision of 2026-09-25): as many free
    // impacts go as coupled ones came, never more than there are, those with
    // the lowest die of their own, so dropping one moves no other. The pairs
    // differ in their index, so the order is total on every library.
    if (coupledKept > 0) {
      std::vector<std::pair<double, std::size_t>> byDie;
      for (std::size_t j = 0; j < cands.size(); ++j) {
        if (!kept[j] || cands[j].seg >= 0) continue;
        Rng die(MixSeed(bseed, 0x7417E00ull + static_cast<std::uint64_t>(cands[j].k)));
        byDie.push_back({die.Uniform(), j});
      }
      std::sort(byDie.begin(), byDie.end());
      const std::size_t gone = std::min<std::size_t>(
          byDie.size(), static_cast<std::size_t>(coupledKept));
      for (std::size_t q = 0; q < gone; ++q) kept[byDie[q].second] = 0;
    }
    std::vector<Aimed> chosen;
    for (std::size_t j = 0; j < cands.size(); ++j) {
      if (!kept[j]) continue;
      if (aimed[j]) {
        chosen.push_back(Aimed{cands[j], aims[j]});
        continue;
      }
      Aim a;
      if (AimOf(asked, cands[j], &a)) chosen.push_back(Aimed{cands[j], a});
    }
    return chosen;
  };
  // No crown stands in another while both live (Settings::splashAvoidsWater):
  // asked in the order they land over the whole shot, on one thread, so a
  // crown alive across the end of a bucket is seen by the next and the
  // answer does not depend on the threads. A raindrop of the rain alone
  // whose crown would stand in one still alive falls on another place of its
  // own dice, as one that would splash through water does, so Amount stays
  // what it says; one the water landed lands silently.
  auto keepApart = [&](std::vector<std::vector<Aimed>>* chosen, SplashAsk& asked) {
    struct Alive {
      Vec3 at;
      double to, reach;
    };
    std::vector<Alive> alive;
    auto CrownAt = [&](std::uint64_t bseed, const SplashCandidate& cd, const Aim& a) {
      const Crown c = CrownOf(ImpactOf(asked, bseed, cd, a), s.splashNatural > 0.0,
                              s.splashDuration);
      return Alive{cd.sp.pos, cd.at + c.life * c.stretch / ts, CrownReach(c)};
    };
    auto Clear = [&](const Alive& one) {
      for (const Alive& o : alive) {
        if (Length(o.at - one.at) < o.reach + one.reach) return false;
      }
      return true;
    };
    for (std::size_t k = 0; k < chosen->size(); ++k) {
      const std::uint64_t bseed = SeedOf(b0 + static_cast<long long>(k));
      std::vector<Aimed> kept;
      for (const Aimed& was : (*chosen)[k]) {
        const SplashCandidate& cd = was.cd;
        alive.erase(std::remove_if(alive.begin(), alive.end(),
                                   [&](const Alive& o) { return !(o.to > cd.at); }),
                    alive.end());
        Alive one = CrownAt(bseed, cd, was.a);
        bool fits = Clear(one);
        Aimed placed = was;
        if (!fits && cd.seg < 0) {
          Alive there{};
          fits = FreeCrownFits(asked, bseed, 0xC20A1ull, cd,
                               [&](const SplashCandidate& moved, const Aim& a) {
                                 there = CrownAt(bseed, moved, a);
                                 return Clear(there);
                               },
                               &placed);
          if (fits) one = there;
        }
        if (!fits) continue;
        alive.push_back(one);
        kept.push_back(placed);
      }
      (*chosen)[k] = std::move(kept);
    }
  };
  // One bucket's crowns, into a plan of its own: every index it records is
  // its own, and moved on where the buckets are joined.
  auto buildIn = [&](long long b, SplashAsk& asked, const std::vector<Aimed>& cands,
                     Plan* plan) {
    PoseSource* pose = asked.pose;
    const std::uint64_t bseed = SeedOf(b);
    const std::size_t firstHere = plan->splashes.size();
    for (const Aimed& aimedOne : cands) {
      const SplashCandidate& cd = aimedOne.cd;
      const double at = cd.at;
      const SurfacePoint& sp = cd.sp;
      // Aimed when it was chosen: one that grazes the face or comes from
      // behind was not kept.
      const Aim& a = aimedOne.a;
      const double d = a.d;
      const Vec3& n0 = a.n0;

      SplashImpact im = ImpactOf(asked, bseed, cd, a);
      Crown c = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
      const double reach = CrownReach(c);
      im.keep = RoomFor(m, sp.tri, sp.pos, n0, reach);
      c.keep = im.keep;
      // The foot glued to the skin rather than to this triangle's plane, and
      // the droplets leaving from the crown as it is then drawn.
      // Planned on ground that is flat, the droplets leave exactly as they
      // always did: a lift of rounding would move them, and a motion that
      // never moves has to plan what the object standing still does.
      const bool flat =
          PlaceFeet(m, reach, pose != nullptr, &plan->splashFeet, &im);
      const FootLift lift =
          flat ? FootLift{}
               : LiftOf(*plan, im, [](int, const Vec3& p) { return p; },
                        [](const Vec3& v) { return v; });
      auto fromCrown = [&](const Vec3& local) {
        const Vec3 p = FromCrown(im, local);
        return OnSkin(lift, im, p, p);
      };
      // On an object that moves, a droplet leaves into the world with the
      // skin's pose and speed of the moment it leaves its spike: it is in
      // still air from then on and nothing carries it.
      auto launch = [&](SplashDrop* dd) {
        if (!asked.everMoves) return;
        pose->Launch(dd->at, im.tri, &dd->from, &dd->vel);
        dd->world = true;
      };

      // The droplets, from their own dice so the crown's are its own.
      im.firstDrop = static_cast<int>(plan->splashDrops.size());
      Rng dr(MixSeed(im.seed, 0xD209ull));
      const double amount = s.splashDroplets;
      double latest = c.life * c.stretch;
      SpikeDroplets(im, c, d, at, ts, amount, s.splashDropletSize, pull, dr, fromCrown, launch,
                    &plan->splashDrops);
      ContactSpray(im, c, d, at, ts, amount, s.splashDropletSize, pull, dr, fromCrown, launch,
                   &plan->splashDrops);
      im.dropCount = static_cast<int>(plan->splashDrops.size()) - im.firstDrop;
      for (int j = im.firstDrop; j < im.firstDrop + im.dropCount; ++j) {
        SplashDrop& dd = plan->splashDrops[static_cast<std::size_t>(j)];
        if (dd.world) continue;   // landed by the caller, on the pose
        Land(m, tree, s.gravity, ts, &dd);
        const double end = std::isfinite(dd.land) ? dd.land : dd.at + kSplashFlight / ts;
        latest = std::max(latest, (end - at) * ts);
      }
      // The streaks its foot tears at its fingers as it falls in, sliding out
      // from the foot: at each finger as likely as it is strong, and a few
      // small ones between, the longer the finger the longer and fatter its
      // streak (viewer/prototype_splash_streaks.html, 2026-09-27).
      if (s.rimStreaks > 0.0 && s.rimAmount > 0.0 && c.keep > 0.0) {
        Rng rr(MixSeed(im.seed, 0x51A5ull));
        const double foot = CrownBase(c, 0.5 * c.life);
        auto one = [&](double th, double st) {
          th += (rr.Uniform() - 0.5) * 0.08;
          const double from = foot * (0.6 + 0.35 * rr.Uniform());
          double len = s.rimLength * d * (0.25 + 1.1 * st) * (0.7 + 0.6 * rr.Uniform());
          const double r = s.rimSize * d * (0.05 + 0.08 * st) * (0.8 + 0.4 * rr.Uniform());
          const double appear = c.life * c.stretch * (0.55 + 0.35 * rr.Uniform());
          const Vec3 out = TurnFromCrown(im, Vec3{Cos(th), 0.0, Sin(th)});
          // Never over a fold (the user, 2026-09-27): none beyond one, and
          // one that would run over it ends before it.
          const double stop =
              FoldReach(m, im.tri, im.place, out, from + len + r, s.splashEdge, 0.4 * d);
          if (stop < from + 0.5 * r) return;
          len = std::min(len, std::max(stop - from - r, 0.0));
          const SplashFootPlace under = WalkTowards(m, im.tri, im.place + out * from);
          SplashDrop rb;
          rb.rim = true;
          rb.at = rb.grow = rb.land = at + appear / ts;
          rb.tri = under.tri >= 0 ? under.tri : im.tri;
          rb.lies = under.tri >= 0 ? under.pos : im.place + out * from;
          rb.from = rb.lies;
          rb.radius = r;
          const Vec3& nrm = m.normals[static_cast<std::size_t>(rb.tri)];
          const Vec3 along = AlongSurface(out, nrm);
          rb.smear = Length(along) > 0.0 ? Normalized(along) * len : Vec3{};
          plan->splashDrops.push_back(rb);
          latest = std::max(latest, appear);
        };
        const int fingers = c.natural ? static_cast<int>(c.finger.size()) : c.spikes;
        for (int k = 0; k < fingers; ++k) {
          const std::size_t i = static_cast<std::size_t>(k);
          const double st = c.natural ? c.finger[i].strength
                                      : std::clamp((c.spike[i].len - 0.5) / 0.9, 0.0, 1.0);
          const double splash = c.natural ? c.finger[i].splash : c.spike[i].splash;
          const double th = c.natural ? c.finger[i].th : c.spike[i].th;
          if (rr.Uniform() < s.rimAmount * (0.35 + 0.65 * st) * splash) one(th, st);
        }
        const int extra = static_cast<int>(std::lround(0.4 * s.rimAmount * fingers * c.splash));
        for (int k = 0; k < extra; ++k) {
          // One draw at a time, the strength first: the order a call's
          // arguments are worked out in is each compiler's own, and written
          // as one call a Mac drew another shower of these streaks than
          // Windows (2026-11-09). This is the order Windows always drew.
          const double strength = 0.15 * rr.Uniform();
          const double where = rr.Uniform() * 2.0 * kPi;
          one(where, strength);
        }
        im.dropCount = static_cast<int>(plan->splashDrops.size()) - im.firstDrop;
      }
      plan->splashSpan = std::max(plan->splashSpan, latest / ts);
      plan->splashes.push_back(im);
    }
    std::stable_sort(plan->splashes.begin() + static_cast<std::ptrdiff_t>(firstHere),
              plan->splashes.end(),
              [](const SplashImpact& a, const SplashImpact& b2) {
                return a.at < b2.at;
              });
  };
  const std::size_t count = static_cast<std::size_t>(b1 - b0);
  std::vector<Plan> parts(count);
  Borrowed<SplashAsk> askers(ask);
  // In blocks, and progress asked between them on this thread, so the stage
  // can be stopped: it could not, and a splash-only replan asked nothing at
  // all (the audit of 2026-09-24). Joined in order below as before.
  // Twice: the impacts chosen, kept apart in order, and their crowns built.
  const std::size_t block = 32;
  std::vector<std::vector<Aimed>> chosen(count);
  for (int pass = 0; pass < 2; ++pass) {
    if (pass == 1 && water != nullptr) askers.With([&](SplashAsk& asked) { keepApart(&chosen, asked); });
    for (std::size_t first = 0; first < count; first += block) {
      const std::size_t last = std::min(count, first + block);
      InParts(threads, last - first, 1, [&](std::size_t a, std::size_t e) {
        askers.With([&](SplashAsk& asked) {
          for (std::size_t k = first + a; k < first + e; ++k) {
            const long long b = b0 + static_cast<long long>(k);
            if (pass == 0) {
              chosen[k] = chooseIn(b, asked);
              continue;
            }
            Plan& part = parts[k];
            part.t0 = into->t0;
            part.t1 = into->t1;
            part.timeScale = into->timeScale;
            buildIn(b, asked, chosen[k], &part);
          }
        });
      });
      const double done = (static_cast<double>(last) / static_cast<double>(count) + pass) / 2.0;
      if (progress && !progress(done)) return false;
    }
  }
  for (Plan& part : parts) {
    const int drops = static_cast<int>(into->splashDrops.size());
    const int feet = static_cast<int>(into->splashFeet.size());
    for (SplashImpact im : part.splashes) {
      im.firstDrop += drops;
      if (im.firstFoot >= 0) im.firstFoot += feet;
      into->splashes.push_back(im);
    }
    into->splashDrops.insert(into->splashDrops.end(), part.splashDrops.begin(),
                             part.splashDrops.end());
    into->splashFeet.insert(into->splashFeet.end(), part.splashFeet.begin(),
                            part.splashFeet.end());
    into->splashSpan = std::max(into->splashSpan, part.splashSpan);
  }
  IndexSplashLandings(into);
  return true;
}

void IndexSplashLandings(Plan* plan) {
  plan->splashLandings.clear();
  for (std::size_t i = 0; i < plan->splashes.size(); ++i) {
    // A rain landing only: a falling drop that splashes lands whole, and
    // grown out of its crown it was drawn at nothing the instant it touched
    // and whole again 3 to 5 frames later (the audit of 2026-09-28).
    if (plan->splashes[i].seg >= 0 && !plan->splashes[i].fall) {
      plan->splashLandings.push_back(static_cast<int>(i));
    }
  }
  // One impact per landing, so no two share a segment and the order is
  // total on every library.
  std::sort(plan->splashLandings.begin(), plan->splashLandings.end(),
            [plan](int a, int b) {
              return plan->splashes[static_cast<std::size_t>(a)].seg <
                     plan->splashes[static_cast<std::size_t>(b)].seg;
            });
}

// A drop a splash landed grows out of its crown's floor over the crown's
// life, from nothing at the strike, while the crown falls in, so the
// hand-over is a ramp and never a switch (the user's decision of
// 2026-09-25). The landing is the last `replaced` stretch at or before `seg`.
double LandingShare(const Plan& plan, int seg, double t) {
  if (plan.splashLandings.empty() || seg < 0 ||
      seg >= static_cast<int>(plan.segs.size())) {
    return 1.0;
  }
  // The last coupled splash at or before this stretch, found by its segment.
  // Looking through the impacts of the last tenth of a second instead cost
  // the wall 6 per cent of a frame, done for every drop of every frame.
  const auto after = std::upper_bound(
      plan.splashLandings.begin(), plan.splashLandings.end(), seg,
      [&plan](int s, int i) {
        return s < plan.splashes[static_cast<std::size_t>(i)].seg;
      });
  if (after == plan.splashLandings.begin()) return 1.0;
  const int index = *(after - 1);
  if (index < 0 || index >= static_cast<int>(plan.splashes.size())) return 1.0;
  const SplashImpact& landed = plan.splashes[static_cast<std::size_t>(index)];
  // As long as the crown the skin draws lives, stretched by Crown duration;
  // its life is its size's alone, so no crown need be made to know it.
  const double life = CrownLife(landed.diameter) *
                      plan.settings.splashDuration / plan.timeScale;
  if (!(life > 0.0) || !(t - landed.at < life)) return 1.0;
  // Only while it is this drop, and the slot has landed no other since.
  const int drop = static_cast<int>(
      std::upper_bound(plan.dropOffset.begin(), plan.dropOffset.end(), seg) -
      plan.dropOffset.begin()) - 1;
  if (landed.seg < plan.dropOffset[static_cast<std::size_t>(drop)]) return 1.0;
  for (int k = landed.seg + 1; k <= seg; ++k) {
    if (plan.segs[static_cast<std::size_t>(k)].replaced) return 1.0;
  }
  return Smooth(0.0, life, t - landed.at);
}

std::vector<SplashLanding> FallLandings(const Plan& plan) {
  std::vector<SplashLanding> out;
  for (int d = 0; d < plan.dropCount; ++d) {
    const int to = plan.dropOffset[static_cast<std::size_t>(d) + 1];
    for (int i = plan.dropOffset[static_cast<std::size_t>(d)] + 1; i < to; ++i) {
      const Segment& g = plan.segs[static_cast<std::size_t>(i)];
      const Segment& f = plan.segs[static_cast<std::size_t>(i) - 1];
      if (!f.falling || g.falling || g.replaced || g.tri < 0 || !(g.radius > 0.0)) continue;
      if (std::fabs(f.t1 - g.t0) > 1e-9) continue;
      SplashLanding l;
      l.at = g.t0;
      l.tri = g.tri;
      l.place = g.p0;
      l.diameter = 2.0 * g.radius;
      l.drop = d;
      l.seg = i;
      l.fall = true;
      l.fell = VelAt(f.v0, Motion{f.vT, f.tau}, (f.t1 - f.t0) * plan.timeScale);
      out.push_back(l);
    }
  }
  std::stable_sort(out.begin(), out.end(),
                   [](const SplashLanding& a, const SplashLanding& b) {
                     return a.at < b.at || (a.at == b.at && a.drop < b.drop);
                   });
  return out;
}

std::vector<SplashLanding> RainLandings(const Plan& plan) {
  std::vector<SplashLanding> out;
  for (int d = 0; d < plan.dropCount; ++d) {
    const int to = plan.dropOffset[static_cast<std::size_t>(d) + 1];
    for (int i = plan.dropOffset[static_cast<std::size_t>(d)]; i < to; ++i) {
      const Segment& g = plan.segs[static_cast<std::size_t>(i)];
      if (!g.replaced || g.falling || g.tri < 0 || !(g.radius > 0.0)) continue;
      SplashLanding l;
      l.at = g.t0;
      l.tri = g.tri;
      l.place = g.p0;
      l.diameter = 2.0 * g.radius;
      l.drop = d;
      l.seg = i;
      out.push_back(l);
    }
  }
  std::stable_sort(out.begin(), out.end(),
                   [](const SplashLanding& a, const SplashLanding& b) {
                     return a.at < b.at || (a.at == b.at && a.drop < b.drop);
                   });
  return out;
}

void PlanSplashes(
    const Mesh& m, const Settings& s, const RainOverTime* rain,
    const std::function<double(const SurfacePoint&, double)>& exposure,
    PoseSource* pose, const TriangleTree* shared, Plan* plan) {
  PlanSplashes(
      m, s, rain,
      [&]() {
        std::unique_ptr<SplashAsk> one(new SplashAsk);
        one->exposure = exposure;
        one->pose = pose;
        one->everMoves = pose != nullptr && pose->EverMoves();
        return one;
      },
      shared, plan, std::vector<SplashLanding>(), ForParts());
}

bool PlanSplashStage(const Mesh& m, const Settings& ss, const RainOverTime* rain,
                     PoseSource* pose,
                     const std::function<std::unique_ptr<PoseSource>()>& posed,
                     const ForParts& threads,
                     const std::function<StageProgress(int part, int parts)>& splashPart,
                     Plan* plan) {
  if (m.tris.empty() || !(ss.splashAmount > 0.0)) return true;
  const RainExposure sky(m, ss, 1.0, pose);
  const bool everMoves = pose && pose->EverMoves();
  // Each part of the work asks a pose and a sky of its own, which keep
  // what they last read: see SplashAsk.
  const auto ask = [&]() {
    std::unique_ptr<SplashAsk> one(new SplashAsk);
    one->ownPose = posed();
    one->ownSky.reset(new RainExposure(sky.For(one->ownPose.get())));
    one->pose = one->ownPose.get();
    one->everMoves = one->pose != nullptr && everMoves;
    RainExposure* k = one->ownSky.get();
    one->exposure = [k](const SurfacePoint& sp, double when) {
      return k->Weight(sp, when);
    };
    return one;
  };
  const int parts = everMoves ? 3 : 1;
  // The raindrops the water landed, read from the water already planned;
  // nothing in the water reads back (docs/superpowers/specs/
  // 2026-09-25-splashes-where-drops-land-design.md).
  std::vector<SplashLanding> landings = RainLandings(*plan);
  if (ss.splashLanding > 0.0) {
    const std::vector<SplashLanding> falls = FallLandings(*plan);
    landings.insert(landings.end(), falls.begin(), falls.end());
    std::stable_sort(landings.begin(), landings.end(),
                     [](const SplashLanding& a, const SplashLanding& b) {
                       return a.at < b.at || (a.at == b.at && a.drop < b.drop);
                     });
  }
  // Planned once, and up to twice again with fewer free raindrops in each
  // tenth of a second where their crowns and streaks would stand more
  // triangles at once than a host can take (NextSplashShares), from what
  // stands there alone, so a shorter plan's splashes are the longer one's
  // (the audit of 2026-10-07, H4). Twice, because fewer raindrops are turned away
  // from water and other crowns, so a share keeps more than its own part:
  // once left a 1 m floor 19 per cent over. An object under it, or less
  // than a tenth over, keeps the first.
  constexpr int kPasses = 3;
  // The splashes with `shares` of the free raindrops, the bar's passes from
  // `first` of all of them.
  const auto planWith = [&](const SplashShares& shares, int first) {
    if (!PlanSplashes(m, ss, rain, ask, sky.Tree(), plan, landings, threads,
                      splashPart(first, kPasses * parts), shares)) {
      return false;
    }
    if (everMoves) {
      if (!LandSplashDrops(m, ss, pose, posed, threads, plan,
                           splashPart(first + 1, kPasses * parts)) ||
          !ThrowSplashBeads(m, ss, pose, posed, threads, plan,
                            splashPart(first + 2, kPasses * parts))) {
        return false;
      }
    }
    // Once every droplet is down: where each smears to, and when the water
    // runs over it (2026-09-27).
    SmearAndTakeSplashBeads(m, ss, everMoves ? pose : nullptr, plan);
    return true;
  };
  SplashShares shares;
  if (!planWith(shares, 0)) return false;
  for (int pass = 1; pass < kPasses; ++pass) {
    bool changed = false;
    shares = NextSplashShares(*plan, ss, shares, &changed);
    if (!changed) break;
    if (!planWith(shares, pass * parts)) return false;
  }
  // The bar to its end where fewer passes were needed.
  return splashPart(kPasses * parts - 1, kPasses * parts)(1.0);
}

// How finely splashes are drawn: half of Density, since at what ships they
// were still the most of a frame's triangles (the user, 2026-10-05, on a box
// 3 m wide). Drawing only; the plan does not read it.
double SplashQuality(const Settings& s) { return 0.5 * s.shapeQuality; }

Surface SplashDroplet(const Settings& s) {
  Surface out;
  const int around = std::max(8, RoundToInt(14.0 * SplashQuality(s)));
  const int up = std::max(4, around / 2);
  out.points.push_back(Vec3{0.0, 1.0, 0.0});
  for (int j = 1; j < up; ++j) {
    const double a = kPi * j / up;
    for (int i = 0; i < around; ++i) {
      const double b = 2.0 * kPi * i / around;
      out.points.push_back(Vec3{Sin(a) * Cos(b), Cos(a),
                                Sin(a) * Sin(b)});
    }
  }
  out.points.push_back(Vec3{0.0, -1.0, 0.0});
  const int bottom = static_cast<int>(out.points.size()) - 1;
  auto ring = [&](int j, int i) { return 1 + (j - 1) * around + (i % around); };
  for (int i = 0; i < around; ++i) out.tris.push_back({{0, ring(1, i + 1), ring(1, i)}});
  for (int j = 1; j + 1 < up; ++j) {
    for (int i = 0; i < around; ++i) {
      out.tris.push_back({{ring(j, i), ring(j, i + 1), ring(j + 1, i)}});
      out.tris.push_back({{ring(j, i + 1), ring(j + 1, i + 1), ring(j + 1, i)}});
    }
  }
  for (int i = 0; i < around; ++i) {
    out.tris.push_back({{bottom, ring(up - 1, i), ring(up - 1, i + 1)}});
  }
  return out;
}

namespace {

// A point of the plan's space moved onto the pose of the moment by the
// triangle it belongs to, or left as it is on a mesh standing still.
struct Poser {
  const Mesh& mesh;
  const Posing& posing;
  Vec3 At(int tri, const Vec3& p) const {
    if (posing.planned == nullptr || tri < 0) return p;
    return PosedPlace(*posing.planned, mesh, tri, p);
  }
  // A direction at `p`, turned and stretched with its triangle.
  Vec3 Turn(int tri, const Vec3& p, const Vec3& v) const {
    if (posing.planned == nullptr || tri < 0) return v;
    const double k = 1e-3;
    return (At(tri, p + v * k) - At(tri, p)) * (1.0 / k);
  }
  // The skin's own speed at a place, for motion blur, per display second.
  Vec3 Skin(int tri, const Vec3& p) const {
    if (posing.planned == nullptr || posing.velocity == nullptr || tri < 0) {
      return Vec3{0.0, 0.0, 0.0};
    }
    return PosedVelocity(mesh, *posing.velocity, tri, At(tri, p));
  }
};

// How finely a crown is cut: the angles of its points round it and the rows
// up its wall. An ideal crown's points lie evenly. A natural crown has enough
// for every bead of its rim, and as many again as there are spikes six times
// over gathered where its fingers stand, so a round finger has points across
// it: about three times the ideal crown's points. Fixed for its whole life, so
// every frame has the same points.
// `round` is the Density it is cut at round it and `up` up its wall.
void CrownGrid(double round, double up, const Crown& c,
               std::vector<double>* th, int* rows) {
  const double q = std::max(round, 0.1);
  const double qr = std::max(up, 0.1);
  int even = std::max(
      24, RoundToInt(q * std::max(6 * c.spikes, 60)));
  th->clear();
  if (!c.natural) {
    *rows = std::max(3, RoundToInt(8.0 * qr));
    for (int i = 0; i < even; ++i) th->push_back(2.0 * kPi * i / even);
    return;
  }
  *rows = std::max(3, RoundToInt(16.0 * qr));
  even = std::max(even, RoundToInt(q * 6 * c.beads));
  const int gathered = RoundToInt(q * 6 * c.spikes);
  const int around = even + gathered;
  // The density of points round the crown, summed into bins and read back
  // at even steps of the sum.
  constexpr int kBins = 2048;
  std::vector<double> sum(kBins + 1, 0.0);
  for (int b = 0; b < kBins; ++b) {
    const double a = (b + 0.5) / kBins * 2.0 * kPi;
    double dens = even / (2.0 * kPi);
    for (const Crown::Finger& f : c.finger) {
      const double w = 1.3 * f.F / c.rRef;
      const double x = AngleApart(a, f.th) / w;
      dens += static_cast<double>(gathered) / c.spikes * Exp(-x * x) /
              (w * std::sqrt(kPi));
    }
    sum[static_cast<std::size_t>(b) + 1] = sum[static_cast<std::size_t>(b)] + dens;
  }
  int b = 0;
  for (int j = 0; j < around; ++j) {
    const double target = (j + 0.5) / around * sum[kBins];
    while (b < kBins - 1 && sum[static_cast<std::size_t>(b) + 1] < target) ++b;
    const double lo = sum[static_cast<std::size_t>(b)];
    const double hi = sum[static_cast<std::size_t>(b) + 1];
    th->push_back((b + (target - lo) / (hi - lo)) / kBins * 2.0 * kPi);
  }
}

// A crown as drawn: round it at half of Density, as every splash
// (SplashQuality); up its wall never coarser than at Density as the engine
// has it. Fewer rows let the wall pass through itself where a finger bends
// out of the rim, 6 to 12 pairs of triangles at three quarters of them and
// fewer, none at seven eighths (TestACrownDoesNotPassThroughItself,
// 2026-10-05), which a Density under about 70 drew before.
void CrownGrid(const Settings& s, const Crown& c, std::vector<double>* th,
               int* rows) {
  CrownGrid(SplashQuality(s), std::max(s.shapeQuality, Settings().shapeQuality),
            c, th, rows);
}

// The skin under `im`'s crown as it stands on the pose drawn.
FootLift CrownLift(const Plan& plan, const SplashImpact& im,
                   const Poser& pose) {
  if (im.firstFoot < 0) return FootLift{};
  return LiftOf(
      plan, im, [&](int tri, const Vec3& p) { return pose.At(tri, p); },
      [&](const Vec3& v) { return pose.Turn(im.tri, im.place, v); });
}


// The rings of a crown's closed profile besides its walls: across its
// underside, over the bead along its top, round the fillet at the foot of its
// inner wall, and across its floor.
constexpr int kUnder = 2;
constexpr int kBead = 7;
constexpr int kFillet = 4;
constexpr int kFloor = 2;
// How far the middle of a crown's floor stands off the ground at least, as a
// share of the drop: 0.27 mm under the biggest, 0.06 under the smallest.
constexpr double kFloorClear = 0.06;
int CupRings(int rows) {
  return kUnder + 2 * (rows + 1) + kBead + kFillet + kFloor;
}

// Everything a frame needs from one impact, at the moment asked.
struct SplashNow {
  const SplashImpact* impact = nullptr;
  Crown crown;
  double since = 0.0;      // display seconds since it landed
};

// The crown's sheet and rim at display time `since` after the impact, in the
// plan's space, appended as points to `pts`. The same count every call for
// the same crown, so two calls give a velocity point by point.
void CrownPoints(const SplashNow& n, double since, double timeScale,
                 const std::vector<double>& angles, int rows,
                 std::vector<Vec3>* pts) {
  const SplashImpact& im = *n.impact;
  const Crown& c = n.crown;
  const int around = static_cast<int>(angles.size());
  const double tc = since * timeScale / c.stretch;
  // The crown is one closed body, a cup, swept round its axis from pole to
  // pole: from the middle of its underside, which lies just inside the
  // surface, out to the foot of its outer wall, up the wall, over the top,
  // down the inner wall, round a fillet onto the floor, and across the floor
  // of water lying inside it to the middle. The floor is the drop's own water
  // spread over the surface, which is what fills a real crown's eye, and the
  // fillet is where the wall rises out of it. Everything that gives it
  // thickness goes to nothing with the crown's height, so it never lies on
  // the ground as a flat ring.
  const double Hc = CrownHeight(c, tc);
  const double half = std::min(0.02 * c.d, 0.3 * Hc);   // half the wall
  const double film = 2.0 * half;                         // the floor
  const double sink = 0.5 * half;                         // the underside
  const double fillet = std::min(0.25 * CrownBase(c, tc), 0.35 * Hc);
  const Vec3 centre{CrownDrift(c, tc), 0.0, 0.0};
  // The cup grows out of the point of impact, hidden by the raindrop sinking
  // into it, and falls in on itself at the end, so its floor is never a disc
  // that appears or goes whole. Only after the last droplet has left, and
  // only in the first twelfth of its life, when no droplet is on a spike.
  const double share = c.life > 0.0 ? tc / c.life : 1.0;
  const double gather =
      Smooth(0.0, 0.08, share) * (1.0 - Smooth(kLastDroplet, 1.0, share));
  auto squeeze = [&](const Vec3& local) {
    return Vec3{centre.x + (local.x - centre.x) * gather, local.y,
                centre.z + (local.z - centre.z) * gather};
  };
  const bool bends = Bends(im);
  auto push = [&](const Vec3& local) {
    const Vec3 q = squeeze(local);
    Vec3 p = FromCrown(im, q);
    if (bends) p = p + CrownBend(im, c, q, tc);
    pts->push_back(p);
  };
  auto at = [&](const Vec3& u, double r, double h) {
    return Vec3{centre.x + u.x * r, h, centre.z + u.z * r};
  };
  // Per side: how high the rim stands, the floor and the fillet there, which
  // shrink where a one-sided crown's wall does, and the radii of the feet.
  std::vector<double> top(static_cast<std::size_t>(around));
  std::vector<double> H(static_cast<std::size_t>(around));
  std::vector<double> floorH(static_cast<std::size_t>(around));
  std::vector<double> bend(static_cast<std::size_t>(around));
  std::vector<double> rOut(static_cast<std::size_t>(around));
  std::vector<double> rIn(static_cast<std::size_t>(around));
  std::vector<double> inFoot(static_cast<std::size_t>(around));
  // The bead along the top: a real crown's rim is drawn by its own surface
  // tension into a thicker edge, which is where its spikes grow from. It is
  // part of the cup's own profile, never thicker than a quarter of the crown
  // is tall there and never thinner than the wall; the walls stop where it
  // takes over, `below` under the top. It used to be a tube of its own round
  // the top edge, with the wall ending inside it: two bodies of water in one
  // another, whose inner faces a renderer refracting through water draws.
  const double rad = std::min(0.07 * c.d, 0.35 * Hc);
  std::vector<double> bead(static_cast<std::size_t>(around));
  std::vector<double> below(static_cast<std::size_t>(around));
  // Half the wall where it meets the bead: `half` all round an ideal crown.
  std::vector<double> halfEnd(static_cast<std::size_t>(around), half);
  // A natural crown's sides: its wall thins as it rises and a finger rises
  // round, leaning, out of the rim.
  std::vector<SideNow> side(c.natural ? static_cast<std::size_t>(around) : 0);
  double pole = film;
  for (int i = 0; i < around; ++i) {
    const std::size_t k = static_cast<std::size_t>(i);
    const double th = angles[k];
    const Vec3 u{Cos(th), 0.0, Sin(th)};
    if (c.natural) {
      const SideNow& S = side[k] = SideOf(c, th, tc);
      H[k] = S.H;
      top[k] = S.H + S.ext;
      floorH[k] = std::min(film, 0.3 * top[k]);
      bend[k] = std::min(fillet, 0.4 * top[k]);
      halfEnd[k] = HalfAt(c, S, half, top[k]);
      // Up a finger its own round body closes it, not the rim's bead, so
      // its tip is a half ball rather than a box.
      double rim = std::min(rad, 0.25 * top[k]) * BeadMod(c, th, tc);
      rim *= 1.0 - Smooth(0.0, 0.12 * c.d, S.ext);
      bead[k] = std::max(rim, halfEnd[k]);
      below[k] = std::sqrt(
          std::max(bead[k] * bead[k] - halfEnd[k] * halfEnd[k], 0.0));
      pole = std::min(pole, floorH[k]);
      const double lo = floorH[k] + bend[k];
      rOut[k] = Dot(CrownPoint(c, th, 0.0, H[k], tc) - centre, u) +
                HalfAt(c, S, half, 0.0);
      rIn[k] = Dot(CrownPoint(c, th, lo, H[k], tc) - centre, u) -
               HalfAt(c, S, half, lo);
      inFoot[k] = Dot(CrownPoint(c, th, floorH[k], H[k], tc) - centre, u) -
                  HalfAt(c, S, half, floorH[k]);
      continue;
    }
    H[k] = CrownRim(c, th, tc);
    top[k] = H[k] + CrownEdge(c, th, tc);
    floorH[k] = std::min(film, 0.3 * top[k]);
    bend[k] = std::min(fillet, 0.4 * top[k]);
    bead[k] = std::max(std::min(rad, 0.25 * top[k]), half);
    below[k] = std::sqrt(std::max(bead[k] * bead[k] - half * half, 0.0));
    pole = std::min(pole, floorH[k]);
    rOut[k] = Dot(CrownPoint(c, th, 0.0, H[k], tc) - centre, u) + half;
    rIn[k] = Dot(CrownPoint(c, th, floorH[k] + bend[k], H[k], tc) - centre, u) -
             half;
    inFoot[k] = Dot(CrownPoint(c, th, floorH[k], H[k], tc) - centre, u) - half;
  }
  // The middle of the floor stands clear of the ground by a little of the
  // drop, rising to it from where the floor meets the fillet, so a renderer
  // never has the floor and the object in one place: at its own thickness,
  // 0.04 of the drop and less as the crown falls back, it flickered against
  // the object, the user's report of 2026-09-22, more so on a curved object
  // whose facets the glued foot cuts across. The outside and the underside
  // stay where they are, in the ground.
  pole = std::max(pole, kFloorClear * c.d);
  push(Vec3{centre.x, -sink, centre.z});                  // the underside's pole
  auto ringOf = [&](const std::function<Vec3(int, const Vec3&, double)>& f) {
    for (int i = 0; i < around; ++i) {
      const double th = angles[static_cast<std::size_t>(i)];
      push(f(i, Vec3{Cos(th), 0.0, Sin(th)}, th));
    }
  };
  // How high row `v` of a natural crown's walls stands on side `k`, 0 at
  // the foot of the inner wall and 1 where the walls meet the bead. The
  // outside and the inside have their rows at the same heights, so a wall
  // leaned or rippled is the same curve moved in and out and its two sides
  // cannot cross; at different heights the straight pieces between rows cut
  // through each other where a finger bends out of the rim, a wall 0.09 mm
  // thick against rows a millimetre apart (the test floor, 2026-09-26). Up
  // to 60 per cent of the rows go to the finger over the rim, as many as it
  // is long against a quarter of the rim's height.
  auto rowAt = [&](std::size_t k, double v) {
    const double lo = floorH[k] + bend[k], end = top[k] - below[k];
    const double split = std::clamp(side[k].H, lo, std::max(end, lo));
    const double ext = side[k].ext;
    const double v0 = 1.0 - 0.6 * ext / (ext + 0.25 * std::max(side[k].H, 1e-12));
    if (v <= v0) return lo + (split - lo) * (v / v0);
    return split + (end - split) * ((v - v0) / (1.0 - v0));
  };
  // A point `h` up a natural crown's wall on side `k`, `sign` +1 outside and
  // -1 inside, the top row meeting the bead: thinned, rippled and leaned by
  // its finger.
  auto naturalWall = [&](std::size_t k, const Vec3& u, double th, double h,
                         bool atTop, double sign) {
    const SideNow& S = side[k];
    const double halfHere = atTop ? halfEnd[k] : HalfAt(c, S, half, h);
    const double r = sign * halfHere + RippleAt(c, th, h, S.H, tc);
    return CrownPoint(c, th, h, H[k], tc) + u * r + LeanOf(c, S, u, h);
  };
  for (int m = 1; m <= kUnder; ++m) {
    const double f = static_cast<double>(m) / (kUnder + 1);
    ringOf([&](int i, const Vec3& u, double) {
      return at(u, rOut[static_cast<std::size_t>(i)] * f, -sink);
    });
  }
  for (int j = 0; j <= rows; ++j) {
    const double v = static_cast<double>(j) / rows;
    ringOf([&](int i, const Vec3& u, double th) {
      const std::size_t k = static_cast<std::size_t>(i);
      if (c.natural) {
        return naturalWall(k, u, th, j == 0 ? 0.0 : rowAt(k, v), j == rows, 1.0);
      }
      const double h = v * (top[k] - below[k]);
      return CrownPoint(c, th, h, H[k], tc) + u * half;
    });
  }
  // Over the bead, from where it meets the outer wall to where it meets the
  // inner one, round a circle whose centre stands `below` over the wall's
  // middle line where the walls stop, so each end lands on its wall.
  for (int m = 1; m <= kBead; ++m) {
    ringOf([&](int i, const Vec3& u, double th) {
      const std::size_t k = static_cast<std::size_t>(i);
      const double from = -Atan2(below[k], halfEnd[k]);
      const double a = from + (kPi - 2.0 * from) * m / (kBead + 1);
      const Vec3 mid = CrownPoint(c, th, top[k] - below[k], H[k], tc) +
                       Vec3{0.0, below[k], 0.0};
      const Vec3 p = mid + u * (bead[k] * Cos(a)) +
                     Vec3{0.0, bead[k] * Sin(a), 0.0};
      if (!c.natural) return p;
      return p + LeanOf(c, side[k], u, top[k] - below[k]);
    });
  }
  for (int j = rows; j >= 0; --j) {
    const double v = static_cast<double>(j) / rows;
    ringOf([&](int i, const Vec3& u, double th) {
      const std::size_t k = static_cast<std::size_t>(i);
      if (c.natural) return naturalWall(k, u, th, rowAt(k, v), j == rows, -1.0);
      const double lo = floorH[k] + bend[k];
      const double h = lo + v * (top[k] - below[k] - lo);
      return CrownPoint(c, th, h, H[k], tc) - u * half;
    });
  }
  // The fillet: on down the line of the inner wall to the floor's height and
  // round onto the floor, a curve that never leaves the inside of that line.
  // A quarter circle standing upright did, wherever the wall leans out more
  // than about 45 degrees: it passed out through the foot of the outer wall.
  for (int m = 1; m <= kFillet; ++m) {
    const double f = static_cast<double>(m) / kFillet;
    const double w0 = (1.0 - f) * (1.0 - f), w1 = 2.0 * f * (1.0 - f), w2 = f * f;
    ringOf([&](int i, const Vec3& u, double) {
      const std::size_t k = static_cast<std::size_t>(i);
      return at(u, w0 * rIn[k] + w1 * inFoot[k] + w2 * (inFoot[k] - bend[k]),
                floorH[k] + (w0 * bend[k]));
    });
  }
  for (int m = 1; m <= kFloor; ++m) {
    const double f = 1.0 - static_cast<double>(m) / (kFloor + 1);
    ringOf([&](int i, const Vec3& u, double) {
      const std::size_t k = static_cast<std::size_t>(i);
      return at(u, (inFoot[k] - bend[k]) * f, pole + (floorH[k] - pole) * f);
    });
  }
  push(Vec3{centre.x, pole, centre.z});                   // the floor's pole
}

// The raindrop coming in at display time `since`, negative before it lands:
// where its centre is and how big it is drawn. It grows from nothing over
// the last 40 to 20 mm of its fall and sinks into what it becomes.
struct Falling {
  Vec3 centre;
  double size = 0.0;
};
Falling RaindropAt(const SplashNow& n, double since, double timeScale) {
  const SplashImpact& im = *n.impact;
  const Crown& c = n.crown;
  double t = since * timeScale;
  Falling f;
  const double r = 0.5 * im.diameter;
  if (t < 0.0) {
    const double gone = Length(im.rain) * -t;
    f.size = r * Smooth(0.04, 0.02, gone);
    f.centre = im.place + im.normal * r + im.rain * t;
  } else {
    t /= c.stretch;
    const double sink = 1.0 - Smooth(0.0, 2.5 * Tau(c), t);
    f.size = r * sink;
    f.centre = im.place + im.normal * std::max(r - c.vn * t, 0.4 * r * sink);
  }
  return f;
}

}  // namespace

namespace {

// Where `p`, near triangle `tri` of `m`, lies on the surface: the closest
// point on that triangle, its neighbours or theirs, and which triangle that
// is. A streak's rows are a few millimetres apart, so a ring of two reaches
// as far as one row goes.
Vec3 OnSurfaceNear(const Mesh& m, int tri, const Vec3& p, int* onTri) {
  int ring[13];
  int n = 0;
  ring[n++] = tri;
  for (int e = 0; e < 3; ++e) {
    const int a = m.neighbours[static_cast<std::size_t>(tri)][e];
    if (a < 0) continue;
    ring[n++] = a;
    for (int f = 0; f < 3 && n < 13; ++f) {
      const int b = m.neighbours[static_cast<std::size_t>(a)][f];
      if (b >= 0 && b != tri) ring[n++] = b;
    }
  }
  double best = 1e300;
  Vec3 at = p;
  *onTri = tri;
  for (int k = 0; k < n; ++k) {
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(ring[k])];
    const Vec3 q = ClosestOnTri(p, m.points[static_cast<std::size_t>(v[0])],
                                m.points[static_cast<std::size_t>(v[1])],
                                m.points[static_cast<std::size_t>(v[2])]);
    const double g = Length(q - p);
    if (g < best) {
      best = g;
      at = q;
      *onTri = ring[k];
    }
  }
  return at;
}

// A splash bead smeared into a streak, lying on the planned mesh `on` from
// triangle `tri`: its tail's tip at `lies`, its round head `len` along `dir`,
// `r` wide and 0.9 r tall as every bead, the tail thinning to `tail` of the
// head and to a round tip; its edges a little under the surface. Rows along
// it, a third of them round the head so its front is round however long the
// tail (viewer/prototype_splash_streaks.html, 2026-09-27).
//
// Each row is laid on the surface where it lies, on its own triangle and
// against that triangle's normal, and carried with that triangle. Laid flat
// in the plane of the triangle it landed on, a streak reaching over an edge
// the surface bends away at stood off into the air at its far end: 464 of
// 47809 on the user's paddle wheel more than half a millimetre, the worst
// 8.2 mm (platonic_test_003, --smeargaps). A fold of Streak edge or more
// still stops it where it is planned (FoldReach).
// A streak's rows along its tail and round its head and its points across:
// these at Density as the engine has it, fewer below it, never more, and an
// odd number across so a row has a crest.
constexpr int kTailRows = 6, kHeadRows = 4, kCols = 7;
struct SmearGrid {
  int tail, head, cols;
};
SmearGrid SmearGridAt(double quality) {
  const double r = std::clamp(quality / Settings().shapeQuality, 0.0, 1.0);
  return {std::max(2, static_cast<int>(std::lround(kTailRows * r))),
          std::max(3, static_cast<int>(std::lround(kHeadRows * r))),
          2 * std::max(1, static_cast<int>(std::lround((kCols - 1) / 2 * r))) + 1};
}
// What one streak is drawn with: its top, the same mirrored under it, and a
// band of two between the two round its rim (CloseBelow).
int SmearTriangles(const SmearGrid& g) {
  return 2 * 2 * (g.tail + g.head - 1) * (g.cols - 1) +
         2 * 2 * ((g.tail + g.head - 1) + (g.cols - 1));
}

void AppendSmear(Surface* out, const Poser& pose, const Mesh& on, int tri,
                 const Vec3& lies, const Vec3& dir, double len, double r,
                 double tail, const SmearGrid& g,
                 const FrameChannels& channels, float age) {
  const int tailRows = g.tail, headRows = g.head, rowCount = g.tail + g.head;
  const int cols = g.cols;
  const Vec3 skin = pose.Skin(tri, lies);
  const int base = static_cast<int>(out->points.size());
  const std::size_t fromTri = out->tris.size();
  int rowTri = tri;
  // Each row's ground, to close the streak under it.
  std::array<Vec3, kTailRows + kHeadRows> mids, ups;
  std::array<int, kTailRows + kHeadRows> tris;
  std::array<Vec3, (kTailRows + kHeadRows) * kCols> planned;
  const double sink = 0.05 * r;
  for (int i = 0; i < rowCount; ++i) {
    double x, w;
    if (i < tailRows) {
      x = len * i / tailRows;
      const double u = len > 0.0 ? x / len : 1.0;
      const double tip = std::sqrt(Smooth(0.0, std::min(1.0, 0.6 * r / std::max(len, 1e-12)), u));
      w = r * (tail + (1.0 - tail) * Pow(u, 1.6)) * tip;
    } else {
      const double h = static_cast<double>(i - tailRows) / (headRows - 1);
      x = len + r * h;
      w = r * std::sqrt(std::max(0.0, 1.0 - h * h));
    }
    const Vec3 mid = OnSurfaceNear(on, rowTri, lies + dir * x, &rowTri);
    const Vec3& n = on.normals[static_cast<std::size_t>(rowTri)];
    Vec3 way = AlongSurface(dir, n);
    way = Length(way) > 1e-12 ? Normalized(way) : dir;
    const Vec3 across = Cross(n, way);
    mids[static_cast<std::size_t>(i)] = mid;
    ups[static_cast<std::size_t>(i)] = n;
    tris[static_cast<std::size_t>(i)] = rowTri;
    for (int c = 0; c < cols; ++c) {
      const double z = 2.0 * c / (cols - 1) - 1.0;
      const double z6 = z * z * z * z * z * z;
      const double y = w > 0.0 ? 0.9 * w * std::sqrt(std::max(0.0, 1.0 - z * z)) - sink * z6
                               : -sink;
      const Vec3 p = mid + across * (z * w) + n * y;
      planned[static_cast<std::size_t>(i * cols + c)] = p;
      out->points.push_back(pose.At(rowTri, p));
      if (channels.velocity) out->velocity.push_back(skin);
      if (channels.age) out->age.push_back(age);
    }
  }
  // Facing away from the surface.
  for (int i = 0; i + 1 < rowCount; ++i) {
    for (int c = 0; c + 1 < cols; ++c) {
      const int a = base + i * cols + c, b = a + cols;
      out->tris.push_back({{a, b, a + 1}});
      out->tris.push_back({{a + 1, b, b + 1}});
    }
  }
  const std::size_t added = static_cast<std::size_t>(2 * (rowCount - 1) * (cols - 1));
  if (channels.kind) out->kind.insert(out->kind.end(), added, WaterKind::Splash);
  if (channels.body) out->body.insert(out->body.end(), added, -1);
  // Closed by its top mirrored under each row's ground (CloseBelow).
  CloseBelow(out, static_cast<std::size_t>(base), fromTri, [&](std::size_t k) {
    const std::size_t row = (k - static_cast<std::size_t>(base)) / static_cast<std::size_t>(cols);
    const Vec3& q = planned[k - static_cast<std::size_t>(base)];
    const Vec3 flat = q - ups[row] * (2.0 * Dot(q - mids[row], ups[row]));
    return pose.At(tris[row], flat);
  });
}

// How many triangles a crown cut at `quality` round it and up its wall has:
// a fan at each pole of its cup and a band between each two rings.
int CrownTriangles(double quality, const Crown& c) {
  std::vector<double> angles;
  int rows = 0;
  CrownGrid(quality, quality, c, &angles, &rows);
  const int around = static_cast<int>(angles.size());
  return 2 * around + 2 * (CupRings(rows) - 1) * around;
}

}  // namespace

std::vector<double> SplashStandingProfile(const Plan& plan, const Settings& s) {
  // At what ships, crowns and streaks stood 1.9 million triangles a frame on
  // a 0.5 m icosahedron, 7.3 million on one 2 m across and 18 million on a
  // floor 3 m across, nine tenths of it streaks (2026-10-05): any object
  // from about a metre reached the 2000 impacts a second it may take.
  // Thirty times a display second, the plan's own steps at Speed 1: a tenth
  // of a second missed the busiest frames by up to a quarter.
  const double step = kProfileStep;
  if (plan.splashes.empty() || !(plan.t1 > plan.t0)) return std::vector<double>();
  const int samples = static_cast<int>(std::ceil((plan.t1 - plan.t0) / step));
  std::vector<double> standing(static_cast<std::size_t>(samples) + 1, 0.0);
  // `tris` from display time a until b, on every sample in it.
  const auto stands = [&](double a, double b, double tris) {
    const auto first = [&](double t) {
      return std::clamp(static_cast<int>(std::ceil((t - plan.t0) / step - 0.5)),
                        0, samples);
    };
    const int from = first(a), to = first(b);
    if (to <= from) return;
    standing[static_cast<std::size_t>(from)] += tris;
    standing[static_cast<std::size_t>(to)] -= tris;
  };
  // Counted at Density as the engine has it, as every splash was drawn until
  // they were drawn at half of it later the same day (SplashQuality): the
  // plan cannot read a drawing setting, and the halving was to lighten each
  // splash and keep as many, so it moved no plan. A big object's splashes
  // draw about 1 million triangles since.
  const double at = Settings().shapeQuality;
  const double ts = plan.timeScale;
  const double stay = std::max(s.splashStay, 0.0);
  const int smear = SmearTriangles(SmearGridAt(at));
  for (const SplashImpact& im : plan.splashes) {
    const Crown c = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
    if (c.keep > 0.0 && c.life > 0.0) {
      stands(im.at, im.at + c.life * c.stretch / ts, CrownTriangles(at, c));
    }
    // Each streak as long as it lies, as AppendSplashSurface draws it.
    for (int j = im.firstDrop; j < im.firstDrop + im.dropCount; ++j) {
      const SplashDrop& d = plan.splashDrops[static_cast<std::size_t>(j)];
      if (!std::isfinite(d.land) || !(Length(d.smear) > 0.0)) continue;
      double gone = d.land + SplashBeadLife(im.seed, j, stay, s);
      gone = std::min(gone, d.thrown);
      gone = std::min(gone, d.taken + plan.beadAbsorb);
      gone = std::min(gone, d.swept + d.sweepOver);
      stands(d.land, gone, smear);
    }
  }
  std::vector<double> profile(static_cast<std::size_t>(samples), 0.0);
  double sum = 0.0;
  for (int k = 0; k < samples; ++k) {
    sum += standing[static_cast<std::size_t>(k)];
    profile[static_cast<std::size_t>(k)] = sum;
  }
  return profile;
}

double SplashStanding(const Plan& plan, const Settings& s) {
  double most = 0.0;
  for (double v : SplashStandingProfile(plan, s)) most = std::max(most, v);
  return most;
}

SplashShares NextSplashShares(const Plan& plan, const Settings& s, const SplashShares& was, bool* changed) {
  *changed = false;
  const std::vector<double> at = SplashStandingProfile(plan, s);
  const double step = kProfileStep, bucket = kSplashBucket;
  SplashShares next;
  next.first = static_cast<long long>(std::floor(plan.t0 / bucket));
  const long long last = static_cast<long long>(std::ceil(plan.t1 / bucket));
  next.share.assign(static_cast<std::size_t>(last - next.first + 1), 0.0);
  std::vector<double> most(next.share.size(), 0.0);
  for (std::size_t k = 0; k < at.size(); ++k) {
    const double t = plan.t0 + static_cast<double>(k) * step;
    const long long b = std::clamp(static_cast<long long>(std::floor(t / bucket)), next.first, last);
    double& m = most[static_cast<std::size_t>(b - next.first)];
    m = std::max(m, at[k]);
  }
  for (std::size_t j = 0; j < next.share.size(); ++j) {
    const long long b = next.first + static_cast<long long>(j);
    double share = was.At(b);
    const double ratio = most[j] > kSplashMostTriangles ? kSplashMostTriangles / most[j] : 1.0;
    // Within a tenth of it is near enough: a 0.5 m floor 8 per cent over
    // took twice as long to plan for it.
    if (ratio < 0.9) {
      share *= ratio;
      *changed = true;
    }
    next.share[j] = share;
  }
  return next;
}

int AppendSplashSurface(Surface* into, SplashInstances* instInto,
                        const Mesh& mesh, const Plan& plan, double t,
                        const Settings& given, const FrameChannels& channels,
                        const Posing& posing, const ForParts& threads,
                        bool crowns) {
  // A time that is not a number draws nothing (the audit of 2026-09-24).
  if (plan.splashes.empty() || !std::isfinite(t) || !PlanFitsMesh(plan, mesh)) return 0;
  const Settings s = SkinSettings(plan, given);
  const double ts = plan.timeScale;
  const Vec3 gravity = s.gravity;
  const double stay = std::max(s.splashStay, 0.0);
  const Poser pose{mesh, posing};
  // How far back a splash can still be seen: its droplets' flights and the
  // beads' stay.
  // A bead's own time can be longer than Beads stay by as much as it varies.
  const double back =
      plan.splashSpan + stay * (1.0 + std::max(s.splashStayVaries, 0.0)) + 0.35;
  // And how far ahead: while the smallest raindrop falls its last 40 mm, the
  // part over which it grows from nothing. A fixed 0.05 s was shorter than
  // that in slow motion, so below Speed 0.2 a 1 mm drop appeared whole in
  // the air (the audit of 2026-09-21).
  // The slowest raindrop there is: a drop the water lands is as big as that
  // drop and may be under Smallest drop, and a face falling away from the
  // rain closes on it slower still, so the smallest free raindrop's speed
  // drew such a raindrop only when it was nearly down (the audit of
  // 2026-11-24, F89). No slower than 5 cm/s, which bounds the window.
  double slowest = RaindropSpeed(
      std::max(std::min(s.splashSmallest, s.splashBiggest), 1e-6));
  for (const SplashImpact& im : plan.splashes) {
    const double closing = Length(im.rain);
    if (closing > 0.0 && closing < slowest) slowest = std::max(closing, 0.05);
  }
  const double ahead =
      slowest > 0.0 && ts > 0.0 ? 1.05 * 0.04 / (slowest * ts) + 1e-3 : 0.05;
  const auto first = std::lower_bound(
      plan.splashes.begin(), plan.splashes.end(), t - back,
      [](const SplashImpact& a, double when) { return a.at < when; });
  const auto last = std::upper_bound(
      first, plan.splashes.end(), t + ahead,
      [](double when, const SplashImpact& a) { return when < a.at; });
  const Surface ball = SplashDroplet(s);
  // One splash, into `out` and `inst`: true if anything of it is seen. Each
  // is its own, so on threads they are drawn in parts and joined in order.
  auto drawOne = [&](const SplashImpact& im, Surface* out, SplashInstances* inst,
                 std::vector<Vec3>& now, std::vector<Vec3>& later) {
    SplashNow n;
    n.impact = &im;
    n.crown = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
    n.since = t - im.at;
    const Crown& c = n.crown;
    bool any = false;
    const float age = static_cast<float>(std::max(n.since, 0.0));
    // The skin under the crown, as it stands now: the foot and the spikes'
    // droplets are lifted onto it.
    const FootLift lift = CrownLift(plan, im, pose);

    // The raindrop, which a falling drop of the water is itself: drawn for
    // it as well, a second drop fell beside it, 1 to 3 mm off.
    if (s.splashFalling > 0.0 && !im.fall) {
      const Falling f = RaindropAt(n, n.since, ts);
      if (f.size > 1e-9) {
        any = true;
        const Falling f2 = RaindropAt(n, n.since + 1e-4, ts);
        const Vec3 fall = im.rain * (1.0 / std::max(Length(im.rain), 1e-12));
        const Vec3 side = Normalized(Cross(fall, AnyAcross(fall)));
        // side, fall, side2 right-handed, or the ball is turned inside out.
        const Vec3 side2 = Cross(side, fall);
        // Flattened along the way it falls, as a raindrop is.
        const double ob = 1.0 - 0.12 * SizeShare(im.diameter);
        const int base = static_cast<int>(out->points.size());
        for (const Vec3& p : ball.points) {
          const Vec3 local = side * (p.x * f.size / std::sqrt(ob)) +
                             fall * (p.y * f.size * ob) +
                             side2 * (p.z * f.size / std::sqrt(ob));
          out->points.push_back(pose.At(im.tri, f.centre + local));
          if (channels.velocity) {
            // Its fall alone: it grows in over its last 4 cm and sinks away
            // after, which fades it and does not move it; handed out as
            // velocity, that growth drew a cone many times its width
            // (TestARaindropMovesWithItsFallAlone).
            const Vec3 v = (f2.centre - f.centre) * 1e4;
            out->velocity.push_back(pose.Turn(im.tri, f.centre, v) +
                                    pose.Skin(im.tri, im.place));
          }
          if (channels.age) out->age.push_back(age);
        }
        for (const std::array<int, 3>& tr : ball.tris) {
          out->tris.push_back({{base + tr[0], base + tr[1], base + tr[2]}});
          if (channels.kind) out->kind.push_back(WaterKind::Raindrop);
          if (channels.body) out->body.push_back(-1);
        }
      }
    }

    // The crown.
    // Physical time: a crown lives as long as it does in the rain, so at a
    // low frame rate most of them fall between two frames and only their
    // droplets are seen, which is what a camera sees.
    const double tc = n.since * ts / c.stretch;
    if (crowns && CrownHeight(c, tc) > 1e-4 * c.d) {
      any = true;
      std::vector<double> angles;
      int rows = 0;
      CrownGrid(s, c, &angles, &rows);
      const int around = static_cast<int>(angles.size());
      now.clear();
      CrownPoints(n, n.since, ts, angles, rows, &now);
      if (channels.velocity) {
        later.clear();
        CrownPoints(n, n.since + 1e-4, ts, angles, rows, &later);
      }
      const int base = static_cast<int>(out->points.size());
      // No faster than the crown goes on average (CrownPace), in display
      // seconds, and no faster than its size now over its life; the skin's
      // own speed comes on top. Held to the pace alone, a crown caught as it
      // is born or falls in, a disc a few millimetres across, went at the
      // full pace and any renderer's velocity blur drew it as a ball 6 to 19
      // times its size (the user's render of 2026-09-26). Half way through
      // its life its size over its life is about its pace, so the look the
      // user signed off there stays.
      double pace = CrownPace(c) * ts / c.stretch;
      if (channels.velocity && c.life > 0.0) {
        double size = 0.0;
        for (const Vec3& p : now) size = std::max(size, Length(p - im.place));
        pace = std::min(pace, size * ts / (c.life * c.stretch));
      }
      for (std::size_t k = 0; k < now.size(); ++k) {
        const Vec3 at = OnSkin(lift, im, now[k], pose.At(im.tri, now[k]));
        out->points.push_back(at);
        if (channels.velocity) {
          const Vec3 then =
              OnSkin(lift, im, later[k], pose.At(im.tri, later[k]));
          Vec3 own = (then - at) * 1e4;
          const double speed = Length(own);
          if (speed > pace) own = own * (pace / speed);
          out->velocity.push_back(own + pose.Skin(im.tri, im.place));
        }
        if (channels.age) out->age.push_back(age);
      }
      // The cup: a fan at each pole and a band between each two rings of its
      // profile, which runs out, up, over and down, so every band faces out.
      const int rings = CupRings(rows);
      const int bottom = base;
      const int topPole = base + 1 + rings * around;
      auto ringAt = [&](int r, int i) { return base + 1 + r * around + (i % around); };
      for (int i = 0; i < around; ++i) {
        out->tris.push_back({{bottom, ringAt(0, i), ringAt(0, i + 1)}});
        out->tris.push_back({{ringAt(rings - 1, i), topPole, ringAt(rings - 1, i + 1)}});
      }
      // The inner wall runs down where the outer runs up, so its bands are
      // split along the other diagonal, which is the same line in space as
      // the outer wall's. Split the same way round in ring order, a band on
      // the flank of a spike, whose four corners are far from flat, was cut
      // one way outside and the other way inside, and the two sides of a wall
      // 0.04 of the drop thick passed through each other.
      const int innerFrom = kUnder + (rows + 1) + kBead;
      for (int r = 0; r + 1 < rings; ++r) {
        const bool inner = r >= innerFrom && r < innerFrom + rows;
        for (int i = 0; i < around; ++i) {
          if (inner) {
            out->tris.push_back(
                {{ringAt(r, i), ringAt(r + 1, i), ringAt(r + 1, i + 1)}});
            out->tris.push_back(
                {{ringAt(r, i), ringAt(r + 1, i + 1), ringAt(r, i + 1)}});
          } else {
            out->tris.push_back(
                {{ringAt(r, i), ringAt(r + 1, i), ringAt(r, i + 1)}});
            out->tris.push_back(
                {{ringAt(r, i + 1), ringAt(r + 1, i), ringAt(r + 1, i + 1)}});
          }
        }
      }
      const std::size_t added =
          static_cast<std::size_t>(around) * 2 +
          static_cast<std::size_t>(rings - 1) * around * 2;
      if (channels.kind) out->kind.insert(out->kind.end(), added, WaterKind::Splash);
      if (channels.body) out->body.insert(out->body.end(), added, -1);
    }

    // The droplets: swelling on their spikes, in flight, and lying as beads.
    std::vector<char> bulb(static_cast<std::size_t>(c.spikes), 0);
    for (int j = im.firstDrop; j < im.firstDrop + im.dropCount; ++j) {
      const SplashDrop& d = plan.splashDrops[static_cast<std::size_t>(j)];
      const double tt = t - d.at;
      Vec3 pos, vel{0.0, 0.0, 0.0};
      Vec3 ax{1.0, 0.0, 0.0}, ay{0.0, 1.0, 0.0}, az{0.0, 0.0, 1.0};
      double size = 0.0, flat = 1.0, wide = 1.0;
      bool onCrown = false;
      Vec3 posLater;   // on a crown, where it is 1e-4 s on
      // In the air in the world, where nothing carries it.
      bool inWorld = d.world && tt >= 0.0 && t < d.land;
      int tri = im.tri;
      if (tt < 0.0) {
        // Only the next droplet of each spike swells on it, and only on a
        // spike the crown has: the crown is worked out again here, and a
        // plan saved by another build may have counted its spikes otherwise
        // (the audit of 2026-09-24).
        if (d.spike < 0 || d.spike >= c.spikes ||
            bulb[static_cast<std::size_t>(d.spike)]) {
          continue;
        }
        bulb[static_cast<std::size_t>(d.spike)] = 1;
        const double grow = Smooth(d.grow, d.at, t);
        if (grow <= 0.0) continue;
        const Vec3 tip = SpikeTip(c, d.spike, tc);
        const double tc2 = (n.since + 1e-4) * ts / c.stretch;
        const Vec3 tip2 = SpikeTip(c, d.spike, tc2);
        pos = FromCrown(im, tip);
        Vec3 later2 = FromCrown(im, tip2);
        if (Bends(im)) {
          pos = pos + CrownBend(im, c, tip, tc);
          later2 = later2 + CrownBend(im, c, tip2, tc2);
        }
        vel = (later2 - pos) * 1e4;
        posLater = later2;
        // On the tip of a spike of a crown standing on the skin.
        onCrown = true;
        size = d.radius * grow;
      } else if (t < d.land) {
        const double flight = kSplashFlight / ts;
        const bool flown = !std::isfinite(d.land);   // it lands nowhere
        if (flown && tt >= flight) continue;
        pos = SplashDropAt(d, gravity, tt * ts);
        vel = SplashDropVel(d, gravity, tt * ts) * ts;
        size = d.radius;
        // The spray thrown at contact swells in over its first millisecond and
        // a half, as a bead settles,
        // and one that flies on fades in the air.
        if (d.spike < 0) size *= Smooth(0.0, kSettle / ts, tt);
        // Over the last quarter of its flight: a fixed 0.3 s was longer than
        // the whole flight above Speed 3.3, so it left already shrinking.
        if (flown) size *= 1.0 - Smooth(0.75 * flight, flight, tt);
      } else {
        const double lay = t - d.land;
        // Its own time: Beads stay, differing by as much as Beads vary, each
        // from its own die, so they dry one by one (2026-09-27).
        const double life = SplashBeadLife(im.seed, j, stay, s);
        // Thrown off again before it soaked away: it flies from where it lay.
        const bool flies =
            t >= d.thrown && d.thrown - d.land < life;
        if (lay >= life && !flies) continue;
        // Taken up by water that ran over it: it goes over the plan's
        // beadAbsorb, as a trail's bead does.
        double kept = std::isfinite(d.taken) && !flies
                          ? 1.0 - Smooth(d.taken, d.taken + plan.beadAbsorb, t)
                          : 1.0;
        // And swept away by a later crown's foot as its wall reached it.
        if (std::isfinite(d.swept) && !flies) {
          kept *= 1.0 - Smooth(d.swept, d.swept + d.sweepOver, t);
        }
        if (!(kept > 0.0)) continue;
        tri = d.tri;
        const double e = Smooth(0.0, kSettle / ts, lay);
        // Half of it in the surface, as mist and every drop lies: its centre
        // stays where it landed and the half above is a dome as tall as the
        // bead stood before, 0.9 of its radius. It lay on the surface whole,
        // its round underside showing, and shaded unlike every other body of
        // water on it (the user's report of 2026-09-26).
        flat = 1.0 - 0.1 * e;
        wide = 1.0 + 0.35 * e;
        // Over its last 0.3 s, or the last half of a shorter stay, so a bead
        // never lands already smaller than it flew.
        const double dries = std::min(0.3, 0.5 * life);
        size = d.radius * kept *
               (1.0 - Smooth(life - dries, life, flies ? d.thrown - d.land : lay));
        // Smeared into a streak: drawn as one, thinner as it dries or is
        // taken, at its full length.
        const double smear = Length(d.smear);
        if (smear > 0.0 && !flies) {
          if (size <= 1e-9) continue;
          const Mesh& on = posing.planned != nullptr ? *posing.planned : mesh;
          const double len = smear * Smooth(0.0, std::max(s.smearTime, 1e-6) / ts, lay);
          // A torn streak's thickness is planned (Settings::rimSize); a
          // landed droplet's is its own size, drawn Thickness thick.
          const double broad = d.rim ? size : size * std::max(s.smearWidth, 0.0);
          // Its age since it landed, as Surface::age says, not since the
          // raindrop struck: off by its flight (the audit of 2026-09-29).
          AppendSmear(out, pose, on, d.tri, d.lies, d.smear * (1.0 / smear), len,
                      broad, std::clamp(s.smearTail, 0.05, 1.0),
                      SmearGridAt(SplashQuality(s)), channels,
                      static_cast<float>(std::max(lay, 0.0)));
          any = true;
          continue;
        }
        const Mesh& planned =
            posing.planned != nullptr ? *posing.planned : mesh;
        const Vec3& nrm = planned.normals[static_cast<std::size_t>(tri)];
        ay = nrm;
        const Vec3 any2 = AnyAcross(nrm);
        ax = Normalized(AlongSurface(any2, nrm));
        az = Cross(ax, ay);
        // Its centre landed on the surface and stays in it.
        pos = d.lies;
        if (flies) {
          // Leaving the pose it lay on from where it lay, rounding out over
          // the millisecond and a half it flattened in and shrinking away
          // over the fall's own window, as thrown water does.
          const double up = t - d.thrown;
          const double fade = std::max(s.fallLife / ts, 1e-6);
          if (up >= fade) continue;
          SplashDrop air;
          air.from = d.thrownFrom;
          air.vel = d.thrownVel;
          air.drag = d.thrownDrag;
          const double round = 1.0 - Smooth(0.0, kSettle / ts, up);
          flat = 1.0 - 0.1 * round * e;
          wide = 1.0 + 0.35 * round * e;
          ax = Normalized(pose.Turn(tri, d.lies, ax));
          ay = Normalized(pose.Turn(tri, d.lies, ay));
          az = Normalized(pose.Turn(tri, d.lies, az));
          pos = SplashDropAt(air, gravity, up * ts);
          vel = SplashDropVel(air, gravity, up * ts) * ts;
          size *= 1.0 - Smooth(0.0, fade, up);
          // Thrown off as a streak, it gathers from the streak's thickness
          // into a ball over a twentieth of a second, a frame or two, or half
          // its fade if that is shorter: it became one three times wider
          // from one frame to the next (the audit of 2026-09-29).
          if (Length(d.smear) > 0.0 && !d.rim) {
            const double thin = std::clamp(s.smearWidth, 0.0, 1.0);
            const double gather = std::min(0.05 / ts, 0.5 * fade);
            size *= thin + (1.0 - thin) * Smooth(0.0, gather, up);
          }
          inWorld = true;
        }
      }
      if (size <= 1e-9) continue;
      any = true;
      Instance in;
      if (inWorld) {
        in.pos = pos;
        in.x = ax * (size * wide);
        in.y = ay * (size * flat);
        in.z = az * (size * wide);
        inst->droplets.push_back(in);
        inst->id.push_back(j);
        if (channels.velocity) inst->velocity.push_back(vel);
        continue;
      }
      in.pos = pose.At(tri, pos);
      if (onCrown) in.pos = OnSkin(lift, im, pos, in.pos);
      in.x = pose.Turn(tri, pos, ax * (size * wide));
      in.y = pose.Turn(tri, pos, ay * (size * flat));
      in.z = pose.Turn(tri, pos, az * (size * wide));
      inst->droplets.push_back(in);
      inst->id.push_back(j);
      if (channels.velocity) {
        Vec3 v = pose.Turn(tri, pos, vel) + pose.Skin(tri, pos);
        // Lifted onto the skin by as much as the skin stands under it, which
        // changes as the tip moves out: its velocity without that was about
        // a fifth slow (the audit of 2026-09-29).
        if (onCrown) {
          const Vec3 at2 = pose.At(tri, posLater);
          v = v + ((OnSkin(lift, im, posLater, at2) - at2) -
                   (in.pos - pose.At(tri, pos))) * 1e4;
        }
        inst->velocity.push_back(v);
      }
    }
    return any;
  };
  // The same, and the share of source water in it: a splash is the water
  // that landed, rain but for a drop of a flow source falling, whose splash
  // is the source's (docs/superpowers/specs/2026-09-30-flow-sources-design.md).
  auto one = [&](const SplashImpact& im, Surface* out, SplashInstances* inst,
                 std::vector<Vec3>& now, std::vector<Vec3>& later) {
    if (!channels.source) return drawOne(im, out, inst, now, later);
    out->source.resize(out->points.size(), 0.0f);
    out->sourceOf.resize(out->tris.size(), -1);
    int from = -1;
    const double share = im.seg >= 0 ? SegmentShare(plan, im.seg, &from) : 0.0;
    const bool any = drawOne(im, out, inst, now, later);
    out->source.resize(out->points.size(), static_cast<float>(share));
    out->sourceOf.resize(out->tris.size(), share >= 0.5 ? from : -1);
    return any;
  };
  const std::size_t n = static_cast<std::size_t>(last - first);
  const std::size_t base = static_cast<std::size_t>(first - plan.splashes.begin());
  if (!threads) {
    int drawn = 0;
    std::vector<Vec3> now, later;
    for (std::size_t k = 0; k < n; ++k) {
      if (one(plan.splashes[base + k], into, instInto, now, later)) ++drawn;
    }
    return drawn;
  }
  const std::size_t part = 8;
  const std::size_t parts = (n + part - 1) / part;
  // Named on the caller's thread: a thread_local named in the lambda would be
  // each worker's own.
  static thread_local Scratch<std::vector<Surface>> drawnKept;
  static thread_local Scratch<std::vector<SplashInstances>> placedKept;
  static thread_local Scratch<std::vector<int>> countKept;
  std::vector<Surface>& drawnIn = drawnKept;
  std::vector<SplashInstances>& placed = placedKept;
  std::vector<int>& count = countKept;
  if (drawnIn.size() < parts) drawnIn.resize(parts);
  if (placed.size() < parts) placed.resize(parts);
  count.assign(parts, 0);
  InParts(threads, n, part, [&](std::size_t a, std::size_t b) {
    const std::size_t k = a / part;
    Surface& out = drawnIn[k];
    ClearSurface(&out);
    SplashInstances& inst = placed[k];
    inst.droplets.clear();
    inst.id.clear();
    inst.velocity.clear();
    static thread_local Scratch<std::vector<Vec3>> nowKept, laterKept;
    for (std::size_t i = a; i < b; ++i) {
      if (one(plan.splashes[base + i], &out, &inst, nowKept, laterKept)) {
        ++count[k];
      }
    }
  });
  JoinSurfaces(into, drawnIn, parts, channels, threads);
  int drawn = 0;
  for (std::size_t k = 0; k < parts; ++k) {
    const SplashInstances& inst = placed[k];
    instInto->droplets.insert(instInto->droplets.end(), inst.droplets.begin(),
                              inst.droplets.end());
    instInto->id.insert(instInto->id.end(), inst.id.begin(), inst.id.end());
    instInto->velocity.insert(instInto->velocity.end(), inst.velocity.begin(),
                              inst.velocity.end());
    drawn += count[k];
  }
  return drawn;
}

std::vector<Vec3> SplashCrownFoot(const Mesh& mesh, const Plan& plan,
                                  const SplashImpact& im, double t,
                                  const Settings& given, const Posing& posing) {
  const Settings s = SkinSettings(plan, given);
  const Poser pose{mesh, posing};
  SplashNow n;
  n.impact = &im;
  n.crown = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
  n.since = t - im.at;
  std::vector<double> angles;
  int rows = 0;
  CrownGrid(s, n.crown, &angles, &rows);
  const int around = static_cast<int>(angles.size());
  const FootLift lift = CrownLift(plan, im, pose);
  std::vector<Vec3> pts;
  CrownPoints(n, n.since, plan.timeScale, angles, rows, &pts);
  // The outer wall's foot is the first ring after the underside's, after
  // the underside's pole.
  std::vector<Vec3> foot;
  for (int i = 0; i < around; ++i) {
    const std::size_t k = static_cast<std::size_t>(1 + kUnder * around + i);
    foot.push_back(OnSkin(lift, im, pts[k], pose.At(im.tri, pts[k])));
  }
  return foot;
}

// Splash droplets lying as beads on an object that moves, thrown off again
// by the rule lying water obeys (SkinThrows, which ThrowOffLooseWater asks
// too): at the first sample the water a bead holds weighs more than the
// surface holds it by, asked with the force it feels there, and not only
// because gravity alone would. No window of how long a bead lies is asked here, since that is a
// drawing control: a bead is asked for as long as the range runs, and the
// readout draws it thrown only if it was thrown before it had soaked away.
bool ThrowSplashBeads(
    const Mesh& m, const Settings& s, PoseSource* pose,
    const std::function<std::unique_ptr<PoseSource>()>& another,
    const ForParts& threads, Plan* plan, const StageProgress& progress) {
  if (!(s.throwOff > 0.0)) return true;
  std::vector<int> order;
  for (std::size_t i = 0; i < plan->splashDrops.size(); ++i) {
    const SplashDrop& d = plan->splashDrops[i];
    if (d.world && std::isfinite(d.land) && d.tri >= 0) order.push_back(static_cast<int>(i));
  }
  if (order.empty()) return true;
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    return plan->splashDrops[static_cast<std::size_t>(a)].land <
           plan->splashDrops[static_cast<std::size_t>(b)].land;
  });
  const int subs = pose->Subframes() > 0 ? pose->Subframes() : 1;
  const int lastSample = (s.frameEnd - s.frameStart) * subs;
  const double pull = Length(s.gravity);
  // Every bead is its own question, so each sample's are asked in parts
  // (SkinThrows), the force a triangle's water feels asked at its middle.
  SkinThrows throws(m, s, another);
  auto middle = [&](int tri) {
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
    return (m.points[static_cast<std::size_t>(v[0])] +
            m.points[static_cast<std::size_t>(v[1])] +
            m.points[static_cast<std::size_t>(v[2])]) * (1.0 / 3.0);
  };
  // Which samples anything accelerates at, each its own question.
  const std::vector<char> moves = throws.Accelerating(threads, lastSample);
  std::vector<int> lying;
  std::vector<char> gone;
  std::size_t next = 0;
  for (int sample = 0; sample <= lastSample; ++sample) {
    if (progress && !progress(static_cast<double>(sample) / (lastSample + 1))) {
      return false;
    }
    const double when = plan->t0 + static_cast<double>(sample) / (subs * s.fps);
    while (next < order.size() &&
           plan->splashDrops[static_cast<std::size_t>(order[next])].land < when) {
      lying.push_back(order[next]);
      ++next;
    }
    if (lying.empty() || !moves[static_cast<std::size_t>(sample)]) continue;
    gone.assign(lying.size(), 0);
    InParts(threads, lying.size(), 64, [&](std::size_t a, std::size_t b) {
     throws.With([&](SkinThrows::Asker& o) {
      for (std::size_t q = a; q < b; ++q) {
        SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(lying[q])];
        Vec3 from, vel;
        if (!o.Leaves(sample, d.tri, middle(d.tri), d.lies, d.radius, &from, &vel)) continue;
        gone[q] = 1;
        d.thrown = when;
        d.thrownFrom = from;
        // Per simulated second, as every splash droplet's speed is.
        d.thrownVel = vel;
        d.thrownDrag = SplashAirTime(d.radius, Length(d.thrownVel), pull);
      }
     });
    });
    std::size_t keep = 0;
    for (std::size_t q = 0; q < lying.size(); ++q) {
      if (!gone[q]) lying[keep++] = lying[q];
    }
    lying.resize(keep);
  }
  return true;
}

// Every splash droplet that flies in the world, landed on the pose of the
// moment it comes down: the first place its flight meets the object, asked
// along it in the pieces `Land` uses, each piece of the pose of the sample
// that sees its start. The samples are walked in order with one tree refitted
// to each, as the rain exposure does, and every droplet in the air is carried
// from one to the next.
//
// That takes the object to stand in the nearest sample for a piece, so a
// surface that moves onto a droplet between two samples, a tread block
// turning onto a slow droplet in its groove, left it inside:
// `--splashinside` counted 8 per cent of the tire's droplets and 13 of the
// dancer's drawn inside at some frame. So a droplet is also asked in the
// frame of the triangle it left: there the object stands still, a piece of
// flight is a line through the planned mesh, and a groove wall turning onto
// it is a wall it flies into. Exact on a rigid object; on one that bends,
// what it meets there is taken only where that surface really is then.
// Asking every piece against every triangle moving between two samples
// instead took the tire's plan from 2 s to 182.
// How far a droplet may be from the surface it is found to meet in the
// frame of the triangle it left, for the landing to stand: this, its own
// size, and half the piece of flight it was found on, since the piece is a
// straight line and the flight is not. A droplet a few hundredths of a
// millimetre across is braked by the air within milliseconds, and without
// the half piece a floor rising onto it was found and then thrown out. The
// margin is SplashLandsNear.

bool LandSplashDrops(
    const Mesh& m, const Settings& s, PoseSource* pose,
    const std::function<std::unique_ptr<PoseSource>()>& another,
    const ForParts& threads, Plan* plan, const StageProgress& progress) {
  // Every droplet in the air is its own question, so each sample's are asked
  // in parts, each part with a pose of its own; the samples stay in order.
  Borrowed<PoseSource> poses(another);
  const double landsNear = SplashLandsNear(s);
  std::vector<int> order;
  for (std::size_t i = 0; i < plan->splashDrops.size(); ++i) {
    if (plan->splashDrops[i].world) order.push_back(static_cast<int>(i));
  }
  if (order.empty()) return true;
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    return plan->splashDrops[static_cast<std::size_t>(a)].at <
           plan->splashDrops[static_cast<std::size_t>(b)].at;
  });
  struct Flying {
    int drop;
    double t;   // simulated seconds of flight asked so far
    Vec3 at;    // and where that put it
    Vec3 rest;  // and where, seen from the triangle it left
    bool seen = false;
  };
  std::vector<Flying> air;
  TriangleTree tree = BuildTriangleTree(m);
  // The planned mesh, which never moves: the near field is asked of it.
  const TriangleTree still = BuildTriangleTree(m);
  // The triangle each droplet left.
  std::vector<int> leftTri(plan->splashDrops.size(), -1);
  for (const SplashImpact& im : plan->splashes) {
    for (int k = im.firstDrop; k < im.firstDrop + im.dropCount; ++k) {
      leftTri[static_cast<std::size_t>(k)] = im.tri;
    }
  }
  const double ts = plan->timeScale;
  const double pull = Length(s.gravity);
  const Vec3 up = pull > 0.0 ? s.gravity * (-1.0 / pull) : Vec3{0.0, 1.0, 0.0};
  std::size_t next = 0;
  const int last = pose->LastSample();
  for (int j = 0; j <= last && (next < order.size() || !air.empty()); ++j) {
    if (progress && !progress(static_cast<double>(j) / (last + 1))) {
      return false;
    }
    const double ends = j < last ? pose->SampleEnds(j) : 1e300;
    while (next < order.size() &&
           plan->splashDrops[static_cast<std::size_t>(order[next])].at < ends) {
      const SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(order[next])];
      air.push_back(Flying{order[next], 0.0, d.from, Vec3{}});
      ++next;
    }
    if (air.empty()) continue;
    // Its own copy: asking the triangle a droplet left where it stood touches
    // other samples, and the few `PoseSource` keeps could let this one go
    // while it is still read, which crashed the plan of a spinning floor.
    const Mesh posed = PosedMesh(m, pose->Points(j));
    RefitTriangleTree(posed, &tree);
    // How low the object reaches in this pose: a droplet below that and
    // falling can never come back up to it, since its speed upwards only
    // ever falls, so it is let go there rather than followed for the rest of
    // its second. An object coming down onto it faster than it falls would
    // still catch it, which is the compromise above once more.
    const TriangleTree::Node& root = tree.nodes[0];
    double floorUp = 1e300;
    for (int k = 0; k < 8; ++k) {
      const Vec3 corner{(k & 1) ? root.hi.x : root.lo.x,
                        (k & 2) ? root.hi.y : root.lo.y,
                        (k & 4) ? root.hi.z : root.lo.z};
      floorUp = std::min(floorUp, Dot(corner, up));
    }
    // Whether each is down or gone, written by its own part.
    std::vector<char> down(air.size(), 0);
    InParts(threads, air.size(), 16, [&](std::size_t from, std::size_t to) {
     poses.With([&](PoseSource& own) {
     PoseSource* mine = &own;
     for (std::size_t fi = from; fi < to; ++fi) {
      Flying& f = air[fi];
      SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(f.drop)];
      bool done = false;
      while (!done && d.at + f.t / ts < ends) {
        const double step = f.t < 0.08 ? 0.008 : 0.04;
        double tn = std::min(f.t + step, kSplashFlight);
        // Never across either end of the range, where the object starts or
        // stops dead and the flight seen from the triangle it left turns
        // sharply: a droplet a floor was rising onto dipped under it and
        // back out between the two ends of a piece across the last frame
        // and was never met. Cut at every sample as well, it cost the
        // dancer, sampled four times a frame, a third of its plan.
        const double past = mine->NextEndOfRange(d.at + f.t / ts);
        if (d.at + tn / ts > past && (past - d.at) * ts > f.t) {
          tn = (past - d.at) * ts;
        }
        const Vec3 b = SplashDropAt(d, s.gravity, tn);
        // Near where it left, in the frame of the triangle it left, where
        // the object stands still.
        const int home = leftTri[static_cast<std::size_t>(f.drop)];
        if (home >= 0) {
          const Vec3 ra =
              f.seen ? f.rest : mine->ToPlanned(d.at + f.t / ts, home, f.at);
          const Vec3 rb = mine->ToPlanned(d.at + tn / ts, home, b);
          f.rest = rb;
          f.seen = true;
          const Vec3 rseg = rb - ra;
          const double rlen = Length(rseg);
          double rhit = 0.0;
          int rtri = -1;
          if (rlen > 0.0 &&
              LineFirstHit(m, still, ra, rseg * (1.0 / rlen), rlen, &rhit,
                           &rtri)) {
            const double when = d.at + (f.t + (tn - f.t) * rhit / rlen) / ts;
            const Vec3 q = ra + rseg * (rhit / rlen);
            const Vec3& n = m.normals[static_cast<std::size_t>(rtri)];
            const Vec3& c0 = m.points[static_cast<std::size_t>(
                m.tris[static_cast<std::size_t>(rtri)][0])];
            const Vec3 lies = q - n * Dot(q - c0, n);
            // Taken only where the surface really is then: on a rigid object
            // always, and on one that bends only where the part it met moves
            // with the part it left, or it would land on where that part was
            // when the plan was made rather than where it is.
            const Vec3 there = mine->FromPlanned(when, rtri, lies);
            const Vec3 flying = SplashDropAt(d, s.gravity, (when - d.at) * ts);
            if (Length(there - flying) < landsNear + d.radius + 0.5 * rlen) {
              d.land = when;
              d.tri = rtri;
              d.lies = lies;
              done = true;
              break;
            }
          }
        }
        const Vec3 seg = b - f.at;
        const double len = Length(seg);
        double hit = 0.0;
        int tri = -1;
        if (len > 0.0 &&
            LineFirstHit(posed, tree, f.at, seg * (1.0 / len), len, &hit, &tri)) {
          d.land = d.at + (f.t + (tn - f.t) * hit / len) / ts;
          d.tri = tri;
          // The same place on the planned triangle, so the bead is carried
          // by the skin from then on.
          const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
          const Vec3 p = f.at + seg * (hit / len);
          double w[3];
          Barycentric(posed.points[static_cast<std::size_t>(v[0])],
                      posed.points[static_cast<std::size_t>(v[1])],
                      posed.points[static_cast<std::size_t>(v[2])], p, w);
          d.lies = m.points[static_cast<std::size_t>(v[0])] * w[0] +
                   m.points[static_cast<std::size_t>(v[1])] * w[1] +
                   m.points[static_cast<std::size_t>(v[2])] * w[2];
          done = true;
          break;
        }
        f.at = b;
        f.t = tn;
        if (tn >= kSplashFlight) done = true;
        if (Dot(b, up) < floorUp && Dot(SplashDropVel(d, s.gravity, tn), up) <= 0.0) {
          done = true;
        }
      }
      down[fi] = done ? 1 : 0;
     }
     });
    });
    std::size_t keep = 0;
    for (std::size_t w = 0; w < air.size(); ++w) {
      if (!down[w]) air[keep++] = air[w];
    }
    air.resize(keep);
  }
  // How long any splash lasts now that these have landed.
  for (const SplashImpact& im : plan->splashes) {
    for (int k = im.firstDrop; k < im.firstDrop + im.dropCount; ++k) {
      const SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(k)];
      const double end = std::isfinite(d.land) ? d.land : d.at + kSplashFlight / ts;
      plan->splashSpan = std::max(plan->splashSpan, end - im.at);
    }
  }
  return true;
}

namespace {

// When the foot of crown `c` of `im`, spreading out, reaches a bead of radius
// `r` lying at `p`, and when it has passed over it, in the crown's own time:
// its foot's radius that way (BaseAt, the natural crown's unevenness
// included) and the wall's half thickness, from its middle as it slides
// downhill. False where it never reaches it.
bool FootReaches(const SplashImpact& im, const Crown& c, const Vec3& p, double r,
                 double* from, double* to) {
  const Vec3 rel = p - im.place;
  const double x = Dot(rel, im.along), z = Dot(rel, Across(im));
  const double wall = 0.02 * c.d;
  auto gap = [&](double t, double inflate) {
    const double dx = x - CrownDrift(c, t);
    const double th = Atan2(z, dx);
    return std::sqrt(dx * dx + z * z) - (BaseAt(c, th, t) + wall + inflate);
  };
  // The foot only grows, so the first moment is found by halving.
  auto first = [&](double inflate, double* when) {
    if (gap(c.life, inflate) > 0.0) return false;
    double lo = 0.0, hi = c.life;
    if (gap(0.0, inflate) <= 0.0) {
      *when = 0.0;
      return true;
    }
    for (int k = 0; k < 40; ++k) {
      const double mid = 0.5 * (lo + hi);
      (gap(mid, inflate) > 0.0 ? lo : hi) = mid;
    }
    *when = hi;
    return true;
  };
  if (!first(r, from)) return false;
  // Passed over it once the wall's outside is beyond its far side.
  if (!first(-r, to)) *to = c.life;
  return true;
}

}  // namespace

void SweepUnderCrowns(const Settings& s, Plan* plan) {
  const double ts = plan->timeScale;
  // Where every bead of the water and every landed splash droplet lies.
  const double cell = std::max(4.0 * s.radiusMean, 2e-3);
  auto key = [cell](const Vec3& p, int dx, int dy, int dz) {
    const auto c = [cell](double v) { return static_cast<std::int64_t>(std::floor(v / cell)); };
    return (static_cast<std::uint64_t>(c(p.x) + dx) * 73856093ull) ^
           (static_cast<std::uint64_t>(c(p.y) + dy) * 19349663ull) ^
           (static_cast<std::uint64_t>(c(p.z) + dz) * 83492791ull);
  };
  std::unordered_map<std::uint64_t, std::vector<int>> beads, drops;
  for (std::size_t i = 0; i < plan->beads.size(); ++i) {
    const Bead& b = plan->beads[i];
    if (b.tri < 0 || b.flung >= 0) continue;
    beads[key(b.pos, 0, 0, 0)].push_back(static_cast<int>(i));
  }
  for (std::size_t i = 0; i < plan->splashDrops.size(); ++i) {
    const SplashDrop& d = plan->splashDrops[i];
    if (!std::isfinite(d.land) || d.tri < 0) continue;
    drops[key(d.lies, 0, 0, 0)].push_back(static_cast<int>(i));
  }
  // Each place's droplets in the order they landed, so a crown asks only
  // those that can still lie there when it stands: a crown turned away from
  // water falls on a dry place, the same dry places take crown after crown
  // over the shot, and asking every droplet that ever landed there made this
  // step four times the whole splash plan (2026-09-27).
  auto landed = [plan](int a, int b) {
    const double la = plan->splashDrops[static_cast<std::size_t>(a)].land;
    const double lb = plan->splashDrops[static_cast<std::size_t>(b)].land;
    return la < lb || (la == lb && a < b);
  };
  for (auto& cellDrops : drops) std::sort(cellDrops.second.begin(), cellDrops.second.end(), landed);
  // And each place's beads in the order they were laid, so a crown stops at
  // the first laid after it stood.
  auto laid = [plan](int a, int b) {
    const double la = plan->beads[static_cast<std::size_t>(a)].t0;
    const double lb = plan->beads[static_cast<std::size_t>(b)].t0;
    return la < lb || (la == lb && a < b);
  };
  for (auto& cellBeads : beads) std::sort(cellBeads.second.begin(), cellBeads.second.end(), laid);
  // No droplet lies longer than Beads stay at its most varied.
  const double longest = std::max(s.splashStay, 0.0) * (1.0 + std::max(s.splashStayVaries, 0.0));
  // A bead is loose, and so swept, only where neither of its links holds:
  // one still part of a streak stays, the user's call.
  auto loose = [&](const Bead& b, double at) {
    if (b.mist >= 0) return true;
    if (b.linkUntil > at) return false;
    if (b.next < 0) return false;
    return plan->beads[static_cast<std::size_t>(b.next)].linkUntil <= at;
  };
  std::unordered_map<int, SplashClear> swept;
  for (const SplashImpact& im : plan->splashes) {
    const Crown c = CrownOf(im, s.splashNatural > 0.0, s.splashDuration);
    if (!(im.keep > 0.0) || !(c.life > 0.0)) continue;   // no crown drawn
    const double reach = CrownBase(c, c.life) * 1.1 + CrownDrift(c, c.life) +
                         0.02 * c.d + 4.0 * s.radiusMean;
    const int span = ToInt(reach / cell) + 1;
    auto display = [&](double t) { return im.at + t * c.stretch / ts; };
    for (int dx = -span; dx <= span; ++dx) {
      for (int dy = -span; dy <= span; ++dy) {
        for (int dz = -span; dz <= span; ++dz) {
          const std::uint64_t k = key(im.place, dx, dy, dz);
          const auto bi = beads.find(k);
          if (bi != beads.end()) {
            const double until = display(c.life);
            for (int i : bi->second) {
              const Bead& b = plan->beads[static_cast<std::size_t>(i)];
              if (!(b.t0 <= until)) break;
              double from, to;
              if (!FootReaches(im, c, b.pos, b.radius, &from, &to)) continue;
              const double at = display(from);
              if (!(b.t0 <= at) || !(b.t1 > at)) continue;
              if (b.takenBy >= 0 && b.takenAt <= at) continue;
              if (!loose(b, at)) continue;
              const double over = std::max(display(to) - at, 0.05 * c.life * c.stretch / ts);
              // Mist comes back one refill later, as rain would land it
              // again: swept for good, 3533 of the cube's 12000 slots lay
              // empty after 20 s and rising (the audit of 2026-09-28).
              const double back =
                  b.mist >= 0 && s.mistRefill > 0.0
                      ? at + over + s.mistRefill / ts
                      : std::numeric_limits<double>::infinity();
              const auto was = swept.find(i);
              if (was == swept.end() || at < was->second.at) swept[i] = SplashClear{i, at, over, back};
            }
          }
          const auto di = drops.find(k);
          if (di != drops.end()) {
            const std::vector<int>& here = di->second;
            const double since = im.at - longest, until = display(c.life);
            auto first = std::partition_point(here.begin(), here.end(), [&](int i) {
              return plan->splashDrops[static_cast<std::size_t>(i)].land < since;
            });
            for (auto it = first; it != here.end(); ++it) {
              const int i = *it;
              SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(i)];
              if (!(d.land < until)) break;
              double from, to;
              if (!FootReaches(im, c, d.lies, d.radius, &from, &to)) continue;
              const double at = display(from);
              // Lying when the foot comes, and not its own crown's.
              if (!(d.land < at) || !(at < d.swept) || at >= d.thrown) continue;
              if (std::isfinite(d.taken) && d.taken <= at) continue;
              d.swept = at;
              d.sweepOver = std::max(display(to) - at, 0.05 * c.life * c.stretch / ts);
            }
          }
        }
      }
    }
  }
  plan->splashClears.clear();
  plan->splashClears.reserve(swept.size());
  for (const auto& e : swept) plan->splashClears.push_back(e.second);
  std::sort(plan->splashClears.begin(), plan->splashClears.end(),
            [](const SplashClear& a, const SplashClear& b) { return a.bead < b.bead; });
}

namespace {

// A bead running water took up, or a crown swept away, before a moving skin
// would throw it is gone and is not thrown: the throw was planned first and
// never asked, so such a bead flew off whole (the audit of 2026-11-24, F23).
void NoThrowOfGoneBeads(Plan* plan) {
  for (SplashDrop& d : plan->splashDrops) {
    if (std::isfinite(d.thrown) && (d.taken < d.thrown || d.swept < d.thrown)) {
      d.thrown = std::numeric_limits<double>::infinity();
    }
  }
}

}  // namespace

void SmearAndTakeSplashBeads(const Mesh& m, const Settings& s, PoseSource* pose,
                             Plan* plan) {
  const double ts = plan->timeScale;
  // Which way and how far each landed droplet smears: along the surface the
  // way it was going, its own size times how flat it came in (the tangent of
  // its angle to the normal, up to 6), as the user signed it off in
  // viewer/prototype_splash_streaks.html on 2026-09-27.
  if (s.splashStreaks > 0.0 && s.smearLength > 0.0) {
    for (const SplashImpact& im : plan->splashes) {
      for (int k = im.firstDrop; k < im.firstDrop + im.dropCount; ++k) {
        SplashDrop& d = plan->splashDrops[static_cast<std::size_t>(k)];
        if (d.rim || !std::isfinite(d.land) || d.tri < 0) continue;
        const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
        Vec3 v, dir;
        double into = 0.0;
        if (!d.world) {
          v = SplashDropVel(d, s.gravity, (d.land - d.at) * ts);
          dir = AlongSurface(v, n);
          into = -Dot(v, n);
        } else if (pose != nullptr) {
          // Flown in the world: which way its path met the skin, turned back
          // onto the planned mesh by where it landed from where it struck.
          v = SplashDropVel(d, s.gravity, (d.land - d.at) * ts);
          // The skin's own normal where and when it landed. Taken from two
          // places differing only in height over the triangle, which
          // FromPlanned does not keep, it was nothing, and every droplet
          // smeared at the cap (the audit of 2026-11-24, F04).
          Vec3 at[3];
          pose->CornersAt(d.land, d.tri, at);
          const Vec3 nw = FaceNormal(at[0], at[1], at[2]);
          into = -Dot(v, nw);
          dir = AlongSurface(d.lies - im.place, n) *
                (Length(AlongSurface(v, nw)) / std::max(Length(AlongSurface(d.lies - im.place, n)), 1e-12));
        }
        const double along = Length(dir);
        if (!(along > 0.0)) continue;
        const double flat = std::min(along / std::max(into, 1e-6), 6.0);
        double len = s.smearLength * d.radius * 1.6 * flat;
        // Up to a fold at most, never over it (the user, 2026-09-27).
        const Vec3 way = dir * (1.0 / along);
        const double stop =
            FoldReach(m, d.tri, d.lies, way, len + d.radius, s.splashEdge, 0.4 * im.diameter);
        len = std::min(len, std::max(stop - d.radius, 0.0));
        d.smear = way * len;
      }
    }
  }
  // What each crown's foot sweeps away as it spreads (the user, 2026-09-27).
  if (s.splashClears > 0.0) SweepUnderCrowns(s, plan);
  // When running water took each up: the first trail bead laid over it after
  // it landed, within the bead's own width of the streak's line, or the
  // moment it landed where a streak already lies: asked of later beads only,
  // 766 of 6414 droplets on the cube lay inside a streak for their whole life
  // (the audit of 2026-09-28).
  if (!(s.splashTaken > 0.0) || plan->beads.empty()) {
    NoThrowOfGoneBeads(plan);
    return;
  }
  const double cell = std::max(4.0 * s.radiusMean, 1e-3);
  auto key = [cell](const Vec3& p, int dx, int dy, int dz) {
    const auto c = [cell](double v) { return static_cast<std::int64_t>(std::floor(v / cell)); };
    return (static_cast<std::uint64_t>(c(p.x) + dx) * 73856093ull) ^
           (static_cast<std::uint64_t>(c(p.y) + dy) * 19349663ull) ^
           (static_cast<std::uint64_t>(c(p.z) + dz) * 83492791ull);
  };
  std::unordered_map<std::uint64_t, std::vector<int>> grid;
  double widest = 0.0;
  for (std::size_t i = 0; i < plan->beads.size(); ++i) {
    const Bead& b = plan->beads[i];
    if (b.mist >= 0) continue;   // mist lies; it runs over nothing
    grid[key(b.pos, 0, 0, 0)].push_back(static_cast<int>(i));
    widest = std::max(widest, std::max(b.radius, b.track));
  }
  for (SplashDrop& d : plan->splashDrops) {
    if (!std::isfinite(d.land) || d.tri < 0) continue;
    const double len = Length(d.smear);
    const double reach = d.radius + widest;
    const int span = ToInt((len + reach) / cell) + 1;
    const Vec3 mid = d.lies + d.smear * 0.5;
    double first = std::numeric_limits<double>::infinity();
    for (int dx = -span; dx <= span; ++dx) {
      for (int dy = -span; dy <= span; ++dy) {
        for (int dz = -span; dz <= span; ++dz) {
          const auto it = grid.find(key(mid, dx, dy, dz));
          if (it == grid.end()) continue;
          for (int bi : it->second) {
            const Bead& b = plan->beads[static_cast<std::size_t>(bi)];
            // Lying there as it lands, or laid over it later.
            // Never is infinity: the warmup's times are negative, and -1 for
            // never threw away every take before frame 0 (the audit of
            // 2026-09-29).
            const double when =
                b.t0 > d.land ? b.t0
                              : (b.t1 > d.land ? d.land
                                               : std::numeric_limits<double>::infinity());
            if (!(when < first)) continue;
            // Nearest point of the streak's line to the bead.
            double u = len > 0.0 ? Dot(b.pos - d.lies, d.smear) / (len * len) : 0.0;
            u = std::clamp(u, 0.0, 1.0);
            const double gap = Length(b.pos - (d.lies + d.smear * u));
            if (gap < d.radius + std::max(b.radius, b.track)) first = when;
          }
        }
      }
    }
    d.taken = first;
  }
  NoThrowOfGoneBeads(plan);
}

}  // namespace drippy
