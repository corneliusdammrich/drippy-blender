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

#include "drippy_core.h"
#include "drippy_tiles.h"
#include "drippy_internal.h"
#include "drippy_pose.h"

#include "drippy_noise.h"
#include "drippy_settings.h"
#include "drippy_controls.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <memory>
#include <vector>

namespace drippy {

// A condensation droplet's size as a share of Mist size, kMistSmallest to
// kMistSmallest + kMistSpread, and how far apart two may stand and still touch:
// the numbers that must move together, one of them a bare literal in each
// place before (the audit of 2026-11-24, F92).
constexpr double kMistSmallest = 0.4;
constexpr double kMistSpread = 1.2;
constexpr double kMistTouch = 3.2;
static_assert(2.0 * (kMistSmallest + kMistSpread) == kMistTouch, "two of the largest droplets touch at kMistTouch");

namespace {

std::vector<ScratchBase*>& Registered() {
  static thread_local std::vector<ScratchBase*> all;
  return all;
}

}  // namespace

ScratchBase::ScratchBase() { Registered().push_back(this); }

ScratchBase::~ScratchBase() {
  std::vector<ScratchBase*>& all = Registered();
  all.erase(std::remove(all.begin(), all.end(), this), all.end());
}

void ReleaseThreadScratch() {
  for (ScratchBase* s : Registered()) s->Release();
}
namespace {

// A window of no length, for a ramp that has been switched off: long enough
// that nothing divides by zero, short enough that nothing can be seen.
constexpr double kInstant = 1e-9;
// Past this much steadying the steadied resistance is what decides whether a
// drop is parked. See Settings::holdSteady.
constexpr double kSteadyInCharge = 0.5;
// How many points across one step a drop picks water up at, at most.
constexpr int kPickupSamples = 16;
// Crossings in one step that cover no ground before the step is given up.
// Measured, no healthy case reaches three. See CrossedNowhere.
constexpr int kMostCrossingsInPlace = 8;
// What the count of crossings in place is set to once a drop stuck in a
// valley has been handed to the fold for the step. See StepMoving.
//
// A count and not a flag on purpose, and it does two things at once: it says
// the drop was handed over this step, and, standing past
// kMostCrossingsInPlace, it makes any further crossing in place give the
// step up at once; putting a drop back on its triangle sets the count to 0,
// which lifts both. A separate flag was weighed in the audit of 2026-09-24
// and would have changed the water.
constexpr int kHandedToValley = 1000;
// How small a bled-dry drop is kept rather than let go, as a share of the
// size at which a drop slides.
constexpr double kBledDry = 0.05;
// The water's own clock: steps of the plan per simulated second, whatever the
// host's frame rate. Every step freezes what a drop feels for its length, so
// a step that was a frame made the water a different shower at 24, 30 and 60
// frames a second: small drops on a wall meandered measurably less at 60.
// Thirty is what every measurement here was taken at, so a plan at 30 fps is
// the plan it always was, and at any other rate it is that same plan read at
// other moments.
constexpr double kStepsPerSecond = 30.0;

}  // namespace

double MassFromRadius(double radius) {
  return kWaterDensity * (4.0 / 3.0) * kPi * radius * radius * radius;
}

bool KeepsShedding(double radius, double mass, double one) {
  return radius > one && mass >= 1.5 * MassFromRadius(one);
}

Merged MergeWater(double massA, const Vec3& velA, double massB,
                  const Vec3& velB, const Vec3& n) {
  Merged out;
  out.mass = massA + massB;
  if (!(out.mass > 0.0)) return out;
  const Vec3 vel = (velA * massA + velB * massB) * (1.0 / out.mass);
  out.vel = AlongSurface(vel, n);
  return out;
}

// Water `mass` of share `share` from source `source` taken into drop `d`:
// the share by mass, and the source of the most source water.
template <class Drop>
void MixSource(Drop& d, double mass, double share, int source) {
  const double total = d.mass + mass;
  if (!(total > 0.0) || !(mass > 0.0)) return;
  if (mass * share > d.mass * d.share) d.sourceMost = source;
  double mixed = (d.mass * d.share + mass * share) / total;
  if (!(mixed > 0.0)) mixed = 0.0;
  if (mixed > 1.0) mixed = 1.0;
  d.share = mixed;
}

double RadiusFromMass(double mass) {
  if (mass <= 0.0) return 0.0;
  return Cbrt(3.0 * mass / (4.0 * kPi * kWaterDensity));
}

Vec3 TangentForce(const Mesh& m, int tri, const Vec3& gravity, double mass) {
  const Vec3 f = gravity * mass;
  const Vec3& n = m.normals[tri];
  return AlongSurface(f, n);
}

namespace {

// How much of the adhesion the pull out of the surface has already spent, in
// [0, 1]. Nothing on a wall, all of it on a drop about to let go.
double SpentHoldingOn(double normalForce, double radius, double gripCoeff,
                      double coupling) {
  if (normalForce <= 0.0 || coupling <= 0.0 || gripCoeff <= 0.0 ||
      radius <= 0.0) {
    return 0.0;
  }
  const double most = gripCoeff * kPi * radius * radius;
  const double spent = coupling * normalForce / most;
  return spent > 1.0 ? 1.0 : spent;
}

}  // namespace

bool IsHeldInPlace(double tangentForce, double normalForce, double radius,
                   double holdCoeff, double gripCoeff, double coupling) {
  const double spent =
      SpentHoldingOn(normalForce, radius, gripCoeff, coupling);
  const double left = std::sqrt(1.0 - spent * spent);
  return tangentForce <= holdCoeff * radius * left;
}

namespace {

// Is this edge of this triangle a fold, by the same measure the crossing uses?
//
// Symmetric on purpose. The crossing asks how much more the face a drop is
// about to enter points away from gravity than the one it is leaving, which
// depends on which way it is going. An edge either is a fold or is not, so
// here it is the size of that difference and not its sign.
bool IsFold(const Mesh& m, const Settings& s, int tri, int e) {
  if (tri < 0 || e < 0) return false;
  const int other = m.neighbours[static_cast<std::size_t>(tri)][e];
  if (other < 0) return false;
  const double g = Length(s.gravity);
  if (g <= 0.0) return false;
  const Vec3 down = s.gravity * (1.0 / g);
  const double a = Dot(m.normals[static_cast<std::size_t>(tri)], down);
  const double b = Dot(m.normals[static_cast<std::size_t>(other)], down);
  return TurnsAway(a, b, s) || TurnsAway(b, a, s);
}

// Whether gravity along a triangle pulls water standing on edge `e` of it
// back across the triangle, away from the edge. Water only ever stops at an
// edge it is pulled towards, so on a mesh that does not move this is never
// true of one; on a moving one the pose can turn that round.
bool PullsOffEdge(const Mesh& m, int tri, int e, const Vec3& gravity) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  const Vec3& n = m.normals[static_cast<std::size_t>(tri)];
  const Vec3 along = m.points[static_cast<std::size_t>(v[(e + 1) % 3])] -
                     m.points[static_cast<std::size_t>(v[e])];
  const Vec3 out = Cross(along, n);   // across the edge, out of the triangle
  const Vec3 pull = AlongSurface(gravity, n);
  return Dot(pull, out) < 0.0;
}

// The face a drop can step back onto from a corner, if any.
//
// This is what closes the cycle. On a face a drop already stops, takes its
// own trail back in and sets off again; at a fold it used to stop once and
// the only thing left to it was falling. Where the surface has turned back so
// that the fold test no longer holds, there is somewhere to go.
//
// The candidate has to be pulled down and not be an overhang from where the
// water is standing, or the drop would step onto the very underside the fold
// stopped it from following in the first place.
bool FaceOnFrom(const Mesh& m, const Settings& s, int at, int from,
                double radius, int* tri) {
  if (at < 0 || at + 1 >= static_cast<int>(m.pointAt.size())) return false;
  if (from < 0) return false;
  const double g = Length(s.gravity);
  if (g <= 0.0) return false;
  const Vec3 down = s.gravity * (1.0 / g);
  const double here = Dot(m.normals[static_cast<std::size_t>(from)], down);
  const double hold = s.holdCoeff * radius;
  double best = hold;
  int found = -1;
  for (int k = m.pointAt[static_cast<std::size_t>(at)];
       k < m.pointAt[static_cast<std::size_t>(at) + 1]; ++k) {
    const int t = m.pointTris[static_cast<std::size_t>(k)];
    if (t == from) continue;
    if (TurnsAway(here, Dot(m.normals[static_cast<std::size_t>(t)], down),
                  s)) {
      continue;                            // an overhang, so not a way on
    }
    const double pull =
        Length(TangentForce(m, t, s.gravity, MassFromRadius(radius)));
    if (pull > best) {
      best = pull;
      found = t;
    }
  }
  if (found < 0) return false;
  *tri = found;
  return true;
}

// The fold that carries on from a point, if any does.
//
// Every edge meeting the point which is itself a fold, and of those the one
// pointing most steeply downhill from it. If none points downhill the water
// has reached a low point of the fold and there is nowhere left for it to go,
// which is where drips collect and why a windowsill drips at one spot.
//
// The tie is broken on the lower point index and never on whichever triangle
// came first in the list: the same shape must not behave differently after a
// re-export.
bool FoldOnFrom(const Mesh& m, const Settings& s, int at, int* tri,
                int* local) {
  if (at < 0 || at + 1 >= static_cast<int>(m.pointAt.size())) return false;
  const double g = Length(s.gravity);
  if (g <= 0.0) return false;
  const Vec3 down = s.gravity * (1.0 / g);
  double steepest = 0.0;
  int bestFar = -1;
  for (int k = m.pointAt[static_cast<std::size_t>(at)];
       k < m.pointAt[static_cast<std::size_t>(at) + 1]; ++k) {
    const int t = m.pointTris[static_cast<std::size_t>(k)];
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(t)];
    for (int e = 0; e < 3; ++e) {
      const int a = v[e], b = v[(e + 1) % 3];
      if (a != at && b != at) continue;
      const int far = a == at ? b : a;
      if (!IsFold(m, s, t, e)) continue;
      Vec3 away = m.points[static_cast<std::size_t>(far)] -
                  m.points[static_cast<std::size_t>(at)];
      const double len = Length(away);
      if (len <= 1e-12) continue;
      const double drop = Dot(away * (1.0 / len), down);
      if (drop <= 0.0) continue;           // not downhill, so not a way on
      if (drop > steepest ||
          (drop == steepest && far < bestFar)) {
        steepest = drop;
        bestFar = far;
        *tri = t;
        *local = e;
      }
    }
  }
  return bestFar >= 0;
}

}  // namespace

double FoldLimit(const Settings& s) {
  return 1.0 - Cos(Radians(s.edgeAngle));
}

bool TurnsAway(double fromDown, double toDown, const Settings& s) {
  return toDown - fromDown > FoldLimit(s);
}

// A fold only where the triangles AND the water agree on one, so a speck of a
// scan lying at an angle is not an overhang to a drop bigger than it: the
// triangles asked first, since they cost nothing, then the surface under the
// water on both sides at `at` (`underHere` where it is known already, else
// asked here). A crossing, OverAFold and a landing wrote the pair out each
// (the audit of 2026-11-24, F35).
bool FoldBothAgree(const Mesh& m, const Settings& s, int tri, int next, const Vec3& down, const Vec3& at,
                   double radius, const Vec3* underHere) {
  if (!TurnsAway(Dot(m.normals[static_cast<std::size_t>(tri)], down), Dot(m.normals[static_cast<std::size_t>(next)], down), s))
    return false;
  const Vec3 here = underHere != nullptr ? *underHere : SurfaceUnder(m, tri, at, radius);
  return TurnsAway(Dot(here, down), Dot(SurfaceUnder(m, next, at, radius), down), s);
}

// The point of the edge `from` to `to` nearest `p`.
Vec3 NearestOnEdge(const Vec3& p, const Vec3& from, const Vec3& to) {
  const Vec3 along = to - from;
  const double len2 = Dot(along, along);
  double u = len2 > 0.0 ? Dot(p - from, along) / len2 : 0.0;
  u = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
  return from + along * u;
}

Vec3 FoldDirection(const Mesh& m, int tri, int local, const Vec3& gravity,
                   double* length) {
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  Vec3 along = m.points[static_cast<std::size_t>(v[(local + 1) % 3])] -
               m.points[static_cast<std::size_t>(v[local])];
  const double len = Length(along);
  *length = len;
  if (len <= 1e-12) return Vec3{};
  along = along * (1.0 / len);
  if (Dot(along, gravity) < 0.0) along = along * -1.0;
  return along;
}

// Which way the surface faces under a drop, where the drop is on a FOLD.
//
// On a fold neither of the two faces is the surface the water is on, and
// taking either is wrong in a way that shows twice over. A drop pinned on the
// front of a windowsill stands on a vertical face, and gravity pulls a drop
// off a vertical face with a force of exactly nothing, so it can never let go
// however big it gets: measured, drops of 7.5 mm still growing, against a
// size of 2.7 mm at which one should fall. And drawn against that same face,
// half its lens hangs over the edge with nothing under it.
//
// The bisector is what both faces agree on, and it is what the skin already
// uses for water running along a fold. On a square edge it puts the drop half
// way to hanging, which is what a drop on a square edge is.
FoldSeat SeatOnFold(const Mesh& m, int tri, int local, const Vec3& pos,
                    const Vec3& gravity, double reach) {
  FoldSeat out;
  if (tri < 0 || tri >= static_cast<int>(m.tris.size()) || local < 0 ||
      local > 2) {
    return out;
  }
  const double g = Length(gravity);
  const int other = m.neighbours[static_cast<std::size_t>(tri)][local];
  if (!(g > 0.0) || other < 0) return out;
  const Vec3& nt = m.normals[static_cast<std::size_t>(tri)];
  const Vec3& no = m.normals[static_cast<std::size_t>(other)];
  const double at = std::clamp(Dot(gravity, nt) / g, 0.0, 1.0);
  const double ao = std::clamp(Dot(gravity, no) / g, 0.0, 1.0);
  const int face = ao > at ? other : tri;
  const double most = std::max(at, ao);
  // A hundredth, the share of gravity the skin draws a pendant from.
  if (!(most > kHangsAsPendant)) return out;
  const double k = std::fabs(at - ao);
  const Vec3& nf = m.normals[static_cast<std::size_t>(face)];
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  const Vec3 a = m.points[static_cast<std::size_t>(v[local])];
  const Vec3 b = m.points[static_cast<std::size_t>(v[(local + 1) % 3])];
  if (!(Length(b - a) > 0.0)) return out;
  const Vec3 e = Normalized(b - a);
  Vec3 in = m.centres[static_cast<std::size_t>(face)] - a;
  in = AlongSurface(in - e * Dot(in, e), nf);
  if (!(Length(in) > 0.0)) return out;
  const Vec3 bis = FoldNormal(m, tri, local);
  Vec3 facing = bis * (1.0 - k) + nf * k;
  facing = Length(facing) > 0.0 ? Normalized(facing) : nf;
  out.seated = true;
  out.tri = face;
  out.pos = pos + Normalized(in) * (k * reach);
  out.facing = facing;
  return out;
}

Vec3 FoldNormal(const Mesh& m, int tri, int local) {
  const Vec3& n = m.normals[static_cast<std::size_t>(tri)];
  if (local < 0) return n;
  const int other = m.neighbours[static_cast<std::size_t>(tri)][local];
  if (other < 0) return n;
  const Vec3 both = n + m.normals[static_cast<std::size_t>(other)];
  const double len = Length(both);
  return len > 1e-12 ? both * (1.0 / len) : n;
}

double SlidingRadius(double holdCoeff, double gravity) {
  // Holding is holdCoeff * r, weight is (4/3) pi rho r^3 g. They cross where
  // r = sqrt(3 * holdCoeff / (4 pi rho g)).
  if (gravity <= 0.0 || holdCoeff <= 0.0) return 0.0;
  return std::sqrt(3.0 * holdCoeff / (4.0 * kPi * kWaterDensity * gravity));
}

double UpnessAt(const Mesh& m, int tri, int edgeLocal, const Vec3& gravity) {
  const double g = Length(gravity);
  if (g <= 0.0) return 0.0;
  // A drop pinned on a fold stands on neither face, so neither face's normal
  // is the surface it is on. See FoldNormal, and the letting-go test, which
  // asks the same question the same way.
  Vec3 n{};
  if (edgeLocal >= 0) {
    n = FoldNormal(m, tri, edgeLocal);
  } else if (tri >= 0 && tri < static_cast<int>(m.normals.size())) {
    n = m.normals[static_cast<std::size_t>(tri)];
  }
  return UpnessFacing(n, gravity);
}

// Which way the surface faces under a drop, as far as the plan is concerned.
//
// Not the one triangle the drop names, which on a scan is a speck a quarter
// of a millimetre across and can lie at any angle to the surface round it.
// Reported on the skull: a drop stood on such a speck lying flat in a steep
// wall, read it as level ground, sat for 20 seconds and grew to 7 mm. The
// surface under the whole drop, but only across triangles smaller than it:
// see FootprintNormal and `keepFolds`. On a mesh whose faces are bigger than
// the water this is the triangle's own normal to the bit.
Vec3 SurfaceUnder(const Mesh& m, int tri, const Vec3& at, double radius) {
  return FootprintNormal(m, tri, at, radius, true);
}

// Gravity along the surface `under` a drop, carried in its own triangle.
//
// The path is worked out in the triangle's plane, so the pull has to lie in
// it, but how hard and roughly which way it pulls is what the surface under
// the whole drop says. Laid into the plane and given back its strength: on a
// speck lying flat in a wall the wall still pulls with the whole of its
// slope, and the drop is carried off the speck by it.
Vec3 PullAlong(const Mesh& m, int tri, const Vec3& under, const Vec3& gravity,
               double mass) {
  const Vec3& n = m.normals[static_cast<std::size_t>(tri)];
  if (under.x == n.x && under.y == n.y && under.z == n.z) {
    return TangentForce(m, tri, gravity, mass);
  }
  const Vec3 f = gravity * mass;
  const Vec3 felt = AlongSurface(f, under);
  const Vec3 carried = AlongSurface(felt, n);
  const double len = Length(carried);
  const double feltLen = Length(felt);
  // How much of the felt pull the triangle's plane can carry at all. Where
  // it can carry little, the triangle's own pull takes over, so the answer
  // goes smoothly to what the triangle alone says. Laid in at full strength
  // however little of it fitted, a speck square to the surface got nothing
  // and one turned a tenth of a degree the whole of the wall's pull.
  const double share = feltLen > 0.0 ? len / feltLen : 0.0;
  const double w = Smoothstep01(share / 0.1);
  if (w >= 1.0) return carried * (feltLen / len);
  const Vec3 own = TangentForce(m, tri, gravity, mass);
  if (w <= 0.0) return own;
  return carried * (feltLen / len * w) + own * (1.0 - w);
}

// UpnessAt for a normal already in hand.
double UpnessFacing(const Vec3& n, const Vec3& gravity) {
  const double g = Length(gravity);
  if (g <= 0.0) return 0.0;
  const double up = -Dot(gravity, n) / g;
  if (up < 0.0) return 0.0;
  return up > 1.0 ? 1.0 : up;
}

double RainedOnPatch(double radius, double dt, double patch,
                     const Settings& s) {
  // Its own footprint already covers more than its patch, so the patch is
  // what it is collecting and it cannot collect it twice. This branch is the
  // whole of the old law, and on a wall `patch` is zero, so a wall never
  // leaves it.
  if (patch <= kPi * radius * radius) return radius + s.rain * dt;
  // The catchment is fixed, so the VOLUME grows at a constant rate and the
  // radius is the cube root of a straight line. The rainfall the old law
  // carries is 4 * rain: a drop catches it over pi r^2 and holds (4/3) pi
  // r^3, and the two cancel to a constant rate of radius. So dV/dt is
  // 4 * rain * patch, and r^3 gains 3 * rain * patch * dt / pi.
  const double r3 = radius * radius * radius +
                    3.0 * s.rain * patch * dt / kPi;
  return Cbrt(r3);
}

double DetachRadius(double edgeGrip, double gravity) {
  // m g > grip pi r^2 with m = (4/3) pi rho r^3 reduces to a radius.
  if (gravity <= 0.0) return 0.0;
  return 3.0 * edgeGrip / (4.0 * kWaterDensity * gravity);
}

Motion MotionOnTri(const Vec3& force, double mass, double drag) {
  Motion mo;
  if (drag <= 0.0 || mass <= 0.0) return mo;
  mo.vT = force * (1.0 / drag);
  mo.tau = mass / drag;
  return mo;
}

// A drop falling free: gravity against the drag of the air. The time
// constant is what a raindrop of a few millimetres takes to reach its
// terminal speed, about half a second, which puts that speed at 4.4 m/s: in
// the range measured for drops of one to two millimetres. It is the same
// for every size on purpose, because the fall fades out within 0.7 s and the
// point is that it starts slow and gathers speed, not the exact speed it
// would reach a metre further down.
Motion FallThroughAir(const Settings& s) {
  const double tau = 0.45;
  Motion mo;
  mo.tau = tau;
  mo.vT = s.gravity * tau;
  return mo;
}

namespace {

// Moves a drop that has come off its own triangle back onto the surface: the
// closest point of the triangles around it, found by walking the neighbours
// outwards. Returns whether it moved.
//
// A drop running on a surface stands inside the triangle it names. One that
// does not can never be seen to leave it: the walk asks when it goes from
// inside to outside, the answer is now, the crossing covers no ground, and
// after nine of those the step is given up. On the skull a drop sat like that
// for the whole shot, emitting nothing, and was drawn flying off in a straight
// line along the last stretch it had.
bool BackOntoMesh(const Mesh& m, int* tri, Vec3* pos) {
  const int start = *tri;
  if (start < 0 || start >= static_cast<int>(m.tris.size())) return false;
  static thread_local Scratch<std::vector<int>> seen, queue;
  seen.clear();
  queue.clear();
  queue.push_back(start);
  seen.push_back(start);
  double best = 1e30;
  int bestTri = start;
  Vec3 bestAt = *pos;
  for (std::size_t q = 0; q < queue.size() && q < 128; ++q) {
    const int t = queue[q];
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(t)];
    const Vec3 at = ClosestOnTri(*pos, m.points[static_cast<std::size_t>(v[0])],
                                 m.points[static_cast<std::size_t>(v[1])],
                                 m.points[static_cast<std::size_t>(v[2])]);
    const double d = Length(at - *pos);
    if (d < best) {
      best = d;
      bestTri = t;
      bestAt = at;
    }
    for (int e = 0; e < 3; ++e) {
      const int n = m.neighbours[static_cast<std::size_t>(t)][e];
      if (n < 0) continue;
      if (std::find(seen.begin(), seen.end(), n) != seen.end()) continue;
      seen.push_back(n);
      queue.push_back(n);
    }
  }
  const bool moved = bestTri != *tri || Length(bestAt - *pos) > 1e-9;
  *tri = bestTri;
  *pos = bestAt;
  return moved;
}

}  // namespace

Vec3 VelAt(const Vec3& v0, const Motion& mo, double dt) {
  if (mo.tau <= 0.0) return v0;
  const double decay = Exp(-dt / mo.tau);
  return mo.vT + (v0 - mo.vT) * decay;
}

Vec3 PosAt(const Vec3& p0, const Vec3& v0, const Motion& mo, double dt) {
  if (mo.tau <= 0.0) return p0 + v0 * dt;
  const double decay = Exp(-dt / mo.tau);
  return p0 + mo.vT * dt + (v0 - mo.vT) * (mo.tau * (1.0 - decay));
}

namespace {

// When the trajectory first gets `dist` away from `from`, or tMax if never.
// Bisected rather than stepped, so the answer is a property of the path and
// not of how finely time happens to be chopped.
double TimeToReach(const Vec3& p0, const Vec3& v0, const Motion& mo,
                   const Vec3& from, double dist, double tMax) {
  if (tMax <= 0.0) return tMax;
  // Nothing left to travel is there already. It used to read as never, and a
  // drop freed exactly on the far corner of a fold ran past it along the
  // line of the edge for the whole step, off the mesh.
  if (dist <= 0.0) return 0.0;
  if (Length(PosAt(p0, v0, mo, tMax) - from) < dist) return tMax;
  double lo = 0.0;
  double hi = tMax;
  for (int i = 0; i < 40; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (Length(PosAt(p0, v0, mo, mid) - from) < dist) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return lo;
}

}  // namespace

double FindExitTime(const Mesh& m, int tri, const Vec3& p0, const Vec3& v0,
                    const Motion& mo, double tMax) {
  if (tMax <= 0.0) return 0.0;

  // Probe step sized so the drop cannot skip across the triangle unseen.
  const double reach = std::sqrt(2.0 * m.areas[tri]);
  const double speed = std::max(Length(v0), Length(mo.vT));
  double probe = tMax;
  if (speed > 0.0) probe = std::min(tMax, 0.25 * reach / speed);
  if (probe <= 0.0) probe = tMax;

  double inside = 0.0;
  double outside = -1.0;
  for (double t = probe; t <= tMax; t += probe) {
    if (InsideTri(m, tri, PosAt(p0, v0, mo, t), 0.0)) {
      inside = t;
    } else {
      outside = t;
      break;
    }
  }
  if (outside < 0.0) {
    if (InsideTri(m, tri, PosAt(p0, v0, mo, tMax), 0.0)) return tMax;
    outside = tMax;
  }

  for (int i = 0; i < 40; ++i) {
    const double mid = 0.5 * (inside + outside);
    if (InsideTri(m, tri, PosAt(p0, v0, mo, mid), 0.0)) {
      inside = mid;
    } else {
      outside = mid;
    }
  }
  return inside;
}

int ExitEdge(const Mesh& m, int tri, const Vec3& p) {
  const std::array<int, 3>& v = m.tris[tri];
  const Vec3& n = m.normals[tri];
  int worst = -1;
  double worstValue = 0.0;
  for (int e = 0; e < 3; ++e) {
    const Vec3& a = m.points[v[e]];
    const Vec3& b = m.points[v[(e + 1) % 3]];
    const double side = Dot(Cross(b - a, p - a), n);
    if (side < worstValue) {
      worstValue = side;
      worst = e;
    }
  }
  return worst;
}

Vec3 TransferVelocity(const Mesh& m, int fromTri, int toTri, int edge,
                      const Vec3& vel) {
  const std::array<int, 3>& v = m.tris[fromTri];
  const Vec3 axis = Normalized(m.points[v[(edge + 1) % 3]] - m.points[v[edge]]);
  const Vec3 perpFrom = Cross(m.normals[fromTri], axis);
  const Vec3 perpTo = Cross(m.normals[toTri], axis);
  return axis * Dot(vel, axis) + perpTo * Dot(vel, perpFrom);
}

namespace {

// The biggest body of water holds together, against a drop that drips
// (DetachRadius): past two drops' water, so two that run together stay one,
// and a little under the biggest raindrop that holds together falling. At
// twice, bodies of 5 mm lay in the corners of the user's paddle wheel, fed
// by the drops running in, and read as blobs (2026-09-28).
constexpr double kBiggestBody = 1.5;

// A raindrop is born no bigger than a body may be while Break up holds
// bodies to that: from Drop size 25 upward they landed over it, shed at once
// into pieces that ran out of spare slots, and a wall at Drop size 40 planned
// 931 thousand stretches against 45 at 15 (the audit of 2026-09-29).
// The cap is the world's gravity's: on a moving object s may carry the
// gravity a drop felt, the skin's swing in it, and a slot's next raindrop
// was capped by its predecessor's swing (the audit of 2026-11-24, F16).
double DrawRadius(const Settings& s, const Vec3& world, Rng& rng) {
  const double jitter = (rng.Uniform() * 2.0 - 1.0) * s.radiusSpread;
  double r = s.radiusMean * (1.0 + jitter);
  if (s.breakUp > 0.0) {
    const double most =
        kBiggestBody * DetachRadius(s.edgeGrip, Length(world));
    if (most > 0.0 && r > most) r = most;
  }
  return r > 1e-6 ? r : 1e-6;
}

// Everything one drop needs to be advanced independently of the others.
struct StepContext;
enum class SegmentKind { Resting, Moving };

// Everything a moving stretch's trajectory is worked out from, held still for
// the life of that stretch: the rule that has bitten six times (cpp/CLAUDE.md).
// Filled once where a moving stretch opens (OpenStretch, and `overflow` where
// the drop sets off pouring), and compared in one place where it may end
// (Drifted). Each used to be a member of its own on DropState, sampled in two
// functions and each with its own close test (the audit of 2026-11-24, F31),
// so a new force on a running drop needs a field here, filled in OpenStretch
// and asked in Drifted or ended by distance in StepMoving.
//
// What the drop FEELS, the pull of gravity or of a moving skin, is the one
// input held outside: it ends a resting stretch too, so it is DropState::felt,
// compared in FeelThisStep.
struct StretchInputs {
  // The size the open segment's trajectory was worked out from. The
  // simulation keeps using it for as long as that segment is open, so what
  // is read back is exactly what was simulated.
  double radius = 0.0;
  // The surface character where this segment began, held for its life like
  // everything else the trajectory was worked out from.
  double hold = 0.0;
  Vec3 side;
  // Which way the surface under the drop faced where this segment began. It
  // depends on where the drop stands and how big it is, and both move while
  // the segment runs.
  Vec3 under;
  // Where this segment opened. The character was sampled there, so the
  // segment must not outrun the feature it was sampled from, and counting
  // distance rather than capping each stretch is what keeps that independent
  // of how finely time is chopped.
  Vec3 start;
  // How far this segment may run before a speck could come into reach or
  // stop being where it was, or -1 for no limit from specks. Worked out where
  // the segment opened, for the same reason as everything above.
  double speckRun = -1.0;
  // Likewise the heading the resistance opposes. Held for the life of the
  // segment: a drop just starting off has no heading yet, and letting it
  // appear part way through would change the force inside a segment the
  // readout assumes is uniform.
  Vec3 heading;
  // Pouring off ground that cannot hold it: the pull that makes, held for
  // the life of a stretch like everything else (DropState::overflowing).
  Vec3 overflow;

  // Whether the drop, `radiusNow` across and leaving the step at `vEnd`, has
  // drifted so far from what this stretch was worked out from that its
  // trajectory no longer describes it: its size, or its heading.
  bool Drifted(const Settings& s, double radiusNow, const Vec3& vEnd) const {
    const bool sizeDrifted =
        radius > 0.0 && std::fabs(radiusNow - radius) >
                            s.trailMotionTolerance * radius;
    const Vec3 now = Normalized(vEnd);
    const double turnLimit =
        Cos(Radians(s.headingTolerance));
    const bool turned =
        Length(now) > 0.0 && Dot(now, heading) < turnLimit;
    return sizeDrifted || turned;
  }
};

struct DropState {
  int tri = -1;
  Vec3 pos;
  Vec3 vel;
  double radius = 0.0;
  double mass = 0.0;
  double local = 0.0;        // simulated seconds this drop has consumed
  bool justReplaced = false;
  // This slot is shedding water it cannot hold as one body now
  // (Settings::breakUp).
  bool shedding = false;
  int shedCount = 0;
  // The slot of the body this drop was shed from, or -1: counted when it
  // merges back while it is still growing in (Plan::BreakUpTally).
  int shedFrom = -1;
  // How much of the rain reaches where it lies, asked where it stands and
  // kept until it moves (SkyOver): still water under shelter grows from
  // only what reaches it.
  double sky = 1.0;
  int skyTri = -1;
  int skySample = -1;
  Vec3 skyPos;
  // The slot holds no water: its drop went while it rained too little to
  // land another. It is recorded as a stretch of radius 0 until it lands.
  bool waiting = false;
  double rainRank = 0.0;   // RainRank of this slot
  // Which flow source this slot is one of, or -1 for the rain's and the
  // spare ones (docs/superpowers/specs/2026-09-30-flow-sources-design.md). A property of the slot, not of the
  // drop in it: Respawn leaves it.
  int source = -1;
  // A source's drop still growing where it came out, fed by the source and
  // not the rain, until it first moves from `feedAt`.
  bool feeding = false;
  Vec3 feedAt;
  // While Drop size holds it: the most it may grow at the source, just under
  // what one body may hold, or 0 (AdvanceDrop sets it each step).
  double feedCap = 0.0;
  // How much of this drop's water came out of a flow source, 0 for rain to
  // 1, and which source gave most of it (Segment::share).
  double share = 0.0;
  int sourceMost = -1;
  // Index of the segment currently being extended, or -1. A step boundary is
  // an artefact of contact checking, not of the physics: the closed form is
  // exact over the whole triangle, so a drop that neither crossed an edge nor
  // changed extends its segment instead of starting a new one. Without this a
  // drop emits a segment per step and the plan bloats by a factor of thirty.
  int openResting = -1;
  int openMoving = -1;

  // A cosmetic FACTOR on the drawn size, travelling from one value to another
  // over a window of simulated time. A factor rather than an absolute size so
  // it composes with the trail, which shrinks the real radius by distance
  // travelled while this ramps by time. Negative means none is running.
  double fadeFrom = -1.0;
  bool fadeSwap = true;
  double fadeTo = 1.0;
  double fadeT0 = 0.0;
  double fadeT1 = 0.0;

  // While being absorbed a drop has no physics of its own. It glides on a
  // fixed straight line until `dyingUntil`, then is replaced.
  double dyingUntil = -1.0;
  bool fadingOut = false;
  // Caught on an overhang: it has stopped travelling and is collecting.
  bool hanging = false;
  // Running along a fold. The fold is edge `edgeLocal` of triangle `tri`, so
  // everything that asks what surface is under the drop still has an answer
  // and only the direction it may travel is different.
  bool onEdge = false;
  int edgeLocal = -1;
  // Let go and falling free, off the surface entirely.
  bool falling = false;
  // It is falling because it let go of hanging, not off an edge. See
  // Segment::letGo.
  bool letGo = false;
  // Falling, and still able to come down on the object: not yet below it,
  // and not fading. Where it let go of, whose own surface it cannot land on.
  bool mayLand = false;
  int fallTri = -1;
  Vec3 fallFrom;

  // Trail bookkeeping: how far since the last bead, and the mass shed since
  // then that has not been put into one yet.
  double sinceBead = 0.0;
  double owedMass = 0.0;
  // How fast it has been running lately, in metres per displayed second,
  // smoothed over kThreadSpeedWindow, and when that was last brought up to
  // date; below 0 when nothing has been measured yet. What a thread's life
  // goes by: one stretch alone swings with every turn of a meandering path.
  double speedLately = -1.0;
  double speedLatelyAt = 0.0;
  Vec3 stepFrom;       // where this contact step found it
  // Set when a drop was replaced during the step, so it is somewhere else
  // entirely rather than having travelled there. Judging the stretch between
  // the two as a path swept the whole wall and merged everything it crossed:
  // measured, 902 merges became 12417.
  bool jumped = false;
  int lastBead = -1;   // so a trail knows what it is a continuation of
  // The far end of the trail, and how far the drawing back has got into the
  // gap beyond it. Kept on the drop rather than walked for, because a trail
  // is linked backwards and its far end is the one thing that cannot be
  // found from the front without walking the whole of it every step.
  int tailBead = -1;
  double drawnBack = 0.0;
  // When the drop last came to rest. A thread does not start receding the
  // instant a drop pauses: a stop that lasts less than a frame is not a stop
  // at all, it is a moment between two steps, and letting it eat the trail
  // made a short thread go out and come back as the drop laid the next bead.
  // Measured, that alone was 25 times the blink rate.
  double stillFrom = -1.0;
  bool wasDrawing = false;
  std::uint64_t beadNo = 0;  // this drop's own count, for the trail jitter
  // How many drops this slot has held before this one. A drop's dice are
  // its slot, this and its bead number: without it every drop in a slot
  // laid its trail at the same run of spacings.
  std::uint64_t generation = 0;
  // What the open moving stretch was worked out from (StretchInputs).
  StretchInputs motion;
  // The last answer SurfaceUnder gave for this drop and what it was asked. A
  // drop sitting still asks the same question every step, only a little
  // bigger each time, and on a skull that was a third of the whole pass.
  int underTri = -1;
  Vec3 underPos;
  double underRadius = 0.0;
  Vec3 underValue;
  // Pouring off ground that cannot hold it: where to and how steeply, and
  // the pull that makes (StretchInputs::overflow), held for the life of a
  // stretch like everything else.
  // The place is kept from the moment it set off, and not asked again as it
  // goes: on a ridge between two falls the answer flips from one triangle to
  // the next, and a drop asking at every crossing was sent back and forth a
  // tenth of a millimetre every frame. See Settings::overflow.
  bool overflowing = false;
  // The ground this body collects the rain of as it lies, beyond its own:
  // its share of what drains to the low point under it, worked out at the
  // start of each step. See Settings::poolFill.
  double fillPatch = 0.0;
  int fillSink = -1;
  // The body this drop was shed from, which it does not run straight back
  // into until `shunUntil`.
  int shun = -1;
  double shunUntil = -1.0;
  int pourTo = -1;
  double pourGrade = 0.0;
  // The last answer the ground gave a resting drop and what it was asked,
  // for the same reason as `underValue`.
  int spillTri = -1;
  Vec3 spillPos;
  double spillRadius = 0.0;
  Spill spillValue;

  // What gravity this drop felt this step, on a moving mesh: the pose's
  // down and the skin's acceleration, turned into its own planned triangle.
  // A stretch is worked out from one force, so one that changes ends it
  // (FeelThisStep); the rest of what a moving one is worked out from is
  // `motion`.
  Vec3 felt;
  // Whether it felt a level top tilted towards its edge last step
  // (Settings::levelRunoff), so the step it stops feeling that ends the
  // stretch too.
  bool pushed = false;

  Rng rng{1};

  // The drawn radius at a moment inside this drop's life: the real size,
  // scaled by whatever cosmetic ramp is running.
  double DrawnRadius(double atLocal) const { return radius * Fade(atLocal); }

  double Fade(double atLocal) const {
    if (fadeFrom < 0.0 || fadeT1 <= fadeT0) return 1.0;
    if (atLocal <= fadeT0) return fadeFrom;
    if (atLocal >= fadeT1) return fadeTo;
    const double u = (atLocal - fadeT0) / (fadeT1 - fadeT0);
    // A drop being SWAPPED for a fresh one elsewhere is cubed, and that shape
    // is what matters rather than a nicety. The swap lasts a couple of frames,
    // so on a straight ramp the last frame before the swap still shows the old
    // drop at a quarter of its size while its replacement is already visible
    // somewhere else. Two visible dots in two places read as one dot that slid
    // across the wall, which is what was reported. Cubed, both ends of the
    // swap are under one per cent.
    //
    // A drop changing size because it MERGED keeps the straight ramp, and the
    // two must not share a curve. Cubing a merge puts the whole change at one
    // end of the window, which is the jump the blend exists to remove:
    // measured, it left a blended merge only 13 per cent gentler than an
    // instant one where the straight ramp makes it 42 per cent gentler.
    if (!fadeSwap) return fadeFrom + (fadeTo - fadeFrom) * u;
    const double w = fadeTo > fadeFrom
                         ? u * u * u
                         : 1.0 - (1.0 - u) * (1.0 - u) * (1.0 - u);
    return fadeFrom + (fadeTo - fadeFrom) * w;
  }

  // Opens a segment where the drop stands now, of the kind given, filling in
  // what every segment carries and recording it as the open one of its kind.
  // The five places that used to build one by hand each filled in a
  // different subset.
  Segment& OpenSegment(const StepContext& c, int drop, SegmentKind kind);
  // Ends segment `index` at `atLocal`, with the drawn size there.
  void EndSegment(const StepContext& c, int index, double atLocal,
                  bool volumeRamp = false);
  // No segment is open: the next stretch of either kind starts a new one.
  // Every end of a stretch goes through these three, so that where a stretch
  // ends can be found by name. Written by hand at thirty places, they had
  // spread back into the contact pass and the plan's step loop after the
  // audit of 2026-09-18 had gathered them here (the audit of 2026-09-21).
  void CloseSegments() {
    CloseResting();
    CloseMoving();
  }
  // Only the still stretch: the next moment of rest starts a new one.
  void CloseResting() { openResting = -1; }
  // Only the moving stretch: the next moment of travel starts a new one.
  void CloseMoving() { openMoving = -1; }

  // True while this drop is being swapped, which is the only ramp that is not
  // a straight line and so the only one the readout has to curve.
  bool Swapping() const { return fadeFrom >= 0.0 && fadeSwap; }

  // True while this drop grows in from no size at all (shed), as against
  // easing from one size to another.
  bool GrowingIn(double atLocal) const {
    return fadeFrom == 0.0 && fadeTo > 0.0 && atLocal < fadeT1;
  }

  void SetFade(double from, double to, double t0, double t1,
               bool swap = true) {
    fadeSwap = swap;
    fadeFrom = from;
    fadeTo = to;
    fadeT0 = t0;
    fadeT1 = t1;
  }
};

// The combinations of flags a drop is ALLOWED to be in, written down so that
// the space can be looked at all.
//
// A drop's state is a set of independent booleans on DropState (fifteen,
// counted on 2026-11-25; this asks five of them and `edgeLocal`). Of all
// their combinations only a few are legal, and which ones was written down
// nowhere: a space that is not written down cannot be checked for holes,
// which is the structural reason the holes here have all been found by eye.
// Three of the four found in September 2026 were one shape each, a state a
// drop can be in that one rule never asked about.
//
// It is an assertion and not a guard. Release is untouched to the
// instruction, and a combination that fires is the finding: either it is
// legal and belongs on this list, or it is a hole. Loosening the list to
// silence it without deciding which would give the list away entirely.
[[maybe_unused]] bool LegalState(const DropState& d) {
  // No water in the slot at all, so it is doing nothing else.
  if (d.waiting) {
    return !d.falling && !d.hanging && !d.onEdge && !d.fadingOut &&
           d.edgeLocal < 0;
  }
  // Off the surface. `tri` no longer means anything and no fold can hold it.
  if (d.falling) return !d.hanging && !d.onEdge;
  // Standing on a fold and collecting, against running ALONG one: the two are
  // told apart by which of these is set and never both, and either way the
  // drop names the edge it is on.
  if (d.hanging) return !d.onEdge && d.edgeLocal >= 0;
  if (d.onEdge) return d.edgeLocal >= 0;
  // On a face: it names no edge.
  return d.edgeLocal < 0;
}

// Did that crossing move the drop anywhere?
//
// A crossing is supposed to be the drop LEAVING a triangle, having travelled
// across it. When it travels nothing, it was already standing exactly on the
// edge, and stepping over puts it exactly on the edge again: the same point,
// the same instant, a different triangle. Nothing has changed, so the next
// step over happens on the same terms, and the walk goes round for ever
// emitting a segment each time.
//
// Measured on a 457k triangle skull: one drop crossed back and forth between
// triangles 208041 and 208042 one and a half million times inside a single
// frame, every segment of zero length and zero duration, at one fixed point.
// The plan for 250 drops over 200 frames came to 216 million segments and six
// minutes, against 14 thousand segments and 139 ms for the same drops on the
// platonic object.
//
// It is a fine mesh that brings it out rather than a strange one. A drop only
// ever lands exactly on an edge when the edges are dense enough to land on,
// and half a million triangles over a skull puts one every third of a
// millimetre.
//
// Why it happens is NOT claimed here. A story about the two faces pushing
// against each other was written first and the measurement refused it: asked
// which way the face across pulls, the answer was away and not back, so the
// drop is not being shoved from side to side. What is measured is that the
// crossing moves it nowhere, and that is the whole of what this tests.
bool CrossedNowhere(const DropState& d, const Vec3& at) {
  // A thousandth of its own width, so the bar travels with the water rather
  // than with the object.
  return Length(at - d.pos) <= d.radius * 1e-3;
}

// A bead's own dice, in [0, 1). Taken from the drop that laid it, which of
// that slot's drops it was, and its number in that drop's trail, rather than
// from a running stream, so it is the same number however the plan was
// reached and whatever else has drawn dice meanwhile.
double Jitter(std::uint64_t seed, int drop, std::uint64_t generation,
              std::uint64_t beadNo, int which) {
  Rng r(MixSeed(MixSeed(seed + 0x51ED2701ull + static_cast<std::uint64_t>(which),
                        static_cast<std::uint64_t>(drop)),
                MixSeed(generation, beadNo)));
  return r.Uniform();
}

// Records a segment's end size, but only when it is actually going somewhere.
// A constant size is the normal case and must stay marked as one.
void SetEndRadius(Segment* seg, double endRadius, bool fadeRamp = false,
                  bool volumeRamp = false) {
  seg->radius1 = endRadius != seg->radius ? endRadius : -1.0;
  seg->cubeRamp = seg->radius1 >= 0.0 && fadeRamp;
  seg->volumeRamp = seg->radius1 >= 0.0 && volumeRamp && !seg->cubeRamp;
}

// A segment plus the drop it belongs to, since a stepped loop cannot append
// one drop's segments contiguously.
struct TaggedSegment {
  int drop = 0;
  Segment seg;
  // Plan::shareOf and shareSource of this stretch.
  float share = 0.0f;
  int source = -1;
};

// How many copies of the field are stacked, and how much smaller each one is
// than the last. Three is enough to read as a mix rather than as a pattern,
// and 2.17 rather than 2 so the copies never line up and repeat.
const int kCharacterOctaves = 3;
// How far Patchy wetting moves the film either way at its top, as a share
// of the film.
const double kFilmSwing = 0.5;
// How long a drop's speed is smoothed over before a thread's life is read
// from it, in simulated seconds. Not the skin's window for the head's speed,
// which became half a second in 223cbe8 when the heads pulsed: the two were
// set alike once and are measured apart now.
const double kThreadSpeedWindow = 0.1;
const double kCharacterStep = 2.17;

}  // namespace

// The surface character at one place, in roughly [-1, 1]. One field for the
// whole engine: it decides how hard a spot holds, its slope decides which
// way a drop is nudged, and with Patchy wetting on it decides how much water
// a passing drop leaves. All come from here so they cannot disagree.
double Character(const Settings& s, const Vec3& pos) {
  const std::uint64_t seed = MixSeed(s.seed, 0xD12D12ull);
  const double inv = 1.0 / s.surfaceScale;
  double sum = Noise3(pos * inv, seed);
  if (s.surfaceDetail <= 0.0) return sum;

  // How busy this part of the wall is, taken from a feature far larger than
  // the ones being mixed, so it changes slowly enough to read as a region
  // rather than as more noise.
  double busy = 1.0;
  if (s.surfacePatchy > 0.0) {
    const double where =
        Noise3(pos * (inv * 0.13), MixSeed(seed, 0xB0551ull));
    busy = 1.0 + s.surfacePatchy * where;
    if (busy < 0.0) busy = 0.0;
  }

  double gain = s.surfaceDetail * 0.5 * busy;
  if (gain > 0.9) gain = 0.9;
  double amp = 1.0;
  double norm = 1.0;
  double freq = 1.0;
  for (int o = 1; o < kCharacterOctaves; ++o) {
    freq *= kCharacterStep;
    amp *= gain;
    sum += amp * Noise3(pos * (inv * freq), MixSeed(seed, 17ull * o));
    norm += amp;
  }
  return sum / norm;
}

namespace {

// The distance a segment may run before the character it was sampled from is
// no longer the character it is standing in. It has to follow the SMALLEST
// feature that still carries real weight, not the biggest one: a stretch that
// outruns the detail replays a wiggle that is no longer there.
double FeatureRun(const Settings& s) {
  double freq = 1.0;
  if (s.surfaceDetail > 0.0) {
    // The strongest the fine octaves can get anywhere on the wall.
    double gain = s.surfaceDetail * 0.5 * (1.0 + s.surfacePatchy);
    if (gain > 0.9) gain = 0.9;
    double amp = 1.0;
    for (int o = 1; o < kCharacterOctaves; ++o) {
      amp *= gain;
      // Below a fifth of the base it is texture, not movement, and chasing it
      // would cost segments for something nobody can see.
      if (amp < 0.2) break;
      freq *= kCharacterStep;
    }
  }
  return s.surfaceScale * 0.25 / freq;
}

// The speck nearest a point, if one reaches it.
//
// One speck in every cell of a grid `speckSpacing` across, at a place in the
// cell drawn from the cell's own seed, so a speck is a fixed spot on the
// surface and the same one however the drops arrive at it. The grid is in
// space rather than on the mesh, so it needs nothing from the mesh and a
// re-export cannot move it.
struct Speck {
  bool near = false;
  Vec3 at;
  double dist = 0.0;     // from the point to the speck
  double weight = 0.0;   // 1 on the speck, 0 at the edge of its reach
  bool left = false;     // which way a drop dead on top of it goes
};

Speck NearestSpeck(const Settings& s, const Vec3& pos, double reach) {
  Speck out;
  if (s.speckSpacing <= 0.0 || reach <= 0.0) return out;
  const double inv = 1.0 / s.speckSpacing;
  const long long cx = ToInt64(std::floor(pos.x * inv));
  const long long cy = ToInt64(std::floor(pos.y * inv));
  const long long cz = ToInt64(std::floor(pos.z * inv));
  double best = 1e30;
  for (long long dz = -1; dz <= 1; ++dz) {
    for (long long dy = -1; dy <= 1; ++dy) {
      for (long long dx = -1; dx <= 1; ++dx) {
        std::uint64_t h = MixSeed(s.seed, 0x5BEC5ull);
        h = MixSeed(h, static_cast<std::uint64_t>(cx + dx));
        h = MixSeed(h, static_cast<std::uint64_t>(cy + dy));
        h = MixSeed(h, static_cast<std::uint64_t>(cz + dz));
        Rng rng(h);
        const Vec3 at{(static_cast<double>(cx + dx) + rng.Uniform()) *
                          s.speckSpacing,
                      (static_cast<double>(cy + dy) + rng.Uniform()) *
                          s.speckSpacing,
                      (static_cast<double>(cz + dz) + rng.Uniform()) *
                          s.speckSpacing};
        const double d = Length(at - pos);
        if (d < best) {
          best = d;
          out.at = at;
          out.left = rng.Uniform() < 0.5;
        }
      }
    }
  }
  out.dist = best;
  out.near = best < reach;
  if (out.near) {
    out.weight = Smoothstep01(1.0 - best / reach);
  }
  return out;
}

// How far the drop reaches for a speck: the speck's own size and the front
// half of the drop.
double SpeckReach(const Settings& s, double radius) {
  return s.speckSize + 0.5 * radius;
}

// How hard a speck shoves a drop of this size, as a multiple of gravity along
// the surface. A speck catches the edge of a drop, which grows with its width,
// while gravity grows with its volume, so a big drop ploughs through what
// turns a small one aside. Taken as the same for every size, the drops merged
// up to three millimetres on a busy wall were inside the reach of one speck or
// another all the time and every streak came out as a worm.
double SpeckShove(const Settings& s, double radius) {
  if (radius <= 0.0 || s.radiusMean <= 0.0) return s.speckStrength;
  const double share = s.radiusMean / radius;
  return s.speckStrength * (share < 1.0 ? share * share : 1.0);
}

// How hard the surface holds at one place. The character field varies it, so
// some spots pin a drop that would run anywhere else.
//
// A speck does NOT hold harder. It was built to, by half its strength, and at
// the strength that makes a kink most drops caught on a speck and stayed: the
// streaks came out as short crumpled blobs.
double HoldAt(const Settings& s, const Vec3& pos) {
  if (s.surface <= 0.0 || s.surfaceScale <= 0.0) return s.holdCoeff;
  const double hold = s.holdCoeff * (1.0 + s.surface * Character(s, pos));
  return hold > 0.0 ? hold : 0.0;
}

// The drop has stopped feeding this trail, so what is left of it begins to
// age.
//
// A thread of water is unstable and pinches into separate beads, which is
// what filamentLife says. There is one exception: a bead laid on ground that
// is already wet keeps its link for as long as the bead itself lasts, because
// there it is a rivulet running in a film and not a bare thread. That is
// right while the drop is running and feeding it, and wrong the moment the
// drop has gone, because then nothing is feeding it at all.
//
// Left alone, the ribbon simply stopped: measured on the skull, one streak
// sat at 15 points and 62.0 mm, identical to the decimal, for the whole rest
// of the shot. Nothing was wrong with any bead in it. It never showed before
// because a trail whose drop had gone was not drawn at all.
//
// So the links are brought in to filamentLife from here, and the thread
// pinches from the far end over the next few frames, which is what an unfed
// thread does. A link that was already shorter than that is left alone: this
// only ever takes life away, so turning threads off still leaves nothing but
// beads.
void LetTrailGo(std::vector<Bead>* beads, DropState& d, const Settings& s,
                double planT0) {
  // A thread's life of 0 parts every link at once below, and the water still
  // dries: Breaks up after 0 also stopped the drying (the audit of
  // 2026-11-24, F79).
  if (d.lastBead < 0) return;
  const int last = d.lastBead;
  const double now = planT0 + d.local / s.timeScale;
  const double life = s.filamentLife / s.timeScale;
  // How much of it there is to let go of. Walking back only while there is
  // something to shorten: a stretch that has already pinched needs no visit,
  // and neither does anything beyond it.
  int n = 0;
  for (int k = d.lastBead; k >= 0 && k < static_cast<int>(beads->size());) {
    const Bead& b = (*beads)[static_cast<std::size_t>(k)];
    if (b.linkUntil <= now + life) break;
    ++n;
    k = b.prev;
  }
  // The FAR end goes first, and that is the whole point of doing it in order
  // rather than all at once. Given one expiry, every link in the thread runs
  // out on the same frame and the streak goes out whole, which is the pop
  // this was meant to cure wearing a hat. Staggered, the tail pinches off
  // first and the thread shortens frame by frame towards where the drop was,
  // which is what an unfed thread does.
  //
  // Exactly the n counted above and no further. The walk used to stop only
  // where a link was already shorter than its share, and past the n-th bead
  // the share goes on falling by a whole thread's life a bead: every link
  // behind was set further and further into the past, down to before its own
  // bead was laid. That rewrote the trail's history, so the streak a drop had
  // been dragging vanished from frames long before it let go. Measured at 250
  // drops, 4773 of 11037 links on the platonic object and 4069 of 32333 on
  // the flat wall ended before their bead existed.
  int j = n;
  for (int k = d.lastBead;
       j > 0 && k >= 0 && k < static_cast<int>(beads->size());) {
    Bead& b = (*beads)[static_cast<std::size_t>(k)];
    const double until = now + life * static_cast<double>(j) /
                                   static_cast<double>(n > 0 ? n : 1);
    if (b.linkUntil <= until) break;
    b.linkUntil = until;
    --j;
    k = b.prev;
  }

  // And the water, which the links alone never took with them.
  //
  // ONE end for the whole chain and one window to shrink over, not a stagger.
  // Staggered, a bead is inside its own fade while its neighbour is still at
  // full size, and the outline pinches at it: measured, 0.308, 0.103 and
  // 0.303 mm across three neighbours, and a head's shoulder bent 49 degrees
  // against a limit of 45. Given one end between them the whole trail thins
  // at the same rate and nothing steps. The links above still part on their
  // own stagger, so it breaks into droplets while it thins, which is what an
  // unfed trail does.
  //
  // Shortened only, never extended: a bead already near its end keeps it.
  if (s.unfedShare < 1.0 && s.trailLife > 0.0) {
    const double over = s.trailLife * s.unfedShare / s.timeScale;
    const double until = now + over;
    for (int k = last; k >= 0 && k < static_cast<int>(beads->size());) {
      Bead& b = (*beads)[static_cast<std::size_t>(k)];
      if (b.t1 > until) {
        b.t1 = until;
        // The window is the whole drying, so the bead is at full size now and
        // shrinks from here. Left at `beadAbsorb` it would be part way down
        // its own fade in the very frame the drop left, which is a switch.
        b.dryOver = over;
        b.dryEnd = until;
      }
      k = b.prev;
    }
  }
  d.lastBead = -1;
}

// A place for a raindrop: over the area, drawn again until the rain accepts
// it where `sky` says how much reaches, as mist is placed. Scattered over
// the area alone, the sheltered underside of the user's cube took 137 of
// 801 raindrops in 20 s, more than its top (the audit of 2026-09-28). One
// the rain never accepts is placed where it was last drawn.
SurfacePoint ScatterUnderRain(const Mesh& m, Rng& rng, RainExposure* sky,
                              double when) {
  SurfacePoint sp = ScatterPoint(m, rng);
  if (sky == nullptr) return sp;
  for (int tries = 0; tries < 256; ++tries) {
    if (tries > 0) sp = ScatterPoint(m, rng);
    if (rng.Uniform() < sky->Weight(sp, when)) break;
  }
  return sp;
}

void Respawn(const Mesh& m, const Settings& s, const Vec3& world, DropState& d,
             RainExposure* sky = nullptr, double when = 0.0) {
  const SurfacePoint sp = ScatterUnderRain(m, d.rng, sky, when);
  d.tri = sp.tri;
  d.pos = sp.pos;
  d.vel = Vec3{};
  d.radius = DrawRadius(s, world, d.rng);
  d.mass = MassFromRadius(d.radius);
  d.justReplaced = true;
  d.jumped = true;
  ++d.generation;
  d.CloseSegments();
  d.lastBead = -1;     // a new drop starts a new trail
  d.tailBead = -1;
  d.drawnBack = 0.0;
  d.stillFrom = -1.0;
  d.wasDrawing = false;
  d.beadNo = 0;
  d.dyingUntil = -1.0;
  d.fadingOut = false;
  d.hanging = false;
  d.falling = false;
  d.letGo = false;
  // Nothing of the drop this slot held carries over. A drop that was running
  // along a fold when it was swallowed passed that on, and the new raindrop
  // was snapped onto an edge of whatever triangle it landed on: 26 of 1724
  // landings on a tilted lip. What it owed its trail went with it too, into
  // the first bead of a trail it never laid.
  d.onEdge = false;
  d.edgeLocal = -1;
  d.sinceBead = 0.0;
  d.owedMass = 0.0;
  d.speedLately = -1.0;
  d.underTri = -1;
  d.spillTri = -1;
  d.overflowing = false;
  d.fillPatch = 0.0;
  d.shedding = false;
  d.pushed = false;   // a new drop carries no Runs-off hysteresis of the last (audit F17)
  d.shedCount = 0;
  d.shedFrom = -1;
  d.feeding = false;
  // A new drop is a raindrop landing, and that is an instant. It used to
  // swell in over spawnFade, which is the time the drop it REPLACED needs to
  // shrink away, and the two are not the same event at all. Measured at 250
  // drops: with six replacements a frame and twelve frames of swelling, more
  // than half the wall was growing or shrinking at any moment, and one still
  // drop in eight visibly changed size every single frame. The wall breathed
  // instead of being rained on. Landing outright took that from 11.8 per
  // cent to 2.4, and what is left is drops swelling as they absorb others,
  // which is the one size change that should be seen.
  d.fadeFrom = -1.0;
  d.shun = -1;
  d.share = 0.0;
  d.sourceMost = -1;
}

// Where the beads are, so a drop can pick up the ones it runs over.
//
// Separate from the wetness field below on purpose. That one answers "how
// much water has been near here lately" and deliberately looks at only the
// newest few beads per cell, because it saturates and the rest cost time for
// nothing. This one has to find EVERY bead the drop touches: one that is
// missed is not approximated, it lies on the wall for the rest of the shot.
//
// A bead that has been taken is unlinked, which is what keeps the walk short.
// The population settles because the drops sweep the wall at about the rate
// they are wetting it.
struct BeadGrid {
  double cell = 0.006;
  std::vector<int> head;
  std::vector<int> next;
  std::uint64_t mask = 0;

  void Prepare(const Settings& s) {
    // A cell as big as a drop, or as a mist droplet's reach where that is
    // the larger: sized by the drop alone, mist placement looked through a
    // cube of cells growing with the cube of mist size over drop size (the
    // audit of 2026-09-24).
    const double byDrop = s.radiusMean > 0.0 ? s.radiusMean * 4.0 : 0.006;
    cell = std::max(byDrop, 0.5 * s.mistRadius);
    head.assign(1u << 16, -1);
    mask = head.size() - 1;
    next.clear();
  }

  std::uint64_t Slot(int x, int y, int z) const {
    return CellHash(x, y, z, mask);
  }

  void Coords(const Vec3& p, int* x, int* y, int* z) const {
    *x = ToInt(std::floor(p.x / cell));
    *y = ToInt(std::floor(p.y / cell));
    *z = ToInt(std::floor(p.z / cell));
  }

  void Add(int index, const Vec3& p) {
    int x, y, z;
    Coords(p, &x, &y, &z);
    const std::uint64_t slot = Slot(x, y, z);
    next.resize(static_cast<std::size_t>(index) + 1, -1);
    next[static_cast<std::size_t>(index)] = head[slot];
    head[slot] = index;
  }

  // Every bead within `reach` of p that this drop did not lay itself, handed
  // over. The caller decides what taking one means, and says whether it is
  // gone: only then is it removed from the grid. A bead that has not landed
  // yet has to stay, or a drop passing over the spot early makes it immune
  // to every drop after it, which is what mist due to land later used to be.
  template <class F>
  void TakeNear(const std::vector<Bead>& beads, const Vec3& p, double reach,
                int drop, F&& take) {
    int x, y, z;
    Coords(p, &x, &y, &z);
    const int span = static_cast<int>(reach / cell) + 1;
    for (int dx = -span; dx <= span; ++dx) {
      for (int dy = -span; dy <= span; ++dy) {
        for (int dz = -span; dz <= span; ++dz) {
          const std::uint64_t slot = Slot(x + dx, y + dy, z + dz);
          int prev = -1;
          for (int i = head[slot]; i >= 0;) {
            const std::size_t bi = static_cast<std::size_t>(i);
            const int nxt = next[bi];
            // Its own trail is behind it, and a drop must never eat what it
            // has just laid down: that is a loop, not a pickup.
            const bool mine = beads[bi].drop == drop;
            if (!mine && Length(beads[bi].pos - p) < reach && take(i)) {
              if (prev < 0) {
                head[slot] = nxt;
              } else {
                next[static_cast<std::size_t>(prev)] = nxt;
              }
            } else {
              prev = i;
            }
            i = nxt;
          }
        }
      }
    }
  }
};

// How wet a place is, worked out from the beads that have already been laid
// rather than accumulated anywhere. A bead records that water passed here at
// this time, which is exactly the question, so no second store is needed and
// nothing reads a previous frame. A sum of smooth kernels is smooth, which is
// what the per-triangle version was not.
struct BeadField {
  struct Entry {
    Vec3 pos;
    double t0;
    double weight;
    int drop;   // who laid it, so a drop is not drawn to its own trail
  };

  double reach = 0.006;
  double life = 6.0;
  std::vector<int> head;
  std::vector<int> next;
  std::vector<Entry> entries;
  std::uint64_t mask = 0;

  // No wet ground at all: Wet reach or Wet dries at 0.
  bool off = false;

  void Prepare(const Settings& s) {
    // At 0 there is no wet ground: every control has a value that switches
    // its feature off exactly, and these fell back to numbers of their own,
    // 6 mm and 1 s, so Wet slip went on acting at Wet reach 0 while Wet
    // steer stopped (the audit of 2026-09-24). The reach and life kept while
    // off are only there so that nothing divides by nothing.
    static const Settings defaults;
    off = !(s.wetReach > 0.0) || !(s.wetLife > 0.0);
    reach = off ? defaults.wetReach : s.wetReach;
    // In displayed seconds, the clock it is asked on, so the ground dries
    // over the same water at every Speed (the audit of 2026-09-29).
    life = (off ? defaults.wetLife : s.wetLife) /
           (s.timeScale > 0.0 ? s.timeScale : 1.0);
    // Only read where there are beads, and with no film there are none.
    film = s.trailFilm > 0.0 ? s.trailFilm : defaults.trailFilm;
    head.assign(1u << 16, -1);
    mask = head.size() - 1;
    next.clear();
    entries.clear();
  }

  std::uint64_t Slot(int x, int y, int z) const {
    return CellHash(x, y, z, mask);
  }

  void Coords(const Vec3& p, int* x, int* y, int* z) const {
    *x = ToInt(std::floor(p.x / reach));
    *y = ToInt(std::floor(p.y / reach));
    *z = ToInt(std::floor(p.z / reach));
  }

  double film = 1e-4;
  // The field saturates, so past a couple of dozen beads in one cell more of
  // them change nothing while costing everything. The chain is newest first,
  // so walking a fixed number of it keeps the freshest water, which is the
  // part that matters to a field that fades. Without this cap a dense wall
  // put thousands of beads in every query and the pass took thirty seconds
  // instead of two.
  static const int kPerCell = 8;

  void Add(const Bead& b, int drop) {
    if (off) return;
    int x, y, z;
    Coords(b.pos, &x, &y, &z);
    const std::uint64_t slot = Slot(x, y, z);
    Entry e;
    e.pos = b.pos;
    e.t0 = b.t0;
    e.drop = drop;
    // Water per unit of ground, measured against the film a single pass
    // leaves. A bead's volume spread over the patch the kernel covers, so one
    // pass reads as a fraction and a track many drops have used reads as one.
    // Scaling it by anything else saturates the whole wall, which leaves no
    // dry ground for a track to stand out against.
    const double volume = BallVolume(b.radius);
    const double patch = kPi * reach * reach;
    e.weight = volume / (patch * film);
    next.push_back(head[slot]);
    head[slot] = static_cast<int>(entries.size());
    entries.push_back(e);
  }

  // Smooth falloff, zero at the reach so the field has no edge to catch on.
  static double Kernel(double q) {
    const double v = 1.0 - q * q;
    return v > 0.0 ? v * v : 0.0;
  }
  static double KernelSlope(double q) {
    const double v = 1.0 - q * q;
    return v > 0.0 ? -4.0 * q * v : 0.0;
  }

  // `ignore` leaves one drop's own beads out. A drop sits in the middle of
  // its own trail, which dominates everything nearby, so counting it drowns
  // out the pull of any other track.
  void Sample(const Vec3& p, double now, int ignore, double* value,
              Vec3* grad) const {
    if (off) {
      if (value) *value = 0.0;
      if (grad) *grad = Vec3{};
      return;
    }
    double acc = 0.0;
    Vec3 g;
    int x, y, z;
    Coords(p, &x, &y, &z);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const std::uint64_t slot = Slot(x + dx, y + dy, z + dz);
          int walked = 0;
          for (int i = head[slot]; i >= 0 && walked < kPerCell;
               i = next[static_cast<std::size_t>(i)], ++walked) {
            const Entry& e = entries[static_cast<std::size_t>(i)];
            if (e.drop == ignore) continue;
            // Distance first, and squared, because it throws away most of
            // the work. Cells are the width of the reach, so of the 27 around
            // a point only the sphere inside them counts: five entries out of
            // six are too far, and testing them with a square root and then
            // an exponential was the single biggest cost in the pass.
            const Vec3 away = p - e.pos;
            const double d2 = Dot(away, away);
            if (d2 >= reach * reach) continue;
            const double age = now - e.t0;
            if (age < 0.0) continue;          // not laid down yet
            const double dist = std::sqrt(d2);
            const double fade = Exp(-age / life);
            const double q = dist / reach;
            acc += e.weight * fade * Kernel(q);
            if (grad && dist > 1e-12) {
              const double ds = e.weight * fade * KernelSlope(q) / reach;
              g = g + away * (ds / dist);
            }
          }
        }
      }
    }
    if (value) *value = acc > 1.0 ? 1.0 : acc;
    if (grad) *grad = acc >= 1.0 ? Vec3{} : g;   // flat once saturated
  }

  double Wetness(const Vec3& p, double now, int ignore = -1) const {
    double v = 0.0;
    Sample(p, now, ignore, &v, nullptr);
    return v;
  }
};

}  // namespace

LetGo AskLetGo(const Mesh& m, const Settings& s, int tri, int edgeLocal,
               const Vec3& under, bool onMesh, double radius, double mass,
               double grip, double keep) {
  LetGo out;
  // A drop pinned on a fold is held by the fold and not by either of the
  // faces that meet there, so that is what is asked. See FoldNormal.
  // A drop on a fold hangs as from the face of the two that faces down the
  // most, so it drips at the size a drop under an overhang does (the user,
  // 2026-09-28). Asked of the fold's bisector, a drop on the cube's bottom
  // edge was pulled off by 0.71 of its weight and hung to 3.8 mm, a row of
  // 65 of them along the edges and seven drips in 4 s.
  if (edgeLocal >= 0) {
    const int other = m.neighbours[static_cast<std::size_t>(tri)][edgeLocal];
    out.pull = Dot(s.gravity, m.normals[static_cast<std::size_t>(tri)]);
    if (other >= 0) {
      out.pull = std::max(
          out.pull, Dot(s.gravity, m.normals[static_cast<std::size_t>(other)]));
    }
    if (out.pull < 0.0) out.pull = 0.0;
  } else {
    out.pull = onMesh ? Dot(s.gravity, under) : 0.0;
  }
  out.weight = mass * out.pull;
  // The same budget seen from the other side: a drop already straining
  // against the surface sideways has less left to hold itself on. On a fold
  // the only way it can slide is along the fold, so that is the strain: the
  // pull down the wall above it, counted whole, spent all of a drop's hold
  // past about 1.1 mm, and every drop reaching the cube's bottom edge fell
  // the instant it got there (the audit of 2026-09-28).
  Vec3 alongPull = PullAlong(m, tri, under, s.gravity, mass);
  if (edgeLocal >= 0) {
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
    const Vec3 e = m.points[static_cast<std::size_t>(v[(edgeLocal + 1) % 3])] -
                   m.points[static_cast<std::size_t>(v[edgeLocal])];
    const double len = Length(e);
    alongPull = len > 0.0 ? e * (Dot(s.gravity, e) * mass / (len * len))
                          : Vec3{};
  }
  const double slideMost = s.holdCoeff * radius;
  double usedSliding = 0.0;
  if (slideMost > 0.0 && s.holdCoupling > 0.0) {
    usedSliding = s.holdCoupling * Length(alongPull) / slideMost;
    if (usedSliding > 1.0 - keep) usedSliding = 1.0 - keep;
  }
  out.held = grip * s.edgeGrip * kPi * radius * radius *
             std::sqrt(1.0 - usedSliding * usedSliding);
  return out;
}


TriangleScrew ScrewOf(const Vec3 from[3], const Vec3 to[3]) {
  TriangleScrew s;
  for (int k = 0; k < 3; ++k) s.from[k] = from[k];
  s.centre0 = (from[0] + from[1] + from[2]) * (1.0 / 3.0);
  const Vec3 centre1 = (to[0] + to[1] + to[2]) * (1.0 / 3.0);
  const Vec3 move = centre1 - s.centre0;
  TriFrame f0, f1;
  bool framed = FrameOf(from[0], from[1], FaceNormal(from[0], from[1], from[2]), &f0) &&
                FrameOf(to[0], to[1], FaceNormal(to[0], to[1], to[2]), &f1);
  double sine = 0.0;
  Vec3 twice;
  if (framed) {
    // The turn that takes one frame to the other: sin of it about its axis
    // from the three crosses, cos of it from the three dots.
    twice = Cross(f0.u, f1.u) + Cross(f0.w, f1.w) + Cross(f0.n, f1.n);
    sine = 0.5 * Length(twice);
    const double cosine =
        0.5 * (Dot(f0.u, f1.u) + Dot(f0.w, f1.w) + Dot(f0.n, f1.n) - 1.0);
    s.angle = Atan2(sine, cosine);
  }
  if (!framed || !(sine > 1e-12)) {
    // No turn to speak of: a straight line for every corner.
    s.turns = false;
    s.slide = move;
    for (int k = 0; k < 3; ++k) s.bend[k] = (to[k] - from[k]) - move;
    return s;
  }
  s.turns = true;
  s.axis = twice * (1.0 / (2.0 * sine));
  s.slide = s.axis * Dot(s.axis, move);
  // Where the axis passes: the middle turns about it by the angle, so what
  // it moves square to the axis is (turn - 1) applied to where it is from
  // the axis. Solved in the plane square to the axis.
  const Vec3 across = move - s.slide;
  const Vec3 e1 = Normalized(std::fabs(s.axis.x) < 0.9
                                 ? Cross(s.axis, Vec3{1.0, 0.0, 0.0})
                                 : Cross(s.axis, Vec3{0.0, 0.0, 1.0}));
  const Vec3 e2 = Cross(s.axis, e1);
  const double c = Cos(s.angle) - 1.0, sn = Sin(s.angle);
  const double det = c * c + sn * sn;
  const double x = Dot(across, e1), y = Dot(across, e2);
  s.swing = e1 * ((c * x + sn * y) / det) + e2 * ((-sn * x + c * y) / det);
  for (int k = 0; k < 3; ++k) {
    const Vec3 rigid = s.centre0 - s.swing + Turn(s.swing, s.axis, s.angle) +
                       s.slide + Turn(from[k] - s.centre0, s.axis, s.angle);
    s.bend[k] = to[k] - rigid;
  }
  return s;
}

Vec3 ScrewCorner(const TriangleScrew& s, int k, double f, Vec3* perSample) {
  if (!s.turns) {
    if (perSample != nullptr) *perSample = s.slide + s.bend[k];
    return s.from[k] + (s.slide + s.bend[k]) * f;
  }
  const double a = s.angle * f;
  const Vec3 swung = Turn(s.swing, s.axis, a);
  const Vec3 arm = Turn(s.from[k] - s.centre0, s.axis, a);
  if (perSample != nullptr) {
    *perSample = Cross(s.axis, swung + arm) * s.angle + s.slide + s.bend[k];
  }
  return s.centre0 - s.swing + swung + s.slide * f + arm + s.bend[k] * f;
}

Vec3 ScrewSpin(const TriangleScrew& s) {
  return s.turns ? s.axis * s.angle : Vec3{};
}

Vec3 CirclePull(const Vec3& a, const Vec3& b, const Vec3& c) {
  const Vec3 in = b - a, out = c - b;
  const Vec3 flat = Cross(in, out);
  const double f2 = Dot(flat, flat);
  const double scale = std::max(Dot(in, in), Dot(out, out));
  // Along a straight line, or standing still: the second difference.
  if (!(f2 > 1e-18 * scale * scale)) return out - in;
  // The circle through the three: its middle, from b.
  const Vec3 ab = a - b, cb = c - b;
  const Vec3 toMiddle =
      (Cross(flat, ab) * Dot(cb, cb) - Cross(flat, cb) * Dot(ab, ab)) *
      (-0.5 / f2);
  const Vec3 middle = b + toMiddle;
  const double r = Length(toMiddle);
  if (!(r > 0.0)) return out - in;
  const Vec3 n = flat * (1.0 / std::sqrt(f2));
  // The angle of each step round the middle, each under half a turn.
  auto angle = [&](const Vec3& p, const Vec3& q) {
    const Vec3 u = p - middle, w = q - middle;
    return Atan2(Dot(Cross(u, w), n), Dot(u, w));
  };
  const double first = angle(a, b), second = angle(b, c);
  const double spin = 0.5 * (first + second);
  const Vec3 along = Normalized(Cross(n, b - middle));
  return toMiddle * (spin * spin) + along * (r * (second - first));
}


namespace {

// What a flow source's drops feel as they are stepped (docs/superpowers/specs/2026-09-30-flow-sources-design.md):
// how fast one still at the source grows, in metres of radius a simulated
// second, in place of the rain's Growth.
struct SourceFeel {
  double growth = 0.0;
  // Follows track, 0 to 1: how much of the surface's roughness its drops
  // are spared, and how hard they are drawn into the wet track before them.
  double follows = 0.0;
  // Start and End on the plan's clock: outside them it feeds nothing.
  double from = 0.0, to = 0.0;
  // Its own of the Drippy object's values, at the scene's size, or negative
  // for the object's: the drag a running drop feels (Run speed) and the
  // film a trail costs (Streak length).
  double dragPerRadius = -1.0;
  double trailFilm = -1.0;
  // Streaks stay for its water alone: the Drippy object's switch made into
  // settings (FromControls), what it sets taken for its drops' whole life.
  bool stays = false;
  double staysFilamentLife = 0.0, staysTrailLife = 0.0, staysKeepsWater = 0.0, staysDrawBack = 0.0;
  // What its hold is multiplied by while a drop is fed at the source (Drop
  // size): the size at which a drop slides goes with the square root of
  // its hold, so a drop twice the size needs four times the hold.
  double feedHold = 1.0;
  // Cling (Source::cling): 1 never lets go, below it divides the hold.
  double cling = 0.0;
};

// Everything one step of one drop reads and writes besides the drop itself.
struct StepContext {
  const Mesh& m;
  const Settings& s;
  const std::vector<double>& curve;
  // Set only when water pours off ground that cannot hold it.
  const Ground* ground;
  double planT0;
  std::vector<TaggedSegment>* out;
  std::vector<Bead>* beads;
  BeadField* wet;
  BeadGrid* grid;
  int* detachCount;
  int* edgeReturns;
  int* creaseCount;
  int* strandedCount;
  int* retakes;
  std::vector<int>* mistTaken;
  // Where the mesh stands at each frame, or nullptr where it never moves.
  PoseSource* pose;
  // Gravity in world space, which is what a falling drop falls under.
  // `s.gravity` is what the water on the surface feels, and with a motion
  // that is its own triangle's gravity for this step.
  Vec3 world;
  // How much it is raining this step, as a share: see RainOverTime.
  double rainShare = 1.0;
  // What a falling drop can land on.
  Catcher* catcher = nullptr;
  // Where the rain reaches, with Rain shadow; null without it, which is
  // everywhere alike.
  RainExposure* sky = nullptr;
  // Every slot, and the first of the spare ones past the rain's, which hold
  // no water until a body too big for the air breaks up into them
  // (Settings::breakUp).
  std::vector<DropState>* drops = nullptr;
  int firstSpare = 0;
  // What break-up did, counted (Plan::BreakUpTally).
  Plan::BreakUpTally* breakUp = nullptr;
  // What a flow source's drops feel, by source, or null without sources.
  const std::vector<SourceFeel>* sourceFeel = nullptr;
  // One past the last spare slot: the sources' slots come after it and are
  // never handed to break-up.
  int spareEnd = 0;
  // Per drop slot, 1 where it is a slot of a source whose streaks stay:
  // water crossing the streak of such a slot passes over it. Empty when no
  // source's do.
  const std::vector<std::uint8_t>* slotStays = nullptr;
  bool Stays(int slot) const {
    return slotStays != nullptr && slot >= 0 &&
           static_cast<std::size_t>(slot) < slotStays->size() &&
           (*slotStays)[static_cast<std::size_t>(slot)] != 0;
  }

  // Where a drop is on the plan's clock, which is the clock everything the
  // plan records is on: display seconds from the start of the range. A drop
  // counts its own simulated seconds from the start of the warmup, and the
  // wetness of the ground was asked on that one while it was written on this
  // one, so every track read as old as the warmup is long.
  double Now(const DropState& d) const { return planT0 + d.local / s.timeScale; }

  // How long taken water takes to go, on the plan's clock. Plan::beadAbsorb.
  double BeadAbsorb() const {
    return s.mergeBlend > 0.0 ? s.mergeBlend / s.timeScale : kInstant;
  }
};

// The same context with other settings, everything else as it is.
StepContext With(const StepContext& c, const Settings& s) {
  StepContext out{c.m, s, c.curve, c.ground, c.planT0,
                  c.out, c.beads, c.wet,
                  c.grid, c.detachCount, c.edgeReturns,
                  c.creaseCount, c.strandedCount,
                  c.retakes, c.mistTaken, c.pose, c.world,
                  c.rainShare, c.catcher, c.sky, c.drops,
                  c.firstSpare, c.breakUp, c.sourceFeel, c.spareEnd,
                  c.slotStays};
  return out;
}

Segment& DropState::OpenSegment(const StepContext& c, int drop,
                                SegmentKind kind) {
  TaggedSegment ts;
  ts.drop = drop;
  ts.share = static_cast<float>(share);
  ts.source = sourceMost;
  ts.seg.tri = tri;
  ts.seg.t0 = c.planT0 + local / c.s.timeScale;
  ts.seg.p0 = pos;
  ts.seg.radius = DrawnRadius(local);
  ts.seg.resting = kind == SegmentKind::Resting;
  ts.seg.replaced = justReplaced;
  justReplaced = false;
  (kind == SegmentKind::Resting ? openResting : openMoving) =
      static_cast<int>(c.out->size());
  c.out->push_back(ts);
  return c.out->back().seg;
}

void DropState::EndSegment(const StepContext& c, int index, double atLocal,
                           bool volumeRamp) {
  // The share of source water as it stands where the stretch ends, which
  // is what it hands out: rain thinning a still drop shows by the end of
  // its stretch.
  (*c.out)[static_cast<std::size_t>(index)].share = static_cast<float>(share);
  (*c.out)[static_cast<std::size_t>(index)].source = sourceMost;
  Segment& seg = (*c.out)[static_cast<std::size_t>(index)].seg;
  seg.t1 = c.planT0 + atLocal / c.s.timeScale;
  SetEndRadius(&seg, DrawnRadius(atLocal), Swapping(), volumeRamp);
}

// Holds a drop where it is until `untilLocal`, on record. For the places a
// step is given up: the drop stays put and the stretch says so. Given up
// without a record, the readout held the drop's last stretch instead, and
// where that was its last one the end of the plan stretched it, and any size
// ramp in it, over the rest of the shot.
void HoldStill(const StepContext& c, DropState& d, int drop,
               double untilLocal) {
  // And it stops. Held with the speed it had, it was asked to move again
  // at the next step and held again, for good: it never rested, so no rain
  // fed it and nothing counted it as lying still. Drop 47 in the bowl, a
  // pool 39 mm across, was held so for the whole shot with the momentum of
  // a drop that had run into it; on the skull, 211 drop-seconds of drops.
  d.vel = Vec3{};
  d.CloseMoving();
  if (d.openResting < 0) d.OpenSegment(c, drop, SegmentKind::Resting);
  d.EndSegment(c, d.openResting, untilLocal);
  d.local = untilLocal;
  // The hold is its own stretch, so whatever comes next starts afresh.
  d.CloseResting();
}

// The one way a slot is handed on: the drop that held it lets its trail go,
// unless that has been done already, and a new raindrop lands somewhere.
void RetireDrop(const StepContext& c, DropState& d, bool letTrailGo) {
  if (letTrailGo) LetTrailGo(c.beads, d, c.s, c.planT0);
  Respawn(c.m, c.s, c.world, d, c.sky, c.Now(d));
  // Where and how big the next raindrop is are drawn now either way, so the
  // slot's dice are the same whenever it lands.
  if (!(d.rainRank < c.rainShare)) d.waiting = true;
}

// How long a resting drop takes to grow from one radius to another in the
// rain, under the law that holds at `from`: its own footprint catches the
// rain, or, while that is smaller than its `patch` of ground, the patch does.
// The inverse of RainedOn, and beside it for that reason.
double RainTime(double from, double to, double patch, const Settings& s) {
  if (!(patch > kPi * from * from)) return (to - from) / s.rain;
  const double dv = to * to * to - from * from * from;
  return kPi * dv / (3.0 * s.rain * patch);
}

}  // namespace

double RainRank(std::uint64_t seed, int slot) {
  Rng rng(MixSeed(seed + 0x52A1D0E5ull, static_cast<std::uint64_t>(slot)));
  return rng.Uniform();
}

double MistRank(std::uint64_t seed, int slot) {
  Rng rng(MixSeed(seed + 0x3157A1E5ull, static_cast<std::uint64_t>(slot)));
  return rng.Uniform();
}

bool TakeBead(Bead* b, int drop, double when, double window,
              double beadAbsorb, double* mass) {
  if (b->takenBy >= 0) return false;
  // What it holds is asked before it is marked taken, which BeadShareWith
  // reads.
  *mass = MassFromRadius(b->radius * BeadShareWith(*b, when, beadAbsorb));
  b->takenBy = drop;
  b->takenAt = when;
  b->t1 = when + window;
  return true;
}

namespace {

// The ground a lying body collects the rain of beyond its own footprint: its
// share of the hollow it lies in (Fill).
double PatchOf(const DropState& d) { return d.fillPatch; }

// The share of the rain that reaches drop `d` where it lies, asked again
// once it has moved, and on a moving mesh at each sample of the motion, since
// a turning object carries a drop lying still into the rain and out of it.
// A change ends the drop's still stretch, which replays one growth law; it
// is asked before one opens.
double SkyOver(const StepContext& c, DropState& d) {
  // Still water is fed only while Rain grows it; asked at Rain 0 it would
  // only cut stretches where the share changed.
  if (c.sky == nullptr || d.tri < 0 || !(c.s.rain > 0.0)) return 1.0;
  const int sample = c.pose != nullptr ? c.pose->SampleAt(c.Now(d)) : -1;
  if (d.skyTri != d.tri || d.skySample != sample || d.skyPos.x != d.pos.x ||
      d.skyPos.y != d.pos.y || d.skyPos.z != d.pos.z) {
    const double was = d.sky;
    d.sky = c.sky->Weight(SurfacePoint{d.tri, d.pos}, c.Now(d));
    d.skyTri = d.tri;
    d.skySample = sample;
    d.skyPos = d.pos;
    if (d.sky != was) d.CloseResting();
  }
  return d.sky;
}

// Rains on a resting drop from now until *untilLocal, ending the stretch
// early where the growth law changes. Returns whether it grew on its patch;
// `lawEnds` says the stretch ended because the law does, so the segment has
// to be closed there: extended into the next step on the other law, its curve
// was overwritten and the whole of it replayed as a straight line.
bool RainOnResting(const StepContext& c, DropState& d, double* untilLocal,
                   bool* lawEnds) {
  *lawEnds = false;
  const Settings& s = c.s;
  bool grewOnPatch = false;
  // Only as much of the rain as reaches it: a drop hanging under the cube
  // grew at the full rate, and its hanging water doubled in 4 s.
  const double reaches = SkyOver(c, d);
  // With Break up, a body still drawn down from a bigger size it shed or
  // merged from takes no rain until it is drawn at its own: rain under that
  // ramp is multiplied by it, and a body at the cap shedding and filling
  // again every few steps was drawn ever bigger, 6.6 mm where it held 4
  // (Alex's scene, 2026-10-06).
  const bool settling = s.breakUp > 0.0 && d.fadeFrom > 1.0 && d.local < d.fadeT1;
  if (s.rain > 0.0 && reaches > 0.0 && !settling) {
    const double patch = PatchOf(d);
    grewOnPatch = patch > kPi * d.radius * d.radius;
    if (grewOnPatch) {
      const double crossAt = std::sqrt(patch / kPi) * (1.0 + 1e-12);
      const double dv = crossAt * crossAt * crossAt -
                        d.radius * d.radius * d.radius;
      const double tCross =
          d.local + kPi * dv / (3.0 * s.rain * reaches * patch);
      if (tCross > d.local && tCross < *untilLocal) {
        *untilLocal = tCross;
        *lawEnds = true;
      }
    }
    double grown = RainedOnPatch(d.radius, (*untilLocal - d.local) * reaches,
                                 patch, s);
    // Held by Drop size, it grows at the source no further than its cap:
    // the stretch ends where it gets there, and it sets off. With Break up
    // no body grows by the rain past what one may be, kBiggestBody: the
    // rain on a full body runs off it. Shedding alone could not hold it
    // where the rain is dense: the shed drops filled every spare slot, and
    // a body on a level top grew to the size of a hand (2026-10-06).
    // A source's own feeding is the source's to hold (Drop size), not this.
    const double cap =
        d.feeding ? d.feedCap
                  : (s.breakUp > 0.0 ? kBiggestBody * DetachRadius(s.edgeGrip, Length(c.world)) : 0.0);
    if (cap > 0.0 && grown > cap) {
      if (d.radius < cap) {
        const double tCap =
            d.local + RainTime(d.radius, cap, patch, s) / reaches;
        if (tCap > d.local && tCap < *untilLocal) {
          *untilLocal = tCap;
          *lawEnds = true;
        }
        grown = cap;
      } else {
        grown = d.radius;   // there already, for the rest of the step
      }
    }
    if (grown > s.maxRadius) grown = s.maxRadius;
    // Water the rain gave is rain: it thins a source's water by its weight.
    // Not while a source feeds the drop, which is its own water.
    if (!d.feeding) {
      MixSource(d, MassFromRadius(grown) - d.mass, 0.0, -1);
    }
    d.radius = grown;
    d.mass = MassFromRadius(grown);
  }
  return grewOnPatch;
}

// How hard this spot holds, asked for only when the answer is used.
//
// Both halves are expensive: the wetness is a walk over every bead near
// the drop, and the surface character is a stack of noise. Both used to
// be worked out on every step of every drop, and a drop in the middle of
// a stretch needs neither: it is going somewhere and nothing here can
// stop it until the stretch ends. Measured, the wetness alone was 197 ms
// of a 472 ms pass.
struct Grip {
  const StepContext& c;
  const DropState& d;
  double cached = -1.0;

  double operator()() {
    const Settings& s = c.s;
    if (cached < 0.0) {
      const double wetHere =
          s.wetSlip > 0.0 ? c.wet->Wetness(d.pos, c.Now(d)) : 0.0;
      cached = HoldAt(s, d.pos) * (1.0 - s.wetSlip * wetHere);
      if (s.curveSteer != 0.0) {
        // A hollow holds water and a ridge sheds it. Made dimensionless by
        // the capillary length, which is the size at which a drop lets go
        // and the distance over which surface tension reaches: a fold as
        // tight as a drop is big counts for about one, and a gentle bend
        // across a whole wall for nothing.
        const double reach = DetachRadius(s.edgeGrip, Length(s.gravity));
        cached *= 1.0 + s.curveSteer * CurvatureAt(c.m, c.curve, d.tri) * reach;
      }
      if (cached < 0.0) cached = 0.0;
    }
    return cached;
  }
};

// A drop being absorbed or run off: it glides on a fixed straight line until
// `dyingUntil`, then its slot is handed on.
void StepFadingOut(const StepContext& c, DropState& d, int drop,
                   double untilLocal) {
  const double end = d.dyingUntil < untilLocal ? d.dyingUntil : untilLocal;
  if (d.openMoving < 0) {
    Segment& seg = d.OpenSegment(c, drop, SegmentKind::Moving);
    // A straight line needs no special case in the readout: a zero time
    // constant makes the closed form p0 + v * dt.
    seg.v0 = d.vel;
    seg.vT = d.vel;
    seg.tau = 0.0;
    seg.fading = true;
  }
  d.EndSegment(c, d.openMoving, end);
  // The drop goes with its glide, as a fall does. Left at the glide's start,
  // a stretch closed for any other reason, a moving mesh's felt gravity
  // above all, reopened from there: 3795 jumps and 2900 mm of them on the
  // paddle wheel.
  d.pos = d.pos + d.vel * (end - d.local);
  d.local = end;
  if (d.local >= d.dyingUntil) {
    // Whatever it was doing, the slot now belongs to somebody else and
    // nothing is feeding the old trail.
    RetireDrop(c, d, true);
  }
}

// Falling drops off (Settings::dripsVanish): a drop that would let go or run
// off an open edge shrinks away where it stands over spawnFade, as a drop
// being absorbed does, and its slot is handed on when it has gone (the
// user's decision of 2026-09-30). It was handed on at once, so a hanging
// drop went whole from one frame to the next (the audit of 2026-11-24, F02).
// With no spawnFade it goes at once, as before.
void ShrinkAwayWhereItStands(const StepContext& c, DropState& d) {
  if (!(c.s.spawnFade > 0.0)) {
    RetireDrop(c, d, true);
    return;
  }
  d.CloseSegments();
  d.fadingOut = true;
  d.vel = Vec3{};
  d.dyingUntil = d.local + c.s.spawnFade;
  d.SetFade(d.Fade(d.local), 0.0, d.local, d.dyingUntil);
}

// The fall fades out from here: the drop has passed below the object, or
// fallen for as long as anything could, and can land on nothing any more.
void FadeWhileFalling(DropState& d, const Settings& s) {
  d.mayLand = false;
  d.CloseMoving();
  d.dyingUntil = d.local + s.fallLife;
  d.SetFade(d.Fade(d.local), 0.0, d.local, d.dyingUntil);
}

// A spare slot free to wake at `now`: waiting, and since no later than that.
// A slot whose drop faded out further on in the same step, its clock ahead
// of the one waking it, was woken before its last life had ended, and its
// empty stretch ran backwards (the standing paddle wheel, 2026-09-28).
bool FreeAt(const StepContext& c, const DropState& p, double now) {
  if (!p.waiting) return false;
  return p.openResting < 0 ||
         (*c.out)[static_cast<std::size_t>(p.openResting)].seg.t0 <= now;
}

// A body of water bigger than kBiggestBody breaks up the moment
// it leaves the surface (Settings::breakUp): into pieces of equal water,
// none bigger than a drop that drips, one kept in this slot and the rest
// woken in spare slots. Each piece starts where the body is, hidden inside
// it, and drifts out at the speed surface tension gives a drop its size,
// sqrt(sigma / (rho r)), a tenth of a metre a second at 3 mm, while the body
// shrinks to its own piece over the time a piece takes to cross it. Falling
// drops never merge, so the pieces stay apart until they land. Where there
// are not spare slots enough, the body keeps what could not go.
void BreakUpInAir(const StepContext& c, DropState& d) {
  const Settings& s = c.s;
  if (!(s.breakUp > 0.0) || c.drops == nullptr) return;
  const double most = DetachRadius(s.edgeGrip, Length(c.world));
  if (!(most > 0.0) || !(d.radius > kBiggestBody * most) || !(d.mass > 0.0)) return;
  // As a double: past an int, which a grip of next to nothing asks for, it
  // is as many as there are.
  const double want = std::ceil(Pow(d.radius / most, 3.0) - 1e-9);
  std::vector<DropState>& all = *c.drops;
  std::vector<int> spare;
  for (int j = c.firstSpare;
       j < c.spareEnd && static_cast<double>(spare.size()) < want - 1.0;
       ++j) {
    if (FreeAt(c, all[static_cast<std::size_t>(j)], c.Now(d))) spare.push_back(j);
  }
  if (static_cast<double>(spare.size()) < want - 1.0 && c.breakUp != nullptr) {
    ++c.breakUp->noSpare;
  }
  if (spare.empty()) return;
  const double share = d.mass / static_cast<double>(spare.size() + 1);
  const double r = RadiusFromMass(share);
  const double was = d.radius;
  const double apart = std::sqrt(kSurfaceTension / (kWaterDensity * r));
  double over = was / apart;
  // A fall that can land nowhere fades out after the ramp (StepFalling), so
  // the ramp takes at most half of what is left of its life: at a large
  // Global Scale it outlasted the fall, which went at the ramp's value, near
  // full size (the audit of 2026-11-24, F81).
  if (!d.mayLand && d.dyingUntil > d.local) over = std::min(over, 0.5 * (d.dyingUntil - d.local));
  // Which way the pieces drift: across the fall, any way round it.
  const Vec3 along = Length(d.vel) > 1e-9 ? Normalized(d.vel) : Vec3{0.0, 1.0, 0.0};
  const Vec3 u = Normalized(AnyAcross(along));
  const Vec3 v = Cross(along, u);
  Vec3 pushed;
  for (int j : spare) {
    DropState& p = all[static_cast<std::size_t>(j)];
    // The empty stretch the spare slot recorded ends where the piece begins.
    if (p.openResting >= 0) {
      (*c.out)[static_cast<std::size_t>(p.openResting)].seg.t1 = c.Now(d);
    }
    Respawn(c.m, s, c.world, p);
    p.waiting = false;
    p.share = d.share;             // a piece is the water it broke off
    p.sourceMost = d.sourceMost;
    p.local = d.local;
    p.tri = d.tri;
    p.pos = d.pos;
    p.mass = share;
    p.radius = r;
    p.falling = true;
    p.fallTri = d.fallTri;
    p.fallFrom = d.fallFrom;
    p.mayLand = d.mayLand;
    p.dyingUntil = d.dyingUntil;
    // Its own dice say which way and how fast, from a half to the whole.
    const double turn = 2.0 * kPi * p.rng.Uniform();
    const double pace = apart * (0.5 + 0.5 * p.rng.Uniform());
    const Vec3 push = (u * Cos(turn) + v * Sin(turn)) * pace;
    p.vel = d.vel + push;
    pushed = pushed + push;
    // Grown out of the body over the time it takes to cross it, as the
    // body shrinks to its own piece: whole from the start, the pieces and
    // the body were drawn as twice the water for that time (the audit of
    // 2026-09-28). One that can land nowhere fades out from there
    // (StepFalling).
    p.SetFade(0.0, 1.0, p.local, p.local + over, false);
  }
  // The push the pieces took, the body gives: each holds the same water.
  d.vel = d.vel - pushed;
  // The size it is drawn at, asked before the radius changes under it: asked
  // after, a fall of 8.2 mm was drawn at one piece's 3.0 mm the same instant.
  const double drawn = d.DrawnRadius(d.local);
  d.mass = share;
  d.radius = r;
  d.SetFade(drawn / r, 1.0, d.local, d.local + over, false);
}

Spill PourFrom(const StepContext& c, const DropState& d);

// How far a body reaches for the contacts, which is how far it is drawn:
// its radius. Asked by the contacts and by a body shedding, which must put
// what it sheds out of this reach or have it merged straight back.
double ContactReach(const DropState& d) {
  // Water still growing in reaches as far as it is drawn: a shed drop drawn
  // at nothing but reaching with its whole radius was taken by the next body
  // near it before anybody saw it, 63 per cent of those shed on the paddle
  // wheel within a twentieth of a second.
  const double grown = d.GrowingIn(d.local) ? d.Fade(d.local) : 1.0;
  return grown * d.radius;
}

// What a body on a level top feels besides `down` with Level runoff on
// (Settings::levelRunoff): that top tilted kRunoffTilt towards where it
// drains, the nearest edge of a dead level top (Ground::toEdge) or downhill
// on a gentle one whose water runs off the object. Only for a body lying on
// its face, on ground gentler than kRunoffSteepest, from kRunoffFrom of the
// biggest body a body may be; nothing on a hollow's ground, where its water
// stays.
constexpr double kRunoffTilt = 0.14054083470239145;      // tan 8 degrees
constexpr double kRunoffSteepest = 0.98480775301220806;  // cos 10 degrees
constexpr double kRunoffFrom = 0.9;
// And once running, it runs on down to this, so a body losing water to its
// trail does not stop, grow and set off again at every step.
constexpr double kRunoffKeep = 0.6;
Vec3 RunoffPush(const Mesh& m, const Ground& g, const Settings& s,
                const DropState& d, const Vec3& down) {
  if (!(s.levelRunoff > 0.0) || g.drains.empty() || d.waiting || d.falling ||
      d.fadingOut || d.hanging || d.onEdge || d.tri < 0 ||
      d.tri >= static_cast<int>(m.tris.size())) {
    return Vec3{};
  }
  const double pull = Length(down);
  if (!(pull > 0.0)) return Vec3{};
  const double one = DetachRadius(s.edgeGrip, pull);
  const double from = (d.pushed ? kRunoffKeep : kRunoffFrom) * kBiggestBody;
  if (!(d.radius >= from * one)) return Vec3{};
  const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
  if (!(UpnessFacing(n, down) > kRunoffSteepest)) return Vec3{};
  // Its own triangle's nearest edge where the ground falls away, a wall or
  // a slope steeper than a top or the mesh's own border: straight to it. On
  // a top cut coarse, the cube's of two triangles, every corner is on the
  // edge, and a corner said nothing about which way the edge is.
  const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(d.tri)];
  // On a top that is dead level nothing pulls a body anywhere: it lies and
  // spreads, and only one whose rim already reaches the edge goes over.
  // Pushed from the middle, a body ran across the user's plate sweeping up
  // every drop on its way, 37.6 ml and 16 cm long by frame 90 (issue2.c4d,
  // 2026-10-02). Level as the ground's own walk has it, `Ground::toEdge`.
  const double h0 = g.height[static_cast<std::size_t>(v[0])];
  const bool dead =
      std::fabs(g.height[static_cast<std::size_t>(v[1])] - h0) <= kLevelTop &&
      std::fabs(g.height[static_cast<std::size_t>(v[2])] - h0) <= kLevelTop;
  const double rim = dead ? d.radius : 1e300;
  Vec3 way;
  double nearest = 1e300;
  const Vec3 up = down * (-1.0 / pull);
  for (int e = 0; e < 3; ++e) {
    const Vec3& a = m.points[static_cast<std::size_t>(v[e])];
    const Vec3& b = m.points[static_cast<std::size_t>(v[(e + 1) % 3])];
    const int across = m.neighbours[static_cast<std::size_t>(d.tri)][e];
    if (across >= 0) {
      // Where the face across goes down, away from the top: a wall rising
      // from it is an inside corner, where water gathers and does not go,
      // and pushed into one every body there shed and took back its water
      // (the eaves, where roof meets wall: 356 thousand stretches).
      if (UpnessFacing(m.normals[static_cast<std::size_t>(across)], down) >
          kRunoffSteepest) {
        continue;
      }
      const std::array<int, 3>& w = m.tris[static_cast<std::size_t>(across)];
      int far = w[0];
      for (int q : w) {
        if (q != v[e] && q != v[(e + 1) % 3]) far = q;
      }
      const double edge = std::min(Dot(a, up), Dot(b, up));
      if (!(Dot(m.points[static_cast<std::size_t>(far)], up) < edge)) continue;
    }
    const Vec3 ab = b - a;
    const double len2 = Dot(ab, ab);
    const double u = len2 > 0.0 ? std::clamp(Dot(d.pos - a, ab) / len2, 0.0, 1.0)
                                : 0.0;
    const Vec3 at = a + ab * u;
    const double far = Length(at - d.pos);
    if (far > rim) continue;
    if (far < nearest) {
      nearest = far;
      way = AlongSurface(at - d.pos, n);
    }
  }
  if (!(nearest < 1e300)) {
    if (dead) return Vec3{};
    // None: along the level top the way its walk from the edge came, or
    // downhill on a gentle one whose water runs off the object.
    int c = v[0];
    for (int k = 1; k < 3; ++k) {
      const double a = Length(m.points[static_cast<std::size_t>(v[k])] - d.pos);
      const double b = Length(m.points[static_cast<std::size_t>(c)] - d.pos);
      if (a < b || (a == b && v[k] < c)) c = v[k];
    }
    // The way the ground's own walk goes from that corner, not the
    // triangle's downhill: in a shallow gutter each side's downhill points
    // across it, and a body rocked from side to side for good, 2447
    // stretches of one on the eaves' top.
    const std::size_t ci = static_cast<std::size_t>(c);
    int next = -1;
    if (g.drains[ci]) {
      next = g.toEdge[ci] >= 0 ? g.toEdge[ci] : g.next[ci];
    } else if (g.sink[ci] == -1) {
      next = g.next[ci];
    }
    if (next < 0) return Vec3{};
    way = AlongSurface(m.points[static_cast<std::size_t>(next)] -
                           m.points[ci], n);
  }
  const double len = Length(way);
  if (!(len > 1e-12)) return Vec3{};
  return way * (pull * kRunoffTilt / len);
}

constexpr int kShedPerStep = 3;
constexpr int kShedMostPerStep = 16;
constexpr double kShedOver = 0.25;
// Water no surface holds as one body (Settings::breakUp): a body on the
// surface bigger than kBiggestBody sheds drops the size of one that drips at
// its downhill rim, `kShedPerStep` a step, until it is one itself, whatever
// ground it lies on. Each drop shed is woken in a spare slot just past the
// rim, grows in over `kShedOver` while the body shrinks by its water, and
// merges with whatever it touches as any water does: kept from running back
// into the body for a while, it was drawn inside it and inside its
// neighbours (the user's paddle wheel, drop 572 at frame 6). Growing in from
// nothing, it is no raindrop landing and throws no crown: RainLandings takes
// only water that arrives whole. Asked once a step, after every drop has
// stepped, in the order of the slots, so the same water sheds the same way.
void ShedTooMuch(const StepContext& c, std::vector<DropState>& drops) {
  const Settings& s = c.s;
  if (!(s.breakUp > 0.0)) return;
  const double one = DetachRadius(s.edgeGrip, Length(c.world));
  if (!(one > 0.0)) return;
  const double pieceMass = MassFromRadius(one);
  int spare = c.firstSpare;
  const int count = static_cast<int>(drops.size());
  for (int i = 0; i < count; ++i) {
    DropState& d = drops[static_cast<std::size_t>(i)];
    if (d.waiting || d.falling || d.fadingOut || d.tri < 0 ||
        d.tri >= static_cast<int>(c.m.tris.size())) {
      continue;
    }
    // Too small to shed another piece is no longer shedding, so it merges
    // again: a burst ending between one and 1.145 drip sizes kept the flag
    // for good (the audit of 2026-11-24, F15).
    if (!KeepsShedding(d.radius, d.mass, one)) {
      d.shedding = false;
      continue;
    }
    const Vec3& n = c.m.normals[static_cast<std::size_t>(d.tri)];
    const Vec3 down = c.pose ? d.felt : s.gravity;
    // The line of the fold it sits on, if it sits on one, and whether that
    // fold is an inside corner. In an inside corner it sheds along the fold,
    // one each way in turn, each further out than the last, a row of drops:
    // seated on both faces a big body was a ball wedged in the corner, and
    // drawn as a fillet along it, a long blob (the user's paddle wheel,
    // 2026-09-28).
    Vec3 fold;
    bool corner = false;
    if ((d.onEdge || d.hanging) && d.edgeLocal >= 0) {
      const std::array<int, 3>& v = c.m.tris[static_cast<std::size_t>(d.tri)];
      fold = c.m.points[static_cast<std::size_t>(v[static_cast<std::size_t>((d.edgeLocal + 1) % 3)])] -
             c.m.points[static_cast<std::size_t>(v[static_cast<std::size_t>(d.edgeLocal)])];
      if (Length(fold) > 0.0) fold = Normalized(fold);
      const int other =
          c.m.neighbours[static_cast<std::size_t>(d.tri)][d.edgeLocal];
      corner = Length(fold) > 0.0 && other >= 0 &&
               Dot(n, c.m.centres[static_cast<std::size_t>(other)] -
                          c.m.centres[static_cast<std::size_t>(d.tri)]) > 0.0;
    }
    // Shedding begins past a drop and a half that drip and goes on down to
    // one.
    if (!d.shedding && !(d.radius > kBiggestBody * one)) {
      d.shedding = false;
      continue;
    }
    d.shedding = true;
    // Over the downhill rim, or behind a body that runs: shed ahead of it,
    // a running body ran into what it had shed and took it back, 123 of the
    // 138 taken back on the user's wedge. A running drop leaves water
    // behind it, and a smaller drop runs slower than the body it came from.
    Vec3 along = AlongSurface(down, n);
    const Vec3 travel = AlongSurface(d.vel, n);
    if (Length(travel) > 1e-9) along = travel * -1.0;
    const bool level = !(Length(along) > 1e-9);
    if (level) along = AnyAcross(n);
    along = Normalized(along);
    const Vec3 side = Normalized(Cross(n, along));
    // A shed drop has to land clear of the body, as the contacts measure
    // it: the body's reach, which for a lying body is its pool, and the
    // drop's own. Placed at the body's footprint instead and put back onto
    // the mesh where the straight line left it, at a fold or in a corner,
    // most were placed touching the body and merged straight back into it
    // the next step, so a body shed and took back the same water every step
    // and never came down: 628 of 1606 on the user's wedge, one body at
    // three times the size it may be for over a second (the audit of
    // 2026-09-28).
    const double pieceReach = one;
    const double clear = ContactReach(d) + pieceReach;
    const double out = 1.1 * clear;
    // Where a drop is tried: the preferred place, a row along an inside
    // corner or over the downhill rim, and then, while it lands touching
    // the body, round the body: along a fold it sits on and over the
    // downhill side, never uphill, where it would run straight back in. A
    // neighbour it lands on it merges with, as water does. None clear and
    // the body sheds nothing this step.
    // In an inside corner, a gutter everything round it runs back into, the
    // row goes on out along the fold until a place is clear of every body:
    // dropped on a neighbour there it fed it, and the gutter's water
    // gathered into one body.
    auto clearOfAll = [&](const Vec3& at) {
      for (int o = 0; o < count; ++o) {
        const DropState& e = drops[static_cast<std::size_t>(o)];
        if (o == i || e.waiting || e.falling || e.fadingOut || e.tri < 0) {
          continue;
        }
        if (Length(at - e.pos) < ContactReach(e) + pieceReach) return false;
      }
      return true;
    };
    // In a corner the row first, and where it is full, as anywhere else.
    constexpr int kRow = 32;
    const int kTries = corner ? kRow + 16 : 16;
    auto place = [&](int tried, int nth, Vec3* at, int* tri) {
      Vec3 dir;
      double far = out;
      const bool row = corner && tried < kRow;
      const int attempt = corner && !row ? tried - kRow : tried;
      if (row) {
        dir = fold * ((nth + attempt) % 2 == 0 ? 1.0 : -1.0);
        far = out + 1.1 * one * (attempt / 2);
      } else if (attempt == 0) {
        // Fanned over the downhill half of the rim, a golden turn apart.
        const double fan = 0.618034 * static_cast<double>(nth);
        const double swing = (fan - std::floor(fan) - 0.5) * 2.4;
        dir = along * Cos(swing) + side * Sin(swing);
      } else if (attempt <= 2 && Length(fold) > 0.0) {
        dir = fold * (attempt == 1 ? 1.0 : -1.0);
      } else {
        // Round the downhill half in steps of 15 degrees, or the whole way
        // round on level ground in steps of 30.
        const int k = attempt - 3;
        const double turn = level ? Radians(30.0) * k
                                  : Radians(15.0) * (k % 2 == 0 ? k : -k - 1);
        if (level ? k >= 12 : std::abs(turn) > Radians(100.0)) return false;
        dir = along * Cos(turn) + side * Sin(turn);
      }
      *at = d.pos + dir * far;
      *tri = d.tri;
      BackOntoMesh(c.m, tri, at);
      return Length(*at - d.pos) >= clear && (!row || clearOfAll(*at));
    };
    // Never down to a sliver: a body shedding its last drop's water left
    // 3e-5 mm, and the ease from its drawn size, a factor on the size it
    // has, was 64500 times it; the rain on that sliver then drew it tens of
    // metres across (platonic_test_003, slot 341, 2026-09-28). What stays is
    // at least half a drop that drips.
    // As many a step as it has too much water for, up to kShedMostPerStep:
    // three a step, pieces small at a small Scale could not keep up with a
    // body taking in a plank of water (platonic_test_005, 6.8 mm at 2.0).
    const int over = ToInt(std::ceil((d.mass - MassFromRadius(one)) / pieceMass));
    const int shedNow = std::clamp(over, kShedPerStep, kShedMostPerStep);
    for (int k = 0; k < shedNow && d.radius > one &&
                    d.mass >= 1.5 * pieceMass;
         ++k) {
      while (spare < c.spareEnd &&
             !FreeAt(c, drops[static_cast<std::size_t>(spare)], c.Now(d))) {
        ++spare;
      }
      if (spare >= c.spareEnd) {
        if (c.breakUp != nullptr) ++c.breakUp->noSpare;
        return;
      }
      DropState& p = drops[static_cast<std::size_t>(spare)];
      const int nth = d.shedCount++;
      Vec3 at;
      int tri = d.tri;
      bool clearOf = false;
      for (int attempt = 0; attempt < kTries && !clearOf; ++attempt) {
        clearOf = place(attempt, nth, &at, &tri);
      }
      if (!clearOf) {
        if (c.breakUp != nullptr) ++c.breakUp->noRoom;
        break;
      }
      if (p.openResting >= 0) {
        (*c.out)[static_cast<std::size_t>(p.openResting)].seg.t1 = c.Now(d);
      }
      Respawn(c.m, s, c.world, p);
      p.waiting = false;
      p.share = d.share;           // a piece is the water it was shed from
      p.sourceMost = d.sourceMost;
      p.local = d.local;
      p.tri = tri;
      p.pos = at;
      p.vel = Vec3{};
      p.mass = pieceMass;
      p.radius = one;
      p.shedFrom = i;
      p.SetFade(0.0, 1.0, p.local, p.local + kShedOver, false);
      // Not taken back by the body it came from while it grows in and a
      // while after: a big body on a rocking plank ran back over what it had
      // just shed, took it at once, and grew to 6 mm three pieces a step
      // (the user's platonic_test_005, frame 12).
      p.shun = i;
      p.shunUntil = p.local + 2.0 * kShedOver;
      if (c.breakUp != nullptr) ++c.breakUp->shed;
      const double was = d.DrawnRadius(d.local);
      d.mass -= pieceMass;
      d.radius = RadiusFromMass(d.mass);
      d.CloseSegments();
      d.spillTri = -1;
      d.SetFade(was / d.radius, 1.0, d.local, d.local + kShedOver, false);
    }
  }
}

// Off the surface and falling from where it stands, with the speed it has.
// On a moving mesh it falls in world space, from where the skin is at this
// moment and with the skin's speed. Where there is object below it, it may
// come down on it, and does not fade while it may; where there is none, it
// fades as it falls, exactly as every falling drop did before it could land.
void StartFalling(const StepContext& c, DropState& d) {
  d.hanging = false;
  d.falling = true;
  d.letGo = false;
  // Where it let go, on the planned mesh, before the launch moves it into
  // the world.
  d.fallTri = d.tri;
  d.fallFrom = d.pos;
  // It falls from where its middle is, a radius off the surface it leaves,
  // not from where it touched it: from there a drop off the foot of a wall
  // fell half inside the wall's plane, which drawn as the ball it is in the
  // air put half of it behind the wall.
  //
  // Off a fold under an overhang, from where it hangs drawn, under the face
  // it hangs from (SeatOnFold): from the fold's bisector instead, a drop
  // drawn hanging under a ceiling jumped out to the corner and tipped 45
  // degrees the frame it let go (the user, 2026-09-28).
  if (d.tri >= 0 && d.tri < static_cast<int>(c.m.tris.size())) {
    Vec3 off = d.edgeLocal >= 0 ? FoldNormal(c.m, d.tri, d.edgeLocal)
                                : c.m.normals[static_cast<std::size_t>(d.tri)];
    if (d.edgeLocal >= 0) {
      const bool felt = c.pose != nullptr &&
                        (d.felt.x != 0.0 || d.felt.y != 0.0 || d.felt.z != 0.0);
      const FoldSeat seat =
          SeatOnFold(c.m, d.tri, d.edgeLocal, d.pos, felt ? d.felt : c.s.gravity,
                     kSeatReach * d.radius);
      if (seat.seated) {
        d.pos = seat.pos;
        d.tri = seat.tri;
        off = seat.facing;
      }
    }
    d.pos = d.pos + off * d.radius;
  }
  if (c.pose) c.pose->Launch(c.Now(d), d.tri, &d.pos, &d.vel);
  d.CloseSegments();
  LetTrailGo(c.beads, d, c.s, c.planT0);
  d.mayLand = c.catcher != nullptr &&
              c.catcher->Up(d.pos) > c.catcher->Floor(c.Now(d)) + d.radius;
  if (d.mayLand) {
    d.dyingUntil = d.local + kLongestFall;
  } else {
    FadeWhileFalling(d, c.s);
  }
  BreakUpInAir(c, d);
}

// Comes down on the surface at `tri`, `on`, and is water on it again: a new
// run from here, and nothing of the surface it left carried over. It stands
// where it landed for the rest of the step, which is the splat taking its
// speed.
void Land(const StepContext& c, DropState& d, int drop, int tri,
          const Vec3& on, double untilLocal) {
  d.falling = false;
  d.letGo = false;
  d.mayLand = false;
  d.dyingUntil = -1.0;
  d.tri = tri;
  d.pos = on;
  d.vel = Vec3{};
  d.jumped = true;   // it came through the air, not across the surface
  d.onEdge = false;
  d.edgeLocal = -1;
  d.sinceBead = 0.0;
  d.speedLately = -1.0;
  d.owedMass = 0.0;
  d.lastBead = -1;
  d.tailBead = -1;
  d.drawnBack = 0.0;
  d.stillFrom = -1.0;
  d.wasDrawing = false;
  d.beadNo = 0;
  ++d.generation;    // a trail of its own, on dice of its own
  d.underTri = -1;
  d.spillTri = -1;
  d.overflowing = false;
  d.fillPatch = 0.0;
  // A body that sheds anew, from one and a half drops that drip: carried
  // over from before the fall it shed from 1.15 (the audit of 2026-09-28).
  d.shedding = false;
  d.pushed = false;   // a landed drop is a new body: no Runs-off hysteresis (audit F17)
  d.shedCount = 0;
  d.shedFrom = -1;
  ++c.catcher->landed;
  HoldStill(c, d, drop, untilLocal);
}

// How well this drop clings (Settings::gripVary), rolled from which drop of
// its slot it is, so it is the same however the plan was reached; the hold
// as it was while gripVary is 0.
//
// Two ways, because a drop lets go two ways. A still one hangs until its
// weight beats its hold, which `grip` scales. A running one spends all of
// its hold on sliding once it is heavier than it can hold still, and so
// fell the instant the ground faced down at all: on a sphere every drop
// with Streaks stay let go on the equator, 60 of 60 (2026-09-28). `keep` is
// the share sliding cannot spend, most drops little and a few much, so
// most still go near the line and some run on well underneath first.
struct OwnGrip {
  double grip = 1.0;
  double keep = 0.0;
};
OwnGrip GripOf(const Settings& s, int drop, const DropState& d) {
  OwnGrip out;
  if (!(s.gripVary > 0.0)) return out;
  const double u = Jitter(s.seed, drop, d.generation, 0, 2);
  out.grip = Pow(1.0 + s.gripVary, 2.0 * u - 1.0);
  const double w = Jitter(s.seed, drop, d.generation, 0, 3);
  out.keep = s.gripVary * w * w;
  return out;
}

// Letting go of the surface, which any drop can do the moment the surface
// under it turns far enough downward, whether it stopped at an edge or simply
// ran round onto the underside. Adhesion acts over the contact patch, which
// grows with the square of the radius, while the pull grows with its cube, so
// this is a SIZE and nobody has to write that size down. Returns whether the
// drop has let go, which starts its fall.
bool TryLetGo(const StepContext& c, DropState& d, int drop,
              const Vec3& underHere, bool onMeshNow) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  OwnGrip grip = GripOf(s, drop, d);
  // A source's own water clings as its Cling says: the drop out of it, and
  // a piece that is more than half its water (Source::cling).
  if (c.sourceFeel != nullptr) {
    const int k = d.source >= 0 ? d.source : (d.share > 0.5 ? d.sourceMost : -1);
    if (k >= 0 && static_cast<std::size_t>(k) < c.sourceFeel->size()) {
      const double cling = (*c.sourceFeel)[static_cast<std::size_t>(k)].cling;
      if (cling >= 1.0) return false;
      if (cling > 0.0) grip.grip /= 1.0 - cling;
    }
  }
  const LetGo asked = AskLetGo(m, s, d.tri, d.edgeLocal, underHere, onMeshNow,
                               d.radius, d.mass, grip.grip, grip.keep);
  // And it has to be there before it can fall. A drop that has just
  // been placed on an underside is still fading in, and letting it go at
  // that moment gives a falling drop of no size at all.
  //
  // Only a drop growing in from NOTHING waits, never one whose drawn size
  // is merely easing between two sizes. Refused while any ramp ran, a body
  // too big for its edge shed a drop every step, each restarting a
  // quarter-second ramp, and so never fell: on the user's wedge
  // (platonic_test_003) drops grew to 10 mm under the bottom edge and hung
  // there for the rest of the shot, 405 refusals in one plan.
  if (asked.Pulls() && !d.falling && !d.fadingOut && !d.GrowingIn(d.local)) {
    // Let go. Free fall from here, until it lands or has passed the object.
    // Only a drop the skin draws as a pendant: one hanging still, on ground
    // facing down by more than the skin's own `kHangsAsPendant`. A drop
    // running, or on flatter ground, is drawn as the head of its trail up to
    // the instant it goes, and it stays that head for the instant: drawn on
    // its own it was a lens a third the water of the head it had been.
    // Falling drops off: it shrinks away where it hangs instead, as a drop
    // being replaced does, and the slot rains anew.
    if (s.dripsVanish > 0.0) {
      ShrinkAwayWhereItStands(c, d);
      return true;
    }
    const double g = Length(s.gravity);
    const bool pendant = d.openMoving < 0 && g > 0.0 &&
                         Dot(s.gravity, underHere) / g > kHangsAsPendant;
    d.vel = Vec3{};
    StartFalling(c, d);
    d.letGo = pendant;
    ++(*c.detachCount);
    return true;
  }
  return false;
}

// A still drop draws the thread behind it back into itself: it stops
// feeding its trail, so surface tension pulls the trail in from the far
// end, bead by bead, and every bead's water ends up in the drop. Ends the
// stretch at `*until` early where `goes` says the drop is heavy enough to
// set off. Asked of a drop lying on a face and of one held on a fold or
// hanging alike: only the first drew back, so the trail behind a hanging
// drop lay whole for its whole life, 98 per cent of it a second after a
// stop against 10 on a face (the audit of 2026-09-28).
template <class Goes>
bool DrawBackTrail(const StepContext& c, DropState& d, int drop,
                   double* until, Goes&& goes) {
  const Settings& s = c.s;
  const double planT0 = c.planT0;
  std::vector<Bead>* beads = c.beads;
  if (d.stillFrom < 0.0) d.stillFrom = d.local;
  const double settled = 1.0 / kStepsPerSecond;   // a step
  bool drewBack = false;
  double& untilLocal = *until;
  if (s.trailDrawBack > 0.0 && d.tailBead >= 0 &&
      d.local >= d.stillFrom + settled) {
    const double full = s.trailLife / s.timeScale;
    double at = d.local;
    while (d.tailBead >= 0) {
      Bead& tail = (*beads)[static_cast<std::size_t>(d.tailBead)];
      const double when = planT0 + at / s.timeScale;
      // Gone already, or spoken for by a drop that ran over it. Step
      // past it for nothing: the thread is that much shorter anyway.
      if (tail.t1 <= when || tail.t1 < tail.t0 + full - 1e-9) {
        // The distance already covered is KEPT. Throwing it away here
        // loses however much had been credited when the skip happened,
        // and that is a different amount for every step size.
        d.tailBead = tail.next;
        continue;
      }
      // The last bead of a trail has the drop itself in front of it.
      const Vec3 ahead = tail.next >= 0
                             ? (*beads)[static_cast<std::size_t>(tail.next)]
                                   .pos
                             : d.pos;
      const double gap = Length(ahead - tail.pos);
      double need = (gap - d.drawnBack) / s.trailDrawBack;
      if (need < 0.0) need = 0.0;   // already past it, take it now
      if (at + need > untilLocal) {
        d.drawnBack += s.trailDrawBack * (untilLocal - at);
        break;
      }
      at += need;
      d.drawnBack = 0.0;
      // It slides in over the same short window a picked up bead does,
      // starting now. It used to end now, which put its fade before the
      // moment the thread reached it.
      double water = 0.0;
      if (!TakeBead(&tail, drop, planT0 + at / s.timeScale, c.BeadAbsorb(),
                    c.BeadAbsorb(), &water)) {
        ++(*c.retakes);
      }
      double heavier = d.mass + water;
      if (RadiusFromMass(heavier) > s.maxRadius) {
        heavier = MassFromRadius(s.maxRadius);
      }
      d.mass = heavier;
      d.radius = RadiusFromMass(heavier);
      drewBack = true;
      const int forward = tail.next;
      d.tailBead = forward;
      if (forward < 0) d.lastBead = -1;   // the thread is all gone
      // Heavy enough to set off again, and at an exact moment rather
      // than whenever a step happens to end.
      if (goes(d.radius)) {
        untilLocal = at;
        break;
      }
    }
  }
  return drewBack;
}

// The end of a still stretch, a drop resting on a face or hanging, the same
// for both: they carried two copies, and one had already lost the ramp's
// retirement once (the audit of 2026-11-24, F36). A resting drop's moving
// stretch ends here as well (`closeMoving`).
//
// The rain, over the stretch the drop actually spent resting.
//
// The stretch ends where the growth LAW changes, because one segment
// replays one curve. A drop collecting its whole patch of ground gains
// water at a steady rate, so its radius is the cube root of a straight
// line; once its own footprint is the larger of the two it is back on
// the old law and the radius is straight. Drawn from the wrong one of
// those, a drop growing 1 mm to 8 mm over one segment is 1.85 mm out at
// the middle, which is a whole small drop.
//
// A resting segment is normally extended for as long as the drop sits,
// which is what keeps a still wall to one segment a drop. A drop taking its
// thread in is growing, so that stretch has to be its own segment with its
// own ramp, or the growth would be spread over the whole rest that followed
// it: ended when the drawing starts and when it stops, and NOT every step in
// between, since the growth over a stretch of steady drawing is close enough
// to a straight line (the speed along the thread is constant and the beads
// are evenly spaced). That is not where the cost is: on the icosahedron the
// pass doubles whatever is done here, to 2.77 million segments and 6.7
// seconds, and cutting nothing at all comes to the same figure; it is the
// drops themselves, which now stop, take their thread, get heavy and set off
// again instead of sitting for the rest of the shot.
//
// A finished ramp is retired, or it would cut a fresh segment out of every
// step from here on and the plan would grow without bound; and letting go is
// refused while a ramp runs, so a hanging drop a drop merged into stayed
// hanging for good, growing from the rain.
void EndStillStretch(const StepContext& c, DropState& d, double untilLocal, bool drewBack, bool closeMoving) {
  bool lawEnds = false;
  const bool grewOnPatch = RainOnResting(c, d, &untilLocal, &lawEnds);
  d.EndSegment(c, d.openResting, untilLocal, grewOnPatch);
  if (closeMoving) d.CloseMoving();
  d.local = untilLocal;
  if (lawEnds) d.CloseResting();
  if (drewBack != d.wasDrawing) {
    d.CloseResting();
    d.wasDrawing = drewBack;
  }
  if (d.fadeFrom >= 0.0 && d.local >= d.fadeT1) {
    d.fadeFrom = -1.0;
    d.CloseResting();
  }
}

// Hanging on an edge: it does not travel, it collects, and whether it has
// grown enough to move on is decided here, because that can only change when
// something has arrived. Returns true when the edge has let go of it and the
// step carries on, false when it has been rained on to the end of the step
// and the step is over.
bool StepHanging(const StepContext& c, DropState& d, int drop,
                 double untilLocal) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  // Sitting on a fold and collecting. Two things can end that, and both
  // are a size: it grows until the fold lets it creep along, or until it
  // stops being pinned and simply runs round onto the next face.
  //
  // Asked here rather than once on arrival, because that is the whole
  // point. A drop reaching an edge is usually too small for either, so it
  // stays and gathers what arrives behind it, and only then moves on.
  // A size ramp does NOT stop it. The release below is skipped for a drop
  // that is on its way out or in free fall, which are both real reasons,
  // but a ramp is only the drawn size on its way from one value to
  // another, and a drop sitting on an edge collecting has one running
  // almost always: every drop that arrives merges into it and starts
  // another. Guarded on that, the release was never once asked, and drops
  // grew to 6 mm and more on an edge they should have gone over long
  // before. The detach test above keeps the guard, where it is about a
  // drop fading IN and letting go at no size at all.
  //
  // NOT guarded on `edgeGather` being above zero, which it was until
  // 2026-09-20. At 0 the size a drop is free at is 0, so every drop is free
  // the moment it arrives and an edge holds nothing, which is what this
  // setting's own comment in `Settings` has always said it does. The guard
  // skipped the release instead, so 0 and 1 both meant an edge that never
  // lets go, by two different routes: the artist pulled Gather down to get
  // less gathering and got the most there is. `sweep.py` found it, the two
  // ends being identical to the bit on the windowsill and on the bowl.
  if (d.edgeLocal >= 0 && !d.fadingOut && !d.falling) {
    // Grown to its share of the size that falls, so the edge has let go
    // of it. Whether it goes along the fold or round it is then not a
    // setting: it goes wherever it is pulled hardest, which on a
    // windowsill is along the edge to the low end and on a steep body is
    // over it and on down.
    // At 1 and above the edge never lets go and the water can only hang
    // there until it falls, which is what an edge did before this. Said
    // outright, because a drop CAN pass the falling size without falling
    // where the surface has only turned part of the way over.
    const double freeAt =
        s.edgeGather * DetachRadius(s.edgeGrip, Length(s.gravity));
    if (s.edgeGather < 1.0 && d.radius > freeAt) {
      double len = 0.0;
      const Vec3 along =
          FoldDirection(m, d.tri, d.edgeLocal, s.gravity, &len);
      const double onFold =
          len > 1e-12 ? Dot(s.gravity, along) * d.mass : 0.0;
      const int over =
          m.neighbours[static_cast<std::size_t>(d.tri)][d.edgeLocal];
      // What pulls it over is only the part of the far face's pull that
      // leads AWAY from the edge. In a valley the far face pulls back
      // towards the line, and counted whole that sent a drop over onto a
      // face that handed it straight back: 888 returns on the skull for 12
      // stretches along a fold. Over a ridge or a sill's front the far face
      // pulls away from the edge, and nothing there changes.
      double overThere = 0.0;
      if (over >= 0) {
        const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(d.tri)];
        const Vec3 a = m.points[static_cast<std::size_t>(v[d.edgeLocal])];
        const Vec3 b =
            m.points[static_cast<std::size_t>(v[(d.edgeLocal + 1) % 3])];
        const Vec3 far = m.centres[static_cast<std::size_t>(over)];
        const double u = Dot(far - a, b - a) / Dot(b - a, b - a);
        const Vec3 away = Normalized(far - (a + (b - a) * u));
        const double pull =
            Dot(TangentForce(m, over, s.gravity, d.mass), away);
        overThere = pull > 0.0 ? pull : 0.0;
      }
      // Along the fold only if the fold can carry it, the test the corner
      // already asks. Freed along a fold whose pull does not beat the hold,
      // a drop got no force, could not rest because it was on a fold, and
      // was never rained on because only resting and hanging drops are: it
      // stayed where it was for good, 17.9 drop-seconds on the windowsill.
      // It keeps gathering on the edge instead until the fold does carry it.
      if (onFold >= overThere) {
        if (onFold > s.holdCoeff * d.radius) {
          d.hanging = false;
          d.onEdge = true;
        }
      } else if (over >= 0 && overThere > 0.0) {
        d.tri = over;
        d.hanging = false;
        d.onEdge = false;
        d.edgeLocal = -1;
        ++(*c.edgeReturns);
      }
      if (!d.hanging) {
        d.CloseSegments();
        return true;
      }
    }
  }
  // One resting segment covers it, as for any drop that
  // is not going anywhere; how much rain reaches it is asked first, since a
  // change ends that segment.
  SkyOver(c, d);
  if (d.openResting < 0) {
    Segment& seg = d.OpenSegment(c, drop, SegmentKind::Resting);
    seg.onEdge = d.edgeLocal >= 0;
    seg.edge = d.edgeLocal;
  }
  // Its thread drawn back into it as a drop lying on a face draws its own.
  // Whether it is heavy enough to let go is asked next step, as always.
  const bool drewBack =
      DrawBackTrail(c, d, drop, &untilLocal, [](double) { return false; });
  EndStillStretch(c, d, untilLocal, drewBack, false);
  return false;
}

// Falling free: gravity, no surface, no resistance.
void StepFalling(const StepContext& c, DropState& d, int drop,
                 double untilLocal) {
  const Settings& s = c.s;
  double end = d.dyingUntil < untilLocal ? d.dyingUntil : untilLocal;
  // Gravity against the air, in the closed form the readout replays.
  // It used to be taken at one constant speed, the mean over the fall,
  // on the reasoning that over a fifth of a second nobody would see it.
  // The fall lasts `fallLife`, 0.7 s and 21 frames, and a drop letting go
  // of an overhang left at 114 mm a frame from its very first frame: it
  // read as shot off the surface rather than falling.
  Motion air = FallThroughAir(s);
  // Off the surface it feels the world's gravity, not the skin's: on a
  // moving mesh the two differ, and it is in world space by now.
  if (c.pose) air.vT = c.world * air.tau;
  // Where it comes down, asked piece by piece along the fall: a piece is
  // short enough that the arc and its chord differ by a fiftieth of a
  // millimetre.
  bool lands = false;
  bool fades = false;
  int landTri = -1;
  Vec3 landAt;
  // A drop may let go while its drawn size still eases between two sizes,
  // after a merge or a shed. The stretch ends where that ramp does, because
  // one stretch replays one straight line of size.
  if (d.fadeFrom >= 0.0 && !d.fadeSwap && d.fadeT1 > d.local && d.fadeT1 < end) {
    end = d.fadeT1;
  }
  if (d.mayLand) {
    const double piece = kFallPiece;
    for (double t = d.local; t < end && !lands && !fades;) {
      const double tn = std::min(end, t + piece);
      const Vec3 a = PosAt(d.pos, d.vel, air, t - d.local);
      const Vec3 b = PosAt(d.pos, d.vel, air, tn - d.local);
      const double w0 = c.planT0 + t / s.timeScale;
      const double w1 = c.planT0 + tn / s.timeScale;
      auto fly = [&](double w, Vec3* pos, Vec3* vel) {
        const double fell = (w - c.planT0) * s.timeScale - d.local;
        *pos = PosAt(d.pos, d.vel, air, fell);
        *vel = VelAt(d.vel, air, fell);
      };
      double along = 0.0;
      const bool hit =
          c.catcher->Moving()
              ? c.catcher->HitMoving(w0, w1, a, b, d.fallTri, d.fallFrom,
                                     d.radius, d.radius, s.timeScale, fly,
                                     &along, &landTri, &landAt)
              : c.catcher->Hit(a, b, d.fallFrom, d.radius, &along, &landTri,
                               &landAt);
      if (hit) {
        lands = true;
        end = t + (tn - t) * along;
      } else if (c.catcher->Up(b) < c.catcher->Floor(w0) &&
                 Dot(VelAt(d.vel, air, tn - d.local), c.world) >= 0.0) {
        fades = true;
        end = tn;
      }
      t = tn;
    }
  }
  if (d.openMoving < 0) {
    Segment& seg = d.OpenSegment(c, drop, SegmentKind::Moving);
    seg.v0 = d.vel;
    seg.vT = air.vT;
    seg.tau = air.tau;
    seg.falling = true;
    seg.letGo = d.letGo;
    seg.fading = !d.mayLand;
  }
  d.EndSegment(c, d.openMoving, end);
  {
    const double fell = end - d.local;
    d.pos = PosAt(d.pos, d.vel, air, fell);
    d.vel = VelAt(d.vel, air, fell);
  }
  d.local = end;
  if (d.fadeFrom >= 0.0 && !d.fadeSwap && d.local >= d.fadeT1) {
    d.fadeFrom = -1.0;
    d.CloseMoving();
    // A fall that can land nowhere fades out, from where the ease left it.
    if (!d.mayLand && d.dyingUntil > d.local) {
      d.SetFade(1.0, 0.0, d.local, d.dyingUntil);
    }
  }
  if (lands) {
    Land(c, d, drop, landTri, landAt, untilLocal);
    return;
  }
  if (d.mayLand && (fades || d.local >= d.dyingUntil)) {
    FadeWhileFalling(d, s);
    return;
  }
  if (d.local >= d.dyingUntil) {
    // Whatever it was doing, the slot now belongs to somebody else and
    // nothing is feeding the old trail.
    RetireDrop(c, d, true);
  }
}

// Held in place: rain feeds it and its thread is drawn back into it.
void StepResting(const StepContext& c, DropState& d, int drop,
                 double untilLocal, double forceLen, Grip& gripHere) {
  const Settings& s = c.s;
  // How much rain reaches it, first, since a change ends the still stretch.
  const double reaches = SkyOver(c, d);
  // Resting. Extend the open resting segment rather than starting a new
  // one, so a drop that sits for the whole range still costs one segment.
  if (d.openResting < 0) d.OpenSegment(c, drop, SegmentKind::Resting);
  // Rain keeps falling on it. Without this a drop that stops is stopped
  // for good, and since a drop is only ever replaced when it runs off the
  // surface or is absorbed, the whole wall parks itself: measured at 250
  // drops, 4 of them were still moving at frame 150 and none at frame 300.
  //
  // A drop catches rain over its footprint, which grows with the square of
  // its radius, while its volume grows with the cube. The two cancel, so
  // the radius grows at the same steady rate whatever size the drop is,
  // and the control is that rate.
  //
  // Only a resting drop is fed. A moving one is already going somewhere,
  // and feeding it would rewrite how far a drop reaches, which is a closed
  // form derived from the film alone and measured against it.
  if (s.rain > 0.0 && reaches > 0.0) {
    // The step ends exactly where the drop becomes heavy enough to go,
    // solved for rather than noticed afterwards. Checked after the fact,
    // the moment a drop starts moving lands wherever a step boundary
    // happens to be, and a path is sensitive enough to that for the
    // answer to depend on the step size, which it must not.
    const double gTan = d.mass > 0.0 ? forceLen / d.mass : 0.0;
    const double goAt = SlidingRadius(gripHere(), gTan);
    // Under whichever growth law is running, which is not a straight
    // line while the drop is collecting its whole patch of ground. The
    // stretch is ended at the crossover further down, so one law holds
    // for the whole of it.
    const double patch = PatchOf(d);
    if (goAt > d.radius) {
      // A hair past it, or the drop arrives exactly on the threshold,
      // which still counts as held, and nothing happens. When is under
      // whichever growth law is running NOW.
      const double tGo =
          d.local +
          RainTime(d.radius, goAt * (1.0 + 1e-12), patch, s) / reaches;
      if (tGo > d.local && tGo < untilLocal) untilLocal = tGo;
    }
  }

  // And the thread behind it is drawn back into it. A stopped drop stops
  // feeding its trail, so surface tension pulls the trail in from the far
  // end, bead by bead, and every bead's water ends up in the drop.
  //
  // Walked from the tail forwards, which is the whole reason a bead knows
  // what comes after it. Eaten in whole beads rather than continuously,
  // so the moment a bead goes is an exact time that does not depend on
  // the step size: a step that ends halfway between two beads leaves the
  // distance already covered on the drop and picks it up next time.
  //
  // Before the rain is added rather than after, because the drawing back
  // can end the stretch early and rain applied over the whole of it would
  // then have fed a drop for time it did not spend resting. That is a
  // silent dependence on the step size, and it showed up as the trail
  // convergence going from 1.4 cm at eight steps to 38 cm at two.
  // Gravity along the surface per unit mass, which does not change as the
  // drop takes its thread. Worked out from the mass as it grows, how far it
  // had shrunk by would depend on how many beads fell in one step.
  const double gTan = d.mass > 0.0 ? forceLen / d.mass : 0.0;
  const bool drewBack = DrawBackTrail(c, d, drop, &untilLocal, [&](double r) {
    return r > SlidingRadius(gripHere(), gTan);
  });
  EndStillStretch(c, d, untilLocal, drewBack, true);
}

// What a moving stretch opening where `d` stands now is worked out from
// (StretchInputs), all but the pull of water pouring over a lip, which is
// filled where the drop sets off pouring. `under` and `gravityPull` are the
// surface under it and the pull along it this step.
void OpenStretch(const StepContext& c, const DropState& d, int drop,
                 const Vec3& under, const Vec3& gravityPull, Grip& gripHere,
                 StretchInputs* in) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  in->radius = d.radius;
  in->under = under;

  // Sample the surface where the drop stands. One field, two effects:
  // how hard this spot holds, and which way its slope pushes.
  in->hold = gripHere();
  in->side = Vec3{};
  in->start = d.pos;
  if (s.surface > 0.0 && s.surfaceScale > 0.0) {
    const double here = Character(s, d.pos);

    // Forward differences for the slope, at a fraction of the SMALLEST
    // feature so the sample stays inside it. Stepping a fraction of the
    // big one instead would step clean over the detail and read its
    // slope as zero.
    const double h = FeatureRun(s) * 0.6;
    const Vec3 grad{
        Character(s, d.pos + Vec3{h, 0, 0}) - here,
        Character(s, d.pos + Vec3{0, h, 0}) - here,
        Character(s, d.pos + Vec3{0, 0, h}) - here};
    // Downhill in the field, flattened into the surface, and taken as a
    // DIRECTION only: the push is then a stated fraction of gravity
    // rather than whatever the difference quotient came out as.
    const Vec3& n = m.normals[d.tri];
    const Vec3 inPlane = AlongSurface(grad, n);
    if (Length(inPlane) > 0.0) {
      in->side = Normalized(inPlane) * (-s.surface * s.surfaceSteer);
    }
  }

  // A speck in reach shoves the drop round to one side of it: away from
  // the speck across the way gravity pulls, so a drop coming down onto
  // one steps out sideways and carries on down once it is clear. Dead on
  // top of one it goes whichever way that speck says, so the answer is a
  // property of the speck and not of a rounding error.
  in->speckRun = -1.0;
  if (s.speckSpacing > 0.0 && s.speckStrength > 0.0) {
    const double reach = SpeckReach(s, d.radius);
    const Speck sp = NearestSpeck(s, d.pos, reach);
    // Outside, the segment ends before it can have reached one; inside,
    // it is kept short, because the shove changes as the drop moves past.
    // The floor stops a drop that is closing in from ending a segment on
    // every step for a distance that goes to nothing.
    const double inside = 1.5 * s.speckSize;
    in->speckRun = sp.near ? inside
                           : (sp.dist - reach > inside ? sp.dist - reach
                                                       : inside);
    const Vec3& n = m.normals[d.tri];
    Vec3 down = AlongSurface(gravityPull, n);
    // On a surface facing straight up nothing pulls a drop anywhere, so
    // there is no "round to one side" to be shoved.
    if (sp.near && Length(down) > 0.0) {
      down = Normalized(down);
      Vec3 off = d.pos - sp.at;
      off = AlongSurface(off, n);
      off = AlongSurface(off, down);
      Vec3 side;
      if (Length(off) > 1e-3 * reach) {
        side = Normalized(off);
      } else {
        side = Normalized(Cross(n, down)) * (sp.left ? 1.0 : -1.0);
      }
      in->side =
          in->side + side * (SpeckShove(s, d.radius) * sp.weight);
    }
  }

  // And drawn sideways onto water that is already there, which is what
  // bundles traffic into a track instead of leaving every drop to wander
  // alone. Sideways only, because the wettest ground near a running drop
  // is where it has just been, and an unrestricted pull drags it back up
  // its own trail for ever. Scaled by how steep the gradient is, because
  // a direction alone gives a barely wetter spot the same full shove as
  // a soaking one. Both were learned from the attempt that had to go.
  if (s.wetSteer > 0.0) {
    Vec3 slope;
    c.wet->Sample(d.pos, c.Now(d), drop, nullptr, &slope);
    const Vec3& nrm = m.normals[d.tri];
    Vec3 flat = AlongSurface(slope, nrm);
    const Vec3 along = Length(d.vel) > 0.0 ? Normalized(d.vel)
                                           : Normalized(gravityPull);
    flat = AlongSurface(flat, along);
    // The gradient points away from water, so the pull is the other way.
    // Made dimensionless by the reach, so it reads as how much wetter it
    // is one reach away rather than as a slope in units of per metre,
    // which is always large and would clamp to a full shove every time.
    double strength = Length(flat) * c.wet->reach;
    if (strength > 1.0) strength = 1.0;
    if (strength > 0.0) {
      // The gradient points UPHILL in wetness, which is towards the
      // water, so this adds. Subtracting pushed drops off every track
      // they met and measurably spread them out.
      in->side =
          in->side + Normalized(flat) * (s.wetSteer * strength);
    }
  }

  // A drop just setting off has no heading of its own yet, so take the
  // one gravity is about to give it.
  in->heading =
      Length(d.vel) > 0.0 ? Normalized(d.vel) : Normalized(gravityPull);
}

// Running over the surface or along a fold, for one stretch of path.
void StepMoving(const StepContext& c, DropState& d, int drop,
                double untilLocal, const Vec3& under,
                const Vec3& gravityPull, Grip& gripHere, int& nowhere,
                bool& putBack) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  const double planT0 = c.planT0;
  std::vector<TaggedSegment>* out = c.out;
  std::vector<Bead>* beads = c.beads;
  d.CloseResting();
  d.stillFrom = -1.0;

  // An open segment keeps the trajectory it was opened with. A closed one
  // takes the drop's size as it is now.
  if (d.openMoving < 0) {
    OpenStretch(c, d, drop, under, gravityPull, gripHere, &d.motion);
  }

  // The surface resists a running drop as well as a resting one, opposing
  // whichever way it is going. This is what lets a drop come to a stop
  // rather than merely settling at a slower speed.
  const Vec3 heading = d.motion.heading;
  const Vec3 drive = gravityPull + d.motion.side * Length(gravityPull);
  const double rub = d.motion.hold * s.holdDynamic * d.motion.radius;
  const double pull = Length(drive);
  // How much of the steadying this drop gets, which is the ONE switch:
  // everything below hangs off it, so at zero the force is the force it
  // always was, to the bit.
  //
  // Small drops get it and big ones keep what they had. The swing is size
  // selective by itself, because a drop is pulled by its volume and held by
  // its width, so a big one is never near the balance where it happens:
  // measured, small drops turn 38.7 degrees a frame and big ones 3.8, and
  // that 3.8 reads as a meander worth keeping. A switch with a short blend
  // across, not a slope, and the reason is measured: see holdSteadyUpTo.
  double steady = s.holdSteady;
  if (steady > 0.0 && s.radiusMean > 0.0) {
    const double big = s.holdSteadyUpTo * s.radiusMean;
    const double band = big * 0.25;
    const double u =
        band > 0.0 ? (big + band - d.motion.radius) / (2.0 * band) : 0.0;
    steady *= Smoothstep01(u);
  }

  bool held = false;
  Vec3 force;
  if (steady <= 0.0) {
    force = drive - heading * rub;
  } else {
    // Which way the resistance pushes back: the way the drop is going, the
    // way it is being pulled, or somewhere between the two. See holdSteady.
    const Vec3 mix = heading * (1.0 - steady) +
                     (pull > 0.0 ? drive * (steady / pull) : Vec3{});
    const Vec3 against = Length(mix) > 0.0 ? Normalized(mix) : heading;
    // It can cancel the pull along that direction and no more. Taking more
    // leaves a force pointing backwards along the way the drop is going,
    // which is the swing itself.
    const double offered = Dot(drive, against);
    const double bite = rub < offered ? rub : (offered > 0.0 ? offered : 0.0);
    force = drive - against * bite;
    // And once the pull no longer beats the resistance at all, the drop is
    // going nowhere: it coasts out this stretch and is parked. Only where
    // the steadying is actually in charge; a drop it was withheld from
    // stops the way it always did.
    if (steady > kSteadyInCharge && !(pull > rub)) {
      force = Vec3{};
      held = true;
    }
  }

  // On a fold the only place the drop can go is along the fold, so the
  // pull is asked about that one direction and the force points nowhere
  // else. A mesh edge is straight, so this holds still for the whole of it
  // and the stretch ends at the far vertex: the segment constancy rule is
  // met by the shape of the problem rather than by care.
  double foldLeft = -1.0;
  int foldGoal = -1;
  if (d.onEdge && d.edgeLocal >= 0) {
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(d.tri)];
    const Vec3 a = m.points[static_cast<std::size_t>(v[d.edgeLocal])];
    const Vec3 b =
        m.points[static_cast<std::size_t>(v[(d.edgeLocal + 1) % 3])];
    double len = 0.0;
    const Vec3 along =
        FoldDirection(m, d.tri, d.edgeLocal, s.gravity, &len);
    if (len > 1e-12) {
      // On the fold, every step and not only when it sets off.
      //
      // It arrives on the line, but water on a fold is water that other
      // water runs into, and a merge places the survivor BETWEEN the two
      // drops, which is beside the line. Left there, the next stretch sets
      // off along the fold from beside the fold and the water walks away
      // from the triangle it names, off the mesh and on through the air.
      // Measured on the windowsill before this: nineteen stretches up to
      // 5.9 mm clear of their own triangle, seventeen of them on a fold.
      {
        // Projected onto the edge as the MESH has it, from a to b. The
        // direction above has already been turned downhill, and walking
        // from a along a turned direction leaves the edge instead of
        // landing on it, which made this worse rather than better.
        const Vec3 line = (b - a) * (1.0 / len);
        double u = Dot(d.pos - a, line);
        if (u < 0.0) u = 0.0;
        if (u > len) u = len;
        d.pos = a + line * u;
        // And its velocity along it. A merge hands the survivor the other
        // drop's momentum laid into its triangle's plane, not onto the fold,
        // so it set off across the line: the readout drew it drifting up to
        // 3.3 mm off the fold and the next stretch put it back on, on 157 of
        // 840 stretches along a fold on the windowsill at the shipped
        // settings (the audit of 2026-09-21). Placed on the line, it has to
        // move along it.
        d.vel = line * Dot(d.vel, line);
      }
      const std::array<int, 3>& vv = m.tris[static_cast<std::size_t>(d.tri)];
      const bool toB = Dot(b - a, s.gravity) > 0.0;
      const Vec3 goal = toB ? b : a;
      foldGoal = toB ? vv[(d.edgeLocal + 1) % 3] : vv[d.edgeLocal];
      foldLeft = Dot(goal - d.pos, along);
      if (foldLeft < 0.0) foldLeft = 0.0;
      const double foldDrive =
          Dot(s.gravity, along) * MassFromRadius(d.motion.radius);
      const double foldHold = s.holdCoeff * d.motion.radius;
      force = along * (foldDrive > foldHold ? foldDrive - foldHold : 0.0);
    }
  }

  const Motion mo = MotionOnTri(force, MassFromRadius(d.motion.radius),
                                s.dragPerRadius * d.motion.radius);
  const double remaining = untilLocal - d.local;
  // A drop on a fold sits exactly on the boundary of its triangle, so
  // asking when it leaves that triangle answers now and stalls the walk.
  // What ends its stretch is reaching the far end of the fold instead.
  const double exitDt =
      d.onEdge ? remaining
               : FindExitTime(m, d.tri, d.pos, d.vel, mo, remaining);
  double dt = exitDt;
  bool atVertex = false;
  if (d.onEdge && foldLeft >= 0.0) {
    const double toEnd = TimeToReach(d.pos, d.vel, mo, d.pos, foldLeft, dt);
    if (toEnd < dt) {
      dt = toEnd;
      atVertex = true;
    }
  }

  // What happens at the far corner of a fold, in one place.
  //
  // Two things reach it: an ordinary arrival with a stretch of travel
  // behind it, and a drop already standing exactly on the corner with
  // nothing left to travel. The second used to fall through to the escape
  // below, which moves a drop by the whole rest of the step and checks no
  // boundary at all. On a face that is harmless because there is a triangle
  // to leave; on a fold there is nothing to stop it, and the water left the
  // mesh and flew on along the line of the edge. Measured on the
  // windowsill: nineteen stretches of path began up to 5.9 mm away from the
  // triangle they name, and none at all with edge running off.
  auto atCorner = [&](int goal) {
    d.vel = Vec3{};
    d.CloseSegments();
    // Placed exactly on the corner rather than wherever the arithmetic
    // landed, so the next stretch measures its length from the same point
    // the mesh does.
    if (goal >= 0) d.pos = m.points[static_cast<std::size_t>(goal)];
    int onTri = -1, onLocal = -1;
    bool carriesOn = false;
    if (FoldOnFrom(m, s, goal, &onTri, &onLocal)) {
      double len = 0.0;
      const Vec3 along = FoldDirection(m, onTri, onLocal, s.gravity, &len);
      if (len > 1e-12) {
        if (Dot(s.gravity, along) * d.mass > s.holdCoeff * d.radius) {
          d.tri = onTri;
          d.edgeLocal = onLocal;
          carriesOn = true;
        }
      }
    }
    if (!carriesOn) {
      // No fold carries on downhill. Either the surface has turned back and
      // the water can go on over a face, which closes the cycle, or it has
      // arrived at a low point and stays.
      int ontoTri = -1;
      d.onEdge = false;
      if (FaceOnFrom(m, s, goal, d.tri, d.radius, &ontoTri)) {
        d.tri = ontoTri;
        // And it is not on that fold any more. The number is an index from
        // 0 to 2 into a triangle, so left behind it silently names a
        // DIFFERENT edge of the new one, and the water then sets off along
        // a line that has nothing to do with where it is standing.
        d.edgeLocal = -1;
        ++(*c.edgeReturns);
      } else {
        d.hanging = true;
      }
    }
  };

  // The character was sampled where this segment opened, so the segment
  // must not outrun the feature it came from. Ended at an exact distance
  // from that point: as a distance it does not depend on the mesh, and
  // solved for rather than checked after the fact, it does not depend on
  // the step either. Without that the wander diverges between step sizes,
  // because a meander amplifies the smallest difference in path.
  bool ranPastFeature = false;
  double featureRun = -1.0;
  if (s.surface > 0.0 && s.surfaceScale > 0.0) featureRun = FeatureRun(s);
  if (d.motion.speckRun > 0.0 &&
      (featureRun < 0.0 || d.motion.speckRun < featureRun)) {
    featureRun = d.motion.speckRun;
  }
  if (featureRun > 0.0) {
    const double tCap =
        TimeToReach(d.pos, d.vel, mo, d.motion.start, featureRun, dt);
    if (tCap < dt) {
      dt = tCap;
      ranPastFeature = true;
    }
  }


  // If resistance now beats gravity along the heading, the drop is going to
  // halt. Work out when, in one dimension along that heading, and end the
  // stretch exactly there.
  bool halts = held;
  const double speedNow = Dot(d.vel, heading);
  const double speedEnd = Dot(mo.vT, heading);
  if (speedEnd < 0.0 && speedNow > 0.0 && mo.tau > 0.0) {
    const double tStop =
        mo.tau * Log((speedNow - speedEnd) / (-speedEnd));
    if (tStop >= 0.0 && tStop < dt) {
      dt = tStop;
      halts = true;
    }
  }

  // Standing exactly on the corner already, with nothing to travel. That
  // is an arrival and not a step, so it is handled as one.
  //
  // It covers no ground, so it counts as a crossing that went nowhere. At
  // the low point of a fold whose face leads straight back onto it, the
  // corner hands the drop to the face, the face hands it back to the fold,
  // the fold lets it go at the corner again, all in one instant for ever;
  // it was a drop running past the corner off the mesh that used to end it.
  // Past the same limit the drop hangs there for the rest of the step, which
  // is what a drop at the low point of a fold does.
  if (!(dt > 0.0) && d.onEdge && foldGoal >= 0) {
    if (++nowhere > kMostCrossingsInPlace) {
      ++(*c.creaseCount);
      d.vel = Vec3{};
      d.hanging = true;
      d.CloseSegments();
      Segment& seg = d.OpenSegment(c, drop, SegmentKind::Resting);
      seg.onEdge = true;
      seg.edge = d.edgeLocal;
      d.EndSegment(c, d.openResting, untilLocal);
      d.local = untilLocal;
      return;
    }
    atCorner(foldGoal);
    return;
  }

  // In a valley the fold test does not take for one: the face on either
  // side pulls the drop back across the edge onto the other, so it goes back
  // and forth on the line, or stands on it leaving at once, and was held there step after
  // step for the rest of the shot while both faces pulled it downhill. Drop
  // 202 on the skull, 4147 segments nearly all of them this. The line itself
  // is the way the water can go, and water on a line is what the fold
  // machinery is for, so the drop is handed to it as a drop meeting an
  // overhang is: it gathers there, and runs along the edge or on over a face
  // wherever the pull is strongest. Asked only where the walk has given up,
  // which no healthy crossing reaches, so nothing that walks is touched; and
  // once a step, since handed back onto a face within the same step it
  // would be handed over again for ever.
  auto toValley = [&](int edge, const Vec3& near) {
    if (d.onEdge || edge < 0 || nowhere >= kHandedToValley) return false;
    const int other = m.neighbours[static_cast<std::size_t>(d.tri)][edge];
    if (other < 0) return false;
    const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
    const Vec3& no = m.normals[static_cast<std::size_t>(other)];
    // A valley: the two faces lean together, however narrow the groove. On
    // the skull it is a crack whose faces stand 140 degrees apart, and water
    // runs along a crack. Or a ridge both faces push the drop onto: on the
    // cube's upright edges a drop steered sideways crossed back and forth in
    // ever shorter steps, 281 crossings moving 1 mm (drop 115, the audit of
    // 2026-09-28), and the line was the way it could go there too. A ridge
    // either face pulls the drop off is not one, and is left to the give-up
    // below.
    const Vec3 pullHere = AlongSurface(mo.vT, n);
    const Vec3 across = m.centres[static_cast<std::size_t>(other)] -
                        m.centres[static_cast<std::size_t>(d.tri)];
    const bool valley = Dot(n - no, across) > 0.0;
    const bool squeezed = Dot(pullHere, across) > 0.0 &&
                          Dot(AlongSurface(mo.vT, no), across) < 0.0;
    if (!valley && !squeezed) return false;
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(d.tri)];
    const Vec3 a = m.points[static_cast<std::size_t>(v[edge])];
    const Vec3 b = m.points[static_cast<std::size_t>(v[(edge + 1) % 3])];
    // Pulled along the line as well as across it: a valley that runs
    // downhill, not a pit the drop has already reached the bottom of.
    if (!(std::fabs(Dot(pullHere, Normalized(b - a))) > 0.05 * Length(pullHere))) {
      return false;
    }
    const double u =
        std::clamp(Dot(near - a, b - a) / Dot(b - a, b - a), 0.0, 1.0);
    // And with somewhere to go along it: downhill of where it stands, by more
    // than a rounding. At the low end the valleys of a pit meet and the drop
    // is at the bottom; handed to one of them it was handed to the next the
    // following step, drawn on another edge each frame, and `--glitches` on
    // the skull tripled.
    const double downhillEnd = Dot(b - a, c.s.gravity) > 0.0 ? 1.0 : 0.0;
    if (std::fabs(downhillEnd - u) * Length(b - a) < 0.25 * d.radius) {
      return false;
    }
    d.pos = a + (b - a) * u;
    d.vel = Vec3{};
    d.CloseSegments();
    d.hanging = true;
    d.edgeLocal = edge;
    nowhere = kHandedToValley;
    return true;
  };

  // A stretch that can make no progress. Nearly always the drop stands a
  // rounding outside its own triangle, so the walk finds it leaving at once:
  // 340 times on the standard wall. This used to move it on in a straight
  // line along its plane for the rest of the step, writing nothing down, and
  // next step it was still outside and went on again, which flew drops off
  // the surface for good, up to 66 mm on the wall and metres on the
  // windowsill. It is put back on the surface instead and the step carries
  // on, as a crossing that goes nowhere already does; if that cannot help,
  // it holds still for the rest of the step and is asked again next step.
  if (!(dt > 0.0)) {
    ++(*c.strandedCount);
    if (!putBack && !d.onEdge && BackOntoMesh(m, &d.tri, &d.pos)) {
      putBack = true;
      const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
      d.vel = AlongSurface(d.vel, n);
      d.CloseMoving();
      return;
    }
    if (toValley(ExitEdge(m, d.tri, PosAt(d.pos, d.vel, mo, 1e-6)), d.pos)) {
      return;
    }
    HoldStill(c, d, drop, untilLocal);
    return;
  }

  const Vec3 pEnd = PosAt(d.pos, d.vel, mo, dt);
  const Vec3 vEnd = VelAt(d.vel, mo, dt);
  const double drawnStart = d.DrawnRadius(d.local);

  // Water that is already lying there gets picked up rather than driven
  // over. This is the only thing that ever removes a bead, and it is why a
  // trail can be left to lie: nothing has to guess how long water survives
  // on a wall, because the next drop along decides.
  //
  // Sampled at several points across the stretch, not only at its end. A
  // fast drop covers several bead gaps in one step, and a single sample
  // would step over most of what it crossed.
  if (s.trailPickup > 0.0) {
    const double dx = Length(pEnd - d.pos);
    const double reach = d.radius * s.trailPickup;
    const double fullBody =
        s.breakUp > 0.0 ? kBiggestBody * DetachRadius(s.edgeGrip, Length(c.world)) : 0.0;
    int samples = ToInt(dx / (reach > 0.0 ? reach : 1.0)) + 1;   // a reach of next to nothing
    if (samples > kPickupSamples) samples = kPickupSamples;
    for (int k = 1; k <= samples; ++k) {
      const Vec3 at = d.pos + (pEnd - d.pos) *
                                  (static_cast<double>(k) / samples);
      const double when = planT0 + (d.local + dt * k / samples) /
                                       s.timeScale;
      c.grid->TakeNear(*beads, at, reach, drop, [&](int index) {
        Bead& got = (*beads)[static_cast<std::size_t>(index)];
        if (got.t1 <= when) return true;   // already gone by itself
        if (got.t0 > when) return false;  // and not there yet either
        // Drawn back into its drop already, which leaves it in this grid: a
        // drop hanging on an edge draws its thread in, and one running past
        // asked for those beads again, 150 times on the user's
        // platonic_test_004. Taken water is not there to take.
        if (got.takenBy >= 0) return true;
        // A streak that stays keeps its water, as the drop that laid it
        // did, so water crossing it passes over. Taken, it was water nobody
        // paid for: the cube at Streak length 50 went from 12 to 38 ml and
        // rising, and every crossing cut a gap in the streak it crossed.
        if ((s.trailKeepsWater > 0.0 || c.Stays(got.drop)) && got.mist < 0) return false;
        // A body over what one may be takes nothing in, as it merges with
        // nothing (ResolveContacts).
        if (fullBody > 0.0 && d.radius > fullBody) return false;
        // It slides into the drop over the same short window an absorbed
        // drop uses, so it goes rather than blinks. Water a drop drew back
        // into itself is still where this can find it, and is not there.
        double water = 0.0;
        if (!TakeBead(&got, drop, when, c.BeadAbsorb(), c.BeadAbsorb(),
                      &water)) {
          ++(*c.retakes);
          return true;
        }
        // Rain puts it back somewhere. Not here: landing one adds to the
        // very list `got` points into.
        if (got.mist >= 0) c.mistTaken->push_back(index);
        MixSource(d, water, got.share, got.source);
        const double grown = RadiusFromMass(d.mass + water);
        d.radius = grown < s.maxRadius ? grown : s.maxRadius;
        d.mass = MassFromRadius(d.radius);
        return true;
      });
    }
  }

  // What the drop leaves behind. A film of constant thickness costs mass in
  // proportion to the width it wets, which is the drop's own width, and
  // that is what makes the square of the radius fall linearly with
  // distance. Nothing here is a stopping rule: it stops because it runs out.
  if (s.trailFilm > 0.0) {
    const double dx = Length(pEnd - d.pos);
    if (dx > 0.0) {
      const double before = d.radius;
      // Patches that grip harder keep more of it and slippery ones less, by
      // at most half either way. Let run to nothing, a slippery patch laid
      // beads of almost no water beside full ones on the same thread, and
      // that step in width is what flickers as the thread parts: glitches
      // on the wall rose 1.4 to 2.5 times over four showers.
      double film = s.trailFilm;
      if (s.surfaceFilm > 0.0) {
        double k = 1.0 + kFilmSwing * s.surfaceFilm * Character(s, d.pos);
        if (k < 1.0 - kFilmSwing) k = 1.0 - kFilmSwing;
        film *= k;
      }
      double r2 = before * before - (film / kPi) * dx;
      if (r2 < 0.0) r2 = 0.0;
      double after = std::sqrt(r2);
      // Bled dry. Let it go rather than leaving a drop of nothing behind:
      // several things are conditioned on a drop having a size, and they
      // all stop working on one that has none.
      const double spent =
          SlidingRadius(s.holdCoeff, Length(s.gravity)) * kBledDry;
      if (after < spent) after = spent;
      d.owedMass += MassFromRadius(before) - MassFromRadius(after);
      // Keeping its water, it lays the same trail and stays its size.
      if (!(s.trailKeepsWater > 0.0)) {
        d.radius = after;
        d.mass = MassFromRadius(after);
      }
      d.sinceBead += dx;
      if (s.threadBySpeed > 0.0 && dt > 0.0) {
        // Smoothed over a tenth of a second, kThreadSpeedWindow. Taken fresh
        // after a pause longer than that, so a drop setting off from rest is
        // not carried at a speed it had before. On the simulated clock, so
        // slow motion holds its threads as long as Speed 1 does (the audit
        // of 2026-09-29): read in displayed seconds, a thread at Speed 0.25
        // lived 1.0 s where it lived 1.6 at Speed 1.
        const double seen = dt;
        const double now = d.local + dt;
        const double speed = dx / seen;
        if (d.speedLately < 0.0 ||
            now - seen - d.speedLatelyAt > kThreadSpeedWindow) {
          d.speedLately = speed;
        } else {
          d.speedLately +=
              (speed - d.speedLately) * (1.0 - Exp(-seen / kThreadSpeedWindow));
        }
        d.speedLatelyAt = now;
      }

      // Laid out ALONG the stretch, not once at the end of it. A fast
      // drop can cover several bead gaps between one contact check and the
      // next, and dropping a single bead for all of it left holes the
      // trail could not bridge: gaps of 22 mm where the spacing is 7.
      const double gap = s.trailSpacing * before;
      if (gap > 0.0) {
        for (;;) {
          // Each bead draws its own dice from its own number rather than
          // from the drop's stream, so turning the jitter off reproduces
          // the tidy trail exactly and no other dice are shifted.
          const double roll =
              (Jitter(s.seed, drop, d.generation, d.beadNo, 0) * 2.0 - 1.0) *
              s.trailVary;
          const double spacing = gap * (1.0 + roll);
          if (d.sinceBead < spacing || d.owedMass <= 0.0) break;

          // How far back along this stretch the bead belongs.
          const double back = d.sinceBead - spacing;
          const double along = dx > 0.0 ? 1.0 - back / dx : 1.0;
          const double u = along < 0.0 ? 0.0 : (along > 1.0 ? 1.0 : along);
          const double share = spacing / d.sinceBead;

          Bead bead;
          bead.share = static_cast<float>(d.share);
          bead.source = d.sourceMost;
          bead.tri = d.tri;
          bead.pos = d.pos + (pEnd - d.pos) * u;
          bead.t0 = planT0 + (d.local + dt * u) / s.timeScale;
          bead.t1 = bead.t0 + s.trailLife / s.timeScale;
          bead.radius = RadiusFromMass(d.owedMass * share);
          bead.track = before;
          bead.prev = d.lastBead;
          bead.drop = drop;
          bead.jitter =
              s.trailVary > 0.0
                  ? 1.0 + (Jitter(s.seed, drop, d.generation, d.beadNo, 1) *
                               2.0 -
                           1.0) *
                              s.trailVary
                  : 1.0;
          // A fast drop's thread holds longer and a slow one's parts
          // sooner. The speed is the stretch's own, in simulated seconds,
          // so it is the same at every Speed; speedSlow and speedFast are
          // what it is at Speed 1.
          double life = s.filamentLife;
          if (s.threadBySpeed > 0.0 && d.speedLately >= 0.0) {
            life *= 1.0 + s.threadBySpeed *
                              (2.0 * SpeedShare(d.speedLately, s) - 1.0);
          }
          const double soaked = c.wet->Wetness(bead.pos, bead.t0, -1);
          bead.linkUntil = soaked >= s.ribbonWetness
                               ? bead.t1
                               : bead.t0 + life / s.timeScale;
          d.lastBead = static_cast<int>(beads->size());
          // The bead before it stays joined at least until this one
          // exists. Without that, a drop slower than the thread ages has a
          // stretch with no thread at all every time it travels from one
          // bead to the next, and the trail blinks on and off behind it at
          // the rate it is laying them. There is water between them: the
          // drop put it there on its way past.
          if (bead.prev >= 0 &&
              bead.prev < static_cast<int>(beads->size())) {
            Bead& earlier = (*beads)[static_cast<std::size_t>(bead.prev)];
            // Only ever holds an existing link, never invents one, so
            // turning threads off still leaves nothing but beads.
            //
            // By at most a thread's life past where it would have parted: a
            // drop hanging on the cube's top edge for 6.5 s held its last
            // link that long, and the preview, which plans only so far
            // ahead of the frame (DrawLooksAhead), drew it parted where the
            // bake drew it whole (the audit of 2026-09-28).
            if (earlier.drop == drop && earlier.linkUntil > earlier.t0 &&
                bead.t0 > earlier.linkUntil &&
                bead.t0 <= earlier.linkUntil + s.filamentLife / s.timeScale) {
              earlier.linkUntil = bead.t0;
            }
            earlier.next = static_cast<int>(beads->size());
          }
          if (d.tailBead < 0) {
            d.tailBead = static_cast<int>(beads->size());
            d.drawnBack = 0.0;
          }
          c.grid->Add(static_cast<int>(beads->size()), bead.pos);
          beads->push_back(bead);
          c.wet->Add(bead, drop);

          d.owedMass -= d.owedMass * share;
          d.sinceBead -= spacing;
          ++d.beadNo;
        }
      }
    }
  }

  // Emitted after the trail has taken its share, so the segment's end size
  // is the size the drop actually leaves this stretch with.
  const double drawnEnd = d.DrawnRadius(d.local + dt);
  if (d.openMoving >= 0) {
    // Same triangle, same trajectory: the step boundary is not an event.
    (*out)[d.openMoving].seg.t1 = planT0 + (d.local + dt) / s.timeScale;
    SetEndRadius(&(*out)[d.openMoving].seg, drawnEnd, d.Swapping());
  } else {
    Segment& seg = d.OpenSegment(c, drop, SegmentKind::Moving);
    seg.t1 = planT0 + (d.local + dt) / s.timeScale;
    seg.v0 = d.vel;
    seg.vT = mo.vT;
    seg.tau = mo.tau;
    seg.radius = drawnStart;
    SetEndRadius(&seg, drawnEnd, d.Swapping());
    seg.onEdge = d.onEdge;
    seg.edge = d.onEdge ? d.edgeLocal : -1;
  }

  // Once the size or the heading has drifted far enough that the trajectory
  // no longer describes the drop, or it has run as far as its character and
  // specks were good for, the segment has to end.
  if (d.openMoving >= 0) {
    const bool drifted = d.motion.Drifted(s, d.radius, vEnd);
    if (drifted || ranPastFeature) d.CloseMoving();
  }

  d.local += dt;
  if (halts) {
    // Come to rest. The resting branch takes over from here and will keep
    // it there unless something arrives to move it.
    d.pos = pEnd;
    d.vel = Vec3{};
    d.CloseMoving();
    return;
  }
  if (d.onEdge && atVertex) {
    atCorner(foldGoal);
    return;
  }
  // A stretch cut short for any reason other than reaching an edge has not
  // reached one, and must not be read as having left the mesh. Getting this
  // wrong replaced a drop every time the character cap ended a segment.
  if (dt < exitDt) {
    d.pos = pEnd;
    d.vel = vEnd;
    return;
  }
  if (d.local >= untilLocal) {
    d.pos = pEnd;
    d.vel = vEnd;
    // A segment stops at the end of a ramp so the size stays exact. Retire
    // the ramp with it, or it would cut a fresh segment out of every step
    // from here on and the plan would grow without bound.
    if (d.fadeFrom >= 0.0 && d.local >= d.fadeT1) {
      d.fadeFrom = -1.0;
      d.CloseMoving();
    }
    return;
  }

  // It left the triangle. Nudge past the boundary to pick the edge.
  const Vec3 pJustOut = PosAt(d.pos, d.vel, mo, dt + 1e-9 + dt * 1e-9);
  int edge = ExitEdge(m, d.tri, pJustOut);
  if (edge < 0) edge = ExitEdge(m, d.tri, pEnd);

  // Leaving through a corner, where no one edge is the way out. That is not
  // the edge of the object, and read as one the drop fell through the floor:
  // measured in the bowl, every pool that settled on its lowest point, where
  // six triangles meet, fell off it the moment it moved. It goes on over
  // whichever triangle round there it is nearest, and a corner it cannot
  // leave is held like any other crossing that goes nowhere.
  if (edge < 0) {
    if (++nowhere > kMostCrossingsInPlace) {
      ++(*c.creaseCount);
      HoldStill(c, d, drop, untilLocal);
      return;
    }
    int onto = d.tri;
    Vec3 at = pJustOut;
    BackOntoMesh(m, &onto, &at);
    const Vec3& n = m.normals[static_cast<std::size_t>(onto)];
    d.pos = at;
    d.vel = AlongSurface(vEnd, n);
    d.tri = onto;
    d.CloseMoving();
    return;
  }
  const int next = m.neighbours[d.tri][edge];

  // An overhang is not a new idea: it is a fold that has turned so far from
  // gravity that water will not follow it round. Measured on how much more
  // the next face points away from the pull than this one does.
  if (next >= 0 && s.edgeAngle > 0.0) {
    const Vec3 down = Normalized(s.gravity);
    // A fold only where the triangles AND the water agree on one, so a
    // speck of a scan lying at an angle is not an overhang to a drop bigger
    // than it. The triangles are asked first because they cost nothing,
    // and on a fine mesh the water is asked at every crossing otherwise:
    // a quarter of the whole pass on a flat wall of 1.6 mm triangles.
    if (FoldBothAgree(m, s, d.tri, next, down, pEnd, d.motion.radius, &under)) {
      // A fold. The drop cannot follow the face round it, but it can still
      // go ALONG it, so that is the direction to ask about. If the pull
      // there beats the hold it runs; if it does not it hangs on the corner
      // exactly as it always did, which is what a level fold gives for
      // every drop on it.
      d.pos = pEnd;
      d.vel = Vec3{};
      d.CloseSegments();
      // Held by the edge, and it stays held until it has grown to its
      // share of the size that falls. Whatever it does next is decided
      // there, in one place, rather than here as well.
      d.hanging = true;
      d.edgeLocal = edge;
      return;
    }
  }

  if (next < 0) {
    // Ran off the surface, over an edge with nothing beyond it. It falls
    // from there with the speed it had, fading as it goes, exactly as a
    // drop letting go of an overhang does; the slot is refilled when it has
    // gone, so the count still holds.
    //
    // It used to carry on in a straight line in the plane of the face it
    // left, shrinking over spawnFade: on an open wall a drop slid 15 mm on
    // down through the air below the edge, still dragging its streak, and
    // the streak let go of it with a jump when it had shrunk to nothing.
    // With Falling drops off it shrinks away at the edge instead.
    if (s.spawnFade > 0.0 && !(s.dripsVanish > 0.0)) {
      d.pos = pEnd;
      d.vel = vEnd;
      StartFalling(c, d);
    } else if (s.dripsVanish > 0.0) {
      d.pos = pEnd;
      ShrinkAwayWhereItStands(c, d);
    } else {
      RetireDrop(c, d, true);
    }
  } else if (CrossedNowhere(d, pEnd) && ++nowhere > kMostCrossingsInPlace) {
    ++(*c.creaseCount);
    // Off its own triangle is one way to get here, and one this walk can
    // get out of: put it back on the surface and carry on from there. Only
    // here and not at every step, because a drop a rounding error outside
    // its triangle is harmless and moving it would move every path.
    if (!putBack && !d.onEdge && BackOntoMesh(m, &d.tri, &d.pos)) {
      putBack = true;
      const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
      d.vel = AlongSurface(d.vel, n);
      d.CloseMoving();
      nowhere = 0;
      return;
    }
    if (toValley(edge, pEnd)) return;
    // Going round in a circle on one point. See CrossedNowhere.
    //
    // The rest of the step is given up rather than the drop being moved or
    // held anywhere, because whatever the water is doing here, this walk
    // cannot work it out and another eight goes at it will not either. Next
    // step it starts again from the same place with a fresh budget, so the
    // cost is bounded at nine crossings a drop a step instead of a million,
    // and nothing about where the water goes is decided here.
    //
    // Eight rather than one: a drop threading a corner can cross two
    // triangles in a row without covering any ground, and that is honest
    // travel. Measured, no healthy case reaches three.
    //
    // Putting it ON the edge was tried first, on the reasoning that a drop
    // standing on a line it cannot leave is exactly what the fold machinery
    // is for. It is a behaviour change and eleven tests said so: drops that
    // should have run to the bottom of the wall stopped on the grid lines
    // of its own tessellation.
    HoldStill(c, d, drop, untilLocal);
    return;
  } else {
    // Over a ridge whose far face pulls it straight back: it would cross
    // back and forth in ever shorter steps, each still covering a little
    // ground, so the give-up above never asked (drop 143 on the cube's
    // upright edge, 461 crossings). Handed to the fold as there.
    const Vec3 across = m.centres[static_cast<std::size_t>(next)] -
                        m.centres[static_cast<std::size_t>(d.tri)];
    const Vec3& n = m.normals[static_cast<std::size_t>(d.tri)];
    const Vec3& no = m.normals[static_cast<std::size_t>(next)];
    if (Dot(n - no, across) < 0.0 &&
        Dot(AlongSurface(mo.vT, no), across) < 0.0 && toValley(edge, pEnd)) {
      return;
    }
    d.vel = TransferVelocity(m, d.tri, next, edge, vEnd);
    d.pos = pEnd;
    d.tri = next;
    d.CloseMoving();
  }
}

// Whether the ground under a body holds it, and where it pours if not.
//
// Its own water, standing as high and spread as wide as it is drawn, floods
// the ground from the lowest point under it. Where that runs away over a lip,
// the body is pulled along the grade beyond the lip, towards where the ground
// has fallen away. On a plain slope that is the slope itself, so this is the
// pull the drop already feels; see Settings::overflow.
//
// A body whose own rim reaches over a FOLD pours over it, whatever the
// ground further off could hold.
//
// SpillFrom asks whether the ground holds the water, point by point, and a
// point's share of ground is the mesh's: on the eaves, 12.5 mm cells give
// each point 156 mm2, so a drop 8.6 mm across was held by the very first
// point it stood on and the edge 3.3 mm away was never looked at, while the
// drop was drawn hanging over that edge. Reported by the user as a lip of
// water sitting on the edge, which should run down the face instead.
//
// So the geometry is asked as well: a fold of this drop's own triangle,
// turning away as a crossing would find it, within the drop's own reach.
// It is handed back as a spill towards the far side of that fold, which is
// the pull the drop then feels, so it CREEPS to the edge and arrives there
// running rather than being put on it, which would be a jump.
Spill OverAFold(const StepContext& c, const DropState& d, double reach) {
  Spill out;
  const Mesh& m = c.m;
  const Settings& s = c.s;
  if (!(s.edgeAngle > 0.0) || d.tri < 0) return out;
  const Vec3 down = Normalized(s.gravity);
  double nearest = reach;
  // The drop's own triangle and the three around it: a quad of the mesh is
  // two triangles, and the drop can be standing on the one that does NOT
  // carry the fold. Drop 20 on the eaves stood 3.3 mm from the front edge
  // with its own triangle's nearest edge 1.0 mm away and no fold on it.
  int look[4] = {d.tri, m.neighbours[static_cast<std::size_t>(d.tri)][0],
                 m.neighbours[static_cast<std::size_t>(d.tri)][1],
                 m.neighbours[static_cast<std::size_t>(d.tri)][2]};
  for (int w = 0; w < 4; ++w) {
    const int tri = look[w];
    if (tri < 0) continue;
    const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(tri)];
  for (int e = 0; e < 3; ++e) {
    const int next = m.neighbours[static_cast<std::size_t>(tri)][e];
    if (next < 0 || next == d.tri) continue;
    const Vec3& from = m.points[static_cast<std::size_t>(v[e])];
    const Vec3& to = m.points[static_cast<std::size_t>(v[(e + 1) % 3])];
    const Vec3 on = NearestOnEdge(d.pos, from, to);
    const double away = Length(d.pos - on);
    if (away >= nearest) continue;
    // And the water agrees there is a fold, the second of the two questions
    // a crossing and a landing ask. Left out, on the skull 2830 of 2838 of
    // these were scan specks turned at an angle, each pulling a drop towards
    // a speck and keeping it from the hollow and pool rules (the audit of
    // 2026-09-21). On the eaves, the windowsill and the bowl the two agree
    // every time.
    if (!FoldBothAgree(m, s, tri, next, down, on, d.radius, nullptr)) continue;
    // The corner of the face beyond the fold that is not on it: where the
    // water pours to.
    int past = -1;
    for (int k = 0; k < 3; ++k) {
      const int p = m.tris[static_cast<std::size_t>(next)][k];
      if (p != v[e] && p != v[(e + 1) % 3]) past = p;
    }
    if (past < 0) continue;
    nearest = away;
    out.spills = true;
    out.past = past;
    // How steeply the ground beyond the fold falls, as SpillFrom measures it
    // and as PourBlend reads it: the drop over the run, capped at one.
    const Vec3 lipAt = m.points[static_cast<std::size_t>(v[e])];
    const Vec3 pastAt = m.points[static_cast<std::size_t>(past)];
    const double run = Length(pastAt - lipAt);
    const double fall = Dot(pastAt - lipAt, down);   // down is downhill
    out.grade = run > 0.0 ? fall / run : 1.0;
    if (out.grade > 1.0) out.grade = 1.0;
    if (out.grade < 0.0) out.grade = 0.0;
  }
  }
  return out;
}

Spill PourFrom(const StepContext& c, const DropState& d) {
  const double wide = d.radius;
  const double high = d.radius * (1.0 - c.s.shapeFlatten);
  const Spill fold = OverAFold(c, d, wide);
  if (fold.spills) return fold;
  return SpillFrom(c.m, *c.ground, d.tri, d.pos, wide,
                   kPi * wide * wide * high, high);
}

}  // namespace

namespace {

// The pull of pouring towards point `to` at `grade`, laid into the drop's own
// triangle, or nothing once it is there.
Vec3 PourPull(const StepContext& c, const DropState& d, int to, double grade,
              double mass) {
  if (to < 0) return Vec3{};
  const Vec3& n = c.m.normals[static_cast<std::size_t>(d.tri)];
  Vec3 way = c.m.points[static_cast<std::size_t>(to)] - d.pos;
  way = AlongSurface(way, n);
  if (!(Length(way) > 0.0)) return Vec3{};
  return Normalized(way) *
         (c.s.overflow * grade * Length(c.s.gravity) * mass);
}

// The pull a body feels once the lip is counted, given `own`, the pull of the
// ground under it, and `upness`, how far that ground faces up.
//
// The lip's where that ground is level, its own where that ground already
// slopes as steeply as the grade beyond the lip, and a blend between, squared
// so it fades in gently. A plain slope is therefore left exactly as it was.
// Taking the lip's pull wherever it was the stronger, a drop pinned on the
// skull at 7 degrees was pulled by the 11 degrees further down a curve, let
// go, stopped, and let go again every frame, and every slope that steepens,
// which is most of a skull, pushed its drops.
//
// Only the part of its own pull that already points the way it pours counts
// against the lip. Counted whole, a body 9 mm across in a pocket of the nose
// climbed towards a lip 1.4 mm above it, felt the pocket's wall pull it back
// harder the higher it got, let the lip go for it, rolled back, and did it
// again every 0.43 s, scribbling its streak over itself 25 times.
//
// And only as far as the ground faces up, because only ground facing up holds
// water lying on it. A wall and an underside are left exactly as they were.
// Without it a drop hanging under the jaw was let go by the lip, since the
// pull out of the surface spends its hold, and stopped again at once, since a
// running drop's resistance does not know that: every frame, for 28 seconds.
Vec3 PourBlend(const StepContext& c, const DropState& d, int to, double grade,
               const Vec3& own, double mass, double upness) {
  const double g = Length(c.s.gravity);
  if (to < 0 || !(grade > 0.0) || !(mass > 0.0) || !(g > 0.0) ||
      !(upness > 0.0)) {
    return own;
  }
  const Vec3 pour = PourPull(c, d, to, grade, mass);
  const double strength = Length(pour);
  if (!(strength > 0.0)) return own;
  const double along = Dot(own, pour) / strength;
  double w = 1.0 - (along > 0.0 ? along : 0.0) / (mass * g * grade);
  if (!(w > 0.0)) return own;
  if (w > 1.0) w = 1.0;
  w *= w * (upness < 1.0 ? upness : 1.0);
  return own * (1.0 - w) + pour * w;
}

// Advances one drop until it has consumed untilLocal simulated seconds,
// emitting a segment per triangle it crosses.
void AdvanceDropHere(const StepContext& c, DropState& d, int drop,
                 double untilLocalIn) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  // How many crossings this step has made that covered no ground. See the
  // use below.
  int nowhere = 0;
  bool putBack = false;   // once a step, so it cannot go round in a loop
  while (d.local < untilLocalIn) {
    assert(LegalState(d));
    // A slot holding no water records that it holds none, up to the end of
    // the step, and lands only where BuildPlan says it rains enough.
    if (d.waiting) {
      if (d.openResting < 0) {
        Segment& none = d.OpenSegment(c, drop, SegmentKind::Resting);
        none.radius = 0.0;
        none.radius1 = -1.0;
        // The drop that lands after this is a new one as well.
        d.justReplaced = true;
      }
      (*c.out)[static_cast<std::size_t>(d.openResting)].seg.t1 =
          c.planT0 + untilLocalIn / c.s.timeScale;
      d.local = untilLocalIn;
      return;
    }
    // The drawn size is read back by interpolating across a segment, so a
    // ramp that ends inside one would be smeared over its whole length and
    // the answer would depend on where segment boundaries happened to fall.
    double untilLocal = untilLocalIn;
    if (d.fadeFrom >= 0.0 && d.fadeT1 > d.local && d.fadeT1 < untilLocal) {
      untilLocal = d.fadeT1;
    }
    if (d.fadingOut) {
      StepFadingOut(c, d, drop, untilLocal);
      continue;
    }

    // The surface under the drop, asked once a step. On a fold the faces
    // themselves are what the fold machinery asks about, so it is left alone
    // there. See SurfaceUnder.
    const bool onMeshNow =
        d.tri >= 0 && d.tri < static_cast<int>(m.normals.size());
    // Asked again once the drop has moved or grown by a twentieth, which on
    // a surface with specks this small turns the answer by a fraction of a
    // degree.
    if (onMeshNow && !d.falling && d.edgeLocal < 0 &&
        (d.underTri != d.tri || d.underPos.x != d.pos.x ||
         d.underPos.y != d.pos.y || d.underPos.z != d.pos.z ||
         std::fabs(d.radius - d.underRadius) > 0.05 * d.underRadius)) {
      d.underTri = d.tri;
      d.underPos = d.pos;
      d.underRadius = d.radius;
      d.underValue = SurfaceUnder(m, d.tri, d.pos, d.radius);
    }
    const Vec3 underHere =
        !onMeshNow || d.falling ? Vec3{}
        : d.edgeLocal >= 0     ? m.normals[static_cast<std::size_t>(d.tri)]
                               : d.underValue;
    const double upHere = d.edgeLocal >= 0
                                 ? UpnessAt(m, d.tri, d.edgeLocal, s.gravity)
                                 : UpnessFacing(underHere, s.gravity);
    // A drop that LANDED on a fold, or grew on one, is asked the fold's
    // question too. Only a drop that ARRIVED at one running ever was, so one
    // that landed on the front edge of the eaves sat there and grew for the
    // whole shot: five on that fold at the last frame, three of them past
    // the size at which water drips, 12.5, 12.0 and 7.6 mm across, and
    // neither Overflow nor Gather moved any of them. Reported by the user as
    // water at the edge looking wrong.
    //
    // Asked only where the drop's centre is already ON the line, within a
    // quarter of its own radius, so that putting it on the fold moves it by
    // nothing anybody can see: those drops land there and stay there, drop
    // 184 on the eaves standing 0.1 mm from it. A drop whose centre is
    // further back and which merely REACHES the fold with its rim is not
    // asked, and that is written down rather than hidden: it wants the water
    // spilling over the lip, which is Overflow's question and not this one.
    if (onMeshNow && !d.falling && !d.hanging && !d.onEdge &&
        d.edgeLocal < 0 && s.edgeAngle > 0.0 && !(Length(d.vel) > 0.0)) {
      const Vec3 down = Normalized(s.gravity);
      const std::array<int, 3>& v = m.tris[static_cast<std::size_t>(d.tri)];
      for (int e = 0; e < 3; ++e) {
        const int next =
            m.neighbours[static_cast<std::size_t>(d.tri)][e];
        if (next < 0) continue;
        const Vec3& from = m.points[static_cast<std::size_t>(v[e])];
        const Vec3& to = m.points[static_cast<std::size_t>(v[(e + 1) % 3])];
        const Vec3 on = NearestOnEdge(d.pos, from, to);
        if (Length(d.pos - on) > 0.25 * d.radius) continue;
        // A fold only where the triangles AND the water agree on one, the
        // same pair of questions a crossing asks.
        if (!FoldBothAgree(m, s, d.tri, next, down, on, d.radius, &underHere)) continue;
        d.pos = on;
        d.vel = Vec3{};
        d.CloseSegments();
        d.hanging = true;
        d.edgeLocal = e;
        break;
      }
      if (d.hanging) continue;   // asked as a drop on the fold from here
    }

    if (TryLetGo(c, d, drop, underHere, onMeshNow)) continue;

    // Stopped at an edge rather than running round it. That is a separate
    // thing from letting go, and it is the only reason a drop stays put on a
    // surface that is holding it perfectly well.
    if (d.hanging) {
      // Stopped short by a ramp ending or the rain's growth law changing, it
      // goes on for the rest of the step like every other drop. It returned
      // there, and its clock lagged the rest: a spare slot woken by it began
      // before its last life had ended, 26 stretches ending before they
      // started on the standing paddle wheel.
      const double was = d.local;
      if (StepHanging(c, d, drop, untilLocal)) continue;
      if (d.local > was) continue;
      return;
    }

    // Falling free: gravity, no surface, no resistance.
    if (d.falling) {
      StepFalling(c, d, drop, untilLocal);
      continue;
    }

    const double motionMass =
        d.openMoving >= 0 ? MassFromRadius(d.motion.radius) : d.mass;
    const Vec3 under = d.openMoving >= 0 ? d.motion.under : underHere;
    Vec3 gravityPull = PullAlong(m, d.tri, under, s.gravity, motionMass);

    // Pouring off ground that could not hold it. Asked again each time a
    // stretch opens, and given up once the ground under the drop is as steep
    // as the grade beyond the lip, which is when it has gone over, or once it
    // has come to a stop and the resting test below can ask for itself.
    if (d.overflowing) {
      if (c.ground == nullptr || s.overflow <= 0.0 || d.onEdge ||
          !(Length(d.vel) > 0.0)) {
        d.overflowing = false;
      } else {
        if (d.openMoving < 0) {
          d.motion.overflow = PourBlend(c, d, d.pourTo, d.pourGrade,
                                        gravityPull, motionMass, upHere);
          if (d.motion.overflow.x == gravityPull.x &&
              d.motion.overflow.y == gravityPull.y &&
              d.motion.overflow.z == gravityPull.z) {
            d.overflowing = false;
          }
        }
        if (d.overflowing) gravityPull = d.motion.overflow;
      }
    }
    const double forceLen = Length(gravityPull);

    Grip gripHere{c, d};

    // The cheap half of the test first, so a drop that is plainly moving
    // never asks the expensive half at all.
    if (!d.onEdge && Length(d.vel) <= 0.0 &&
        IsHeldInPlace(forceLen, d.mass * Dot(s.gravity, under), d.radius,
                      gripHere(), s.edgeGrip, s.holdCoupling)) {
      // Held where it stands, and now asked whether the ground under it
      // holds its water, which the surface under its middle cannot say.
      // Only ground facing up can hold water lying on it; see PourBlend.
      if (c.ground != nullptr && s.overflow > 0.0 && upHere > 0.0) {
        if (d.spillTri != d.tri || d.spillPos.x != d.pos.x ||
            d.spillPos.y != d.pos.y || d.spillPos.z != d.pos.z ||
            std::fabs(d.radius - d.spillRadius) > 0.05 * d.spillRadius) {
          d.spillTri = d.tri;
          d.spillPos = d.pos;
          d.spillRadius = d.radius;
          d.spillValue = PourFrom(c, d);
        }
        const Spill& sp = d.spillValue;
        // A dent or a shelf that holds less than the body lets it go as one,
        // because a drop smaller than a capillary length is held together by
        // its skin.
        const Vec3 pour =
            sp.spills ? PourBlend(c, d, sp.past, sp.grade, gravityPull, d.mass,
                                  upHere)
                      : gravityPull;
        if (Length(pour) > forceLen &&
            !IsHeldInPlace(Length(pour), d.mass * Dot(s.gravity, under),
                           d.radius, gripHere(), s.edgeGrip,
                           s.holdCoupling)) {
          d.overflowing = true;
          d.pourTo = sp.past;
          d.pourGrade = sp.grade;
          d.motion.overflow = pour;
          StepMoving(c, d, drop, untilLocal, under, pour, gripHere, nowhere,
                     putBack);
          continue;
        }
      }
      StepResting(c, d, drop, untilLocal, forceLen, gripHere);
      continue;
    }
    StepMoving(c, d, drop, untilLocal, under, gravityPull, gripHere, nowhere,
               putBack);
  }
}

// How much of what one body may hold a drop held by Drop size grows to at
// the source, just under it, so a merge on the way does not push it over.
constexpr double kFeedCapShare = 0.95;

// How hard a flow source's drops at Follows track 1 are drawn into the wet
// track before them, where Wet steer draws the rain's (0.6 in the engine).
// A first value, measured by TestFollowsTrackNarrowsTheFan.
constexpr double kTrackSteer = 3.0;

// A drop one step on. A flow source's drop still growing where it came out
// is fed by its source, which neither the rain's Growth nor Rain shadow
// reaches, and on its own footprint alone; once it has moved it is water
// like any other (docs/superpowers/specs/2026-09-30-flow-sources-design.md).
void AdvanceDrop(const StepContext& c, DropState& d, int drop,
                 double untilLocal) {
  if (d.source < 0 || c.sourceFeel == nullptr || d.waiting) {
    AdvanceDropHere(c, d, drop, untilLocal);
    return;
  }
  const SourceFeel& feel = (*c.sourceFeel)[static_cast<std::size_t>(d.source)];
  // Past End the source gives nothing more: its last drop stops growing.
  if (d.feeding && (c.Now(d) < feel.from - 1e-9 || c.Now(d) > feel.to + 1e-9)) {
    d.feeding = false;
    // Another growth law from here: the still stretch ends, or the readout
    // replays the feeding over the whole of it (cpp/CLAUDE.md, the rule
    // that has bitten six times).
    d.CloseResting();
  }
  // Follows track, for the whole of the drop's life: the same for every
  // stretch of it, so no stretch replays another force than it was worked
  // out from.
  Settings own = c.s;
  const double spared = 1.0 - feel.follows;
  own.surface *= spared;
  own.surfaceSteer *= spared;
  own.surfaceDetail *= spared;
  own.surfacePatchy *= spared;
  own.speckStrength *= spared;
  own.wetSteer += feel.follows * (kTrackSteer - own.wetSteer);
  if (feel.dragPerRadius > 0.0) own.dragPerRadius = feel.dragPerRadius;
  if (feel.trailFilm >= 0.0) own.trailFilm = feel.trailFilm;
  if (feel.stays) {
    // As the Drippy object's Streaks stay makes them (FromControls, the one
    // place it is said); the taper is the skin's, which reads
    // Plan::sourceStays.
    own.trailKeepsWater = feel.staysKeepsWater;
    own.filamentLife = feel.staysFilamentLife;
    own.trailLife = feel.staysTrailLife;
    own.trailDrawBack = feel.staysDrawBack;
  }
  // Drop size holds a drop at the source only up to what one body may hold,
  // the size a drop lets go of an underside at: held past it, it grew to
  // 22 mm on a wall and shed its water as drops all round the source, up to
  // 26 mm beside the user's nostril (head_test_001, 2026-09-30). There it
  // sets off as any drop, and the next one grows.
  d.feedCap = 0.0;
  if (d.feeding && feel.feedHold != 1.0) {
    const double cap =
        kFeedCapShare * DetachRadius(c.s.edgeGrip, Length(c.s.gravity));
    if (d.radius >= cap) {
      d.feeding = false;
      d.CloseResting();   // another hold, another law
    } else {
      d.feedCap = cap;
    }
  }
  if (d.feeding) {
    own.rain = feel.growth;
    if (d.feedCap > 0.0) {
      own.holdCoeff *= feel.feedHold;
      own.edgeGrip *= feel.feedHold;
    }
  }
  StepContext mine = With(c, own);
  if (d.feeding) {
    mine.sky = nullptr;
  }
  const bool wasFeeding = d.feeding;
  AdvanceDropHere(mine, d, drop, untilLocal);
  if (wasFeeding && (d.waiting || d.falling || d.pos.x != d.feedAt.x ||
                     d.pos.y != d.feedAt.y || d.pos.z != d.feedAt.z)) {
    d.feeding = false;
    // The stretch it set off on was worked out under the fed hold; it ends
    // here as at the other two ends of feeding above, or a drop setting off
    // along a fold kept replaying the fed hold (the audit of 2026-11-24, F82).
    if (!d.waiting && !d.falling) d.CloseSegments();
  }
}

// Uniform spatial hash over drop centres. Cell size is twice the largest
// radius, so any contact lies within the 27 cells around a drop.
//
// Built as a head/next chain over a fixed table rather than a map of vectors:
// the grid is rebuilt on every contact step, and a map allocating a bucket per
// cell thousands of times per second is what dominated the cost before.
struct ContactGrid {
  std::vector<int> head;   // table size entries, -1 when empty
  std::vector<int> next;   // one per drop
  std::uint64_t mask = 0;
  double cell = 1.0;

  void Prepare(int dropCount) {
    std::size_t size = 16;
    while (size < static_cast<std::size_t>(dropCount) * 2) size <<= 1;
    head.assign(size, -1);
    next.assign(static_cast<std::size_t>(dropCount), -1);
    mask = static_cast<std::uint64_t>(size) - 1;
  }

  void Clear() { std::fill(head.begin(), head.end(), -1); }

  std::uint64_t Slot(int x, int y, int z) const {
    return CellHash(x, y, z, mask);
  }

  void Coords(const Vec3& p, int* x, int* y, int* z) const {
    *x = ToInt(std::floor(p.x / cell));
    *y = ToInt(std::floor(p.y / cell));
    *z = ToInt(std::floor(p.z / cell));
  }
};

// The square of the closest two moving points came to each other DURING a
// step, both travelling in a straight line over the same stretch of time.
//
// This is what lets the contact rhythm be a frame instead of a millimetre of
// travel. Comparing two POSITIONS only catches a pair that happens to overlap
// at the instant it is asked, so the step had to be short enough that no drop
// could cross another between two asks: measured, that was 983 steps against
// the 200 a frame rhythm needs, and every drop was advanced five times as
// often for it.
//
// At the same moment, which is the whole point. The distance between the two
// PATHS is a different question and a much more generous one: two drops that
// pass over the same spot a second apart never touch, and asking it that way
// merged half the wall.
double NearestApproach2(const Vec3& aFrom, const Vec3& aTo, const Vec3& bFrom,
                        const Vec3& bTo, double* when = nullptr) {
  const Vec3 gap = aFrom - bFrom;
  const Vec3 close = (aTo - aFrom) - (bTo - bFrom);
  const double speed2 = Dot(close, close);
  double u = 0.0;
  if (speed2 > 1e-24) {
    u = -Dot(gap, close) / speed2;
    if (u < 0.0) u = 0.0;
    if (u > 1.0) u = 1.0;
  }
  if (when) *when = u;
  const Vec3 w = gap + close * u;
  return Dot(w, w);
}

void ResolveContacts(const StepContext& c, double stepLen,
                     std::vector<DropState>* drops, ContactGrid* grid,
                     std::vector<bool>* gone, int* mergeCount) {
  const Mesh& m = c.m;
  const Settings& s = c.s;
  const int count = static_cast<int>(drops->size());
  // How far each reaches as it is drawn (ContactReach), asked of the drop
  // as it is at the moment, because a drop that swallows another grows in
  // the middle of this pass and reaches further for the pairs after it.
  // Which way is down for a drop: the world's, or on a moving mesh what it
  // felt this step.
  auto Down = [&](const DropState& d) -> const Vec3& {
    return c.pose != nullptr &&
                   (d.felt.x != 0.0 || d.felt.y != 0.0 || d.felt.z != 0.0)
               ? d.felt
               : s.gravity;
  };
  auto reach = [&](const DropState& d) { return ContactReach(d); };
  // Each drop's reach once, rather than once for every pair it is offered:
  // asking it per pair was most of the pass on the bowl when a pool's reach
  // went through the depth it stood at. Only
  // a merge changes one, and only the survivor's, so that is the one worked
  // out again below, and the pairs after it see it grown as they always did.
  static thread_local Scratch<std::vector<double>> reachOf;
  reachOf.resize(drops->size());
  for (std::size_t k = 0; k < drops->size(); ++k) {
    reachOf[k] = reach((*drops)[k]);
  }
  // Where a body held on a fold under an overhang is drawn, off the edge
  // under the face it hangs from (SeatOnFold, as far as its patch reaches at
  // most), is where it touches: met on the edge itself, water running down
  // the wall merged into it a radius before it got there, into the part of
  // it sunk inside the object (the user, 2026-09-28).
  static thread_local Scratch<std::vector<Vec3>> seatOf;
  seatOf.assign(drops->size(), Vec3{});
  double seatMost = 0.0;
  for (std::size_t k = 0; k < drops->size(); ++k) {
    const DropState& d = (*drops)[k];
    if (d.falling || d.waiting || d.edgeLocal < 0 || !(d.hanging || d.onEdge)) {
      continue;
    }
    const FoldSeat seat = SeatOnFold(m, d.tri, d.edgeLocal, d.pos, Down(d),
                                     kSeatReach * d.radius);
    if (!seat.seated) continue;
    seatOf[k] = seat.pos - d.pos;
    seatMost = std::max(seatMost, Length(seatOf[k]));
  }
  // Only the drops filed below: a falling drop travels tens of centimetres
  // a step, is never in the grid, and made every cell so wide that nearly
  // every pair was compared, planning 1.4 to 2.7 times slower wherever
  // anything fell (the audit of 2026-10-04).
  double biggest = 0.0, furthest = 0.0;
  for (std::size_t k = 0; k < drops->size(); ++k) {
    const DropState& d = (*drops)[k];
    if (d.fadingOut || d.waiting || d.falling) continue;
    const double r = reachOf[k];
    if (r > biggest) biggest = r;
    const double moved = d.jumped ? 0.0 : Length(d.pos - d.stepFrom);
    if (moved > furthest) furthest = moved;
  }
  if (biggest <= 0.0) return;
  // What one body may be with Break up on, and nothing without it.
  const double fullBody =
      s.breakUp > 0.0 ? kBiggestBody * DetachRadius(s.edgeGrip, Length(c.world)) : 0.0;

  // Wide enough to hold the whole of a step's travel as well as the drops
  // themselves, and each drop is filed by the middle of where it went: two
  // paths that touch then have their middles within one cell of each other,
  // so the 27 around one still finds the other.
  grid->cell = 2.0 * biggest + furthest + 2.0 * seatMost;
  grid->Clear();
  for (int i = 0; i < count; ++i) {
    if ((*drops)[static_cast<std::size_t>(i)].fadingOut) continue;
    if ((*drops)[static_cast<std::size_t>(i)].waiting) continue;
    if ((*drops)[static_cast<std::size_t>(i)].falling) continue;
    int x, y, z;
    const DropState& e = (*drops)[static_cast<std::size_t>(i)];
    grid->Coords(e.jumped ? e.pos : (e.pos + e.stepFrom) * 0.5, &x, &y, &z);
    const std::uint64_t slot = grid->Slot(x, y, z);
    grid->next[static_cast<std::size_t>(i)] = grid->head[slot];
    grid->head[slot] = i;
  }

  // A drop already absorbed this step must not take part again, otherwise the
  // outcome would depend on the order the pairs happen to be visited in.
  std::fill(gone->begin(), gone->end(), false);

  // Each drop's partners are taken in the order of their numbers, not the
  // order the cells hold them in: which merge comes first then does not
  // depend on how wide a cell is, for every pair within reach at the start
  // of the step. A survivor grows mid-pass, and a partner only its new reach
  // touches is found where the cell happens to hold it, as before.
  static thread_local Scratch<std::vector<int>> partners;
  for (int i = 0; i < count; ++i) {
    if ((*gone)[static_cast<std::size_t>(i)]) continue;
    if ((*drops)[static_cast<std::size_t>(i)].fadingOut) continue;
    if ((*drops)[static_cast<std::size_t>(i)].waiting) continue;
    if ((*drops)[static_cast<std::size_t>(i)].falling) continue;
    int x, y, z;
    const DropState& mid = (*drops)[static_cast<std::size_t>(i)];
    grid->Coords(mid.jumped ? mid.pos : (mid.pos + mid.stepFrom) * 0.5,
                 &x, &y, &z);
    partners.clear();
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const std::uint64_t slot = grid->Slot(x + dx, y + dy, z + dz);
          for (int j = grid->head[slot]; j >= 0;
               j = grid->next[static_cast<std::size_t>(j)]) {
            if (j > i) partners.push_back(j);
          }
        }
      }
    }
    // A slot can be reached from two of the 27 cells when the grid's table
    // folds them together, so a partner is taken once.
    std::sort(partners.begin(), partners.end());
    partners.erase(std::unique(partners.begin(), partners.end()), partners.end());
    for (int j : partners) {
      if ((*gone)[static_cast<std::size_t>(i)]) continue;
      if ((*gone)[static_cast<std::size_t>(j)]) continue;
      if ((*drops)[static_cast<std::size_t>(j)].fadingOut) continue;
      if ((*drops)[static_cast<std::size_t>(j)].waiting) continue;
      if ((*drops)[static_cast<std::size_t>(j)].falling) continue;

      DropState& a = (*drops)[static_cast<std::size_t>(i)];
      DropState& b = (*drops)[static_cast<std::size_t>(j)];
      if ((a.shun == j && a.local < a.shunUntil) ||
          (b.shun == i && b.local < b.shunUntil)) {
        continue;
      }
      // A body over what one may be, or shedding down from it, takes in
      // nothing: on a level top a body crept into the ring of drops it had
      // shed and into the rain around it faster than it could shed, and in
      // dense rain took dozens of drops in one pass before it shed one; it
      // grew to 31 cm3 where one may hold about 0.28 (Alex's scene,
      // 2026-10-06). Two smaller ones still merge past it, and it sheds.
      if (fullBody > 0.0 && (a.shedding || b.shedding || a.radius > fullBody || b.radius > fullBody)) {
        continue;
      }
      const double touch = reachOf[static_cast<std::size_t>(i)] +
                           reachOf[static_cast<std::size_t>(j)];
      const Vec3& aSeat = seatOf[static_cast<std::size_t>(i)];
      const Vec3& bSeat = seatOf[static_cast<std::size_t>(j)];
      const Vec3 aFrom = (a.jumped ? a.pos : a.stepFrom) + aSeat;
      const Vec3 bFrom = (b.jumped ? b.pos : b.stepFrom) + bSeat;
      double met = 1.0;
      if (NearestApproach2(aFrom, a.pos + aSeat, bFrom, b.pos + bSeat,
                           &met) >= touch * touch) {
        continue;
      }
      // How long ago inside this step they actually touched. The blend
      // keeps its starting size, so the drawn size stays continuous,
      // but it FINISHES where it physically should. Without that every
      // merge begins and ends on a frame boundary, and a blend at the
      // same phase of every frame reads as a jump however long it is.
      const double ago = (1.0 - met) * stepLen;
      const double blend = s.mergeBlend > ago ? s.mergeBlend - ago
                                              : s.mergeBlend * 0.25;

      // The larger absorbs the smaller: the smaller drop sits at higher
      // internal pressure and drains into it.
      const bool aWins = a.radius >= b.radius;
      DropState& keep = aWins ? a : b;
      DropState& lost = aWins ? b : a;

      const Merged merged = MergeWater(keep.mass, keep.vel, lost.mass,
                                       lost.vel, m.normals[keep.tri]);
      MixSource(keep, lost.mass, lost.share, lost.sourceMost);
      const double mass = merged.mass;
      const Vec3 vel = merged.vel;

      double radius = RadiusFromMass(mass);
      if (radius > s.maxRadius) radius = s.maxRadius;
      // A shed drop going back into the body that shed it, while it
      // still grows in: placed clear of it, that is never meant to be.
      if (c.breakUp != nullptr && lost.shedFrom == (aWins ? i : j) &&
          lost.GrowingIn(lost.local)) {
        ++c.breakUp->mergedBack;
      }
      const double drawnBefore = keep.DrawnRadius(keep.local);
      keep.mass = MassFromRadius(radius);
      keep.radius = radius;
      // A drop caught on an overhang stays caught. Inheriting momentum
      // would set it travelling again, which is the one thing it
      // cannot do: it is on a corner with nowhere to go.
      keep.vel = keep.hanging ? Vec3{} : vel;
      keep.CloseSegments();
      // Swell into the new size rather than jumping to it.
      if (s.mergeBlend > 0.0 && radius > 0.0) {
        keep.SetFade(drawnBefore / radius, 1.0, keep.local,
                     keep.local + blend, false);
      } else {
        keep.fadeFrom = -1.0;
      }

      if (s.mergeBlend > 0.0) {
        // Slide into the absorber and shrink away, rather than vanishing.
        // The aim point is where the absorber WILL be when the glide
        // ends, not where it is now, so the small drop arrives on it
        // instead of trailing a drop's width behind.
        const Vec3 aim = keep.pos + keep.vel * blend;
        lost.CloseSegments();
        lost.fadingOut = true;
        lost.vel = (aim - lost.pos) * (1.0 / blend);
        lost.dyingUntil = lost.local + blend;
        // The absorbed drop is disappearing, so it collapses on the
        // curve rather than on a straight ramp: its slot is refilled
        // somewhere else the moment it is gone, and a drop still at
        // half its size when that happens reads as the same drop
        // having slid across the wall. The absorber above keeps the
        // straight ramp, because it is changing size rather than
        // going away.
        lost.SetFade(lost.Fade(lost.local), 0.0, lost.local,
                     lost.dyingUntil);
      } else {
        // Handed on at once, and its trail let go first, as every other
        // hand-over does. Left out here, the trail of a drop swallowed
        // without a blend lay at full size for its whole life: 5445
        // beads on the standard wall at Blend 0.
        RetireDrop(c, lost, true);
      }
      (*gone)[static_cast<std::size_t>(aWins ? j : i)] = true;
      reachOf[static_cast<std::size_t>(aWins ? i : j)] = reach(keep);
      ++(*mergeCount);
    }
  }
}


}  // namespace

SkinThrows::Asker::Asker(const Mesh& m, const Settings& s,
                         std::unique_ptr<PoseSource> pose)
    : m_(m), timeScale_(s.timeScale), pose_(std::move(pose)),
      asMoving_(s), asStanding_(s) {
  feltNow_.resize(m.tris.size());
  feltStill_.resize(m.tris.size());
  feltAt_.assign(m.tris.size(), -1);
  feltStillAt_.assign(m.tris.size(), -1);
}

SkinThrows::Asker::~Asker() = default;

bool SkinThrows::Asker::Leaves(int sample, int tri, const Vec3& middle,
                               const Vec3& at, double radius, Vec3* from,
                               Vec3* vel) {
  // The felt force is a property of the TRIANGLE, so the water sharing one
  // asks for it once, at its middle. Stamped with the sample it was worked
  // out at rather than cleared, since most triangles carry no water at all.
  const std::size_t t = static_cast<std::size_t>(tri);
  if (feltAt_[t] != sample) {
    feltNow_[t] = pose_->Felt(sample, false, tri, middle);
    feltAt_[t] = sample;
  }
  const Vec3& under = m_.normals[t];
  const double mass = MassFromRadius(radius);
  asMoving_.gravity = feltNow_[t];
  const LetGo thrown =
      AskLetGo(m_, asMoving_, tri, -1, under, true, radius, mass);
  if (!(thrown.weight > thrown.held)) return false;
  // Only now: the same pose with the acceleration left out, which is what
  // `warming` means to Felt, so gravity on this pose and nothing else.
  // Worked out here rather than beside the one above because almost nothing
  // ever gets this far. Asked beside the one above it cost the tire's plan
  // 1615 ms at the viewer's drop count against 1579 here, and 379 against
  // 348 at 400 drops.
  if (feltStillAt_[t] != sample) {
    feltStill_[t] = pose_->Felt(sample, true, tri, middle);
    feltStillAt_[t] = sample;
  }
  asStanding_.gravity = feltStill_[t];
  const LetGo standing =
      AskLetGo(m_, asStanding_, tri, -1, under, true, radius, mass);
  if (standing.weight > standing.held) return false;   // gravity's doing
  *from = pose_->PlaceAt(sample, tri, at);
  *vel = pose_->SkinSpeed(sample, false, tri, at) * (1.0 / timeScale_);
  return true;
}

SkinThrows::SkinThrows(const Mesh& m, const Settings& s,
                       const std::function<std::unique_ptr<PoseSource>()>& another)
    : askers_([&m, &s, another]() {
        return std::unique_ptr<Asker>(new Asker(m, s, another()));
      }) {}

std::vector<char> SkinThrows::Accelerating(const ForParts& threads,
                                           int lastSample) {
  std::vector<char> moves(static_cast<std::size_t>(lastSample + 1), 0);
  InParts(threads, moves.size(), 4, [&](std::size_t a, std::size_t e) {
    askers_.With([&](Asker& o) {
      for (std::size_t j = a; j < e; ++j) {
        moves[j] = o.Pose().Accelerates(static_cast<int>(j)) ? 1 : 0;
      }
    });
  });
  return moves;
}

namespace {

// Water a fast surface throws off. Until now only a running drop could be:
// a mist droplet lay until something picked it up and a trail bead until it
// dried, so a spinning wheel flung its drops away and kept its stipple and
// its streaks, which is the wrong picture.
// See `Settings::throwOff` and
// docs/superpowers/specs/2026-09-20-thrown-off-water-design.md.
//
// A bead goes when the rule lying water obeys says so (SkinThrows): at the
// first moment the force it FEELS beats its hold AND the same pose standing
// still would not have thrown it. On an object that does not accelerate the
// two are the same question, so every scene that stands still is identical
// to the bit. It is also the honest statement of what is being added, which
// is the skin's own motion and nothing else.

void ThrowOffLooseWater(
    const Mesh& m, const Settings& s, PoseSource* pose,
    const std::function<std::unique_ptr<PoseSource>()>& another,
    const ForParts& threads, Plan& plan,
    const std::function<void(int)>& thrownMist,
    const std::function<void(double)>& landDue) {
  if (!pose || !(s.throwOff > 0.0) || !(s.fallLife > 0.0) ||
      plan.beads.empty()) {
    return;
  }
  const int subs = pose->Subframes() > 0 ? pose->Subframes() : 1;
  const int lastSample = (s.frameEnd - s.frameStart) * subs;
  // Asked at every sample the motion has, and NOT every fourth frame,
  // which is what this was first built as on the reasoning that a droplet
  // leaving a frame or two late cannot be seen. It can be missed
  // altogether: a wall shaking at 10 Hz sampled every fourth frame at 30
  // is sampled at 7.5 Hz, which lands on whatever phase it lands on and
  // threw nothing off at all. The motion's own sample rate is the
  // statement of how finely it needs looking at, subframes included, so
  // that is what is used: every sample.
  // How long a thrown droplet takes to shrink away, in display seconds,
  // which is the same window a drop that lets go fades over. Water ramps,
  // it never switches.
  const double fade = s.fallLife / plan.timeScale;
  // Every bead is its own question at a sample, so the beads are asked in
  // parts (SkinThrows). What a part throws is kept aside and recorded in the
  // beads' order once all are done, so every thrown bead has the number it
  // had on one thread.
  SkinThrows throws(m, s, another);
  const std::vector<char> moves = throws.Accelerating(threads, lastSample);
  const std::size_t part = 2048;
  std::vector<std::vector<std::pair<int, FlungWater>>> thrownIn;
  // What the pass costs is one `Felt` for each triangle carrying water
  // still lying, at every sample, until that water has flown. On the tire
  // that is 348 ms against 231 with it off at 400 drops, and 1579 against
  // 1434 at the 2000 the viewer opens with, which is 10 per cent. A frame
  // costs the same either way: nothing is added to the readout.
  //
  // Two ways of cutting it were built and measured and neither changed
  // the number at all, so neither is here: hoisting the two copies of the
  // settings out of the bead loop, and walking a list of the beads that
  // could ever be thrown instead of all of them. What DID cut it is asking
  // the second question lazily (SkinThrows::Asker::Leaves).
  for (int sample = 0; sample <= lastSample; ++sample) {
    if (!moves[static_cast<std::size_t>(sample)]) continue;
    const double when =
        plan.t0 + static_cast<double>(sample) / (subs * s.fps);
    // Mist due to land again by now lands first, and is asked too.
    if (landDue) landDue(when);
    thrownIn.resize((plan.beads.size() + part - 1) / part);
    InParts(threads, plan.beads.size(), part,
            [&](std::size_t from, std::size_t to) {
     throws.With([&](SkinThrows::Asker& o) {
      std::vector<std::pair<int, FlungWater>>& thrown_ = thrownIn[from / part];
      thrown_.clear();
    for (std::size_t i = from; i < to; ++i) {
      const Bead& b = plan.beads[i];
      if (b.flung >= 0 || b.radius <= 0.0) continue;
      // Not lying yet, or gone by now.
      if (when <= b.t0 || when >= b.t1) continue;
      // Water a drop drinks is water that drop has already grown by, and
      // that is on record. Letting it fly instead would take the water
      // away from a drop that is drawn holding it.
      if (b.takenBy >= 0) continue;
      if (b.tri < 0 || b.tri >= static_cast<int>(m.tris.size())) continue;
      // ONLY LOOSE WATER FLIES. A bead still joined to a thread stays,
      // and the thread is left exactly as the plan made it: this pass
      // cuts no link and shortens no thread.
      //
      // Water that has already beaded up is free by the plan's own
      // reckoning, and mist is free the moment it lands, so this gives up
      // almost nothing: over the tire's whole shot it throws 4345 beads
      // against the 4472 that letting any bead fly throws, and it does it
      // with 0 cells of `--glitches` against 282.
      //
      // Three ways of letting a joined bead fly were built and measured
      // first, and all three cut its links so that the run would end
      // there. Each was worse on the same count and for the same reason:
      // the pass was reaching into a thread it does not own, so a stretch
      // of surface changed width, or a run stopped dead at a bead that
      // had been a point of it, with no water moving to explain it.
      if (b.linkUntil > when) continue;
      if (b.next >= 0 &&
          plan.beads[static_cast<std::size_t>(b.next)].linkUntil > when) {
        continue;
      }
      // Asked at the triangle's middle as BuildMesh keeps it (the same sum
      // to the bit).
      FlungWater fw;
      if (!o.Leaves(sample, b.tri, m.centres[static_cast<std::size_t>(b.tri)],
                    b.pos, b.radius, &fw.from, &fw.vel)) {
        continue;
      }
      fw.at = when;
      thrown_.emplace_back(static_cast<int>(i), fw);
    }
     });
    });
    // In the beads' order, as one thread records them.
    for (const std::vector<std::pair<int, FlungWater>>& got : thrownIn) {
     for (const std::pair<int, FlungWater>& one : got) {
      Bead& b = plan.beads[static_cast<std::size_t>(one.first)];
      const FlungWater& fw = one.second;
      b.flung = static_cast<int>(plan.flung.size());
      plan.flung.push_back(fw);
      // It shrinks away over the fall's own window, from what it held when
      // it flew (`BeadShare`), and its drying before that is left exactly
      // as it was. It used to be written over, so a bead already part
      // dried read as full over its whole past and flew with all its
      // water: 1013 of 5595 thrown on the tire, 1.4 times the water they
      // had (the audit of 2026-09-21). Its life is never lengthened.
      if (!(b.dryOver > 0.0)) {
        // The fade it had at its end, held where it was, since the end is
        // about to move.
        b.dryEnd = b.t1;
        b.dryOver = plan.beadAbsorb;
      }
      b.t1 = std::min(b.t1, when + fade);
     }
    }
    // A mist slot whose droplet flew lands its next on its next beat, as
    // one a drop took does. It never did: on the tire 4583 of 12000 slots
    // were thrown and every one lay empty for the rest of the shot while it
    // went on raining, the mist down from 10742 to 5520 (the audit of
    // 2026-09-28). After the beads are recorded, since landing adds to them.
    if (thrownMist) {
      for (const std::vector<std::pair<int, FlungWater>>& got : thrownIn) {
        for (const std::pair<int, FlungWater>& one : got) {
          if (plan.beads[static_cast<std::size_t>(one.first)].mist >= 0) {
            thrownMist(one.first);
          }
        }
      }
    }
    for (std::vector<std::pair<int, FlungWater>>& got : thrownIn) got.clear();
  }
}

// Each low point's rain, shared among the bodies lying at it as the step
// begins. Fixed for the step, and a body whose share changes starts a new
// stretch, because one resting stretch replays one growth law.
void ShareTheFill(const Mesh& m, const Settings& s, const Ground& ground,
                  std::vector<DropState>* drops, std::vector<int>* lyingAt) {
  lyingAt->assign(m.points.size(), 0);
  for (DropState& d : *drops) {
    d.fillSink = -1;
    if (Length(d.vel) > 0.0 || d.falling || d.hanging || d.onEdge ||
        d.fadingOut || d.waiting || d.tri < 0) {
      continue;
    }
    int near = -1;
    double best = 0.0;
    for (int v : m.tris[static_cast<std::size_t>(d.tri)]) {
      const Vec3 off = m.points[static_cast<std::size_t>(v)] - d.pos;
      if (near < 0 || Dot(off, off) < best) {
        near = v;
        best = Dot(off, off);
      }
    }
    d.fillSink = ground.sink[static_cast<std::size_t>(near)];
    if (d.fillSink >= 0) ++(*lyingAt)[static_cast<std::size_t>(d.fillSink)];
  }
  for (DropState& d : *drops) {
    const double patch =
        d.fillSink < 0
            ? 0.0
            : s.poolFill *
                  ground.catchment[static_cast<std::size_t>(d.fillSink)] /
                  (*lyingAt)[static_cast<std::size_t>(d.fillSink)];
    if (patch != d.fillPatch) d.CloseResting();
    d.fillPatch = patch;
  }
}

// Beads come out in birth order per drop but interleaved across drops, and
// the window readout needs them globally ordered.
// Sorting moves beads, and each one points at the bead before it on the
// same trail, so those indices have to follow. Getting this wrong would not
// crash: it would quietly join beads that were never part of one trail.
void SortBeadsByBirth(Plan& plan) {
  const std::size_t n = plan.beads.size();
  std::vector<int> order(n);
  for (std::size_t i = 0; i < n; ++i) order[i] = static_cast<int>(i);
  // Stable, because every first droplet of mist lands at the same moment
  // and a bead's index is its name for whatever follows water from frame
  // to frame: a tie broken differently by another compiler would rename
  // them. Its size jitter is its own and goes with it either way.
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    return plan.beads[static_cast<std::size_t>(a)].t0 <
           plan.beads[static_cast<std::size_t>(b)].t0;
  });
  std::vector<int> whereNow(n, -1);
  for (std::size_t i = 0; i < n; ++i) {
    whereNow[static_cast<std::size_t>(order[i])] = static_cast<int>(i);
  }
  std::vector<Bead> sorted(n);
  for (std::size_t i = 0; i < n; ++i) {
    sorted[i] = plan.beads[static_cast<std::size_t>(order[i])];
    if (sorted[i].prev >= 0) {
      sorted[i].prev = whereNow[static_cast<std::size_t>(sorted[i].prev)];
    }
    if (sorted[i].next >= 0) {
      sorted[i].next = whereNow[static_cast<std::size_t>(sorted[i].next)];
    }
  }
  plan.beads.swap(sorted);
}

}  // namespace


namespace {

// The end of a droplet nothing picks up: a time far past any shot, and the
// same whatever range is planned.
constexpr double kLiesForever = 1e9;

// The stipple of mist, which BuildPlan lands before anything moves and
// again wherever a drop picks a droplet up. Lifted out of BuildPlan, which
// had grown back to 694 lines (the audit of 2026-09-24); nothing it does
// changed.
//
// The stipple, laid down before anything moves.
//
// One slot holds one droplet, and it lies there for the whole shot unless a
// drop runs over it and picks it up; then rain lands a new one somewhere
// else, on that slot's next beat of `mistRefill`. It used
// to dry after `trailLife` and land again elsewhere, which was droplets
// vanishing for no reason anyone could see, and it tied the mist to the
// Track slider. Refilled the moment it was picked up, 98 landed a frame on
// the standard wall against about 30 before, and the drops found so much
// more water that the way they run changed.
//
// Each slot rolls its own dice, one set per landing, so changing the amount
// of anything else does not reshuffle the rest.
//
// Deliberately NOT fed to the wetness field. That field is what draws drops
// onto a shared track, and it works by having somewhere wetter than
// somewhere else; an even stipple over the whole wall has no gradient to
// steer by and would only flatten the tracks it does find.
class MistLander {
 public:
  // Condensation lies on a flat top with No water on flat tops too (the
  // user, 2026-10-07): only the raindrops keep off it.
  static Settings WetTops(Settings s) {
    s.dryTops = 0.0;
    return s;
  }

  MistLander(const Mesh& m, const Settings& s, Plan& plan, BeadGrid& grid,
             PoseSource* pose, double origin)
      : m_(m),
        s_(s),
        plan_(plan),
        grid_(grid),
        misty_(s.mistCount > 0 && s.mistRadius > 0.0),
        falloff_(s.mistFalloff < 0.0
                     ? 0.0
                     : (s.mistFalloff > 1.0 ? 1.0 : s.mistFalloff)),
        exposure_(m, WetTops(s), misty_ ? falloff_ : 0.0, pose),
        landings_(misty_ ? static_cast<std::size_t>(s.mistCount) : 0, 0),
        // Each slot's beat: it may land a droplet only on a multiple of
        // `mistRefill` from here, which is the rhythm mist used to dry and
        // land on.
        beat_(landings_.size(), origin),
        rank_(landings_.size()),
        refill_((s.mistRefill > 0.0 ? s.mistRefill : 0.0) / plan.timeScale) {
    // Mist slots the rain does not reach now wait, each with the moment it
    // may land from: its beat, or the start for one that never landed.
    for (std::size_t k = 0; k < rank_.size(); ++k) {
      rank_[k] = MistRank(s.seed, static_cast<int>(k));
    }
  }

  bool Misty() const { return misty_; }

  // Every slot's first droplet, at `origin`, where the rain's share of the
  // moment reaches it; the rest wait. Every slot's first try at a place is
  // its own question, so they are drawn ahead on every core, and only
  // whether each lies clear of the ones before it is asked in order.
  template <class Posed>
  void LandFirst(const ForParts& threads, const Posed& posed, double share,
                 double origin) {
    if (!misty_) return;
    ahead_.resize(static_cast<std::size_t>(s_.mistCount));
    // Each part asks a sky of its own, and on a moving mesh a pose of its
    // own, since asking refits the sky's tree to the pose.
    struct Sky {
      std::unique_ptr<PoseSource> pose;
      std::unique_ptr<RainExposure> sky;
    };
    Borrowed<Sky> skies([&]() {
      std::unique_ptr<Sky> own(new Sky);
      own->pose = posed();
      own->sky.reset(new RainExposure(exposure_.For(own->pose.get())));
      return own;
    });
    InParts(threads, ahead_.size(), 64, [&](std::size_t a, std::size_t b) {
      skies.With([&](Sky& own) {
        for (std::size_t k = a; k < b; ++k) {
          if (!(rank_[k] < share)) continue;
          Ahead& one = ahead_[k];
          one.rng = Dice(static_cast<int>(k), 0);
          one.found = Place(one.rng, origin, *own.sky, &one.sp);
          one.drawn = true;
        }
      });
    });
    for (int i = 0; i < s_.mistCount; ++i) {
      if (rank_[static_cast<std::size_t>(i)] < share) {
        Land(i, origin);
      } else {
        waiting_.emplace_back(i, origin);
      }
      // Every slot on a beat of its own. Every first droplet lands at once,
      // so on one shared beat every slot came due at once too: at the
      // standard wall none was due before the shot ended, and the drops had
      // picked up over half the mist during the warmup.
      Rng stagger(MixSeed(s_.seed + 0x57A66E12ull,
                          static_cast<std::uint64_t>(i)));
      beat_[static_cast<std::size_t>(i)] = origin - stagger.Uniform() * refill_;
    }
  }

  // When a slot whose droplet went at `taken` lands its next: its next beat.
  double NextBeat(int slot, double taken) const {
    if (!(refill_ > 0.0)) return taken;
    const double from = beat_[static_cast<std::size_t>(slot)];
    return from + std::ceil((taken - from) / refill_) * refill_;
  }

  // Mist a drop picked up lands again on its slot's next beat after the old
  // droplet has finished sliding into the drop, `taken`. So a slot lands no
  // more often than mist used to dry and land, and is empty for no longer
  // than it used to be.
  void LandAgain(int slot, double taken, const RainOverTime* rain) {
    const double when = NextBeat(slot, taken);
    // No cut at the end of the range: a droplet landing after it is placed
    // all the same, because it takes its place ahead of time and so keeps
    // any droplet planned later off that place. Cut off at the end, a short
    // range left free what a longer one had taken, and the next droplet of
    // some slot landed elsewhere: the same frame came out as other water
    // depending on where the range ended (2026-09-25, a droplet due at
    // 3.93 s moved one due at 1.91 s). At most one droplet a slot lands
    // after the range, since only a pickup inside it lands another.
    if (rank_[static_cast<std::size_t>(slot)] < RainShareAt(rain, s_, when)) {
      Land(slot, when);
    } else {
      waiting_.emplace_back(slot, when);
    }
  }

  // Mist slots waiting for rain land at the first step, at or after the
  // moment they were due, where it rains enough for them.
  void LandWaiting(double from, double to, double share) {
    if (waiting_.empty()) return;
    std::size_t keep = 0;
    for (const std::pair<int, double>& w : waiting_) {
      const double when = w.second > from ? w.second : from;
      if (when < to && rank_[static_cast<std::size_t>(w.first)] < share) {
        Land(w.first, when);
      } else {
        waiting_[keep++] = w;
      }
    }
    waiting_.resize(keep);
  }

  // After the step loop: mist landed again then (thrown off a moving skin)
  // that came due while it did not rain enough lands at the first frame the
  // rain reaches its slot's rank, in the order of those moments. Only the
  // step loop emptied the waiting list, so such a slot stayed empty for good
  // (the audit of 2026-11-24, F18). Past the range the rain stays at its last
  // share (RainShareAt), so a slot it never reaches waits, as in the loop.
  void LandStillWaiting(const RainOverTime* rain) {
    if (waiting_.empty()) return;
    std::vector<std::pair<double, int>> due;
    std::size_t keep = 0;
    for (const std::pair<int, double>& w : waiting_) {
      const double rank = rank_[static_cast<std::size_t>(w.first)];
      double when = -1.0;
      if (rank < RainShareAt(rain, s_, w.second)) {
        when = w.second;
      } else {
        for (int f = ToInt(std::floor(w.second * s_.fps)) + 1; f <= s_.frameEnd; ++f) {
          const double t = static_cast<double>(f) / s_.fps;
          if (rank < RainShareAt(rain, s_, t)) {
            when = t;
            break;
          }
        }
      }
      if (when >= 0.0) {
        due.emplace_back(when, w.first);
      } else {
        waiting_[keep++] = w;
      }
    }
    waiting_.resize(keep);
    std::sort(due.begin(), due.end());
    for (const std::pair<double, int>& d : due) Land(d.second, d.first);
  }

 private:
  // A slot's first try at a place, drawn ahead: the place and the dice as
  // they stand after it.
  struct Ahead {
    bool drawn = false, found = false;
    SurfacePoint sp;
    Rng rng{0};
  };

  // The dice of one slot's landing, the how-many-th it is.
  Rng Dice(int slot, int landing) const {
    return Rng(MixSeed(MixSeed(s_.seed + 0x5C1FF1E5ull,
                               static_cast<std::uint64_t>(slot)),
                       static_cast<std::uint64_t>(landing)));
  }

  // Where a droplet lands, drawn again until the rain accepts the place, so
  // the droplets move to where rain reaches rather than going missing. False
  // if it never does. `sky` is asked, which on a moving mesh refits a tree.
  bool Place(Rng& rng, double when, RainExposure& sky,
             SurfacePoint* sp) const {
    *sp = ScatterPoint(m_, rng);
    if (falloff_ > 0.0) {
      bool accepted = false;
      for (int tries = 0; tries < 256 && !accepted; ++tries) {
        if (tries > 0) *sp = ScatterPoint(m_, rng);
        accepted = rng.Uniform() < sky.Weight(*sp, when);
      }
      if (!accepted) return false;
    }
    return true;
  }

  // Lands the next droplet of one slot at `when`. False if nowhere was found.
  bool Land(int slot, double when) {
    const std::size_t own = static_cast<std::size_t>(slot);
    const bool drawnAhead = own < ahead_.size() && ahead_[own].drawn;
    Rng rng = drawnAhead ? ahead_[own].rng : Dice(slot, landings_[own]);
    ++landings_[own];
    if (drawnAhead) ahead_[own].drawn = false;   // a first try is used once
    // ponytail: a few draws to land clear of other mist and where the rain
    // reaches; a surface too crowded or too sheltered for that leaves the
    // slot empty until something else frees room, rather than looping.
    for (int attempt = 0; attempt < 16; ++attempt) {
      SurfacePoint sp;
      if (attempt == 0 && drawnAhead) {
        if (!ahead_[own].found) return false;
        sp = ahead_[own].sp;
      } else if (!Place(rng, when, exposure_, &sp)) {
        return false;
      }
      Bead drip;
      drip.tri = sp.tri;
      drip.pos = sp.pos;
      drip.t0 = when;
      // Until picked up, which sets its end then; never on its own, so its
      // readout never shrinks it away. A time that does not depend on the
      // range, for the same reason as above.
      drip.t1 = kLiesForever;
      drip.radius = s_.mistRadius * (kMistSmallest + kMistSpread * rng.Uniform());
      drip.track = drip.radius;   // it wetted nothing, it just landed
      drip.prev = -1;
      drip.drop = -1;             // nobody's trail, so no sweep joins it
      drip.linkUntil = drip.t0;   // and it is never one piece with anything
      drip.mist = slot;
      if (s_.trailVary > 0.0) {
        Rng dice(MixSeed(MixSeed(s_.seed + 0x0DDBA11ull,
                                 static_cast<std::uint64_t>(slot)),
                         landings_[static_cast<std::size_t>(slot)]));
        drip.jitter = 1.0 + (dice.Uniform() * 2.0 - 1.0) * s_.trailVary;
      }
      if (Crowded(drip)) continue;
      grid_.Add(static_cast<int>(plan_.beads.size()), drip.pos);
      plan_.beads.push_back(drip);
      return true;
    }
    return false;
  }

  // Whether `drip` would lie on a droplet already there.
  //
  // Two bodies of water that intersect are the one thing the skin cannot
  // express: from outside it is a seam, and from inside it is a surface
  // in the middle of the water that a refracting shader draws. Measured,
  // droplet on droplet was the largest single kind of it, and the stipple
  // is the one population where it can simply be placed clear instead,
  // because a droplet never moves.
  bool Crowded(const Bead& drip) const {
    int x, y, z;
    grid_.Coords(drip.pos, &x, &y, &z);
    // Two droplets touch at up to twice the largest, each being kMistSmallest
    // to kMistSmallest + kMistSpread of Mist size; two were asked for, which
    // missed overlaps once the mist was over 3.3 times the drops (the audit
    // of 2026-09-29).
    const int look = static_cast<int>(kMistTouch * s_.mistRadius / grid_.cell) + 1;
    for (int dx = -look; dx <= look; ++dx) {
      for (int dy = -look; dy <= look; ++dy) {
        for (int dz = -look; dz <= look; ++dz) {
          const std::uint64_t at = grid_.Slot(x + dx, y + dy, z + dz);
          for (int k = grid_.head[at]; k >= 0;
               k = grid_.next[static_cast<std::size_t>(k)]) {
            const Bead& other = plan_.beads[static_cast<std::size_t>(k)];
            if (other.mist < 0) continue;       // somebody's trail
            if (other.t1 <= drip.t0) continue;  // already picked up
            if (Length(other.pos - drip.pos) < other.radius + drip.radius) {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

  const Mesh& m_;
  const Settings& s_;
  Plan& plan_;
  BeadGrid& grid_;
  const bool misty_;
  const double falloff_;
  RainExposure exposure_;
  std::vector<int> landings_;
  std::vector<double> beat_;
  std::vector<double> rank_;
  const double refill_;
  std::vector<Ahead> ahead_;
  std::vector<std::pair<int, double>> waiting_;
};

}  // namespace

namespace {

// A flow source's drops (docs/superpowers/specs/2026-09-30-flow-sources-design.md). First values, measured in
// the harness (--sourcestats) and to be judged by the user:
//
// How fast a Drip source's drop grows at Flow 100, in metres of radius a
// simulated second: from nothing to the 2.5 mm that slides on a wall in
// a little over a second.
constexpr double kSourceGrowth = 2e-3;
// How fast a Stream source's drop grows, whatever the Flow: fast, so each
// runs off within a few steps and the next is right behind it.
constexpr double kStreamGrowth = 2e-2;
// A Stream source's drops a simulated second at Flow 100.
constexpr double kSourceRate = 20.0;
// How many drops a Drip source may give a simulated second, for its slots:
// more than it can at Flow 100, where a drop needs about a second.
constexpr double kDripsPerSecond = 2.0;
// The most slots one source holds. A source that has used them all gives
// no more.
constexpr int kSourceSlots = 4096;
// The most slots water arriving from outside a plan takes
// (SourceList::arrivals): one each, as they come in bursts along a zone's
// edge. An arrival that finds none free waits for the next step.
constexpr int kArrivalSlots = 20000;
// The size a source's drop starts at, and how long it swells in over when
// Merge blend is 0.
constexpr double kSourceSeedRadius = 2e-4;
constexpr double kSourceSwell = 0.12;

// A source as planning goes: where its drops come out, by area times
// strength over the triangles; when, on the display clock; how many slots it
// has, the next one to wake, the Drip drop still growing, and the Stream's
// next beat.
struct SourceRun {
  std::vector<double> prefix;
  bool stream = false;
  double from = 0.0, to = 0.0;
  double rate = 0.0;
  int slots = 0;
  int next = 0;
  int feeding = -1;
  double nextAt = 0.0;
  double seedRadius = kSourceSeedRadius;
};

// A source's slot takes a drop: at a place in the source's faces, from a
// seed of a size, swelling in from nothing so that it throws no crown
// (RainLandings takes only water that arrives whole), and fed where it is.
void WakeSource(const StepContext& c, DropState& p,
                const std::vector<double>& prefix, double seedRadius) {
  if (p.openResting >= 0) {
    (*c.out)[static_cast<std::size_t>(p.openResting)].seg.t1 = c.Now(p);
  }
  Respawn(c.m, c.s, c.world, p);
  p.waiting = false;
  const SurfacePoint sp = ScatterPointBy(c.m, prefix, p.rng);
  p.tri = sp.tri;
  p.pos = sp.pos;
  p.vel = Vec3{};
  p.radius = seedRadius;
  p.mass = MassFromRadius(p.radius);
  p.feeding = true;
  p.feedAt = p.pos;
  p.share = 1.0;
  p.sourceMost = p.source;
  const double swell = c.s.mergeBlend > 0.0 ? c.s.mergeBlend : kSourceSwell;
  p.SetFade(0.0, 1.0, p.local, p.local + swell, false);
}

// An arrival's slot takes its body: whole, at its place and speed, as a
// drop that lands from a fall does (Land), so it throws no raindrop's crown.
void WakeArrival(const StepContext& c, DropState& p, const Arrival& a) {
  if (p.openResting >= 0) {
    (*c.out)[static_cast<std::size_t>(p.openResting)].seg.t1 = c.Now(p);
  }
  Respawn(c.m, c.s, c.world, p);
  p.waiting = false;
  // Not a raindrop landing: a stretch marked replaced with its full size is
  // what RainLandings takes for one, and with splashes on every drop handed
  // on threw a crown (the review of 2026-10-05). A drop landing from a fall
  // is not marked either (Land).
  p.justReplaced = false;
  p.tri = a.tri;
  p.pos = a.pos;
  if (a.falling) {
    // Dripped off a strip: in the air, falling on as a drop that let go of
    // the object does (StartFalling), from the place it left.
    p.vel = a.vel * (1.0 / (c.s.timeScale > 0.0 ? c.s.timeScale : 1.0));
    p.radius = a.radius;
    p.mass = MassFromRadius(a.radius);
    p.hanging = false;
    p.falling = true;
    p.letGo = false;
    p.fallTri = a.tri;
    p.fallFrom = a.from;
    p.mayLand = c.catcher != nullptr &&
                c.catcher->Up(p.pos) > c.catcher->Floor(c.Now(p)) + p.radius;
    if (p.mayLand) {
      p.dyingUntil = p.local + kLongestFall;
    } else {
      FadeWhileFalling(p, c.s);
    }
    BreakUpInAir(c, p);
    return;
  }
  // Per display second in, per simulated second on the surface, and along
  // the face it lands on: handed on round a wall's foot onto the underside,
  // it came with a speed straight into that face (the review of 2026-10-05).
  const Vec3 v = a.vel * (1.0 / (c.s.timeScale > 0.0 ? c.s.timeScale : 1.0));
  p.vel = AlongSurface(v, c.m.normals[static_cast<std::size_t>(a.tri)]);
  p.radius = a.radius;
  p.mass = MassFromRadius(a.radius);
}

// The flow sources as planning goes, each with what its water feels
// (docs/superpowers/specs/2026-09-30-flow-sources-design.md): where its drops
// come out, by area times strength, and when, and how many slots it holds. A
// source that can give nothing in the range has no slot, and the plan is the
// plan without it. `given` are the settings as the host handed them in, from
// which a source's own controls are made as the Drippy object's are.
std::vector<SourceRun> SourceRunsOf(const Mesh& m, const Settings& s,
                                    const Settings& given,
                                    const SourceList& sources,
                                    std::vector<SourceFeel>* feels) {
  std::vector<SourceRun> runs;
  const double ts = s.timeScale > 0.0 ? s.timeScale : 1.0;
  for (const Source& src : sources.sources) {
    SourceRun run;
    run.stream = src.mode == SourceMode::Stream;
    run.prefix.assign(m.tris.size() + 1, 0.0);
    for (std::size_t t = 0; t < m.tris.size(); ++t) {
      const int face =
          m.hostFace.empty() ? static_cast<int>(t) : m.hostFace[t];
      double w = 0.0;
      if (face >= 0 && static_cast<std::size_t>(face) < src.strength.size()) {
        w = src.strength[static_cast<std::size_t>(face)];
      }
      if (!(w > 0.0)) w = 0.0;   // below 0, or not a number
      run.prefix[t + 1] = run.prefix[t] + m.areas[t] * w;
    }
    // Spread below 1: only the faces near the lowest of them give water,
    // within that share of the farthest one's distance from it. At 1 the
    // sum above stands to the bit.
    const double spread =
        src.spread > 0.0 ? std::min(src.spread, 1.0) : 0.0;
    if (spread < 1.0 && run.prefix.back() > 0.0) {
      const Vec3 down = Normalized(s.gravity);
      int low = -1;
      for (std::size_t t = 0; t < m.tris.size(); ++t) {
        if (!(run.prefix[t + 1] > run.prefix[t])) continue;
        if (low < 0 || Dot(m.centres[t], down) >
                           Dot(m.centres[static_cast<std::size_t>(low)], down)) {
          low = static_cast<int>(t);
        }
      }
      const Vec3 exit = m.centres[static_cast<std::size_t>(low)];
      double reach = 0.0;
      for (std::size_t t = 0; t < m.tris.size(); ++t) {
        if (run.prefix[t + 1] > run.prefix[t]) {
          reach = std::max(reach, Length(m.centres[t] - exit));
        }
      }
      const double within = spread * reach;
      std::vector<double> kept(run.prefix.size(), 0.0);
      for (std::size_t t = 0; t < m.tris.size(); ++t) {
        const double own = run.prefix[t + 1] - run.prefix[t];
        const bool near = static_cast<int>(t) == low ||
                          Length(m.centres[t] - exit) <= within;
        kept[t + 1] = kept[t] + (own > 0.0 && near ? own : 0.0);
      }
      run.prefix = std::move(kept);
    }
    const int b = std::max(src.startFrame, s.frameStart);
    const int e = std::min(src.endFrame, s.frameEnd);
    run.from = static_cast<double>(b) / s.fps;
    run.to = static_cast<double>(e) / s.fps;
    run.nextAt = run.from;
    const double flow = src.flow > 0.0 ? std::min(src.flow, 100.0) : 0.0;
    SourceFeel feel;
    // At the size the scene's drops are, Global Scale and Drop size in it.
    const double unit = s.radiusMean / Settings{}.radiusMean;
    feel.growth = unit * (run.stream ? kStreamGrowth : kSourceGrowth * flow / 100.0);
    run.seedRadius = unit * kSourceSeedRadius;
    feel.follows = src.followsTrack > 0.0 ? std::min(src.followsTrack, 1.0) : 0.0;
    feel.from = run.from;
    feel.to = run.to;
    // Drop size: its hold while it is fed, the square of the size.
    {
      const double size =
          src.dropSize > 1.0 ? std::min(src.dropSize, 2.5) : 1.0;
      feel.feedHold = size * size;
    }
    feel.cling = src.cling > 0.0 ? std::min(src.cling, 1.0) : 0.0;
    // Its own of the Drippy object's controls (SourceOverrides), made into
    // its whole settings once, as the object's are (FromControls), at the
    // scene's size (AtScale); its drops take what each sets.
    const std::vector<ControlValue> overrides = SourceOverrides(src);
    if (!overrides.empty()) {
      const Settings made = Validated(AtScale(FromControls(overrides, given)));
      if (src.runSpeed >= 0.0) feel.dragPerRadius = made.dragPerRadius;
      if (src.streakLength >= 0.0) feel.trailFilm = made.trailFilm;
      if (src.streaksStay > 0.0) {
        feel.stays = true;
        feel.staysFilamentLife = made.filamentLife;
        feel.staysTrailLife = made.trailLife;
        feel.staysKeepsWater = made.trailKeepsWater;
        feel.staysDrawBack = made.trailDrawBack;
      }
    }
    run.rate = kSourceRate * flow / 100.0;   // drops a simulated second
    if (e >= b && flow > 0.0 && !m.tris.empty() && run.prefix.back() > 0.0) {
      const double seconds =
          static_cast<double>(e - b) / s.fps * ts + 1.0 / kStepsPerSecond;
      const double perSecond = run.stream ? run.rate : kDripsPerSecond;
      run.slots = static_cast<int>(
          std::min(static_cast<double>(kSourceSlots),
                   std::ceil(seconds * perSecond) + 1.0));
    }
    runs.push_back(std::move(run));
    feels->push_back(feel);
  }
  return runs;
}

// Where each kind of slot lies among a plan's drops, in this order: the
// rain's; the arrivals' (SourceList::arrivals), empty until an arrival wakes
// one; the spare ones a body too big for itself sheds or breaks into; and
// the sources', which end the plan. PlanIsWhole reads the order back through
// Plan::sourceFrom and Plan::sourceOffset, so it is laid out here alone.
struct PlanSlots {
  int arriveFrom = 0, arriveSlots = 0;
  int spareFrom = 0;
  int sourceFrom = 0;
  // As Plan::sourceOffset: empty where no source holds a slot.
  std::vector<int> sourceOffset;
  int count = 0;
  bool IsArrival(int d) const {
    return d >= arriveFrom && d < arriveFrom + arriveSlots;
  }
  // Source k's slots, from `SourceFirst(k)` to before `SourceEnd(k)`.
  int SourceFirst(std::size_t k) const { return sourceFrom + sourceOffset[k]; }
  int SourceEnd(std::size_t k) const { return sourceFrom + sourceOffset[k + 1]; }
  // The source slot `d` (at or past sourceFrom) belongs to.
  std::size_t SourceOf(int d) const {
    std::size_t k = 0;
    while (SourceEnd(k) <= d) ++k;
    return k;
  }
};

// `rain` slots for the rain, `arrivals` bodies arriving, the sources' slots
// as `runs` hold them, and the spares where Break up is on.
PlanSlots LayOutSlots(int rain, std::size_t arrivals,
                      const std::vector<SourceRun>& runs, bool breakUp) {
  PlanSlots out;
  int count = rain;
  // Spare slots past the rain's, for the water a body too big for itself
  // sheds or breaks into: eight times as many, since a piece lives on as
  // water where it lands and keeps its slot, and the plan without them where
  // it is off. Four were enough only while most shed drops merged straight
  // back into their body and gave their slot back; placed clear of it, they
  // stay, and big drops on a ceiling used every spare, so falls went whole
  // (the audit of 2026-09-28). A spare slot that never wakes costs one empty
  // stretch. Where every spare holds water, a body keeps what could not go,
  // counted in Plan::BreakUpTally.
  // Water arriving from outside the plan (SourceList::arrivals): a slot
  // each after the rain's, empty until its arrival wakes it. Before the
  // spare slots, which a break-up may take, and before the sources', whose
  // slots end the plan.
  out.arriveFrom = count;
  out.arriveSlots = static_cast<int>(
      std::min<std::size_t>(arrivals, static_cast<std::size_t>(kArrivalSlots)));
  count += out.arriveSlots;
  out.spareFrom = count;
  int sourceSlots = 0;
  for (const SourceRun& run : runs) sourceSlots += run.slots;
  if (breakUp && (count > 0 || sourceSlots > 0)) {
    count += std::max(64, 8 * count);
  }
  out.sourceFrom = count;
  if (sourceSlots > 0) {
    out.sourceOffset.push_back(0);
    for (const SourceRun& run : runs) {
      out.sourceOffset.push_back(out.sourceOffset.back() + run.slots);
    }
    count += sourceSlots;
  }
  out.count = count;
  return out;
}

// What a drop feels this step, `f`, its gravity or the pull of a moving
// skin, tilted towards an edge on a level top where Runs off level tops
// does. A stretch replays one trajectory worked out from one force, so one
// open under another force ends here; a resting one only where the rain law
// reads which way is up, and not in a slot holding no water: it has no
// growth law to end, and closed at every sample its one empty stretch
// became one a piece of every step, 991 thousand of the 1.09 million
// stretches of the paddle wheel's plan (2026-09-28). Both meshes, still and
// moving, feel through here.
void FeelThisStep(DropState& ds, const Vec3& f, const Settings& s) {
  if (f.x != ds.felt.x || f.y != ds.felt.y || f.z != ds.felt.z) {
    ds.CloseMoving();
    ds.spillTri = -1;
    if (s.poolFill > 0.0 && !ds.waiting) {
      ds.CloseResting();
    }
  }
  ds.felt = f;
}

}  // namespace

Plan BuildPlan(const Mesh& m, const Settings& given,
               const PlanProgress* progress, const MeshMotion* motion,
               const RainOverTime* rain, const Plan* reuse,
               const ForParts& threads, const SourceList* sources) {
  // Scale is folded in here, as everywhere settings come in, so a host that
  // hands the artist's settings as they are gets it (the audit of
  // 2026-09-24). AtScale sets Scale back to 1, so applying it first too
  // changes nothing.
  Settings askedRaw = Validated(AtScale(given));
  // Big Surface is for filling a big surface with rain (the user,
  // 2026-10-06): no flow source, a hero object's detail, is planned in it,
  // and it always rains on the whole surface, where Whole Surface off left
  // the zones dry and copied nothing. A host greys both out.
  if (askedRaw.tiles > 0.0) {
    askedRaw.wholeSurface = 1.0;
    sources = nullptr;
  }
  const Settings asked = askedRaw;
  // Big Surface on a still object: strips copied across its flat stretches,
  // the rest planned in full (drippy_tiles.h). On a moving one nothing is
  // copied, and its Amount is per square metre as in Big Surface.
  const bool movingAsked = motion != nullptr && static_cast<bool>(motion->pointsAt);
  if (asked.tiles > 0.0 && !movingAsked) {
    return PlanBigSurface(m, asked, progress, rain, threads, sources);
  }
  Settings perArea = asked;
  if (asked.tiles > 0.0) {
    const double area = m.areaPrefix.empty() ? 0.0 : m.areaPrefix.back();
    perArea.dropCount = static_cast<int>(std::min(1e7, std::round(asked.tilesPerM2 * area)));
    perArea.mistCount =
        asked.dropCount > 0
            ? RoundToInt(static_cast<double>(asked.mistCount) / asked.dropCount * perArea.dropCount)
            : 0;
  }
  // Whole Surface off: the rain gives no water, only the sources do. No
  // raindrops and no mist; the splash stage draws no free crowns. The key
  // is taken from what was asked, as a host asks it again.
  Settings dry = perArea;
  if (!(asked.wholeSurface > 0.0)) {
    dry.dropCount = 0;
    dry.mistCount = 0;
    // No rain grows still water or fills a hollow either; a source's drop is
    // fed by its source (AdvanceDrop).
    dry.rain = 0.0;
    dry.poolFill = 0.0;
  }
  const Settings& s = dry;
  Plan plan;
  plan.settings = s;
  plan.meshTris = static_cast<int>(m.tris.size());
  // Every frame of a motion is read and checked here, once, before anything
  // is planned on it.
  const bool moving = motion != nullptr && static_cast<bool>(motion->pointsAt);
  const PlanKeys keys = PlanKeysChecked(m, asked, moving ? motion : nullptr,
                                        rain, &plan.badFrame, true, sources);
  plan.key = keys.all;
  plan.waterKey = keys.water;
  plan.splashKey = keys.splash;
  plan.moving = moving;
  const std::vector<Arrival>* arrivals =
      sources != nullptr && !sources->arrivals.empty() ? &sources->arrivals : nullptr;
  std::vector<SourceFeel> feels;
  std::vector<SourceRun> runs;
  if (sources != nullptr) runs = SourceRunsOf(m, s, given, *sources, &feels);
  const PlanSlots slots =
      LayOutSlots(s.dropCount > 0 ? s.dropCount : 0,
                  arrivals == nullptr ? std::size_t{0} : arrivals->size(), runs,
                  s.breakUp > 0.0);
  plan.dropCount = slots.count;
  plan.sourceFrom = slots.sourceFrom;
  plan.sourceOffset = slots.sourceOffset;
  plan.t0 = static_cast<double>(s.frameStart) / s.fps;
  plan.t1 = static_cast<double>(s.frameEnd) / s.fps;
  plan.timeScale = s.timeScale > 0.0 ? s.timeScale : 1.0;
  plan.dropOffset.assign(plan.dropCount + 1, 0);
  if (plan.badFrame >= 0) return plan;
  // Where the mesh stands at each frame, when it moves. Made before anything
  // else, because splashes need it even where there is no water to plan: with
  // Drops at 0 they were planned on the object standing still (the audit of
  // 2026-09-21).
  std::unique_ptr<PoseSource> pose;
  if (moving) pose.reset(new PoseSource(m, s, *motion, plan.t0));
  // Another of the same, for a part of the work on another thread: a pose
  // keeps the samples it last read, so each part asks one of its own.
  const auto posed = [&]() {
    return std::unique_ptr<PoseSource>(
        pose ? new PoseSource(m, s, *motion, plan.t0) : nullptr);
  };
  // Splashes, last and apart: a side table planned from the rain, the mesh
  // and where the water landed its raindrops, after the water is finished,
  // so nothing that plans the water can read it and it can write nothing
  // there. Rain reaches a face as it reaches
  // the mist at full rain shadow, whatever the mist's own setting, and on a
  // moving mesh the crown is aimed by the pose it lands on.
  //
  // A plan handed in gives either stage whose key matches as it is, so moving
  // a splash control plans the splashes alone and moving anything else plans
  // the water alone. Splashes are planned from SplashSettings, so their key
  // is everything they can read.
  const bool usable = reuse != nullptr && !reuse->cancelled &&
                      reuse->badFrame < 0 && reuse->key != 0;
  const bool keepSplashes = usable && reuse->splashKey == plan.splashKey;
  const bool keepWater = usable && reuse->waterKey == plan.waterKey;
  const Settings splashing = SplashSettings(s);
  // The water is the first part of the bar and the splashes the rest, and
  // Cancel is asked in both: it was asked in the water's step loop alone, so
  // a splash-only replan could not be stopped and the bar stood still (the
  // audit of 2026-09-24).
  const bool splashesPlanned = !keepSplashes && splashing.splashAmount > 0.0 &&
                               !m.tris.empty();
  const double waterShare = splashesPlanned ? 0.7 : 1.0;
  const auto stoppedPlan = [&]() {
    Plan stopped;
    stopped.dropOffset.assign(1, 0);
    stopped.t0 = plan.t0;
    stopped.t1 = plan.t1;
    stopped.timeScale = plan.timeScale;
    stopped.cancelled = true;
    stopped.settings = s;
    stopped.meshTris = plan.meshTris;
    return stopped;
  };
  // The splash stage's share of the bar, split evenly over its passes.
  const auto splashPart = [&](int part, int parts) {
    return StageProgress([&, part, parts](double f) {
      const double done = (part + f) / parts;
      if (progress && progress->at) progress->at(PlanStage::Splashes, done);
      if (!progress || !progress->report) return true;
      return progress->report(waterShare + (1.0 - waterShare) * done);
    });
  };
  const auto planSplashes = [&]() {
    if (keepSplashes) {
      plan.splashes = reuse->splashes;
      plan.splashDrops = reuse->splashDrops;
      plan.splashFeet = reuse->splashFeet;
      plan.splashLandings = reuse->splashLandings;
      plan.splashClears = reuse->splashClears;
      plan.splashSpan = reuse->splashSpan;
      return true;
    }
    return PlanSplashStage(m, splashing, rain, pose.get(), posed, threads,
                           splashPart, &plan);
  };
  if (keepWater) {
    Plan kept = *reuse;
    kept.settings = plan.settings;
    kept.key = plan.key;
    kept.waterKey = plan.waterKey;
    kept.splashKey = plan.splashKey;
    kept.splashes.clear();
    kept.splashDrops.clear();
    kept.splashFeet.clear();
    kept.splashLandings.clear();
    kept.splashClears.clear();
    kept.splashSpan = 0.0;
    plan = std::move(kept);
    if (!planSplashes()) return stoppedPlan();
    return plan;
  }
  // A mesh with no area has nowhere for water to be: all of it was put on
  // its last triangle (the audit of 2026-09-24).
  // Water arriving from outside still has somewhere to be on a mesh the
  // rain does not reach (Big Surface's detail plan of an object that is all
  // zones).
  const bool noArea = m.tris.empty() ||
                      (!(RainPrefix(m).back() > 0.0) && slots.arriveSlots == 0);
  // A range of one frame is a still: the warmup still rains before it, or
  // a render of one frame came out dry (the audit of 2026-09-29), at Warmup
  // 0 too (2026-10-04).
  const bool nothingToPlan = plan.t1 < plan.t0;
  if (plan.dropCount == 0 || noArea || nothingToPlan) {
    // Splashes need no drops: rain can land on an object with no water on it.
    if (!planSplashes()) return stoppedPlan();
    return plan;
  }

  // Sped-up time: the artist's Speed control stretches the simulated span
  // without touching the frame range.
  //
  // Plus however long it has been raining before the first frame. That time
  // is planned exactly like the rest and simply never looked at: the origin
  // moves back instead of the range moving forward, so frame 0 still means
  // frame 0 and everything the readout does is unchanged.
  // A still at Warmup 0 is planned over one step before its frame: over no
  // time at all every stretch had no length and it came out dry (the audit
  // of 2026-10-04).
  const double lead = s.warmup > 0.0 ? s.warmup
                      : (plan.t1 == plan.t0 ? 1.0 / kStepsPerSecond : 0.0);
  const double span = (plan.t1 - plan.t0) * plan.timeScale + lead;
  const double origin = plan.t0 - lead / plan.timeScale;

  // Where the rain reaches, with Rain shadow, for the raindrops and the
  // still water; mist asks its own.
  const double shadow =
      s.mistFalloff < 0.0 ? 0.0 : (s.mistFalloff > 1.0 ? 1.0 : s.mistFalloff);
  std::unique_ptr<RainExposure> dropSky;
  // Asked whatever Rain (the growth) says: raindrops land only where rain
  // reaches, and at Rain 0 they landed under shelter (the audit of
  // 2026-09-29).
  if ((shadow > 0.0 || s.dryTops > 0.0) && !m.tris.empty()) {
    dropSky.reset(new RainExposure(m, s, shadow, pose.get()));
  }
  std::vector<DropState> drops(static_cast<std::size_t>(plan.dropCount));
  for (int d = 0; d < plan.dropCount; ++d) {
    if (slots.IsArrival(d)) {
      // An arrival's slot: empty until its arrival wakes it, which puts it
      // where the arrival says; its dice only break up what it carries.
      DropState& ds = drops[static_cast<std::size_t>(d)];
      ds.rng = Rng(MixSeed(MixSeed(s.seed, 0x41727269ULL),
                           static_cast<std::uint64_t>(d - slots.arriveFrom)));
      ds.tri = 0;
      ds.radius = kSourceSeedRadius;
      ds.mass = MassFromRadius(ds.radius);
      ds.rainRank = 2.0;
      continue;
    }
    if (d >= slots.sourceFrom) {
      // A source's slot: its dice are the source's own, numbered within it,
      // so another source added or taken away changes none of them. Empty
      // until the source wakes it.
      const std::size_t k = slots.SourceOf(d);
      const int j = d - slots.SourceFirst(k);
      DropState& ds = drops[static_cast<std::size_t>(d)];
      ds.rng = Rng(MixSeed(sources->sources[k].seed,
                           static_cast<std::uint64_t>(j)));
      const SurfacePoint sp = ScatterPointBy(m, runs[k].prefix, ds.rng);
      ds.tri = sp.tri;
      ds.pos = sp.pos;
      ds.radius = kSourceSeedRadius;
      ds.mass = MassFromRadius(ds.radius);
      ds.rainRank = 2.0;
      ds.source = static_cast<int>(k);
      continue;
    }
    // Every drop rolls its own dice. See MixSeed in drippy_math.h.
    drops[d].rng = Rng(MixSeed(s.seed, static_cast<std::uint64_t>(d)));
    const SurfacePoint sp = ScatterUnderRain(m, drops[d].rng, dropSky.get(), origin);
    drops[d].tri = sp.tri;
    drops[d].pos = sp.pos;
    drops[d].radius = DrawRadius(s, s.gravity, drops[d].rng);
    drops[d].mass = MassFromRadius(drops[d].radius);
    drops[d].rainRank = RainRank(s.seed, d);
    // A spare slot is never rained into: its rank is past any share.
    if (d >= slots.spareFrom) drops[d].rainRank = 2.0;
  }
  // Slots the rain before the first frame does not reach start empty.
  {
    const double first = RainShareAt(rain, s, plan.t0);
    for (DropState& ds : drops) ds.waiting = !(ds.rainRank < first);
  }

  // How much simulated time may pass between two contact checks.
  //
  // This is a physical interval, not a fraction of the frame range, and that
  // matters: derived per frame and rounded up, it stopped being proportional
  // to the Speed control, so running at double speed for half the range no
  // longer landed where normal speed for the whole range did.
  //
  // The same interval with merging off, and a share of it with `mergeSteps`.
  // Both used to divide the whole span, the warmup included, by the ticks of
  // the range, so the step grew with the warmup and the length of the shot:
  // 0.18 s against a thirtieth at the viewer's warmup (the audit of
  // 2026-09-21).
  double dtStep;
  if (s.mergeSteps > 0) {
    dtStep = 1.0 / kStepsPerSecond / s.mergeSteps;
  } else {
    // One tick, a frame at 30 fps, because contacts are judged over the whole of a step rather
    // than at the instant it ends: a pair that crossed inside one is found
    // just the same. Sized for tunnelling instead, it was 983 steps against
    // 200, and a drop was advanced five times as often for it.
    //
    // A step of simulated time, whatever Speed says: it was a thirtieth of a
    // DISPLAYED second, so slow motion stepped finer and was another shower
    // (Speed 0.5 against 1: 205 of 250 slots apart), which Speed promises it
    // is not (the audit of 2026-09-29).
    dtStep = 1.0 / kStepsPerSecond;
  }
  if (!(dtStep > 0.0)) dtStep = span;

  // ponytail: a hard ceiling on total work. An extreme Speed or an extreme
  // size spread under-samples contacts rather than running for ever.
  const double maxSteps = 200000.0;
  if (span / dtStep > maxSteps) dtStep = span / maxSteps;

  int steps = static_cast<int>(std::ceil(span / dtStep));
  if (steps < 1) steps = 1;

  // Where water has already been, answered from the beads themselves.
  BeadField wet;
  wet.Prepare(s);
  BeadGrid beadGrid;
  beadGrid.Prepare(s);

  MistLander mist(m, s, plan, beadGrid, pose.get(), origin);
  mist.LandFirst(threads, posed, RainShareAt(rain, s, plan.t0), origin);


  ContactGrid grid;
  std::vector<bool> gone;
  if (s.merge) {
    grid.Prepare(plan.dropCount);
    gone.assign(static_cast<std::size_t>(plan.dropCount), false);
  }

  // The curvature the water feels, spread out to reach a capillary length
  // from a fold rather than one triangle. Once per plan, because the reach is
  // a setting and travels with Scale.
  const std::vector<double> curve =
      s.curveSteer != 0.0
          ? SpreadCurvature(m, DetachRadius(s.edgeGrip, Length(s.gravity)))
          : std::vector<double>();

  // How water stands on the mesh, for water that pours off ground that
  // cannot hold it. Only built when asked for, so at 0 nothing is flooded.
  const bool grounded = s.overflow > 0.0 || s.poolFill > 0.0;
  // And where level tops drain, with Level runoff, which asks nothing else
  // of the ground.
  const bool runoff = s.levelRunoff > 0.0;
  Ground ground = grounded || runoff ? BuildGround(m, s.gravity) : Ground();
  // Which frame's pose `ground` was last asked for on a moving mesh, and the
  // points it was built on, so a pose that has not moved keeps it.
  int groundFrame = -1;
  std::vector<Vec3> groundPoints = moving && (grounded || runoff)
                                      ? m.points
                                      : std::vector<Vec3>();

  std::vector<TaggedSegment> tagged;
  std::vector<int> mistTaken;
  std::vector<int> lyingAt;
  // The settings a drop on a moving mesh is stepped with: these, with the
  // gravity it feels in place of the world's.
  Settings feltSettings = s;
  // The settings the drops are stepped with: these, with the rain of the
  // moment. Only `rain` ever differs from `s`, and at a share of 1 it is the
  // same double, so a plan without a curve is untouched.
  Settings rained = s;
  StepContext ctx{
      m, rained, curve, grounded ? &ground : nullptr, origin,
      &tagged, &plan.beads, &wet, &beadGrid, &plan.stats.detachCount,
      &plan.stats.edgeReturnCount, &plan.stats.creaseCount, &plan.stats.strandedCount,
      &plan.stats.retakes, &mistTaken, pose.get(), s.gravity};
  Catcher catcher(m, s.gravity, pose.get(), LandsNear(s));
  if (s.landAgain > 0.0) ctx.catcher = &catcher;
  ctx.sky = dropSky.get();
  ctx.drops = &drops;
  ctx.firstSpare = slots.spareFrom;
  ctx.spareEnd = slots.sourceFrom;
  if (!feels.empty()) ctx.sourceFeel = &feels;
  // Which slots are a source's whose streaks stay, and which sources, for
  // the skin.
  std::vector<std::uint8_t> slotStays;
  plan.sourceStays.clear();
  for (std::size_t k = 0; k < feels.size() && k + 1 < slots.sourceOffset.size(); ++k) {
    plan.sourceStays.push_back(feels[k].stays ? 1 : 0);
    if (!feels[k].stays) continue;
    slotStays.resize(static_cast<std::size_t>(plan.dropCount), 0);
    for (int d = slots.SourceFirst(k); d < slots.SourceEnd(k); ++d) {
      slotStays[static_cast<std::size_t>(d)] = 1;
    }
  }
  if (!slotStays.empty()) ctx.slotStays = &slotStays;
  ctx.breakUp = &plan.stats.breakUp;
  // The same, handed the settings a drop on a moving mesh feels.
  auto feeling = [&](const Settings& felt) { return With(ctx, felt); };
  double lastUntil = 0.0;
  double lastShare = 1.0;
  double stepFrom = 0.0;
  std::size_t nextArrival = 0;
  int arriveNext = 0;
  for (int step = 1; step <= steps; ++step) {
    // Boundaries land on absolute multiples of dtStep, so two runs that
    // differ only in Speed still check contacts at the same simulated times.
    double until = dtStep * static_cast<double>(step);
    if (until > span || step == steps) until = span;
    if (progress && progress->report &&
        !progress->report(waterShare * static_cast<double>(step - 1) / steps)) {
      return stoppedPlan();
    }
    // Where this step takes the water, in display seconds, for a host's log.
    if (progress && progress->at) {
      progress->at(PlanStage::Water, origin + until / plan.timeScale);
    }
    // The pose this step sees: the frame nearest its middle, and the first
    // one, standing still, while it is still raining before the range.
    int frame = 0;   // the sample, which is the frame with one subframe
    bool warming = false;
    if (pose) {
      const double mid = origin + 0.5 * (stepFrom + until) / plan.timeScale;
      frame = pose->SampleAt(mid);
      warming = pose->Warming(mid);
      // How water stands on the ground is the pose's: heights, where rain
      // drains, what a hollow holds. What a drop last asked of the ground
      // is asked again.
      if ((grounded || runoff) && frame != groundFrame) {
        groundFrame = frame;
        const std::vector<Vec3>& now = pose->Points(frame);
        if (!std::equal(now.begin(), now.end(), groundPoints.begin(),
                        groundPoints.end(), SamePoint)) {
          ground = BuildGround(pose->Posed(frame), s.gravity);
          groundPoints = now;
          for (DropState& ds : drops) ds.spillTri = -1;
        }
      }
    }
    const double stepBegan = stepFrom;
    stepFrom = until;
    // How much it is raining this step: the frame nearest the middle of it,
    // and the first frame while it is raining before the range.
    const double share = RainShareAt(
        rain, s, origin + 0.5 * (stepBegan + until) / plan.timeScale);
    if (share != lastShare) {
      // A resting stretch replays one growth law, and the rain is part of
      // it: one that is open under another rain ends here. At step 1 none
      // is open yet.
      for (DropState& ds : drops) {
        if (!ds.waiting) ds.CloseResting();
      }
      lastShare = share;
    }
    rained.rain = s.rain * share;
    feltSettings.rain = rained.rain;
    ctx.rainShare = share;
    if (s.poolFill > 0.0) ShareTheFill(m, s, ground, &drops, &lyingAt);
    // The sources give water this step. Drip: a new drop once the last one
    // has left. Stream: on a steady beat, whatever the last one does. Both
    // only between Start and End, on the display clock.
    const double stepAt = origin + stepBegan / plan.timeScale;
    const double stepEnd = origin + until / plan.timeScale;
    for (std::size_t k = 0; k < runs.size(); ++k) {
      SourceRun& run = runs[k];
      if (run.slots == 0) continue;
      const int first = slots.SourceFirst(k);
      // The next of its slots whose drop has gone, round from the last one
      // taken, so a source whose drops leave gives water to its End.
      const auto wake = [&]() {
        for (int j = 0; j < run.slots; ++j) {
          const int slot = first + (run.next + j) % run.slots;
          DropState& p = drops[static_cast<std::size_t>(slot)];
          if (!FreeAt(ctx, p, ctx.Now(p))) continue;
          run.next = (slot - first + 1) % run.slots;
          WakeSource(ctx, p, run.prefix, run.seedRadius);
          return slot;
        }
        return -1;
      };
      if (!run.stream) {
        if (stepAt < run.from - 1e-9 || stepAt > run.to + 1e-9) continue;
        if (run.feeding < 0 ||
            !drops[static_cast<std::size_t>(run.feeding)].feeding) {
          run.feeding = wake();
        }
        continue;
      }
      // Held by Drop size, the drop at the source takes the water there: the
      // next comes when it has set off, or every drop born on its spot fed
      // it, and it grew past what one body may hold.
      const bool held = feels[k].feedHold != 1.0 && run.feeding >= 0 &&
                        drops[static_cast<std::size_t>(run.feeding)].feeding;
      while (!held && run.nextAt < stepEnd && run.nextAt <= run.to + 1e-9) {
        const int slot = wake();
        // No slot free: the beat waits for the next step, as a Drip does,
        // and the beats missed meanwhile are not made up in one burst. Set
        // to never, the stream stopped for the rest of the shot the first
        // time its slots ran out (the audit of 2026-10-04).
        if (slot < 0) {
          run.nextAt = stepEnd;
          break;
        }
        run.feeding = slot;
        run.nextAt += 1.0 / (run.rate * plan.timeScale);
      }
      if (held) {
        // The beat waits with it rather than pouring out all at once after.
        while (run.nextAt < stepEnd) run.nextAt += 1.0 / (run.rate * plan.timeScale);
      }
    }
    // Water arriving from outside in this step, each into the next free
    // slot of the arrivals'; none free, it waits for the next step.
    while (arrivals != nullptr && nextArrival < arrivals->size() &&
           (*arrivals)[nextArrival].t < stepEnd) {
      // One on no triangle of this mesh is nowhere to be: passed over.
      const int on = (*arrivals)[nextArrival].tri;
      if (on < 0 || on >= static_cast<int>(m.tris.size())) {
        ++nextArrival;
        continue;
      }
      int slot = -1;
      for (int j = 0; j < slots.arriveSlots; ++j) {
        const int k = slots.arriveFrom + (arriveNext + j) % slots.arriveSlots;
        const DropState& p = drops[static_cast<std::size_t>(k)];
        if (FreeAt(ctx, p, ctx.Now(p))) {
          slot = k;
          break;
        }
      }
      if (slot < 0) break;
      arriveNext = (slot - slots.arriveFrom + 1) % slots.arriveSlots;
      WakeArrival(ctx, drops[static_cast<std::size_t>(slot)], (*arrivals)[nextArrival]);
      ++nextArrival;
    }
    for (int d = 0; d < plan.dropCount; ++d) {
      DropState& ds = drops[static_cast<std::size_t>(d)];
      // It rains enough for this slot again: its raindrop lands now, where
      // its dice put it when the slot's last drop went.
      if (ds.waiting && ds.rainRank < share) {
        ds.waiting = false;
        ds.CloseResting();   // the empty stretch ends where this begins
        ds.justReplaced = true;
      }
      ds.stepFrom = ds.pos;
      ds.jumped = false;
      if (!pose) {
        // Tilted towards its edge on a level top, or back to gravity alone
        // the step after: either is another force, which ends the stretch.
        const Vec3 push =
            runoff ? RunoffPush(m, ground, s, ds, s.gravity) : Vec3{};
        const bool pushed = push.x != 0.0 || push.y != 0.0 || push.z != 0.0;
        if (pushed || ds.pushed) {
          Vec3 f = s.gravity;
          if (pushed) {
            f = s.gravity + push;
            f = f * (Length(s.gravity) / Length(f));
          }
          FeelThisStep(ds, f, s);
          ds.pushed = pushed;
          feltSettings.gravity = f;
          AdvanceDrop(feeling(feltSettings), ds, d, until);
        } else {
          AdvanceDrop(ctx, ds, d, until);
        }
      } else {
        // What it feels at `sample`, which FeelThisStep takes.
        bool pushedNow = false;
        auto feltAt = [&](int sample, bool warm) {
          if (ds.falling || ds.tri < 0) return s.gravity;
          const Vec3 felt = pose->Felt(sample, warm, ds.tri, ds.pos);
          if (!runoff) return felt;
          const Vec3 push = RunoffPush(m, ground, s, ds, felt);
          if (push.x == 0.0 && push.y == 0.0 && push.z == 0.0) return felt;
          pushedNow = true;
          const Vec3 f = felt + push;
          return f * (Length(felt) / Length(f));
        };
        auto feel = [&](const Vec3& felt) {
          FeelThisStep(ds, felt, s);
          feltSettings.gravity = felt;
          // Caught on an edge that no longer holds it: the pose has turned
          // so that the edge is no fold at all, or so that its own face
          // pulls it back from the edge. It is a drop on its face again.
          if (ds.hanging && ds.edgeLocal >= 0 && !ds.falling &&
              (!IsFold(m, feltSettings, ds.tri, ds.edgeLocal) ||
               PullsOffEdge(m, ds.tri, ds.edgeLocal, felt))) {
            ds.hanging = false;
            ds.onEdge = false;
            ds.edgeLocal = -1;
            ds.CloseSegments();
          }
        };
        // As many pieces as the motion has samples in a step, so a host at
        // 60 fps has every frame felt although a step spans two of them.
        // A step is a thirtieth of a simulated second, which is 1/Speed
        // thirtieths of a displayed one.
        const int n = std::max(
            1, static_cast<int>(std::lround(pose->Subframes() * s.fps /
                                            (kStepsPerSecond * plan.timeScale))));
        if (n == 1) {
          feel(feltAt(frame, warming));
          AdvanceDrop(feeling(feltSettings), ds, d, until);
        } else {
          // Subframes: the step in `n` pieces, each under what the drop
          // feels at its own sample. Only where that differs from one piece
          // to the next, which is where the skin under the drop moves
          // unevenly within the frame; a drop on skin standing still, or
          // moving steadily, is stepped once as before.
          auto pieceMid = [&](int k) {
            const double a = stepBegan + (until - stepBegan) * k / n;
            const double b = stepBegan + (until - stepBegan) * (k + 1) / n;
            return origin + 0.5 * (a + b) / plan.timeScale;
          };
          const Vec3 first = feltAt(pose->SampleAt(pieceMid(0)),
                                    pose->Warming(pieceMid(0)));
          bool even = true;
          for (int k = 1; k < n && even; ++k) {
            const Vec3 f = feltAt(pose->SampleAt(pieceMid(k)),
                                  pose->Warming(pieceMid(k)));
            even = f.x == first.x && f.y == first.y && f.z == first.z;
          }
          if (even) {
            feel(first);
            AdvanceDrop(feeling(feltSettings), ds, d, until);
          } else {
            for (int k = 0; k < n; ++k) {
              const double upTo =
                  k + 1 == n ? until
                             : stepBegan + (until - stepBegan) * (k + 1) / n;
              feel(feltAt(pose->SampleAt(pieceMid(k)),
                          pose->Warming(pieceMid(k))));
              AdvanceDrop(feeling(feltSettings), ds, d, upTo);
            }
          }
        }
        ds.pushed = pushedNow;
      }
      // Mist this drop picked up lands again on its slot's next beat after
      // the old droplet has finished sliding into the drop. So a slot lands
      // no more often than mist used to dry and land, and is empty for no
      // longer than it used to be.
      for (int taken : mistTaken) {
        const Bead picked = plan.beads[static_cast<std::size_t>(taken)];
        mist.LandAgain(picked.mist, picked.t1, rain);
      }
      mistTaken.clear();
    }
    // Mist slots waiting for rain land at the first step, at or after the
    // moment they were due, where it rains enough for them.
    mist.LandWaiting(origin + stepBegan / plan.timeScale,
                     origin + until / plan.timeScale, share);
    if (s.merge) {
      ResolveContacts(ctx, until - lastUntil, &drops, &grid, &gone,
                      &plan.stats.mergeCount);
      lastUntil = until;
    }
    ShedTooMuch(ctx, drops);

  }

  // Regroup: a stepped loop emits interleaved, the plan wants one run per
  // drop. This is a counting sort rather than a comparison sort, and it is
  // stable by construction because each drop's segments were already emitted
  // in time order.
  for (const TaggedSegment& ts : tagged) ++plan.dropOffset[ts.drop + 1];
  for (int d = 0; d < plan.dropCount; ++d) {
    plan.dropOffset[d + 1] += plan.dropOffset[d];
  }
  plan.segs.resize(tagged.size());
  std::vector<int> cursor(plan.dropOffset.begin(), plan.dropOffset.end() - 1);
  std::vector<std::pair<int, std::size_t>> shared;
  for (std::size_t k = 0; k < tagged.size(); ++k) {
    const TaggedSegment& ts = tagged[k];
    const int at = cursor[ts.drop]++;
    plan.segs[static_cast<std::size_t>(at)] = ts.seg;
    if (ts.share > 0.0f || ts.source >= 0) shared.emplace_back(at, k);
  }
  // Every stretch is at one place, so the order is total.
  std::sort(shared.begin(), shared.end());
  for (const auto& [at, k] : shared) {
    plan.shareSeg.push_back(at);
    plan.shareOf.push_back(tagged[k].share);
    plan.shareSource.push_back(tagged[k].source);
  }

  plan.beadAbsorb =
      s.mergeBlend > 0.0 ? s.mergeBlend / plan.timeScale : kInstant;
  // Twice a link's life, measured rather than chosen. The worst hundredth of
  // the frames where a run sheds thread loses 4.42 mm of it with no thinning
  // at all, 3.78 at half a link's life, 2.98 at one and 2.94 at two. Past
  // that it gets worse again: everything is so thin all the time that there
  // is no thread left to thin.
  plan.beadPinch = s.filamentLife > 0.0 ? s.filamentLife * 2.0 / plan.timeScale
                                        : kInstant;

  // Water a fast surface throws off, and the beads put in order of birth.
  plan.stats.landCount = catcher.landed;
  if (moving) {
    // Landed in the order of when they land, each once its moment has come:
    // asked where the rain reaches at the pose of that moment, a landing out
    // of order refitted the sky's tree every time, and the tire's plan took
    // twice as long.
    std::vector<std::pair<double, std::pair<int, double>>> due;
    auto landUpTo = [&](double upTo) {
      while (!due.empty() && due.front().first <= upTo) {
        std::pop_heap(due.begin(), due.end(), std::greater<>());
        const auto one = due.back();
        due.pop_back();
        mist.LandAgain(one.second.first, one.second.second, rain);
      }
    };
    ThrowOffLooseWater(
        m, s, pose.get(), posed, threads, plan,
        [&](int i) {
          const Bead& flew = plan.beads[static_cast<std::size_t>(i)];
          due.push_back({mist.NextBeat(flew.mist, flew.t1),
                         {flew.mist, flew.t1}});
          std::push_heap(due.begin(), due.end(), std::greater<>());
        },
        landUpTo);
    landUpTo(std::numeric_limits<double>::infinity());
    mist.LandStillWaiting(rain);
  }
  SortBeadsByBirth(plan);

  // How far back the readout walks for trail beads: the longest any of them
  // lives, measured rather than worked out, because a bead taken near the
  // end of its life goes over a window past it. Mist lies for the whole
  // range and is found by its slot instead.
  plan.beadLife = 0.0;
  for (const Bead& b : plan.beads) {
    if (b.mist >= 0) continue;
    if (b.t1 - b.t0 > plan.beadLife) plan.beadLife = b.t1 - b.t0;
  }
  if (mist.Misty()) {
    plan.mistOffset.assign(static_cast<std::size_t>(s.mistCount) + 1, 0);
    for (const Bead& b : plan.beads) {
      if (b.mist >= 0) ++plan.mistOffset[static_cast<std::size_t>(b.mist) + 1];
    }
    for (std::size_t k = 1; k < plan.mistOffset.size(); ++k) {
      plan.mistOffset[k] += plan.mistOffset[k - 1];
    }
    plan.mistBeads.assign(static_cast<std::size_t>(plan.mistOffset.back()), 0);
    std::vector<int> fill(plan.mistOffset.begin(), plan.mistOffset.end() - 1);
    for (std::size_t i = 0; i < plan.beads.size(); ++i) {
      const int slot = plan.beads[i].mist;
      if (slot < 0) continue;
      plan.mistBeads[static_cast<std::size_t>(
          fill[static_cast<std::size_t>(slot)]++)] = static_cast<int>(i);
    }
  }

  // Every drop's last segment has to reach the end of the range. One that
  // moves is only carried to it when it already ends there, to within a
  // rounding: carried any further it would be read as travelling on along
  // that trajectory to the end of the shot. It holds where it stopped
  // instead, because the readout never runs a segment past its end.
  for (int d = 0; d < plan.dropCount; ++d) {
    const int end = plan.dropOffset[d + 1];
    if (end <= plan.dropOffset[d]) continue;
    Segment& last = plan.segs[static_cast<std::size_t>(end - 1)];
    // Every stretch is on record now, so the last one already ends at the end
    // of the range and this only takes up a rounding. A resting one used to
    // be carried to the end from wherever it stopped, which stretched a
    // ramp of a few hundredths of a second over the rest of the shot.
    if (last.t1 >= plan.t1 - 1e-6) last.t1 = plan.t1;
  }

  if (!planSplashes()) return stoppedPlan();
  return plan;
}

double SegmentShare(const Plan& plan, int seg, int* source) {
  *source = -1;
  const auto it =
      std::lower_bound(plan.shareSeg.begin(), plan.shareSeg.end(), seg);
  if (it == plan.shareSeg.end() || *it != seg) return 0.0;
  const std::size_t k = static_cast<std::size_t>(it - plan.shareSeg.begin());
  *source = plan.shareSource[k];
  return plan.shareOf[k];
}

// Where one drop is at time t, without touching any other drop's state.
Sample EvaluateOne(const Plan& plan, int drop, double t) {
  Sample sample;
  const int begin = plan.dropOffset[drop];
  const int end = plan.dropOffset[drop + 1];
  if (end <= begin) return sample;

  // Last segment whose start is at or before t.
  int lo = begin;
  int hi = end - 1;
  while (lo < hi) {
    const int mid = lo + (hi - lo + 1) / 2;
    if (plan.segs[mid].t0 <= t) {
      lo = mid;
    } else {
      hi = mid - 1;
    }
  }
  // A frame never lands in a sliver of a stretch: one shorter than a
  // microsecond is read as the stretch after it, at that one's start. A drop
  // held on an edge tries to leave at every step and is held again a few
  // nanoseconds later, and a frame time that is a step's start to the last
  // bit (every 4th frame at 24 fps, every frame at 30) read it as running
  // for that frame: drawn as its streak's fat head, then hanging again
  // (skulls_drippy.c4d, 2026-11-27; TestAFrameNeverLandsInASliverOfAStretch).
  constexpr double kSliver = 1e-6;
  while (lo + 1 < end && t < plan.segs[lo].t1 &&
         plan.segs[lo].t1 - plan.segs[lo].t0 < kSliver) {
    ++lo;
  }
  const Segment& seg = plan.segs[lo];
  sample.share = SegmentShare(plan, lo, &sample.source);
  // Display seconds into simulated seconds, and never past the segment's own
  // end. A drop the walk could not move for a while emits nothing for it,
  // and reading its last stretch on beyond where it stopped sent it off in a
  // straight line: on the skull, three drops flew away through the air for
  // the whole shot.
  const double upTo = t < seg.t1 ? t : seg.t1;
  const double dt = (upTo > seg.t0 ? upTo - seg.t0 : 0.0) * plan.timeScale;

  // How far through the segment, for anything that ramps.
  double u = 0.0;
  if (seg.t1 > seg.t0) {
    u = (t - seg.t0) / (seg.t1 - seg.t0);
    if (u < 0.0) u = 0.0;
    if (u > 1.0) u = 1.0;
  }

  if (seg.radius1 < 0.0) {
    sample.radius = seg.radius;
  } else if (seg.cubeRamp) {
    // Straight in the cube root, which is the fade curve itself.
    const double a = Cbrt(seg.radius);
    const double b = Cbrt(seg.radius1);
    const double c = a + (b - a) * u;
    sample.radius = c * c * c;
  } else if (seg.volumeRamp) {
    // Straight in the WATER, which is what collecting a fixed patch of ground
    // at a steady rain does.
    const double a = seg.radius * seg.radius * seg.radius;
    const double b = seg.radius1 * seg.radius1 * seg.radius1;
    sample.radius = Cbrt(a + (b - a) * u);
  } else {
    sample.radius = seg.radius + (seg.radius1 - seg.radius) * u;
  }
  // A drop a splash landed grows out of its crown's floor: its WATER ramps,
  // so the radius goes by the cube root. Its size only; its velocity stays
  // its motion alone (2026-09-25).
  if (!plan.splashes.empty()) {
    const double share = LandingShare(plan, lo, t);
    if (share < 1.0) sample.radius *= Cbrt(share);
  }
  sample.moving = !seg.resting;
  sample.falling = seg.falling;
  sample.letGo = seg.letGo;
  sample.onEdge = seg.onEdge;
  sample.edge = seg.edge;
  sample.tri = seg.tri;

  if (seg.resting) {
    sample.pos = seg.p0;
  } else {
    const Motion mo{seg.vT, seg.tau};
    sample.pos = PosAt(seg.p0, seg.v0, mo, dt);
    sample.vel = VelAt(seg.v0, mo, dt);
  }
  return sample;
}

std::vector<Sample> EvaluateFrame(const Plan& plan, double t) {
  std::vector<Sample> out(static_cast<std::size_t>(plan.dropCount));
  for (int d = 0; d < plan.dropCount; ++d) {
    out[static_cast<std::size_t>(d)] = EvaluateOne(plan, d, t);
  }
  return out;
}

// Is the drop in this slot still the one that was there at `since`? Slots
// are reused, so without asking, a trail gets joined to whatever drop happens
// to occupy its slot now, which draws a line clean across the wall.
bool SameDropSince(const Plan& plan, int drop, double since, double t) {
  // From the first stretch after `since`, found by halving: walked from the
  // drop's first stretch, the question cost more the later in the shot it
  // was asked.
  const auto first = plan.segs.begin() + plan.dropOffset[drop];
  const auto last = plan.segs.begin() + plan.dropOffset[drop + 1];
  const int begin = static_cast<int>(
      std::upper_bound(first, last, since,
                       [](double v, const Segment& g) { return v < g.t0; }) -
      plan.segs.begin());
  const int end = plan.dropOffset[drop + 1];
  for (int i = begin; i < end; ++i) {
    const Segment& seg = plan.segs[static_cast<std::size_t>(i)];
    if (seg.t0 > t) break;
    if (seg.t0 > since && seg.replaced) return false;
  }
  return true;
}


// How far a bead reaches for the next point of its run: three of the steps
// the drop that laid it left between beads, so a hole in a trail is judged
// against that trail's own rhythm.
double JoinReach(const Plan& plan, const Bead& b) {
  return 3.0 * plan.settings.trailSpacing * TrackWidth(b);
}

namespace {

// A bead sits at full size and then goes quickly, rather than shrinking away
// over its whole life. It is water lying on a wall: nothing is taking it until
// something does, and then it is gone in a moment. The slow shrink read as
// drops evaporating in seconds, which is not what anyone has ever seen.
//
// How much of itself a bead is at t before anything took it: whole, then down
// its drying window if it dries, or else down the short window of water that
// goes at the end of its life.
double UntakenShare(const Bead& b, double t, double beadAbsorb) {
  const double end = b.dryOver > 0.0 ? b.dryEnd : b.t1;
  const double over = b.dryOver > 0.0 ? b.dryOver : beadAbsorb;
  const double left = end - t;
  if (left >= over) return 1.0;
  return left > 0.0 ? left / over : 0.0;
}

}  // namespace

double BeadShareWith(const Bead& b, double t, double beadAbsorb) {
  if (t >= b.t1) return 0.0;
  if (b.takenBy >= 0 && t >= b.takenAt) {
    const double span = b.t1 - b.takenAt;
    return span > 0.0 ? UntakenShare(b, b.takenAt, beadAbsorb) *
                            ((b.t1 - t) / span)
                      : 0.0;
  }
  return UntakenShare(b, t, beadAbsorb);
}

double BeadShareUnswept(const Plan& plan, const Bead& b, double t);

// How much of bead `b` a crown's foot has left at `t`: all of it until the
// wall reaches it, then down to nothing as the wall passes over it
// (Settings::splashClears).
double SweptShare(const Plan& plan, const Bead& b, double t) {
  if (plan.splashClears.empty() || plan.beads.empty()) return 1.0;
  const int i = static_cast<int>(&b - plan.beads.data());
  if (i < 0 || i >= static_cast<int>(plan.beads.size())) return 1.0;
  const auto at = std::lower_bound(
      plan.splashClears.begin(), plan.splashClears.end(), i,
      [](const SplashClear& c, int bead) { return c.bead < bead; });
  if (at == plan.splashClears.end() || at->bead != i || t < at->at) return 1.0;
  if (t >= at->back) return Smooth(at->back, at->back + at->over, t);
  return 1.0 - Smooth(at->at, at->at + at->over, t);
}

double BeadShare(const Plan& plan, const Bead& b, double t) {
  return BeadShareUnswept(plan, b, t) * SweptShare(plan, b, t);
}

double BeadShareUnswept(const Plan& plan, const Bead& b, double t) {
  // Thrown off a moving surface: from what it held when it flew, down to
  // nothing at the end of its fall.
  if (b.flung >= 0 && b.flung < static_cast<int>(plan.flung.size())) {
    const double at = plan.flung[static_cast<std::size_t>(b.flung)].at;
    if (t >= at) {
      const double span = b.t1 - at;
      return span > 0.0 && t < b.t1
                 ? BeadShareWith(b, at, plan.beadAbsorb) * ((b.t1 - t) / span)
                 : 0.0;
    }
  }
  return BeadShareWith(b, t, plan.beadAbsorb);
}

double BeadSizeAt(const Plan& plan, const Bead& b, double t) {
  return b.radius * BeadShare(plan, b, t);
}

// Whether a bead is in the air at `t`, thrown off by the surface moving
// under it. See `Settings::throwOff`. Its position is then in world space
// and it is no longer part of any thread.
bool Flying(const Plan& plan, const Bead& b, double t) {
  return b.flung >= 0 &&
         t >= plan.flung[static_cast<std::size_t>(b.flung)].at;
}

// Where it is and how fast, at `t`. Gravity against the drag of the air,
// which is the very fall a drop that lets go of an overhang takes, so a
// thrown droplet and a dripping drop fall by one law.
Vec3 FlightAt(const Plan& plan, const Bead& b, double t, Vec3* vel) {
  const FlungWater& f = plan.flung[static_cast<std::size_t>(b.flung)];
  const Motion air = FallThroughAir(plan.settings);
  const double dt = (t > f.at ? t - f.at : 0.0) * plan.timeScale;
  if (vel) *vel = VelAt(f.vel, air, dt);
  return PosAt(f.from, f.vel, air, dt);
}

namespace {

double BeadJitter(const Plan& plan, int index);
double LinkLeft(const Plan& plan, const Bead& b, double t);


// Every bead lying at t, highest index first, which is the order the
// readout has always handed them out in: the trail beads from a walk back
// over the longest a trail bead lives, and each mist slot's droplet from its
// own list, merged in.
void LiveBeads(const Plan& plan, double t, std::vector<int>* live) {
  live->clear();
  if (plan.beads.empty() || plan.beads[0].t0 > t) return;
  const bool indexed = !plan.mistOffset.empty();

  static thread_local Scratch<std::vector<int>> mist;
  mist.clear();
  if (indexed) {
    for (std::size_t k = 0; k + 1 < plan.mistOffset.size(); ++k) {
      const auto from = plan.mistBeads.begin() + plan.mistOffset[k];
      const auto to = plan.mistBeads.begin() + plan.mistOffset[k + 1];
      // The last landing at or before t. A slot lands again only once its
      // droplet has gone, so no earlier one can still be lying.
      const auto after = std::upper_bound(
          from, to, t, [&](double v, int i) {
            return v < plan.beads[static_cast<std::size_t>(i)].t0;
          });
      if (after == from) continue;
      const int i = *(after - 1);
      if (plan.beads[static_cast<std::size_t>(i)].t1 > t) mist.push_back(i);
    }
    std::sort(mist.begin(), mist.end(), std::greater<int>());
  }

  // Last bead born at or before t.
  int first = 0;
  int last = static_cast<int>(plan.beads.size()) - 1;
  while (first < last) {
    const int mid = first + (last - first + 1) / 2;
    if (plan.beads[static_cast<std::size_t>(mid)].t0 <= t) {
      first = mid;
    } else {
      last = mid - 1;
    }
  }
  const double oldest = t - plan.beadLife;
  std::size_t m = 0;
  for (int i = first; i >= 0; --i) {
    const Bead& b = plan.beads[static_cast<std::size_t>(i)];
    if (b.t0 < oldest) break;
    if (indexed && b.mist >= 0) continue;
    if (b.t1 <= t) continue;              // taken or evaporated
    while (m < mist.size() && mist[m] > i) live->push_back(mist[m++]);
    live->push_back(i);
  }
  while (m < mist.size()) live->push_back(mist[m++]);
}

// How long a trail goes on drawing the head of a drop that has left it, in
// display seconds. Water behind a drop that lets go does not vanish with it;
// the thick part runs thin over a moment, and in one frame it read as a jump
// (the user, 2026-09-29).
const double kHeadDrains = 0.5;

// The swept runs at one time, and which beads they are drawing.
//
// One place decides both. When the runs were built here and the "am I part of
// a run" flag was worked out separately in the bead readout, the two could
// disagree: the flag said a bead was in a run so nothing drew it as a sphere,
// while the run builder rejected that run and drew nothing either. The bead
// was simply gone, and it came and went as the drop moved.
//
// A run ends at the drop that is laying it while that drop still holds on to
// it; once the drop has gone, the trail is still a run, headed by its newest
// bead. See `atDrop` in the header, and the note where it is decided below.
void CollectRuns(const Plan& plan, double t, const std::vector<int>& alive,
                 std::vector<Filament>* runs, Marks* drawn) {
  if (plan.beads.empty()) return;
  if (plan.beads[0].t0 > t) return;
  const double oldest = t - plan.beadLife;

  // Two different questions about what follows a bead, and they were once
  // conflated, which is what let an abandoned fragment reach forward to a
  // drop that had long since moved on and draw a line across the wall.
  //   hasLater  - anything at all was laid after it on the same trail, so it
  //               is not the trail's tip and the drop is not just past it.
  //   hasJoined - something after it is still joined to it, so it is not the
  //               head of a run.
  static thread_local Marks hasLater, hasJoined, inARun;
  hasLater.Begin(plan.beads.size());
  hasJoined.Begin(plan.beads.size());
  // Every bead belongs to at most one run. See the note where it is read.
  inARun.Begin(plan.beads.size());
  for (int i : alive) {
    const Bead& b = plan.beads[static_cast<std::size_t>(i)];
    // Only a bead that is still THERE counts as being in the way. Counting
    // gone ones too meant that when another drop ran over the newest bead of
    // a trail and took it, nothing was left that could head the run: the
    // whole streak went out until the drop laid its next bead, which is a
    // long trail blinking for a frame. The longer the trail the likelier it
    // was, because there was more of it for someone to cross.
    if (b.prev >= 0) hasLater.Set(static_cast<std::size_t>(b.prev));
    if (b.prev >= 0 && t < b.linkUntil) {
      hasJoined.Set(static_cast<std::size_t>(b.prev));
    }
  }

  for (int i : alive) {
    const std::size_t hi = static_cast<std::size_t>(i);
    if (hasJoined[hi]) continue;
    const Bead& head = plan.beads[hi];

    if (head.drop < 0 || head.drop >= plan.dropCount) continue;
    const bool joinedBack = head.prev >= 0 && t < head.linkUntil;

    // A run does NOT have to end at its drop, and insisting that it does is
    // what made a streak vanish between one frame and the next.
    //
    // The water in a trail is lying on the surface and nothing about it
    // changes when the drop that laid it goes. The drop can let go and fall,
    // it can be absorbed, its slot can be handed to a new drop somewhere else
    // on the object: none of that is a reason for the thread to stop being a
    // thread. Built from the drop down, all three of those cut it to nothing
    // at once, because the first thing the walk asks is how far the drop
    // stands from the newest bead, and a drop in free fall is already a long
    // way off. Measured on the skull, drop 80 stood 1.42 mm from its newest
    // bead at frame 34 and 97 mm at frame 35, and its whole streak went out.
    //
    // So the drop joins the front of its own trail only while it is still
    // holding on to it, and what is left when it lets go is the trail, headed
    // by its newest bead and closed by an ordinary dome. It thins and it
    // shortens from the far end as the links age, which is what water does.
    //
    // Only the drop's NEWEST bead still lying there can have the drop at its
    // front. `hasLater` used to stop any bead with a later one from heading a
    // run at all, which is a yes or a no that flips the frame that later bead
    // goes: a chain of twenty still-joined beads was drawn as twenty droplets
    // and became one swept streak in a single frame. Asked here instead, it
    // only keeps an older piece of trail from reaching forward to the drop.
    // Whether the drop holds on to this bead as its trail's head at `at`.
    auto holds = [&](double at, Sample* got) {
      if (!SameDropSince(plan, head.drop, head.t0, at)) return false;
      const Sample e = EvaluateOne(plan, head.drop, at);
      if (got) *got = e;
      // A drop that has let go of hanging has left its trail, even at the
      // instant it lets go, when it still stands where it hung. Taken as the
      // head of its trail there, it was drawn for that one frame as a lens
      // flat against the underside with its far side cut off, between the
      // pendant it had been and the ball it was becoming: drop 213 on the
      // skull over the platonic object at frame 124. A drop that runs off an
      // edge stays the head for that instant, as it was drawn running.
      // Nor, now, one that runs off an edge: it falls from its middle, a
      // radius off the surface, and drawn as the whole ball it is in the air
      // it has left the trail as much as one letting go of hanging has. As
      // the trail's head it drew the end of the streak off the wall and the
      // tube bent into it on its far side.
      return e.radius > 0.0 && !e.letGo && !e.falling &&
             Length(head.pos - e.pos) <= JoinReach(plan, head);
    };
    bool hasDrop = false;
    Sample d;
    if (!hasLater[hi]) hasDrop = holds(t, &d);
    // A drop that has just gone leaves its head behind for a moment, easing
    // out over kHeadDrains from when it left, found by halving between the
    // last time it held on and now. Stateless: the moment it left is a fact
    // of the plan, found the same way from any frame.
    double headShare = 0.0, headRadius = 0.0, headLeft = 0.0;
    if (!hasDrop && !hasLater[hi]) {
      double lo = std::max(head.t0, t - kHeadDrains);
      Sample was;
      if (holds(lo, &was)) {
        double hi2 = t;
        for (int k = 0; k < 20; ++k) {
          const double mid = 0.5 * (lo + hi2);
          Sample m;
          if (holds(mid, &m)) {
            lo = mid;
            was = m;
          } else {
            hi2 = mid;
          }
        }
        headLeft = t - lo;
        headShare = 1.0 - Smoothstep01(headLeft / kHeadDrains);
        headRadius = was.radius;
      }
    }
    // A drop and its first bead are a run already. Waiting for a second bead
    // made the first link of every streak appear at full width in one frame.
    // As long as the bead's own thread lasts, which is nothing at all with
    // threads turned off.
    if (!joinedBack && !(hasDrop && t < head.linkUntil)) continue;

    // A bead one run has already taken can never be part of another.
    //
    // Exactly-once used to fall out of how heads are chosen, and it stopped
    // doing so the moment a run could TAKE a bead without drawing a point for
    // it: a bead swallowed inside the drop was no longer the newest of
    // anything, so it could head a run of its own and walk back through the
    // beads the first run had already taken. Measured, three beads in two
    // runs each. Made a property of the loop rather than a consequence.
    if (inARun[static_cast<std::size_t>(i)]) continue;

    Filament f;
    f.drop = head.drop;
    f.atDrop = hasDrop;
    f.headShare = headShare;
    // The run's source is its head's: the drop, or the newest bead.
    {
      const double shareHere = hasDrop ? d.share : head.share;
      const int fromHere = hasDrop ? d.source : head.source;
      f.source = shareHere >= 0.5 ? fromHere : -1;
    }
    f.headRadius = headRadius;
    f.headLeft = headLeft;
    std::vector<int> used;
    if (hasDrop) {
      f.points.push_back(d.pos);
      f.radii.push_back(d.radius);
      f.widths.push_back(d.radius);
      f.ages.push_back(0.0);
      f.shares.push_back(d.share);
      f.tris.push_back(d.tri);
    }
    // What counts as a hole in the trail rather than the space a trail
    // normally leaves is asked of each bead in turn, from the trail's own
    // step, because each one knows it: a bead records how wide the drop that
    // laid it was, and a trail lays them a fixed multiple of that apart.
    // That is JoinReach.
    //
    // Four other ways were tried. Against the thickness of the beads it is a
    // knife edge: a trail lays a bead every one and a half drop radii, and a
    // thread of that water breaks at about the same distance, so the two
    // numbers land on top of each other and the size jitter decided which
    // side the test fell. Against the drop's drawn size, it collapsed to
    // nothing whenever the drop was fading in or out, which broke every gap
    // at once. One number for the whole run, taken at the
    // head, is far too tight by the far end, because a drop is at its biggest
    // when it sets off and so are the gaps it left: a sweep then spanned 41 mm
    // of bare wall. Letting the threshold follow the run's own last step is
    // worse in the other direction, since one short gap collapses it and the
    // next ordinary one breaks the run: measured, a 34 point run cut to 3 in
    // a single frame, which is exactly the jump being chased.
    // How much of its track each bead is drawn at, from 1 for the full width
    // down to 0 for just the water in it, asked of THAT bead and its two
    // links and of nothing else about the run.
    //
    // It used to be a neck carried backwards from the head: the thinnest
    // point anywhere in front of a bead thinned it too. That makes a bead's
    // width depend on which bead happens to head the run, and which bead
    // heads a run is a yes or a no. When a drop crossed a streak and took a
    // bead out of its middle, the bead behind became a head, the neck started
    // again at 1, and everything behind it went from bead size back to the
    // full width of the track in one frame. Measured with --glitches, whole
    // streaks without a drop appearing, vanishing and doubling in width were
    // the biggest glitches on every scene.
    //
    // Asked locally, every input is a ramp in time: a link ageing out, the
    // bead it joins being taken, this bead being taken. A missing link counts
    // as one already gone, so the two ends of every run are drawn at the
    // water in them, and a run that parts, loses a bead or gains one is at
    // that size exactly where it changes.
    // The link on the drop's side of the bead being added. The drop itself
    // holds on to the front of its trail for as long as it is in reach.
    //
    // It lets go by degrees. A drop that falls, or runs on without laying a
    // bead, stands further and further from the newest one, and joined until
    // a set distance and not beyond it the stretch between them went out
    // whole: it is let go over the last half of that reach instead.
    double forward = 0.0;
    if (hasDrop) {
      const double reach = JoinReach(plan, head);
      forward = Smoothstep01(
          reach > 0.0 ? (reach - Length(head.pos - d.pos)) / (0.5 * reach)
                      : 1.0);
    }
    int k = i;
    while (k >= 0) {
      const Bead& b = plan.beads[static_cast<std::size_t>(k)];
      // The same window EvaluateBeads looks in, and that is not tidiness: a
      // bead the run took but the bead list never returned is water drawn
      // twice over, once in the thread and never as itself.
      if (b.t1 <= t || b.t0 > t || b.t0 < oldest) break;
      // In the air, so it is not on the path any more and the thread ends
      // here. Its links were already cut where it went, so the pinch has
      // been thinning this stretch for a while; this only stops the run
      // reaching THROUGH it to the beads beyond.
      if (Flying(plan, b, t)) break;
      if (inARun[static_cast<std::size_t>(k)]) break;
      // The run ends where a bead stands further from the point before it
      // than that bead's join reach: the gap is bare wall, not thread. Every
      // bead that passes is a point of the run, one lying inside the drop
      // too; nothing here leaves such a bead out any more, and a fat end is
      // held by the skin instead (`WholeAt`, `docs/engine/skin.md`) (the
      // audit of 2026-11-24, F105).
      if (!f.points.empty()) {
        const double gap = Length(b.pos - f.points.back());
        if (gap > JoinReach(plan, b)) break;
      }
      f.points.push_back(b.pos);
      // The link from the point before this one, which is the drop holding
      // on for the first bead of a run that has one.
      if (f.points.size() > 1) f.links.push_back(forward);
      // The same size it would be drawn at on its own, jitter included, so a
      // bead does not change size when a run takes it up or lets it go.
      const double r = BeadSizeAt(plan, b, t) * BeadJitter(plan, k);
      f.radii.push_back(r);
      // Each ramp against its own window. A link ages out over the shed
      // window, or over its whole life if that is shorter, so it starts at
      // full however short a life it was given; a bead being taken goes over
      // exactly the window the taking set.
      const double own = Smoothstep01(BeadShare(plan, b, t));
      double back = 0.0;
      if (b.prev >= 0 && t < b.linkUntil) {
        const Bead& p = plan.beads[static_cast<std::size_t>(b.prev)];
        const bool there = !(p.t1 <= t || p.t0 > t || p.t0 < oldest);
        if (there && Length(p.pos - b.pos) <= JoinReach(plan, p)) {
          back = LinkLeft(plan, b, t);
          const double taken = Smoothstep01(BeadShare(plan, p, t));
          if (taken < back) back = taken;
          if (own < back) back = own;
        }
      }
      // How joined the two sides say this bead is. See `beadHalf`.
      const double weaker = forward < back ? forward : back;
      const double join =
          weaker + plan.settings.beadHalf * (0.5 * (forward + back) - weaker);
      double here = own < join ? own : join;
      forward = back;
      const double track = TrackWidth(b);
      f.widths.push_back(r + (track > r ? (track - r) * here : 0.0));
      f.ages.push_back(t > b.t0 ? t - b.t0 : 0.0);
      f.shares.push_back(b.share);
      f.tris.push_back(b.tri);
      used.push_back(k);
      if (b.prev < 0 || t >= b.linkUntil) break;
      k = b.prev;
    }
    // One bead is enough WHERE THERE IS A DROP, and two where there is not.
    //
    // A running drop drags a thread behind it the whole time, and the first
    // bead of that thread is laid exactly where the drop is standing. So a
    // run of drop and one bead starts with no length at all and grows as the
    // drop moves off, which is what growth looks like. Asking for two beads
    // instead, the thread came into being with two full links already in it:
    // measured, 2.2 drops of geometry appearing in a single frame, every time
    // a drop set off.
    //
    // Without a drop there is nothing to stretch away from, so one bead is
    // one bead and is drawn as itself.
    // Counted in POINTS the run will draw, not in beads it took. A bead
    // swallowed inside the drop is taken and never drawn, so a run whose
    // every bead is inside its drop has nothing to sweep and is not a run:
    // the drop is drawn on its own, as it is when it has no trail at all.
    const std::size_t drew = f.points.size() - (hasDrop ? 1u : 0u);
    // A run that draws nothing claims nothing either, exactly as a run with
    // too few beads always did. Its swallowed beads come back as loose
    // spheres and `shapeCull` buries them in the drop they are inside.
    if (drew < (hasDrop ? 1u : 2u)) continue;
    for (int u : used) inARun.Set(static_cast<std::size_t>(u));

    if (drawn) {
      for (int u : used) drawn->Set(static_cast<std::size_t>(u));
    }
    if (runs) {
      f.beads = used;
      f.pointBead.assign(used.rbegin(), used.rend());
      if (hasDrop) f.pointBead.push_back(-1);
      // Tail first, so the sweep runs from the thin end to the drop.
      std::reverse(f.points.begin(), f.points.end());
      std::reverse(f.radii.begin(), f.radii.end());
      std::reverse(f.widths.begin(), f.widths.end());
      std::reverse(f.ages.begin(), f.ages.end());
      std::reverse(f.shares.begin(), f.shares.end());
      std::reverse(f.links.begin(), f.links.end());
      std::reverse(f.tris.begin(), f.tris.end());
      runs->push_back(std::move(f));
    }
  }
}

}  // namespace


Readout EvaluateReadout(const Plan& plan, double t) {
  Readout out;
  static thread_local Scratch<std::vector<int>> alive;
  static thread_local Marks drawn;
  LiveBeads(plan, t, &alive);
  if (alive.empty()) return out;
  drawn.Begin(plan.beads.size());
  CollectRuns(plan, t, alive, &out.runs, &drawn);
  out.beads.reserve(alive.size());
  for (int i : alive) {
    const Bead& b = plan.beads[static_cast<std::size_t>(i)];
    Sample sample;
    sample.pos = b.pos;
    sample.tri = b.tri;
    sample.radius = BeadSizeAt(plan, b, t) * BeadJitter(plan, i);
    sample.moving = false;
    sample.bead = i;
    sample.share = b.share;
    sample.source = b.source;
    if (Flying(plan, b, t)) {
      // Thrown off by the surface. Its place is in WORLD space from here on,
      // which `falling` is exactly what says: PoseSamples leaves such a
      // sample alone and the skin rounds it out as it leaves, both of which
      // a drop that lets go already relies on.
      sample.pos = FlightAt(plan, b, t, &sample.vel);
      sample.falling = true;
      sample.moving = true;
    }
    // Already being drawn by one of the swept runs? Asked of the run builder
    // rather than worked out again here, so the two cannot disagree.
    sample.linked = drawn[static_cast<std::size_t>(i)];
    out.beads.push_back(sample);
  }
  return out;
}

std::vector<Filament> EvaluateFilaments(const Plan& plan, double t) {
  return EvaluateReadout(plan, t).runs;
}

namespace {

// How much of a link is left at t, from 1 down to 0 at linkUntil.
//
// A link ages out over the shed window, or over its whole life if that is
// shorter, so it starts at full however short a life it was given. A link
// that letting the trail go cut short is read against its new end in the
// same way, which starts it thinning before the cut: that is the plan seeing
// it coming, and it is what keeps it gentle. Run from the moment of the cut
// instead, the first links of a trail had a sliver of a second to go from
// whole to parted, and --glitches on the flat wall went from 428 to 726.
double LinkLeft(const Plan& plan, const Bead& b, double t) {
  const double had = b.linkUntil - b.t0;
  const double span = had < plan.beadPinch ? had : plan.beadPinch;
  return Smoothstep01(span > 0.0 ? (b.linkUntil - t) / span : 0.0);
}

// How much bigger or smaller this bead is drawn than the water in it says.
// Cosmetic on purpose: an evenly sized trail reads as a machine made it, and
// the size is the one thing that can be varied without the trail meaning
// something different.
//
// Asked by the swept run as well as by the loose bead, and that is not a
// detail: a bead drawn one size inside a thread and another size outside it
// jumps every time a run takes it up or lets it go.
double BeadJitter(const Plan& plan, int index) {
  return plan.beads[static_cast<std::size_t>(index)].jitter;
}

}  // namespace

void WhichBeadsAreInARun(const Plan& plan, double t, std::vector<char>* out) {
  out->assign(plan.beads.size(), 0);
  for (const Filament& run : EvaluateReadout(plan, t).runs) {
    for (int b : run.beads) (*out)[static_cast<std::size_t>(b)] = 1;
  }
}

std::vector<Sample> EvaluateBeads(const Plan& plan, double t) {
  return EvaluateReadout(plan, t).beads;
}

namespace {

bool OnMesh(const Mesh& m, int tri) {
  return tri >= 0 && tri < static_cast<int>(m.tris.size());
}

// The same triangle's frames in both meshes, or false where either has no
// edge or no area and nothing can be turned.
bool Frames(const Mesh& planned, const Mesh& posed, int tri, TriFrame* from,
            TriFrame* to) {
  const std::array<int, 3>& v = planned.tris[static_cast<std::size_t>(tri)];
  return FrameOf(planned.points[static_cast<std::size_t>(v[0])],
                 planned.points[static_cast<std::size_t>(v[1])],
                 planned.normals[static_cast<std::size_t>(tri)], from) &&
         FrameOf(posed.points[static_cast<std::size_t>(v[0])],
                 posed.points[static_cast<std::size_t>(v[1])],
                 posed.normals[static_cast<std::size_t>(tri)], to);
}

bool Unmoved(const Mesh& planned, const Mesh& posed, int tri) {
  for (int c : planned.tris[static_cast<std::size_t>(tri)]) {
    if (!SamePoint(planned.points[static_cast<std::size_t>(c)],
                   posed.points[static_cast<std::size_t>(c)])) {
      return false;
    }
  }
  return true;
}

}  // namespace

Vec3 PosedPlace(const Mesh& planned, const Mesh& posed, int tri,
                const Vec3& p) {
  if (!OnMesh(planned, tri) || posed.tris.size() != planned.tris.size() ||
      posed.points.size() != planned.points.size() ||
      Unmoved(planned, posed, tri)) {
    return p;
  }
  const std::array<int, 3>& v = planned.tris[static_cast<std::size_t>(tri)];
  const Vec3& a = planned.points[static_cast<std::size_t>(v[0])];
  double w[3];
  Barycentric(a, planned.points[static_cast<std::size_t>(v[1])],
              planned.points[static_cast<std::size_t>(v[2])], p, w);
  const double h = Dot(p - a, planned.normals[static_cast<std::size_t>(tri)]);
  return posed.points[static_cast<std::size_t>(v[0])] * w[0] +
         posed.points[static_cast<std::size_t>(v[1])] * w[1] +
         posed.points[static_cast<std::size_t>(v[2])] * w[2] +
         posed.normals[static_cast<std::size_t>(tri)] * h;
}

Vec3 PosedVelocity(const Mesh& posed, const std::vector<Vec3>& velocity,
                   int tri, const Vec3& p) {
  if (!OnMesh(posed, tri) || velocity.size() != posed.points.size()) {
    return Vec3{};
  }
  const std::array<int, 3>& v = posed.tris[static_cast<std::size_t>(tri)];
  double w[3];
  Barycentric(posed.points[static_cast<std::size_t>(v[0])],
              posed.points[static_cast<std::size_t>(v[1])],
              posed.points[static_cast<std::size_t>(v[2])], p, w);
  return velocity[static_cast<std::size_t>(v[0])] * w[0] +
         velocity[static_cast<std::size_t>(v[1])] * w[1] +
         velocity[static_cast<std::size_t>(v[2])] * w[2];
}

void PoseSamples(const Plan& plan, const Mesh& planned, const Mesh& posed,
                 const std::vector<Vec3>* velocity,
                 std::vector<Sample>* samples) {
  for (Sample& sm : *samples) {
    if (sm.falling || !OnMesh(planned, sm.tri)) continue;
    sm.place = sm.pos;
    sm.placed = true;
    sm.pos = PosedPlace(planned, posed, sm.tri, sm.place);
    TriFrame from, to;
    if (!Unmoved(planned, posed, sm.tri) &&
        Frames(planned, posed, sm.tri, &from, &to)) {
      sm.vel = Carry(from, to, sm.vel);
    }
    // A sample's speed is per simulated second, the host's per display one.
    if (velocity) {
      sm.vel = sm.vel + PosedVelocity(posed, *velocity, sm.tri, sm.pos) *
                            (1.0 / plan.timeScale);
    }
  }
}

void PoseRuns(const Mesh& planned, const Mesh& posed,
              std::vector<Filament>* runs) {
  for (Filament& run : *runs) {
    run.places = run.points;
    for (std::size_t k = 0; k < run.points.size(); ++k) {
      const int tri = k < run.tris.size() ? run.tris[k] : -1;
      run.points[k] = PosedPlace(planned, posed, tri, run.places[k]);
    }
  }
}

}  // namespace drippy
