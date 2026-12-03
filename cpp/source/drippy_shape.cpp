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

#include "drippy_shape.h"
#include "drippy_fields.h"
#include "drippy_internal.h"
#include "drippy_join.h"

#include "drippy_noise.h"
#include "drippy_settings.h"

#include <algorithm>
#include <unordered_map>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>

namespace drippy {

// Points and triangles, and the channels ForPointChannels and ForTriChannels
// list, which every step that copies or compacts a Surface carries.
static_assert(FieldCount<Surface>() == 8, "a Surface member was added: list it in ForPointChannels or ForTriChannels (drippy_shape.h)");

// The steepest a fold may turn a body sitting on it, as a tangent: 63
// degrees either side of the bisector. See PoseOf.
constexpr double kMostFoldTan = 2.0;

namespace {

// A frame to lay a cross-section in: along the trail, across it, and away
// from the wall.
struct Frame {
  Vec3 along;
  Vec3 across;
  Vec3 away;
};

// One cross-section of the skin.
//
// `lift` is what seats it on the wall. The section is an ellipse squashed
// towards the surface, and its LOWEST point sits at the wall rather than its
// centre: a round tube centred on the path would have half of every drop
// buried, and it would read as wire. What makes water look like water on a
// surface is that it is wide and low.
//
// In the domes that close each end all three shrink together, so the bottom
// stays on the wall the whole way and the end closes down onto it. Holding
// `lift` while the section shrank was tried and is wrong: the underside then
// ramps up off the wall and the end finishes in a point hanging above it,
// which reads as a slanted cut across the tip.
struct Section {
  Vec3 centre;
  Frame frame;
  double wide = 0.0;
  double high = 0.0;
  double lift = 0.0;
  // `Settings::shapeLook` as it applies here, and where across the width the
  // top of the section is, from -1 at one edge to 1 at the other. Both are
  // ignored at a look of 0.
  double look = 0.0;
  // Whether its lower side is an underside against the wall, sunk into it
  // (UndersideDepth). Not for a ring of a hanging drop, which is round.
  bool sinks = true;
  // How deep that underside reaches at least, `Settings::embedDepth` as it
  // applies here: EmitSkin sets it, and a unit mist lens its own share.
  double embed = 0.0;
  double peak = 0.0;
  // How much wider than `wide` each side is, at the measured look.
  double left = 1.0;
  double right = 1.0;
  // How far each point moves sideways per unit of its height off the
  // ground: a shear, so where the section touches stays put and its top
  // leans. Zero leaves the section exactly as it was.
  Vec3 shear;
  // How whole the link to the section before is, from 1 joined to 0 parted.
  // What Smoothing may carry a width across.
  double joined = 1.0;
};


// The fewest and most sides round a cross-section, and rings in each dome.
const int kFewestSides = 5;
const int kMostSides = 64;
const int kFewestCaps = 2;
const int kMostCaps = 16;
// The most sections one stretch between two points is cut into, with the
// measured look and without it.
const int kMostCutsLook = 64;
const int kMostCuts = 24;
// Two points closer than this share of the width there are the same point.
const double kSamePoint = 0.05;

// The measured cross-section, from `testfiles/streak_depth.tif` and eight
// streaks of the sequence it came from: height over the half-width x goes as
// 1 - |x|^p, with p 2.2 on a thick streak and 2.6 on a thin one. An ellipse,
// which is what the lens is, has vertical sides instead: measured on the
// engine's own height map the lens stands at 0.66 of its height a tenth of a
// width in from its edge, against 0.25 in the reference.
const double kCapPower = 2.4;
// How old the water at the far end of a fully tapered trail is, in seconds.
// About the length of a streak that is still one thread on a dry wall.
const double kTaperAge = 1.0;
// The underside at the reference look lies INSIDE the wall rather than on
// it, so the two surfaces never fight over the same pixels: a dome a quarter
// of the water's height deep, which meets the wall at the rim at an angle
// and nowhere lies along it. A hair deep, a fiftieth, it lay along the wall
// over the whole of the water's foot, and a renderer looking through the
// water with refraction flickered wherever the object and the water were a
// hair apart, as motion blur leaves them on a rocking object (the user's
// platonic_test_005, 2026-09-28). The water above the wall is untouched.
const double kUnderside = 0.25;

// How deep a section's underside goes into the wall: a quarter of its height,
// or of a quarter of its width where that is more, so a thin film or the end
// of a thread, whose height is next to nothing, still goes in and does not lie
// along the wall: 84 of 736 streak ends on the rocking plank did (2026-09-28).
double UndersideDepth(const Section& sc) {
  return kUnderside * std::max(sc.lift + sc.high, 0.25 * sc.wide);
}
// How deep the underside of a ring goes: at least as deep as `embed` asks,
// but never below half the section's width, a half ball under it, which
// stays inside the object wherever the water lies on it and does not reach
// over an edge. Only the ring's own underside: a dome closing an end and its
// pole go down as deep as UndersideDepth says, since they carry the top of
// the water with them, and the top is not Embed's to move.
double RingUnderside(const Section& sc) {
  return std::max(UndersideDepth(sc), std::min(sc.embed, sc.wide));
}
// How much of the ring goes over the top at the reference look. The underside
// is flat and against the wall, and nobody sees it.
const double kTopShare = 0.7;

// Where the k-th of `sides` points round a section goes.
double RingAngle(double look, int k, int sides) {
  const double f = static_cast<double>(k) / sides;
  const double even = 2.0 * kPi * k / sides;
  if (look <= 0.0) return even;
  const double bunched = f < kTopShare
                             ? kPi * f / kTopShare
                             : kPi + kPi * (f - kTopShare) / (1.0 - kTopShare);
  return even + (bunched - even) * look;
}

// The surface under a whole body, worked out once. A hanging drop asks it for
// each of its seven sections and PoseOf asks it twice, always with the same
// triangle, place and size, and it is the dearest question a frame asks: on
// the skull at the viewer's settings, asking it again was a sixth of a frame.
// One of these may only be shared by calls that ask with the same triangle,
// place and size.
struct UnderOnce {
  bool known = false;
  Vec3 n{};
};

Vec3 UnderBody(const Mesh& mesh, int tri, const Vec3& at, double radius,
               UnderOnce* once) {
  if (!once) return FootprintNormal(mesh, tri, at, radius);
  if (!once->known) {
    once->n = FootprintNormal(mesh, tri, at, radius);
    once->known = true;
  }
  return once->n;
}

// Which way the surface faces under a section, where that has an answer.
//
// On a fold it does not: two faces meet there and neither of them is the
// surface the water is on. Taking one of them puts the whole body visibly on
// one side of the edge, which is what a run along a fold looked like before
// this existed. The bisector is the direction a drop sitting in a fold is
// actually pressed along, and it is what both faces agree on.
//
// The second face is worked out rather than carried. A segment already knows
// its triangle, and a run along a fold travels along one of that triangle's
// edges, so comparing the direction of travel with the three edges finds it
// in three dot products. The alternative is four bytes on every segment of a
// plan that is already 103 MB.
//
// `standing` is for water that is ON a fold without running along it, which
// is what a drop gathering at an edge does. It has no travel direction to
// compare, so the direction test is skipped and only the standing test is
// asked. Without it such a drop is drawn against whichever of the two faces
// it happens to name, and half of its lens hangs over the edge with nothing
// under it, which is what a drop resting on a windowsill looked like.
//
// Off a fold it is the surface under the whole of the water, `radius` across,
// and not the one triangle it names: see FootprintNormal.
//
// `once` keeps that answer for a body that asks again with the same
// triangle, place and size: see UnderOnce.
Vec3 SurfaceAt(const Mesh& mesh, int tri, const Vec3& at, const Vec3& along,
               double radius, bool standing = false, int foldEdge = -1,
               UnderOnce* once = nullptr) {
  if (tri < 0 || tri >= static_cast<int>(mesh.normals.size())) {
    return Vec3{0.0, 0.0, 1.0};
  }
  // The plan says which fold a standing drop is on. Only a sample built by
  // hand leaves it out, and that one is found from the geometry below.
  if (standing && foldEdge >= 0) return FoldNormal(mesh, tri, foldEdge);
  const double going = Length(along);
  if (going < 1e-12 && !standing) return UnderBody(mesh, tri, at, radius, once);
  const Vec3 dir = going > 1e-12 ? along * (1.0 / going) : Vec3{};
  const std::array<int, 3>& v = mesh.tris[static_cast<std::size_t>(tri)];
  for (int e = 0; e < 3; ++e) {
    const int other = mesh.neighbours[static_cast<std::size_t>(tri)][e];
    if (other < 0) continue;
    const Vec3& a = mesh.points[static_cast<std::size_t>(v[e])];
    const Vec3& b = mesh.points[static_cast<std::size_t>(v[(e + 1) % 3])];
    Vec3 edge = b - a;
    const double len = Length(edge);
    if (len < 1e-12) continue;
    edge = edge * (1.0 / len);
    // Travelling along this edge, either way round.
    if (!standing) {
      const double lined = Dot(dir, edge);
      if (lined > -0.999 && lined < 0.999) continue;
    }
    // And standing on it, not merely parallel to it somewhere on the face.
    const Vec3 rel = at - a;
    const double t = Dot(rel, edge);
    if (t < -1e-6 || t > len + 1e-6) continue;
    if (Length(rel - edge * t) > 1e-5) continue;
    return FoldNormal(mesh, tri, e);
  }
  return UnderBody(mesh, tri, at, radius, once);
}

Frame FrameAt(const Mesh& mesh, const Vec3& along, int tri, const Vec3& at,
              double radius, bool standing = false, int foldEdge = -1,
              UnderOnce* once = nullptr) {
  Frame f;
  f.along = along;
  const double len = Length(f.along);
  if (len > 1e-12) {
    f.along = f.along * (1.0 / len);
  } else {
    // A run with no length, the frame a drop sets off on its own first
    // bead. Laid along world +Y as it used to be, the section's height stood
    // along the surface wherever +Y did not lie in it, a drop on its edge on
    // level ground (the audit of 2026-09-21). Any direction IN the surface
    // will do, and +Y where it lies in it, as on a wall.
    const Vec3 n = tri >= 0 && tri < static_cast<int>(mesh.normals.size())
                       ? mesh.normals[static_cast<std::size_t>(tri)]
                       : Vec3{0.0, 0.0, 1.0};
    Vec3 in = Vec3{0.0, 1.0, 0.0} - n * n.y;
    if (Length(in) < 1e-6) in = Vec3{1.0, 0.0, 0.0} - n * n.x;
    f.along = Normalized(in);
  }

  Vec3 up = SurfaceAt(mesh, tri, at, along, radius, standing, foldEdge, once);
  // Squared up against the trail, or a bend would shear the section.
  up = AlongSurface(up, f.along);
  if (Length(up) > 1e-12) {
    f.away = Normalized(up);
  } else {
    // The trail runs straight out of the wall, which only a falling drop
    // does. Any perpendicular will do.
    const Vec3 any = std::fabs(f.along.x) < 0.9 ? Vec3{1.0, 0.0, 0.0}
                                                : Vec3{0.0, 1.0, 0.0};
    f.away = Normalized(AlongSurface(any, f.along));
  }
  f.across = Normalized(Cross(f.along, f.away));
  return f;
}

// How finely everything is built. One number, so a host can trade detail
// against how much geometry it has to swallow a frame.
double Quality(const Settings& s) {
  const double q = s.shapeQuality;
  return q < 0.15 ? 0.15 : (q > 4.0 ? 4.0 : q);
}

// How coarsely a run may be cut along its length at Density 0.
const double kFinestCut = 0.01;

// How many pieces a span asks for at `ratio` of its length to the step it
// wants, one more than whole steps; 0, which asks for nothing, where the
// ratio is past what an int holds or not a number. A step of next to nothing
// (a slug 1e-19 m long, bowl-viewer) gives such a ratio, and turning it into
// an int is undefined: MSVC made it a negative count no rule took, Apple
// Silicon the largest int, which the +1 wrapped and every count before it
// was lost, so a Mac drew six streaks of the bowl with 10 sections where
// Windows drew 20 to 40 (2026-10-07). Asked here, both draw what Windows did.
int PiecesFor(double ratio) {
  return ratio < 2147483646.0 ? static_cast<int>(ratio) + 1 : 0;
}

// Leans a point of `sc` standing `height` off the ground. Not even adding
// nothing when there is no lean, which would turn a -0 into a 0.
Vec3 Leaned(const Section& sc, const Vec3& p, double height) {
  if (sc.shear.x == 0.0 && sc.shear.y == 0.0 && sc.shear.z == 0.0) return p;
  return p + sc.shear * height;
}

Vec3 PointOn(const Section& sc, double angle) {
  if (sc.look <= 0.0) {
    const double height = sc.lift + sc.high * Sin(angle);
    return Leaned(sc,
                  sc.centre + sc.frame.across * (sc.wide * Cos(angle)) +
                      sc.frame.away * height,
                  height);
  }
  const double c = Cos(angle), sn = Sin(angle);
  const double lens = sc.lift + sc.high * sn;
  // The same top height as the lens, so the look changes the shape of the
  // water and not how much of it stands off the wall.
  const double top = sc.lift + sc.high;
  double cap;
  if (sn >= 0.0) {
    const double q = sc.peak;
    const double u = c >= q ? (c - q) / (1.0 - q) : (c - q) / (1.0 + q);
    cap = top * (1.0 - Pow(std::fabs(u), kCapPower));
  } else {
    cap = RingUnderside(sc) * sn;
  }
  const double side = c >= 0.0 ? sc.right : sc.left;
  const double height = lens + (cap - lens) * sc.look;
  return Leaned(sc,
                sc.centre + sc.frame.across * (sc.wide * c * side) +
                    sc.frame.away * height,
                height);
}


// A table sampled every `step`, read smoothly. Past its end it is its last
// value.
double ReadTable(const double* v, int count, double step, double x) {
  const double f = x / step;
  if (f <= 0.0) return v[0];
  if (f >= count - 1) return v[count - 1];
  const int i = static_cast<int>(f);
  auto at = [&](int k) { return v[k < 0 ? 0 : (k >= count ? count - 1 : k)]; };
  const double u = f - i;
  const double u2 = u * u, u3 = u2 * u;
  return 0.5 * (2.0 * at(i) + (at(i + 1) - at(i - 1)) * u +
                (2.0 * at(i - 1) - 5.0 * at(i) + 4.0 * at(i + 1) -
                 at(i + 2)) * u2 +
                (3.0 * at(i) - at(i - 1) - 3.0 * at(i + 1) + at(i + 2)) * u3);
}

// The head, measured off `testfiles/streak_depth2.tif`, in units of the
// head's own half-width back from the drop, every 2.5 of them: the width and
// the height as shares of their greatest. The nose is a little over half as
// wide as the body, the body is widest from 7 to 12 half-widths back, and the
// top is ahead of that, 5 back. Both run out into the trail by 25.
const int kSlugCount = 11;
const double kSlugStep = 2.5;
const double kSlugWide[kSlugCount] = {0.50, 0.62, 0.70, 0.90, 0.95, 0.45,
                                      0.40, 0.37, 0.25, 0.10, 0.0};
const double kSlugHigh[kSlugCount] = {0.45, 0.95, 0.92, 0.68, 0.48, 0.38,
                                      0.36, 0.30, 0.20, 0.08, 0.0};
const double kSlugLength = kSlugStep * (kSlugCount - 1);
// How far the top of a drop on a wall leans downhill at shapeLean 1, per
// unit of its height. About what a front of 70 degrees and a back of 50
// give a lens this flat.
const double kMostLean = 0.35;
// A trail is this share of the width of the drop that laid it. Measured 16
// pixels behind a head 38 wide.
const double kTrailShare = 0.35;
// And this share of its height. The trail's own water, which is what the lens
// is drawn from, leaves it at a tenth of the head's height or less; measured
// against the reference, the head stands 3.45 times the trail.
const double kTrailHigh = 0.3;
// The rhythm of pools and threads, as a multiple of the mean drop radius.
// Measured, it is a fixed LENGTH on the surface, not a share of the width:
// 36 to 59 pixels on streaks from 9 to 31 wide. The value is the noise
// lattice, tuned on a height map of the engine's own streaks until they
// measured like the reference: see `docs/research/research-streak-look.md`.
const double kPoolPeriod = 0.8;

// How long a run is for the slug, with each stretch counted by how whole its
// link still is. Its plain length jumps the frame a bead leaves the tail, and
// every length the slug is scaled by jumped with it: the whole head squeezed
// or stretched at once and its far part vanished. A stretch that is parting
// has already gone out of this sum by the time it goes.
double WholeLength(const Filament& run) {
  double sum = 0.0;
  for (std::size_t i = 0; i + 1 < run.points.size(); ++i) {
    const double link = i < run.links.size() ? run.links[i] : 1.0;
    sum += Length(run.points[i + 1] - run.points[i]) * link;
  }
  return sum;
}

}  // namespace

// How long a head's speed is read over, in displayed seconds. A drop's speed
// swings with every kink in its path, and read over a tenth of a second the
// head swung with it: drop 149 on skull_over_platonic went from 0.46 of its
// length to 0.73 in two frames and back, which the user saw as a pulse. Over
// 0.4 it moved by at most 0.03 a frame there, but a drop running 30 and 90
// mm/s by turns still moved 0.106 of the way from slow to fast in a frame,
// against 0.085 over 0.5 (TestAHeadDoesNotPulseWithItsSpeed). A drop that
// stops is round again about fifteen frames later.
const double kSpeedWindow = 0.5;
// How much shorter a slow head and longer a fast one is drawn at
// shapeBySpeed 1.
const double kHeadBySpeed = 0.6;

double WholeSlug(double half, const Settings& s) {
  return kSlugLength * half * s.shapeHeadLength;
}

double HeadReach(double headHalfWidth, const Settings& s, double lengthBy) {
  return std::max(WholeSlug(headHalfWidth, s) * lengthBy,
                  s.shapeHeadBlend * headHalfWidth);
}

// How much of a drop's head a run draws: all of it at its drop, what is left
// of it just after the drop has gone, none otherwise.
static double HeadShareOf(const Filament& run) {
  return run.atDrop ? 1.0 : run.headShare;
}

double HeadSpeed(const Filament& run, double timeScale) {
  const std::size_t n = run.points.size();
  if (!(HeadShareOf(run) > 0.0) || n < 2 || run.ages.size() != n) return 0.0;
  // Read as it was when the drop left, for a head it has left behind.
  const double off = run.atDrop ? 0.0 : run.headLeft;
  // The ages are displayed seconds; the window and the speed are simulated,
  // so the same water reads the same speed at every Global Time Scale (F20).
  const double ts = timeScale > 0.0 ? timeScale : 1.0;
  double arc = 0.0;
  for (std::size_t k = n - 1; k > 0; --k) {
    const double a0 = (run.ages[k] - off) * ts, a1 = (run.ages[k - 1] - off) * ts;
    const double seg = Length(run.points[k] - run.points[k - 1]);
    if (a1 >= kSpeedWindow) {
      const double u = a1 > a0 ? (kSpeedWindow - a0) / (a1 - a0) : 1.0;
      return (arc + seg * u) / kSpeedWindow;
    }
    arc += seg;
  }
  // A run younger than the window: all of it over its own age, which meets
  // the line above exactly when its oldest point reaches the window.
  return run.ages[0] - off > 0.0 ? arc / ((run.ages[0] - off) * ts) : 0.0;
}

double HeadLengthBySpeed(double speed, bool atDrop, const Settings& s) {
  if (!(s.shapeBySpeed > 0.0) || !atDrop) return 1.0;
  const double r = SpeedShare(speed, s);
  return 1.0 + kHeadBySpeed * s.shapeBySpeed * (2.0 * r - 1.0);
}

double HeadLengthBySpeed(const Filament& run, const Settings& s) {
  if (!(s.shapeBySpeed > 0.0) || !(HeadShareOf(run) > 0.0)) return 1.0;
  return HeadLengthBySpeed(HeadSpeed(run, s.timeScale), true, s);
}

namespace {

// How far back from the drop the slug reaches, for a head `half` wide on a
// run `run` long. Never more than the run: a short run holds a short slug,
// squeezed rather than cut off, so the shape grows as the run does instead of
// switching on when it is long enough.
double SlugLength(double half, double run, const Settings& s) {
  const double whole = WholeSlug(half, s);
  return whole < run ? whole : run;
}

struct Pool {
  double width = 1.0;  // multiply the width by this
  double left = 1.0;   // and each side on top of it by these
  double right = 1.0;
  double high = 1.0;   // and the height by this
  double peak = 0.0;
};

// The pools and threads of a trail at one point on the surface.
//
// Fixed to the surface and never to the run, so a pool stays where it is
// while the trail around it ages, pinches and is taken back. How strongly is
// a question of how thick the trail is: a thick one alternates between
// threads and pools, a thin one hardly varies and its height goes with its
// width. Each side bulges on its own as well, because a pool in the
// reference is lopsided: its top is off centre and one edge stays straight.
Pool PoolAt(const Vec3& p, double base, double fade, const Settings& s) {
  Pool out;
  if (s.shapePools <= 0.0 || s.radiusMean <= 0.0 || fade <= 0.0) return out;
  const Vec3 q = p * (1.0 / (kPoolPeriod * s.radiusMean));
  const double thick = Smooth(0.15, 0.7, base / s.radiusMean);
  // A pool is longer than the trail is wide. On a wide trail the fixed rhythm
  // is shorter than the width and read as a saw blade in the viewer, so a
  // wide trail takes a field three times as long: both are fixed to the
  // surface, and only how much of each is taken moves with the width.
  const double wide = Smooth(0.6, 1.2, base / s.radiusMean);
  const Vec3 slow = q * (1.0 / 3.0);
  auto field = [&](std::uint64_t salt) {
    return Noise3(q, MixSeed(s.seed, salt)) * (1.0 - wide) +
           Noise3(slow, MixSeed(s.seed, salt + 16)) * wide;
  };
  // And a trail wider still than the long field is gentler, so a pool never
  // bulges out further than it is long: the edge of one is a slope, and
  // taken at full strength on a ribbon five millimetres wide it was a spike.
  const double reach = 3.0 * kPoolPeriod * s.radiusMean / (2.4 * base);
  // Tuned twice. 0.75 matched the reference on one thin streak and left the
  // medium trails of a busy wall with saw teeth once kinks turned them about;
  // at 0.45 the single streak still measures inside the reference, 2.5 per
  // cent of places doubling against 1 to 7, and the teeth are gone.
  const double amp = s.shapePools * (0.45 + 0.1 * thick) * fade *
                     (reach < 1.0 ? reach : 1.0);
  out.width = Exp(amp * field(0x9001ull));
  out.left = Exp(amp * field(0x9004ull));
  out.right = Exp(amp * field(0x9005ull));
  // A thin trail's height follows its width half way, a thick one's not at
  // all: 0.54 to 0.75 of correlation on the thin streaks of the reference,
  // 0.19 on the thickest.
  out.high = Pow(out.width * std::sqrt(out.left * out.right),
                      0.5 * (1.0 - thick));
  const double side = Noise3(q * 0.7, MixSeed(s.seed, 0x9003ull));
  const double lean = 0.6 * side * fade * (s.shapePools < 1.0 ? s.shapePools : 1.0);
  out.peak = lean > 0.6 ? 0.6 : (lean < -0.6 ? -0.6 : lean);
  return out;
}

// How much fatter or thinner the skin is here than the radius says, and how
// far it wanders inside its own width. The irregularity a real streak has.
//
// Both act on the SECTION, never along the wall normal. Pushing along the
// normal is what a displacer does, and on a surface it would lift the water
// clear of the wall in places and bury it in others.
// How much wider than its water a body is drawn at `p`, for an irregular
// look. A drop and a trail keep their water: what they widen by this they
// are drawn shallower by, so the look varies and the water does not. A loose
// bead and mist are scaled whole, their size varied on purpose.
// Scaled in all three directions a hanging drop was drawn up to 2.05 times
// its water, 41 per cent of them more (the audit of 2026-09-28).
double Wobble(const Vec3& p, const Settings& s);

// What a body narrowed by the wobble `w` is drawn taller by to keep its
// water, held where it narrows past half: at the wobble's floor of 0.05 a
// drop would stand 400 times its height. Past it a body is drawn with less
// water than it has, never more.
double TallerBy(double w) {
  const double k = w > 0.5 ? w : 0.5;
  return 1.0 / (k * k);
}

// How much of the wobble a drop lying as a lens takes: a quarter, so at the
// shipped Shape noise 0.3 it is 7.5 per cent wider or narrower and, keeping
// its water, at most 17 per cent taller or 13 lower. Taken whole, a drop
// narrowed to 0.7 stood twice as tall as one its width beside it: lying
// drops 7 mm across stood 1.8 to 3.5 mm high on the user's level plate,
// where real water of one width stands to within a tenth or two, and a
// smaller drop stood taller than a bigger one (issue2.c4d, 2026-10-02).
constexpr double kLensWobble = 0.25;
double LensWobble(double w) { return 1.0 + kLensWobble * (w - 1.0); }

double Wobble(const Vec3& p, const Settings& s) {
  if (s.shapeNoise <= 0.0 || s.shapeNoiseScale <= 0.0) return 1.0;
  const double w =
      1.0 + s.shapeNoise * Noise3(p * (1.0 / s.shapeNoiseScale),
                                  MixSeed(s.seed, 0x5AFE5AFEull));
  return w > 0.05 ? w : 0.05;
}

double Sideways(const Vec3& p, const Settings& s) {
  if (s.shapeNoise <= 0.0 || s.shapeNoiseScale <= 0.0) return 0.0;
  return s.shapeNoise * Noise3(p * (1.0 / s.shapeNoiseScale),
                               MixSeed(s.seed, 0x11DE11DEull));
}

// Adds the rings of a dome closing one end, in the order the tube runs. The
// dome has the radius recorded at that point, so where a run ends at a drop
// this IS the drop: there is no drop primitive anywhere in this module.
//
// `outward` is true when the dome closes the far end of the tube, false when
// it opens the near one, which is the only difference between the two ends.
//
// And it goes down into the wall as it closes, as deep as the underside lies
// (kUnderside): shrunk to nothing on the wall, its last rings lay flat along
// it, and a renderer looking through the water drew a black fleck at the tip
// of a streak (the user's platonic_test_005, 2026-09-28).
void AddDome(std::vector<Section>* into, const Section& end, int rings,
             bool outward) {
  const double dir = outward ? 1.0 : -1.0;
  const double sink = UndersideDepth(end);
  for (int j = 1; j < rings; ++j) {
    // Opening the tube, the rings run from the tip inwards; closing it, from
    // the last full section outwards. The tip itself is a single point rather
    // than a ring of no radius, which would be a fan of slivers and a pinch
    // in the shading.
    const int step = outward ? j : rings - j;
    const double phi = (kPi * 0.5) * step / rings;
    const double shrink = Cos(phi);
    Section sc = end;
    sc.centre = end.centre + end.frame.along * (dir * end.wide *
                                                Sin(phi));
    sc.wide = end.wide * shrink;
    sc.high = end.high * shrink;
    sc.lift = end.lift * shrink - sink * (1.0 - shrink);
    into->push_back(sc);
  }
}

// Which way the trail runs at one of its points, over a baseline long enough
// to mean anything.
//
// Taken from the two immediate neighbours, which it was, the baseline is
// however far apart those two points happen to be, and at the head that is
// nothing at all: a bead is laid WHERE THE DROP IS, so the instant one is
// laid the last two points of the run coincide. Measured on the platonic
// object: the head's direction was being worked out over a hundredth of the
// streak's own width, and over a ten-thousandth of it for a run travelling
// fast, which is not a direction, it is noise.
//
// What that costs is not subtle. The dome closing the head IS the drop, so a
// direction that flips puts the drop on the other side of its own section:
// measured, the head's axis swung 168 degrees and the front point of the skin
// moved 1.9 times the streak's own width, in an instant, with no water having
// moved. Every bead laid under a run did it once. That is the flicker at the
// tip of a streak.
//
// Half a width is long enough that no two points inside it can coincide, and
// short enough to still follow a bend.
Vec3 AlongAt(const std::vector<Vec3>& pts, std::size_t i, double want) {
  std::size_t a = i, b = i;
  while (Length(pts[b] - pts[a]) < want) {
    bool moved = false;
    if (b + 1 < pts.size()) { ++b; moved = true; }
    if (a > 0) { --a; moved = true; }
    if (!moved) break;                     // the whole run is shorter
  }
  return pts[b] - pts[a];
}

// Catmull-Rom through four values, for the position and the thickness alike.
// Both have to be smooth for the same reason: a crease in either is a crease
// in the surface, and a water shader shows it.
Vec3 Spline(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
            double u) {
  const double u2 = u * u, u3 = u2 * u;
  return (b * 2.0 + (c - a) * u + (a * 2.0 - b * 5.0 + c * 4.0 - d) * u2 +
          (b * 3.0 - a - c * 3.0 + d) * u3) *
         0.5;
}

// The same curve, but spaced by the distances between the points rather than
// as if they were even. The even version overshoots wherever a short step
// sits between two long ones, and runs BACKWARDS for a stretch: measured on a
// streak that had just stepped round a speck, points 0.36 mm apart between
// steps of 1.4 and 2.6 mm made the path go down to 187.687 mm and back up to
// 187.711. The skin folds over itself there, and it reads as a straight cut
// across the streak. Spaced by the square root of the distance, the curve
// cannot loop or cusp inside a span.
Vec3 SplineSpaced(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                  double u) {
  auto gap = [](const Vec3& p, const Vec3& q) {
    const double g = std::sqrt(Length(q - p));
    return g > 1e-9 ? g : 1e-9;
  };
  const double t0 = 0.0;
  const double t1 = t0 + gap(a, b);
  const double t2 = t1 + gap(b, c);
  const double t3 = t2 + gap(c, d);
  const double t = t1 + (t2 - t1) * u;
  const Vec3 a1 = a * ((t1 - t) / (t1 - t0)) + b * ((t - t0) / (t1 - t0));
  const Vec3 a2 = b * ((t2 - t) / (t2 - t1)) + c * ((t - t1) / (t2 - t1));
  const Vec3 a3 = c * ((t3 - t) / (t3 - t2)) + d * ((t - t2) / (t3 - t2));
  const Vec3 b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
  const Vec3 b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));
  return b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
}

double Spline1(double a, double b, double c, double d, double u) {
  const double u2 = u * u, u3 = u2 * u;
  const double v = 0.5 * (2.0 * b + (c - a) * u +
                          (2.0 * a - 5.0 * b + 4.0 * c - d) * u2 +
                          (3.0 * b - a - 3.0 * c + d) * u3);
  return v > 0.0 ? v : 0.0;
}

// How much of a thread a point on a run is, from 1 in the middle of a whole
// link down to 0 where it is about to be droplets. Asked three ways, which
// differ only AT a bead, where two links meet, and at an end of the run.
enum class Thread {
  // How far a body may REACH across a bead: the lesser of its two links,
  // an end of the run counting as a link already parted, except at a drop,
  // which holds on to its trail. How far the head swells stops at any link
  // that is going.
  Reach,
  // What Smoothing may CARRY across a bead: Reach, except that an end of the
  // run is its one link, since there is nothing beyond it to part from. As
  // Reach, a whole thread's end was never carried and stood as a knob on a
  // flat shoulder the width of the thread behind it (drop 190 on the user's
  // platonic_test_002 at frame 124).
  Carry,
  // What SHAPE a bead is: the greater of its two links, eased, since a bead
  // only leaves as a droplet of its own when both its links are gone and
  // while either holds it is thread. Anything the thread has and a droplet on
  // its own does not, the look's narrowing and the taper, is scaled by this,
  // so a bead leaving a run is already the shape it will be outside it.
  Shape,
};

// A link read for its shape: whole until it is nearly parted, then the rest
// of the way at once. A thread on dry ground parts over its whole life, so a
// bead read at its plain link was half a droplet from the moment it was
// laid, and a bead at the end of a thread, three times the thread's width
// once rounded, sat on the neck that was parting under it: the flat cap on a
// stalk at the top of streaks (drops 97, 187, 231 on platonic_test_002).
// Eased like this it stays thread until the neck behind it is all but gone
// and rounds up as it leaves, which is how water beads up.
constexpr double kShapeLate = 8.0;

// What a link holds, read as Thread::Shape reads it.
double ShapeOfLink(double link) {
  return 1.0 - Pow(1.0 - link, kShapeLate);
}

// Asked as the lesser everywhere, which the three were until 2026-09-26, it
// drew every end of every run, and the bead either side of a parting link, as
// the droplet it was never going to be: its whole water, three times as wide
// as the thread it sat on, closed by a dome as wide, a flat cap on a stalk.
// That was the mushroom head on both ends of a piece of trail (drops 171, 187
// and 205 on the user's platonic_test_002 at frame 124).
double WholeAt(const Filament& run, int i, double u, Thread as, double held) {
  const int spans = static_cast<int>(run.points.size()) - 1;
  if (run.links.empty() || spans < 1) return 1.0;
  auto stored = [&](int k) {
    return k < static_cast<int>(run.links.size())
               ? run.links[static_cast<std::size_t>(k)]
               : 1.0;
  };
  auto link = [&](int k) {
    if (k < 0) return as == Thread::Carry ? stored(0) : 0.0;
    if (k >= spans) {
      if (run.atDrop) return 1.0;
      // A drop just gone still holds its end of the thread as its head
      // drains, or the head was cut at its nose the frame the drop went.
      const double free = as == Thread::Carry ? stored(spans - 1) : 0.0;
      return free + (1.0 - free) * held;
    }
    return stored(k);
  };
  // Point i is between span i - 1 and span i.
  const double here = link(i);
  const double before = link(i - 1), after = link(i + 1);
  double atStart, atEnd;
  if (as == Thread::Shape) {
    atStart = std::max(ShapeOfLink(before), ShapeOfLink(here));
    atEnd = std::max(ShapeOfLink(here), ShapeOfLink(after));
  } else {
    atStart = std::min(before, here);
    atEnd = std::min(here, after);
  }
  const double a = (1.0 - u) * (1.0 - u) * (1.0 - u) * (1.0 - u);
  const double b = u * u * u * u;
  return here - (here - atStart) * a - (here - atEnd) * b;
}

// How many points either side of one the union may reach, whatever the
// widest body in the run says. A bound, not a shape: without it a single fat
// drop on a finely cut trail makes the pass quadratic in the run's length.
constexpr int kUnionSpan = 48;

// How much of a width a body may carry across a link that holds `link`, for
// the union and for Smoothing. Whole until the thread is down to
// Settings::shapeLetGo of itself, and gone with it from there, so a pinching
// end lets go of the shape Smoothing gives it over the last of the pinch
// rather than in the frame the link parts. At 0 it is carried whole until
// the link is gone, as it always was.
double Carried(double link, const Settings& s) {
  const double from = s.shapeLetGo;
  if (!(from > 0.0) || link >= from) return 1.0;
  return link > 0.0 ? link / from : 0.0;
}

// How fast the drawn tube may narrow, as a fall in width per unit of length
// along the trail. The union below takes the cone of this slope over every
// nearby body as well as the body itself, so a bead cannot sit in a pit its
// neighbours have no way down into.
//
// The sphere alone is not enough. Two beads a millimetre apart, one a
// millimetre wide and one a third of that, do not overlap, so the union has
// nothing to say and the sweep draws the pit. Measured on one run at a 4 mm
// drop: input widths of 8.00, 0.19, 2.43, 0.17 on four touching beads, a
// factor of forty, which is not a shape water can take.
constexpr double kNarrowRate = 1.0;

// The recorded points again, with as many in between as the thickness there
// calls for.
//
// A run is recorded a bead apart, and a drop is several times thicker than
// the trail behind it, so the last step used to open from the trail's width
// to the drop's across ONE band. That is a cone with a sharp rim, and the
// dome landing on it made a second crease: the head read as a mushroom
// rather than as a drop with a tail. Spacing the sections against the local
// thickness instead spreads the shoulder over as many as it needs.
//
// Every section is one entry in each list, so the lists are pushed and popped
// together, through Push and Pop alone. `fixed` is where each section lies on
// the planned mesh, kept only when the run was placed on a pose.
struct Resampled {
  struct Cut {
    Vec3 pos, fixed;
    double rad, wid, age, whole, carry, thread;
    int tri;
  };
  std::vector<Vec3> pos, fixed;
  std::vector<double> rad, wid, age, whole, carry, thread;
  std::vector<int> tri;
  void Push(const Cut& c, bool placed) {
    pos.push_back(c.pos);
    if (placed) fixed.push_back(c.fixed);
    rad.push_back(c.rad);
    wid.push_back(c.wid);
    age.push_back(c.age);
    whole.push_back(c.whole);
    carry.push_back(c.carry);
    thread.push_back(c.thread);
    tri.push_back(c.tri);
  }
  void Pop(bool placed) {
    pos.pop_back();
    if (placed) fixed.pop_back();
    rad.pop_back();
    wid.pop_back();
    age.pop_back();
    whole.pop_back();
    carry.pop_back();
    thread.pop_back();
    tri.pop_back();
  }
  void clear() {
    pos.clear();
    fixed.clear();
    rad.clear();
    wid.clear();
    age.clear();
    whole.clear();
    carry.clear();
    thread.clear();
    tri.clear();
  }
  // For Scratch, which gives the memory back by swapping with an empty one.
  void swap(Resampled& o) noexcept { std::swap(*this, o); }
};

void Resample(const Filament& run, const Settings& s, Resampled* out) {
  const int n = static_cast<int>(run.points.size());
  // The end a drop has just left is held as thread while its head drains,
  // which only the look draws.
  const double held = s.shapeLook > 0.0 ? run.headShare : 0.0;
  auto at = [&](int i) {
    return run.points[static_cast<std::size_t>(i < 0 ? 0
                                               : (i >= n ? n - 1 : i))];
  };
  // Where each point lies on the planned mesh: the same as `at` unless the
  // run has been moved onto a pose. Every decision about how finely to cut
  // is taken here, and every point emitted carries its place, so on a moving
  // mesh the pools, the noise and the number of sections stay on the skin
  // rather than changing as the skin stretches. See Filament::places.
  const bool placed = run.places.size() == run.points.size();
  auto fx = [&](int i) {
    const std::vector<Vec3>& from = placed ? run.places : run.points;
    return from[static_cast<std::size_t>(i < 0 ? 0 : (i >= n ? n - 1 : i))];
  };
  auto rat = [&](int i) {
    return run.radii[static_cast<std::size_t>(i < 0 ? 0
                                              : (i >= n ? n - 1 : i))];
  };
  auto wat = [&](int i) {
    const std::size_t k =
        static_cast<std::size_t>(i < 0 ? 0 : (i >= n ? n - 1 : i));
    return k < run.widths.size() ? run.widths[k] : run.radii[k];
  };
  auto aat = [&](int i) {
    const std::size_t k =
        static_cast<std::size_t>(i < 0 ? 0 : (i >= n ? n - 1 : i));
    return k < run.ages.size() ? run.ages[k] : 0.0;
  };
  // How finely each span is cut, from how much the skin actually CHANGES
  // across it rather than from how long it is.
  //
  // Cutting by length spends the same on thirty millimetres of even film as
  // on the back of a drop, and a film is the same ring over and over: at 250
  // drops that was 3200 triangles for a streak and half of every frame. What
  // needs sections is a width that is changing, a path that is turning, and
  // the swell at the head, and each of those says for itself how many.
  const double head = n > 0 ? (run.widths.empty() ? rat(n - 1)
                                                  : wat(n - 1))
                            : 0.0;
  const double blend = s.shapeHeadBlend > 0.5 ? s.shapeHeadBlend : 0.5;
  // Below Density 15 the sections along a run go on thinning out, where the
  // rings round it are already at their fewest: by every measure below, and
  // the ten a neck asks, which with Streaks stay is nearly every span (on
  // issue2.c4d at frame 190, 24876 of 26515), down to two.
  const bool coarse = s.shapeQuality < 0.15;
  const double fine = coarse ? std::max(s.shapeQuality, kFinestCut) : Quality(s);
  const int neck = coarse ? std::max(2, static_cast<int>(std::lround(10.0 * fine / 0.15))) : 10;
  // The swell runs over this, so it is also the distance over which the
  // height climbs and the only scale that stretch has. Long reaches change
  // slowly and need no more sections than anywhere else.
  const double reach = head * blend;
  std::vector<int> cuts(static_cast<std::size_t>(n > 0 ? n - 1 : 0), 1);
  // The measured look asks for more: a pool is a fixed length on the surface
  // and needs a handful of sections across it, and the slug at the head
  // changes over a couple of half-widths. See SlugLength.
  const double look = s.shapeLook;
  double poolStep = 0.0, slugStep = 0.0, slug = 0.0;
  if (look > 0.0) {
    if (s.shapePools > 0.0) poolStep = kPoolPeriod * s.radiusMean / 6.0;
    slug = HeadShareOf(run) > 0.0
               ? SlugLength(run.atDrop ? head : run.headRadius,
                            WholeLength(run), s)
               : 0.0;
    slugStep = slug / kSlugLength * 2.0 / fine;
  }
  // How far either side of a point the union below has to look, and whether
  // it is worth looking at all.
  //
  // A body of water reaches as far as its own radius, so a 4 mm drop covers
  // every point within 4 mm of it, which on a trail cut at a fifth of a
  // millimetre is twenty points either side. Looking only at the immediate
  // neighbours, which is what this did first, leaves the drop standing on a
  // thread it should have swallowed, and that is exactly the worst case the
  // measure reports: "head end is 8.23 mm against 0.16 mm behind it, at its
  // drop".
  //
  // The reach is the widest body anywhere in the run, so the window is wide
  // only where something wide is near. Where every point nearby is much of a
  // size the union and the sweep give the same tube, so the window is marked
  // dead and the work is skipped, which is most of a trail.
  static thread_local Scratch<std::vector<char>> spread;
  static thread_local Scratch<std::vector<int>> unLo, unHi;
  {
    const std::size_t sz = static_cast<std::size_t>(n > 0 ? n : 1);
    spread.assign(sz, 0);
    unLo.assign(sz, 0);
    unHi.assign(sz, 0);
    double reachMax = 0.0;
    for (int i = 0; i < n; ++i) {
      const double w = wat(i) > rat(i) ? wat(i) : rat(i);
      if (w > reachMax) reachMax = w;
    }
    for (int i = 0; i < n; ++i) {
      const Vec3 p = fx(i);
      int lo = i, hi = i;
      // Walked outward rather than taken from an arc length, because a run
      // can fold back on itself and then a point far along it is close by.
      // Bounded, so one fat drop on a finely cut trail cannot make this
      // quadratic.
      const double far = reachMax / kNarrowRate;
      while (lo > 0 && i - lo < kUnionSpan &&
             Length(p - fx(lo - 1)) < far) --lo;
      while (hi + 1 < n && hi - i < kUnionSpan &&
             Length(p - fx(hi + 1)) < far) ++hi;
      if (lo > i - 2) lo = i - 2 < 0 ? 0 : i - 2;
      if (hi < i + 2) hi = i + 2 >= n ? n - 1 : i + 2;
      unLo[static_cast<std::size_t>(i)] = lo;
      unHi[static_cast<std::size_t>(i)] = hi;
      double small = 1e30, big = 0.0;
      for (int j = lo; j <= hi; ++j) {
        const double w = wat(j) > rat(j) ? wat(j) : rat(j);
        small = std::min(small, w);
        big = std::max(big, w);
      }
      spread[static_cast<std::size_t>(i)] = big > small * 1.05 ? 1 : 0;
    }
  }

  double fromHead = 0.0;
  for (int i = n - 2; i >= 0; --i) {
    const double span = Length(fx(i + 1) - fx(i));
    const double thick = wat(i) > wat(i + 1) ? wat(i) : wat(i + 1);
    int k = 1;
    if (thick > 0.0) {
      // A width that steps is a ring in the surface, so no piece may change
      // it by much of itself.
      const double dw = std::fabs(wat(i + 1) - wat(i));
      k = PiecesFor(dw / (thick * 0.15 / fine));
      // A long straight still wants a few, or the noise on it has nowhere to
      // land and a bend has nothing to bend.
      const int byLength =
          PiecesFor(span / (thick * 1.5 / fine));
      if (byLength > k) k = byLength;
      // And the head's swell, which climbs over its whole reach.
      if (reach > 0.0 && fromHead < reach) {
        const int bySwell =
            PiecesFor(span / (reach * 0.06 / fine));
        if (bySwell > k) k = bySwell;
      }
      // The pools, by how much they change across the span rather than by
      // its length: spread evenly, they took a frame of the flat wall from
      // 216k triangles to 541k, and most of a trail is between pools.
      if (poolStep > 0.0) {
        const int probes = PiecesFor(span / poolStep);
        const double base = thick * (1.0 + (kTrailShare - 1.0) * look);
        double change = 0.0, wasL = 0.0, wasR = 0.0;
        for (int j = 0; j <= probes; ++j) {
          const Pool pool = PoolAt(fx(i) + (fx(i + 1) - fx(i)) *
                                               (static_cast<double>(j) / probes),
                                   base, 1.0, s);
          const double l = base * pool.width * pool.left;
          const double r = base * pool.width * pool.right;
          if (j > 0) {
            const double dl = std::fabs(l - wasL), dr = std::fabs(r - wasR);
            change += dl > dr ? dl : dr;
          }
          wasL = l;
          wasR = r;
        }
        // How far the edge moves, against a small share of the rhythm: a
        // share of the width instead left corners on the wide trails, where
        // the same share is a long way.
        const int byPool =
            PiecesFor(change / (0.15 * kPoolPeriod * s.radiusMean / fine));
        if (byPool > k) k = byPool;
      }
      if (slugStep > 0.0 && fromHead < slug) {
        const int bySlug = PiecesFor(span / slugStep);
        if (bySlug > k) k = bySlug;
      }
      const int most = look > 0.0 ? kMostCutsLook : kMostCuts;
      if (k > most) k = most;
    }
    // A path that turns needs a section at the turn, whatever its width is
    // doing.
    const Vec3 before = fx(i) - fx(i - 1);
    const Vec3 after = fx(i + 1) - fx(i);
    const double lb = Length(before), la = Length(after);
    if (lb > 0.0 && la > 0.0) {
      double dot = Dot(before, after) / (lb * la);
      if (dot > 1.0) dot = 1.0;
      if (dot < -1.0) dot = -1.0;
      const int byTurn =
          PiecesFor(Acos(dot) / (0.2 / fine));
      if (byTurn > k) k = byTurn;
    }
    // A link that is parting necks in, and a neck needs sections across it
    // to be one.
    if (i < static_cast<int>(run.links.size()) &&
        run.links[static_cast<std::size_t>(i)] < 1.0 && k < neck) {
      k = neck;
    }
    cuts[static_cast<std::size_t>(i)] = k;
    fromHead += span;
  }

  for (int i = 0; i + 1 < n; ++i) {
    const int steps = cuts[static_cast<std::size_t>(i)];
    for (int k = 0; k < steps; ++k) {
      const double u = static_cast<double>(k) / steps;
      // The measured look uses the spaced curve. The lens keeps the even one
      // so that it stays what it was to the bit, fold and all.
      const Vec3 p =
          look > 0.0 ? SplineSpaced(at(i - 1), at(i), at(i + 1), at(i + 2), u)
                     : Spline(at(i - 1), at(i), at(i + 1), at(i + 2), u);
      const Vec3 q =
          !placed ? p
          : look > 0.0
              ? SplineSpaced(fx(i - 1), fx(i), fx(i + 1), fx(i + 2), u)
              : Spline(fx(i - 1), fx(i), fx(i + 1), fx(i + 2), u);
      // A recorded point can sit right on top of the one before it, and a
      // drop can be a few microns from the bead it has just laid. Two rings
      // that close together are a band of slivers: invisible, and still a
      // defect in the mesh handed to a renderer.
      const double tooClose = wat(i) * kSamePoint;
      const std::vector<Vec3>& kept = placed ? out->fixed : out->pos;
      if (!kept.empty() && Length(q - kept.back()) < tooClose) continue;
      // As the link between two beads parts, the stretch between them turns
      // into the two droplets they will be once it has: a round lens of each
      // bead's own size, and nothing in the gap. Necked in along a straight
      // taper instead, which was the first try, each bead read as a diamond
      // on a thread and then as a round droplet the frame the link parted.
      const double link = i < static_cast<int>(run.links.size())
                              ? run.links[static_cast<std::size_t>(i)]
                              : 1.0;
      double tubeR = Spline1(rat(i - 1), rat(i), rat(i + 1), rat(i + 2), u);
      double tubeW = Spline1(wat(i - 1), wat(i), wat(i + 1), wat(i + 2), u);
      // The UNION of what every nearby point covers, never less than the
      // sweep through them.
      //
      // A sweep interpolates between the points it passes, so a point much
      // wider than its neighbour makes a spindle: the tube climbs to it and
      // falls off again, which reads as a blob on a stalk. Water does not do
      // that. Two bodies of water that touch are the larger with the smaller
      // inside it, which is a union and not an interpolation.
      //
      // It can only ever widen the sweep, so nothing that was smooth becomes
      // less so, and a point's own body reaches nothing at its own edge, so a
      // point coming into range or leaving it changes the answer by nothing.
      // Measured: the flat wall went from 85 jumping cells to 12 and the
      // icosahedron from 12 to 0.
      //
      // Skipped where the points nearby are all much of a size, which is most
      // of a trail, because there a union and a sweep give the same tube and
      // the work is thrown away. One square root per neighbour, not two:
      // the cover is the square root of w squared less the distance squared.
      if (spread[static_cast<std::size_t>(i)] ||
          spread[static_cast<std::size_t>(i + 1 < n ? i + 1 : i)]) {
        const int j1 = i + 1 < n ? i + 1 : i;
        int lo = std::min(unLo[static_cast<std::size_t>(i)],
                          unLo[static_cast<std::size_t>(j1)]);
        int hi = std::max(unHi[static_cast<std::size_t>(i)],
                          unHi[static_cast<std::size_t>(j1)]);
        // A body covers this point only as far as every link between them
        // holds. Across a thread that is parting, a fat bead at the end of a
        // streak widened the body behind it, Smoothing carried that along
        // the whole streak, and the frame the link went all of it fell back:
        // drop 10 on skull_over_platonic, 837 mm2 of skin to 402 in a frame.
        // The point sits on span i, so a body beyond i + 1 reaches it across
        // link i as well.
        const auto linkOf = [&](int k) {
          return k >= 0 && k < static_cast<int>(run.links.size())
                     ? Carried(run.links[static_cast<std::size_t>(k)], s)
                     : 1.0;
        };
        const auto takeUp = [](double* have, double cover, double hold) {
          if (!(cover > *have)) return;
          *have = hold >= 1.0 ? cover : *have + (cover - *have) * hold;
        };
        static thread_local Scratch<std::vector<double>> holds;
        holds.assign(static_cast<std::size_t>(hi - lo + 1), 1.0);
        {
          double m = 1.0;
          for (int j = i; j >= lo; --j) {
            if (j < i) m = std::min(m, linkOf(j));
            holds[static_cast<std::size_t>(j - lo)] = m;
          }
          m = linkOf(i);
          for (int j = i + 1; j <= hi; ++j) {
            if (j > i + 1) m = std::min(m, linkOf(j - 1));
            holds[static_cast<std::size_t>(j - lo)] = m;
          }
        }
        for (int j = lo; j <= hi; ++j) {
          const double hold = holds[static_cast<std::size_t>(j - lo)];
          if (!(hold > 0.0)) continue;
          const Vec3 away = p - at(j);
          const double d2 = Dot(away, away);
          const double d = std::sqrt(d2);
          const double w = wat(j);
          double cover = w - d * kNarrowRate;
          if (w * w > d2) {
            const double ball = std::sqrt(w * w - d2);
            if (ball > cover) cover = ball;
          }
          takeUp(&tubeW, cover, hold);
          const double rj = rat(j);
          double deepest = rj - d * kNarrowRate;
          if (rj * rj > d2) {
            const double ball = std::sqrt(rj * rj - d2);
            if (ball > deepest) deepest = ball;
          }
          takeUp(&tubeR, deepest, hold);
        }
      }
      double shape = WholeAt(run, i, u, Thread::Shape, held);
      if (link < 1.0) {
        const double span = Length(at(i + 1) - at(i));
        auto lens = [](double d, double r) {
          if (r <= 0.0 || d >= r) return 0.0;
          return r * std::sqrt(1.0 - (d / r) * (d / r));
        };
        const double drop = std::max(lens(u * span, rat(i)),
                                     lens((1.0 - u) * span, rat(i + 1)));
        // Within a bead's own width the section is that bead, and has its
        // shape rather than the neck's: read at the neck's own link, a bead
        // wider than a short span was drawn as a thread where it sat and as
        // a droplet a hair further on, a flat plate round the end of the
        // streak (drop 26 on platonic_test_002 at frame 170). Eased out over
        // the bead's width, where it covers nothing any more.
        auto near = [](double d, double w) {
          return w > 0.0 && d < w ? std::sqrt(1.0 - (d / w) * (d / w)) : 0.0;
        };
        shape = std::max({shape,
                          near(u * span, wat(i)) *
                              WholeAt(run, i, 0.0, Thread::Shape, held),
                          near((1.0 - u) * span, wat(i + 1)) *
                              WholeAt(run, i + 1, 0.0, Thread::Shape, held)});
        tubeR = tubeR * link + drop * (1.0 - link);
        tubeW = tubeW * link + drop * (1.0 - link);
      }
      Resampled::Cut c{};
      c.pos = p;
      c.fixed = q;
      // Never quite nothing: a section of no width divides by zero further on.
      c.rad = std::max(tubeR, 1e-7);
      c.wid = std::max(tubeW, 1e-7);
      c.age = aat(i) + (aat(i + 1) - aat(i)) * u;
      c.whole = WholeAt(run, i, u, Thread::Reach, held);
      c.carry = WholeAt(run, i, u, Thread::Carry, held);
      c.thread = shape;
      c.tri = i < static_cast<int>(run.tris.size())
                  ? run.tris[static_cast<std::size_t>(i)]
                  : -1;
      out->Push(c, placed);
    }
  }
  // The head always goes in: it is the drop, and it is what the run is for.
  // Whatever crowds it gives way instead.
  while (out->pos.size() > 1 &&
         Length(fx(n - 1) - (placed ? out->fixed.back() : out->pos.back())) <
             wat(n - 1) * kSamePoint) {
    out->Pop(placed);
  }
  Resampled::Cut c{};
  c.pos = at(n - 1);
  c.fixed = fx(n - 1);
  c.rad = rat(n - 1);
  c.wid = wat(n - 1);
  c.age = aat(n - 1);
  c.whole = WholeAt(run, n - 1, 0.0, Thread::Reach, held);
  c.carry = WholeAt(run, n - 1, 0.0, Thread::Carry, held);
  c.thread = WholeAt(run, n - 1, 0.0, Thread::Shape, held);
  c.tri = n - 1 < static_cast<int>(run.tris.size())
              ? run.tris[static_cast<std::size_t>(n - 1)]
              : -1;
  out->Push(c, placed);
}

// A drop standing still at the head of its own run is drawn as that run's
// end and nothing else. Drawn as a lens
// as well, it stood twice in one place, and the lens was left out only while
// it lay wholly inside the run's head, a yes or a no that flipped with every
// hair of either size: a drop creeping down the user's wedge, stopping for a
// few hundredths of a second at a time, swelled out of its streak and sank
// back into it again and again (platonic_test_003, drop 113, frames 147 to
// 158; 1599 lenses popping in beside their own run over 200 frames).
bool StillDrawnAsHead(const Sample& d, bool headed) {
  return headed && !d.moving;
}

// No body of water stands taller than water stands on level ground, whichever
// way the ground under it faces (Settings::standCap): the section's
// half-height is held to half of Depth, and the water it held spreads it
// wider, held through wide^2 * high. A drop no bigger than
// one that drips stands lower than that and is not touched.
bool StandsNoTaller(double* wide, double* high, const Settings& s) {
  if (!(s.standCap > 0.0) || !(*wide > 0.0) || !(*high > 0.0)) return false;
  const double cap =
      0.5 * s.poolStand * DetachRadius(s.edgeGrip, Length(s.gravity));
  if (!(cap > 0.0) || *high <= cap) return false;
  const double water = *wide * *wide * *high;
  *high = cap;
  *wide = std::sqrt(water / cap);
  return true;
}

// No drop stands steeper than half a ball over its own footprint, which is
// as steep as water beads on an ordinary surface (Settings::standCap, the
// same switch): past it the water spreads wider, held through wide^2 * high
// as StandsNoTaller holds it. A plain lens stands at 0.9 of that and is not
// touched; one the wobble narrowed to 0.7 was drawn taller by 1/0.7^2 to
// keep its water and stood 2.6 times as steep: on the user's
// platonic_test_005 one lying drop in ten stood 1.76 or more, and drop 23 at
// frame 40 2.66, its height against half its narrowest width.
bool NoSteeperThanHalfBall(double* wide, double* high, const Settings& s) {
  if (!(s.standCap > 0.0) || !(*wide > 0.0) || !(*high > 0.0)) return false;
  // `high` is half the height, so a half ball's is half its `wide`.
  const double most = 0.5 * *wide;
  if (*high <= most) return false;
  const double water = *wide * *wide * *high;
  *wide = Cbrt(water / 0.5);
  *high = 0.5 * *wide;
  return true;
}

// Every section of a body, once its shape is final.
//
// `frame.away` IS the surface normal for anything built by FrameAt: the frame
// squares the normal up against a direction that already lies in the surface,
// so nothing is taken off it. A run and a lens both qualify.
//
// StandsNoTaller after it, the same way, whichever way the ground faces.
//
// Asked here rather than where each section is first sized, because a run's
// height is written four times over: the base section, the look's pools, the
// tail taper and the head's swell. Capped early, the passes after it would
// put the height straight back.
void StandAll(std::vector<Section>* body, const Settings& s) {
  if (!(s.standCap > 0.0)) return;
  for (Section& sc : *body) {
    if (StandsNoTaller(&sc.wide, &sc.high, s)) sc.lift = sc.high;
  }
}

// A share of what the streak of the drop in slot `drop` would be, `base`
// varied by `vary` with dice of its own (`salt`). Rolled from the slot alone,
// which a trail keeps whatever becomes of its drop, so a streak and the beads
// it breaks into never change from one frame to the next. Held to a tenth,
// below which a streak is lost in its own surface.
double StreakShareOf(double base, double vary, std::uint64_t seed,
                     std::uint64_t salt, int drop) {
  double f = base;
  if (vary > 0.0 && drop >= 0) {
    Rng r(MixSeed(MixSeed(seed, salt), static_cast<std::uint64_t>(drop)));
    f *= 1.0 - vary * r.Uniform();
  }
  return f > 0.1 ? f : 0.1;
}

// How tall the streak of the drop in slot `drop` stands, as a share of what
// it would be (Settings::streakHeight, streakHeightVary).
double StreakHeightOf(const Settings& s, int drop) {
  return StreakShareOf(s.streakHeight, s.streakHeightVary, s.seed,
                       0x57EA4A11ull, drop);
}

// How wide the streak of the drop in slot `drop` and the drop itself are
// drawn, as a share (Settings::streakWidth, streakWidthVary), on dice apart
// from the height's, so a wide streak is not for that a tall one.
double StreakWidthOf(const Settings& s, int drop) {
  return StreakShareOf(s.streakWidth, s.streakWidthVary, s.seed,
                       0x57EAD1D7ull, drop);
}

// Every section that much wider or narrower, before StandAll holds each to
// half a ball, so a drop narrowed past that comes out flatter instead.
void Widen(std::vector<Section>* body, double widthness) {
  if (widthness == 1.0) return;
  for (Section& sc : *body) sc.wide *= widthness;
}

// The drop easing into the trail behind it.
//
// A drop is a lens about as long as it is wide, and the last bead of a
// trail sits well inside that: measured, a third of a millimetre behind the
// centre of a drop over a millimetre across. Drawn as the film it is, the
// skin fell from the drop's height to the film's between two sections a
// third of a millimetre apart, which is a cliff, and the head read as a
// mushroom sitting on a stalk. Taking the greater of the two instead lets
// the film come out from under the drop.
//
// Only for something that is SITTING on the surface. The swell is a drop's
// own bulge easing into the trail behind it, and it seats every section it
// touches against the wall. A drop hanging underneath sits on nothing, and
// seating it dragged the whole pendant sideways by its own radius.
void SwellHead(std::vector<Section>* bodyPtr, const Settings& s,
               const std::vector<double>* hold = nullptr) {
  std::vector<Section>& body = *bodyPtr;
  const std::size_t n = body.size();
  if (n < 1) return;
  const Section& top = body.back();
  const double blend = s.shapeHeadBlend > 0.0 ? s.shapeHeadBlend : 1.0;
  const double reach = top.wide * blend;
  double back = 0.0;
  for (std::size_t k = n - 1; k > 0 && reach > 0.0; --k) {
    back += Length(body[k].centre - body[k - 1].centre);
    if (back >= reach) break;
    // Not a circle. A lens meets the film with a vertical tangent, so a
    // plain half-lens leaves a crease exactly where it lands, which is the
    // thing being fixed. This one flattens out as it goes, so the drop
    // settles onto the film instead of ending on it.
    //
    // Both the width and the depth, or the drop grows out of the trail in
    // one of the two and steps out of it in the other, which is what a
    // shoulder is.
    // Steady growth rather than a bulge. The cube profile was almost
    // flat next to the head and then fell away, which puts the change in
    // one place: the eye reads that as an edge however smooth it is.
    // Smoothstep grows at an even rate through the middle and still meets
    // the trail without a corner.
    const double bump = 1.0 - Smoothstep01(back / reach);
    Section& sc = body[k - 1];
    // Given way, where a run says how whole its thread is, towards water
    // that is about to go: a swell reaching full width to the last bead of a
    // short run took a whole width of skin with it when that bead let go.
    const double keep =
        hold && k - 1 < hold->size() ? (*hold)[k - 1] : 1.0;
    const double w = top.wide * bump;
    const double d = top.high * bump;
    if (w > sc.wide) sc.wide += (w - sc.wide) * keep;
    if (d > sc.high) sc.high += (d - sc.high) * keep;
    sc.lift = sc.high;
  }
}

// Everything from a list of cross-sections to triangles: the narrowing limit,
// the domes that close each end, and the stitching. The head's swell is the
// caller's, which does it before this for a run and has nothing to swell on a
// body of one section.
//
// Shared by a run and by a single droplet on purpose. A droplet is a run with
// no length, and if it had a shape of its own a drop would change material the
// moment it stopped moving.
void EmitSkin(Surface* out, std::vector<Section>* bodyPtr, int sides,
              int capRings, const Settings& s) {
  std::vector<Section>& body = *bodyPtr;
  const std::size_t n = body.size();
  // One section is a whole body: a droplet has no length, so it is a single
  // cross-section with a dome closing each side of it, and the two domes ARE
  // the droplet. It used to be given two sections two microns apart, which
  // bought a band of triangles that covered nothing.
  if (n < 1) return;
  static thread_local Scratch<std::vector<Section>> chain;
  if (s.embedDepth > 0.0) {
    for (Section& sc : body) {
      if (sc.sinks) sc.embed = std::max(sc.embed, s.embedDepth);
    }
  }

  // No body of water narrows faster than this along its own length.
  //
  // Two sweeps of a cone over the finished sections: forwards, every section
  // is at least its predecessor less the rate times the step, and backwards
  // the same the other way. Linear in the number of sections, and it only
  // ever widens, so a shape that already obeys it comes out unchanged.
  //
  // Why here and not where a width is first decided: four separate passes
  // write a section's width, and a limit imposed at any one of them is simply
  // overwritten by the next. Measured on one run at a 4 mm drop, the input
  // widths of four touching beads were 8.00, 0.19, 2.43 and 0.17 mm.
  //
  // Only as far as the link between two sections holds. A fat bead at the
  // end of a streak that was pinching off held the whole thin body behind it
  // out at its own width, and the frame the link went the body fell back at
  // once: drop 10 on skull_over_platonic, 837 mm2 of skin to 402 in a frame.
  // Carried by the share the link still holds, the body lets go of the bead
  // as the thread does.
  auto raise = [](Section& sc, double w, double joined) {
    if (!(w > sc.wide)) return;
    sc.wide = joined >= 1.0 ? w : sc.wide + (w - sc.wide) * joined;
  };
  if (s.shapeNarrow > 0.0 && n > 1) {
    for (std::size_t k = 1; k < n; ++k) {
      const double fall =
          Length(body[k].centre - body[k - 1].centre) * s.shapeNarrow;
      raise(body[k], body[k - 1].wide - fall, body[k].joined);
    }
    for (std::size_t k = n - 1; k > 0; --k) {
      const double fall =
          Length(body[k].centre - body[k - 1].centre) * s.shapeNarrow;
      raise(body[k - 1], body[k].wide - fall, body[k].joined);
    }
    // Water lies on the surface, so it is never deeper than it is wide, and
    // the lift keeps whatever share of the depth it had.
    for (Section& sc : body) {
      if (sc.high > sc.wide) sc.high = sc.wide;
    }
  }

  // One chain of sections from tip to tip, so the rings can only ever be
  // stitched in order and a cap cannot be wound against the body it closes.
  chain.clear();
  chain.reserve(n + 2 * static_cast<std::size_t>(capRings));
  AddDome(&chain, body.front(), capRings, false);
  chain.insert(chain.end(), body.begin(), body.end());
  AddDome(&chain, body.back(), capRings, true);

  // A pole at each end rather than a ring of zero radius, which would be a
  // fan of degenerate triangles and a pinch in the shading.
  // A body is stored tail first, so the front section closes the tail.
  //
  // A body that already closes itself, with an end section of no size, which
  // is how a hanging drop's slices end, has that point for its pole and no
  // ring there: every one of its points lands on one spot, and drawn as a
  // ring it was 4 times sides triangles of no area on every hanging drop, 13
  // per cent of the triangles on the lip scene, with a pole beside them that
  // belonged to nothing else (the audit of 2026-09-21).
  auto collapsed = [](const Section& sc) {
    return !(sc.wide > 0.0) && !(sc.high > 0.0);
  };
  const bool shutTail = chain.size() > 2 && collapsed(chain.front());
  const bool shutHead = chain.size() > 2 && collapsed(chain.back());
  const Vec3 tailAt = shutTail ? PointOn(chain.front(), 0.0) : Vec3{};
  const Vec3 headAt = shutHead ? PointOn(chain.back(), 0.0) : Vec3{};
  if (shutTail) chain.erase(chain.begin());
  if (shutHead) chain.pop_back();
  const Section& tail = body.front();
  const Section& head = body.back();
  const int base = static_cast<int>(out->points.size());
  const int tailPole = base;
  // Each pole as deep in the wall as its dome goes (AddDome).
  auto sunk = [](const Section& sc) {
    return sc.frame.away * UndersideDepth(sc);
  };
  out->points.push_back(shutTail ? tailAt
                                 : tail.centre - tail.frame.along * tail.wide -
                                       sunk(tail));

  const int firstRing = static_cast<int>(out->points.size());
  for (const Section& sc : chain) {
    for (int k = 0; k < sides; ++k) {
      out->points.push_back(PointOn(sc, RingAngle(sc.look, k, sides)));
    }
  }
  const int headPole = static_cast<int>(out->points.size());
  out->points.push_back(shutHead ? headAt
                                 : head.centre + head.frame.along * head.wide -
                                       sunk(head));

  // Stitch: a fan onto the first ring, a band between every neighbouring
  // pair, a fan off the last. The two fans wind opposite ways, which is what
  // makes the whole skin face outwards.
  for (int k = 0; k < sides; ++k) {
    const int k1 = (k + 1) % sides;
    out->tris.push_back({{tailPole, firstRing + k, firstRing + k1}});
  }
  for (std::size_t r = 0; r + 1 < chain.size(); ++r) {
    const int a = firstRing + static_cast<int>(r) * sides;
    const int b = a + sides;
    for (int k = 0; k < sides; ++k) {
      const int k1 = (k + 1) % sides;
      out->tris.push_back({{a + k, b + k, b + k1}});
      out->tris.push_back({{a + k, b + k1, a + k1}});
    }
  }
  const int lastRing =
      firstRing + (static_cast<int>(chain.size()) - 1) * sides;
  for (int k = 0; k < sides; ++k) {
    const int k1 = (k + 1) % sides;
    out->tris.push_back({{headPole, lastRing + k1, lastRing + k}});
  }
}

}  // namespace

int SidesFor(const Settings& s, double radius) {
  int most = static_cast<int>(s.shapeSides * Quality(s) + 0.5);
  if (most < kFewestSides) most = kFewestSides;
  if (most > kMostSides) most = kMostSides;
  if (s.radiusMean <= 0.0 || radius <= 0.0) return most;
  // Square root, so halving the size takes a third off the ring rather than
  // half of it: a bead still has to read as round.
  const double share = std::sqrt(radius / s.radiusMean);
  int n = static_cast<int>(most * share + 0.5);
  if (n < kFewestSides) n = kFewestSides;
  if (n > kMostSides) n = kMostSides;
  return n;
}

// Two is the floor and not one, because one is not a coarse dome, it is no
// dome at all: AddDome's loop runs zero times and the tip hangs straight off
// the last full ring. A droplet, which is nothing but its two domes, came out
// as a five sided double pyramid with a spike at each end. At the default
// quality every body reached that floor, so twelve thousand mist droplets
// were twelve thousand spikes, and any change of size stepped the count and
// swung the spike.
int CapsFor(const Settings& s, double radius) {
  int most = static_cast<int>(s.shapeCapRings * Quality(s) + 0.5);
  if (most < kFewestCaps) most = kFewestCaps;
  if (most > kMostCaps) most = kMostCaps;
  if (s.radiusMean <= 0.0 || radius <= 0.0) return most;
  const double share = std::sqrt(radius / s.radiusMean);
  int n = static_cast<int>(most * share + 0.5);
  if (n < kFewestCaps) n = kFewestCaps;
  if (n > kMostCaps) n = kMostCaps;
  return n;
}

// A run never takes the small-body reduction. See the note in the header.
int SidesForRun(const Settings& s, double biggest) {
  return SidesFor(s, biggest < s.radiusMean ? s.radiusMean : biggest);
}

int CapsForRun(const Settings& s, double biggest) {
  return CapsFor(s, biggest < s.radiusMean ? s.radiusMean : biggest);
}

// How a lone drop or droplet sits: the section a lens is built from, and how
// much it hangs. Shared by the lens built as triangles and the lens placed as
// an instance, so the two cannot come to disagree.
struct LensPose {
  Section sc;
  Vec3 facing;
  double hang = 0.0;  // above kHangsAsPendant it is a pendant, not a lens
};

// `whole`: the shape's irregularity scales the lens whole rather than
// keeping its water, for mist, which is handed out as instances of one
// droplet a size can scale but never flatten.
// `facing`, where given, is where the surface faces under it in place of
// what the mesh says: a drop hanging off a fold (SeatedOnFold).
LensPose PoseOf(const Mesh& mesh, const Sample& blob, const Settings& s,
                bool whole = false, const Vec3* facing = nullptr);
void AppendDripSurface(Surface* out, const Sample& blob, const Settings& s,
                       const Vec3& away, double hang);
Sample SeatedOnFold(const Mesh& mesh, const Sample& blob, const Settings& s,
                    Vec3* facing = nullptr, bool* seated = nullptr);

namespace {

// A mist droplet as this thread last drew it, and everything it was drawn
// from. Mist lies still for the whole shot, and its place, triangle and size
// change only while it lands or is taken, so from its second frame on a
// droplet is a copy of what it drew: the same doubles, so the same surface.
// On the skull at the viewer's settings mist was 70 per cent of a frame, most
// of it droplets under the overhangs drawn as hanging drops, seven sections
// each.
struct MistDrawn {
  bool known = false;
  Vec3 pos{};
  int tri = -1;
  double radius = 0.0;
  bool onEdge = false;
  int edge = -1;
  bool instance = false;  // drawn as an Instance rather than as triangles
  Instance as{};
  std::vector<Vec3> points;
  std::vector<std::array<int, 3>> tris;  // counted from its first point

  bool DrawnFrom(const Sample& b) const {
    return known && pos.x == b.pos.x && pos.y == b.pos.y && pos.z == b.pos.z &&
           tri == b.tri && radius == b.radius && onEdge == b.onEdge &&
           edge == b.edge;
  }
};

thread_local std::size_t g_mistAfresh = 0;

// The droplets this thread has drawn, one per bead of the plan, or nullptr
// where nothing may be kept. Everything the frame is drawn for is compared
// first: another plan, another mesh, instances asked for or not, any
// setting. A plan with no key was put together by hand rather than planned,
// and is never kept.
//
// Four plans a thread, the one used longest ago given up for a new one: with
// one, two Drippy objects in a scene drawn by turns threw each other's away
// every frame and drew all their mist again (the audit of 2026-09-24).
// ReleaseThreadScratch gives the memory back.
std::vector<MistDrawn>* MistMemo(const Plan& plan, const Mesh& mesh,
                                 const Settings& s, bool instanced) {
  struct For {
    const Plan* plan = nullptr;
    std::uint64_t key = 0;
    std::size_t beads = 0;
    const Mesh* mesh = nullptr;
    std::size_t tris = 0;
    bool instanced = false;
    Settings s;
  };
  struct Slot {
    For was;
    Scratch<std::vector<MistDrawn>> drawn;
    std::uint64_t used = 0;
  };
  static thread_local std::array<Slot, 4> slots;
  static thread_local std::uint64_t clock = 0;
  if (plan.key == 0) return nullptr;
  Slot* hit = nullptr;
  Slot* oldest = &slots[0];
  for (Slot& slot : slots) {
    const For& was = slot.was;
    if (was.plan == &plan && was.key == plan.key &&
        was.beads == plan.beads.size() && was.mesh == &mesh &&
        was.tris == mesh.tris.size() && was.instanced == instanced &&
        slot.drawn.size() == plan.beads.size() && SameSettings(was.s, s)) {
      hit = &slot;
    }
    if (slot.used < oldest->used) oldest = &slot;
  }
  if (hit == nullptr) {
    hit = oldest;
    hit->drawn.clear();
    hit->drawn.resize(plan.beads.size());
    For& was = hit->was;
    was.plan = &plan;
    was.key = plan.key;
    was.beads = plan.beads.size();
    was.mesh = &mesh;
    was.tris = mesh.tris.size();
    was.instanced = instanced;
    was.s = s;
  }
  hit->used = ++clock;
  return &hit->drawn;
}

// A frame, decided: what the plan says at `t`, on the pose, and which bodies
// are hidden inside others. What is left is drawing every body that shows,
// and no body's shape depends on another's, so the pieces can be drawn on
// any threads, each part into a Surface of its own, and joined in order.
// Every index a piece writes is relative to where its part starts, so the
// result is the same to the bit however the pieces are cut.
struct FrameParts {
  enum Kind { kRun, kBead, kStill, kLoose, kKinds };
  const Mesh* mesh = nullptr;
  const Plan* plan = nullptr;
  double t = 0.0;
  Settings s;
  FrameChannels channels;
  Posing posing;
  Readout readout;
  std::vector<Sample> drops;
  std::vector<char> hiddenBead, hiddenDrop, headed;
  // What is drawn, in the order it is drawn: an index into the runs, the
  // beads or the drops, kind k from start[k] up to start[k + 1].
  std::vector<int> pieces;
  std::array<std::size_t, kKinds + 1> start{};
  int left = 0;   // how many were left out, as AppendFrameSurface returns
  // A flow source's own Streak height and Streak width, by source, or null.
  const std::vector<SourceStreak>* sourceStreaks = nullptr;
  // The settings a run of a source whose streaks stay is drawn with: no
  // taper, as the Drippy object's Streaks stay draws them.
  Settings staying;
};

// Which source the drop in slot `drop` is one of, or -1 for the rain's.
int SourceOfSlot(const Plan& plan, int drop) {
  if (drop < plan.sourceFrom || plan.sourceOffset.size() < 2) return -1;
  const auto it = std::upper_bound(plan.sourceOffset.begin(), plan.sourceOffset.end(),
                                   drop - plan.sourceFrom);
  const std::size_t k = static_cast<std::size_t>(it - plan.sourceOffset.begin()) - 1;
  return k + 1 < plan.sourceOffset.size() ? static_cast<int>(k) : -1;
}

// Whether the streak of the drop in slot `drop` stays as its source says.
bool StaysBySource(const Plan& plan, int drop) {
  const int k = SourceOfSlot(plan, drop);
  return k >= 0 && static_cast<std::size_t>(k) < plan.sourceStays.size() &&
         plan.sourceStays[static_cast<std::size_t>(k)] != 0;
}

// The look of the flow source the drop in slot `drop` is one of, where the
// host handed one, or null.
const SourceStreak* OwnStreakOf(const FrameParts& f, int drop) {
  if (f.sourceStreaks == nullptr) return nullptr;
  const int k = SourceOfSlot(*f.plan, drop);
  return k >= 0 && static_cast<std::size_t>(k) < f.sourceStreaks->size()
             ? &(*f.sourceStreaks)[static_cast<std::size_t>(k)]
             : nullptr;
}

// How tall the streak of the drop in slot `drop` stands: Streak height, or
// the height of the flow source the slot is one of where it has its own.
double HeightOf(const FrameParts& f, int drop) {
  const SourceStreak* own = OwnStreakOf(f, drop);
  return own != nullptr && own->height >= 0.0
             ? StreakShareOf(own->height, f.s.streakHeightVary, f.s.seed,
                             0x57EA4A11ull, drop)
             : StreakHeightOf(f.s, drop);
}

}  // namespace

double DrawnWidthOf(const Plan& plan, const Settings& s,
                    const std::vector<SourceStreak>* streaks, int drop) {
  const int k = streaks != nullptr ? SourceOfSlot(plan, drop) : -1;
  const SourceStreak* own =
      k >= 0 && static_cast<std::size_t>(k) < streaks->size()
          ? &(*streaks)[static_cast<std::size_t>(k)]
          : nullptr;
  return own != nullptr && own->width >= 0.0
             ? StreakShareOf(own->width, s.streakWidthVary, s.seed,
                             0x57EAD1D7ull, drop)
             : StreakWidthOf(s, drop);
}

namespace {

// How wide the streak of the drop in slot `drop` and the drop are drawn.
double WidthOf(const FrameParts& f, int drop) {
  return DrawnWidthOf(*f.plan, f.s, f.sourceStreaks, drop);
}

FrameParts PrepareFrame(const Mesh& mesh, const Plan& plan, double t,
                        const Settings& given, const FrameChannels& channels,
                        const Posing& posing, const ForParts& threads,
                        const std::vector<SourceStreak>* sourceStreaks = nullptr) {
  FrameParts f;
  f.mesh = &mesh;
  f.plan = &plan;
  f.sourceStreaks = sourceStreaks;
  f.t = t;
  f.channels = channels;
  f.posing = posing;
  // Everything that moves the water as the plan was made with it, so a frame
  // cannot be drawn at a size or a seed the plan never saw.
  f.s = SkinSettings(plan, given);
  const Settings& s = f.s;
  f.readout = EvaluateReadout(plan, t);
  f.drops = EvaluateFrame(plan, t);
  Readout& readout = f.readout;
  std::vector<Sample>& drops = f.drops;
  // On a moving mesh, onto the pose of the moment. The skin's own speed is
  // added below, point by point, rather than to the samples: a sample's
  // speed only reaches the part of a body near its drop.
  const Mesh* planned = posing.planned;
  if (planned) {
    PoseRuns(*planned, mesh, &readout.runs);
    PoseSamples(plan, *planned, mesh, nullptr, &readout.beads);
    PoseSamples(plan, *planned, mesh, nullptr, &drops);
  }
  // A still drop hanging from a fold is drawn hanging under it, and the run
  // that brought it runs on to the fold, where the drop's patch begins, as a
  // thread rather than as the drop: drawn as the run's end it was a lump on
  // the corner with the run's flat underside on the edge (the user's
  // platonic_test_004, 2026-09-28); ended at its newest bead instead, it
  // shrank up the wall while the drop grew with nothing between them.
  for (Filament& run : readout.runs) {
    if (!run.atDrop || run.drop < 0 ||
        run.drop >= static_cast<int>(drops.size())) {
      continue;
    }
    const Sample& d = drops[static_cast<std::size_t>(run.drop)];
    bool seatedHere = false;
    const Sample seated = SeatedOnFold(mesh, d, s, nullptr, &seatedHere);
    if (d.moving || !seatedHere) continue;
    const std::size_t n = run.points.size();
    if (n < 2) continue;
    // Its last point stays where the drop stands on the fold, as wide as
    // the thread before it, and one more goes round the corner onto the face
    // the drop hangs from, to the middle of its patch: the run bends round
    // the edge on the two faces and ends inside the drop. Ended on the edge
    // it left a gap, the patch being sunk into the face and the drop drawn
    // narrower where it comes out of it (the user, 2026-09-28).
    auto thread = [n](std::vector<double>& v) {
      if (v.size() == n) v[n - 1] = v[n - 2];
    };
    thread(run.radii);
    thread(run.widths);
    auto again = [n](auto& v) {
      if (v.size() == n) v.push_back(v.back());
    };
    again(run.radii);
    again(run.widths);
    again(run.ages);
    again(run.shares);
    again(run.pointBead);
    // Its place on the planned mesh is the seat there, not the fold point's
    // again: on a moving mesh the last span was cut as if it had no length,
    // and the streak ran straight through the corner (the audit of
    // 2026-11-24, F86).
    if (run.places.size() == n) {
      Vec3 seatPlace = run.places.back();
      if (planned != nullptr) {
        Sample onPlan = d;
        onPlan.pos = d.place;
        bool there = false;
        const Sample seat = SeatedOnFold(*planned, onPlan, s, nullptr, &there);
        if (there) seatPlace = seat.pos;
      }
      run.places.push_back(seatPlace);
    }
    if (run.links.size() + 1 == n) run.links.push_back(run.links.back());
    if (run.tris.size() == n) run.tris.push_back(seated.tri);
    run.points.push_back(seated.pos);
    run.atDrop = false;
  }
  const std::vector<Filament>& runs = readout.runs;
  const std::vector<Sample>& beads = readout.beads;

  // Every lens on the wall, in one list, so each can be asked whether
  // anything swallows it. A run is left out of the asking: it is one
  // continuous swept surface, so a section of it cannot be dropped on its own
  // however deeply buried that section is.
  //
  // Each is what is DRAWN, not a ball as big as the water: water is drawn
  // wide and low, and with Look on its rim runs down to the wall, so a
  // droplet near the rim of a big drop sticks out of it. Judged as a ball
  // inside a ball it was hidden all the same.
  struct Lens {
    Vec3 p, n;          // where it sits on the wall, and which way that faces
    double wide = 0.0;  // the size it is given, before the skin's wobble
    double deep = -1.0; // its half height if given, or -1 to flatten `wide`
    double side = 0.0;  // what its sideways shift is a share of
    // Bounds that need no noise: the smallest it can be drawn, the biggest,
    // and how far from `p` anything it covers can be.
    double least = 0.0, most = 0.0, reach = 0.0;
    // As drawn, worked out only once something is near enough to ask:
    // the noise under them cost a fifth of the frame when taken for all.
    bool ready = false;
    double r = 0.0;     // how far it reaches along the wall
    double h = 0.0;     // half its drawn height; it stands twice this off it
    double off = 0.0;   // how far off `p` it is drawn, which way unknown
    int bead = -1, drop = -1;  // the body it is, for a candidate
  };
  // Every buffer the threads read is named here, on the caller's thread: a
  // thread_local named inside a lambda is the running thread's own, and on a
  // worker that is an empty one.
  static thread_local Scratch<std::vector<Lens>> lensesKept;
  std::vector<Lens>& lenses = lensesKept;
  lenses.clear();
  const double squash = 1.0 - s.shapeFlatten;
  const double noise =
      s.shapeNoise > 0.0 && s.shapeNoiseScale > 0.0 ? s.shapeNoise : 0.0;
  // Where each lens lies on the planned mesh, for its noise, beside the list
  // rather than in it and only on a moving mesh: the test below walks every
  // lens on the wall, and a wider one cost the skull half a millisecond a
  // frame standing still.
  static thread_local Scratch<std::vector<Vec3>> lensAtKept;
  std::vector<Vec3>& lensAt = lensAtKept;
  lensAt.clear();
  auto add = [&](const Vec3& p, const Vec3& at, int tri, double wide,
                 double deep, double side, int bead, int drop) {
    Lens l;
    l.p = p;
    if (planned) lensAt.push_back(at);
    if (tri >= 0 && tri < static_cast<int>(mesh.normals.size())) {
      l.n = mesh.normals[static_cast<std::size_t>(tri)];
    }
    l.wide = wide;
    l.deep = deep;
    l.side = side;
    l.least = wide * std::max(0.05, 1.0 - noise);
    double most = wide * (1.0 + noise);
    double high = deep < 0.0 ? most * squash : deep;
    const double tall = high;
    StandsNoTaller(&most, &high, s);
    l.most = most;
    l.reach = std::sqrt(most * most + 4.0 * tall * tall) + noise * side;
    l.bead = bead;
    l.drop = drop;
    lenses.push_back(l);
  };
  // The same sizes the skin gives it: the wobble, the flattening, and how far
  // sideways its centre is moved.
  auto settle = [&](Lens& l) {
    if (l.ready) return;
    l.ready = true;
    const Vec3& at =
        planned ? lensAt[static_cast<std::size_t>(&l - lenses.data())] : l.p;
    // A bead and a droplet of mist are varied in size on purpose
    // (BeadJitter), and mist is handed out as instances of one droplet,
    // which a size can turn and scale but never flatten: the wobble scales
    // them whole, as it always did.
    const double w = Wobble(at, s);
    l.r = l.wide * (l.drop >= 0 ? LensWobble(w) : w);
    l.h = l.deep < 0.0 ? l.r * squash : l.deep;
    StandsNoTaller(&l.r, &l.h, s);
    l.off = std::fabs(Sideways(at, s)) * l.side;
  };
  // Each as wide as Streak width draws it, so what it hides and keeps clear
  // of is the water as it is drawn.
  for (std::size_t i = 0; i < beads.size(); ++i) {
    const Sample& b = beads[i];
    if (b.linked || b.radius <= 0.0) continue;
    const int laidBy =
        b.bead >= 0 ? plan.beads[static_cast<std::size_t>(b.bead)].drop : -1;
    const double wide = b.radius * (laidBy >= 0 ? WidthOf(f, laidBy) : 1.0);
    add(b.pos, PlaceOf(b), b.tri, wide, -1.0, b.radius,
        static_cast<int>(i), -1);
  }
  for (std::size_t i = 0; i < drops.size(); ++i) {
    const Sample& d = drops[i];
    if (d.moving || d.radius <= 0.0) continue;
    add(d.pos, PlaceOf(d), d.tri, d.radius * WidthOf(f, static_cast<int>(i)),
        -1.0, d.radius, -1, static_cast<int>(i));
  }
  // The runs go in as swallowers only, never as candidates. Taken as a lens
  // at each point, which leaves out that a pool in a trail leans to one side.
  const std::size_t candidates = lenses.size();
  for (const Filament& run : runs) {
    const double widthness = WidthOf(f, run.drop);
    for (std::size_t i = 0; i < run.points.size(); ++i) {
      const double r = run.radii[i];
      const double w = i < run.widths.size() ? run.widths[i] : r;
      if (w <= 0.0) continue;
      const double deep = std::min(r * r / w, w) * squash;
      const int tri = i < run.tris.size() ? run.tris[i] : -1;
      add(run.points[i],
          i < run.places.size() ? run.places[i] : run.points[i], tri,
          w * widthness, deep, w, -1, -1);
    }
  }

  // Does `b` cover `a`? Where `a` stands, `b`'s top has to be above `a`'s
  // across the whole of `a`'s footprint, and `b`'s top is lowest at the
  // footprint's far edge. A lens is lowest along its length, where the dome
  // closing it is a half ellipse on the wall, and Look draws its rim down
  // further still.
  const double look = s.shapeLook;
  auto covers = [&](Lens& b, Lens& a) {
    if (b.most <= a.least || Dot(a.n, b.n) < 0.5) return false;
    const Vec3 d = a.p - b.p;
    const double dn = Dot(d, b.n);
    const double dt = Length(d - b.n * dn);
    // Too far along the surface even at the most generous sizes either could
    // be drawn at. Asked before the noise that settles the real sizes, which
    // is what the test costs: taken for every pair, it cost 30 ms a frame on
    // the skull at the viewer's settings to hide a few hundred droplets.
    if (dt + a.least >= b.most) return false;
    settle(a);
    settle(b);
    if (b.r <= a.r) return false;
    if (dn < -b.h) return false;   // behind the surface it sits on
    const double x = (dt + a.off + b.off + a.r) / b.r;
    if (x >= 1.0) return false;
    double top = 2.0 * b.h * std::sqrt(1.0 - x * x);
    if (look > 0.0) top *= 1.0 - look * Pow(x, kCapPower);
    return dn + 2.0 * a.h <= top;
  };

  // Only something BIGGER can swallow, so the smallest candidate sets the bar
  // for what even goes in a grid. Everything on this wall is a droplet, so
  // filing all of them and then walking past them cost twelve milliseconds a
  // frame, more than building the whole surface does.
  //
  // Filed by how far each can reach, a level per doubling, and each level's
  // cells twice as wide as the furthest anything on it reaches: then all that
  // can reach a point lies in the two by two by two cells nearest it. With
  // one grid, or two, the cells were as wide as the biggest body there, and
  // every droplet walked past every run point for a hand's width around it.
  double smallest = 1e30, base = 1e30;
  for (std::size_t i = 0; i < candidates; ++i) {
    if (lenses[i].least < smallest) smallest = lenses[i].least;
  }
  double furthest = 0.0;
  for (const Lens& l : lenses) {
    if (!(l.most > smallest)) continue;
    if (l.reach < base) base = l.reach;
    if (l.reach > furthest) furthest = l.reach;
  }
  const int kLevels = 24;
  // The top level has to hold the body that reaches furthest, or it is filed
  // with cells smaller than itself and not found. A thread pinched down to
  // nearly nothing set the bar so low that 24 doublings fell short of a pool,
  // and what the pool covered was drawn on the frames such a thread was there:
  // a droplet in the rim of a still pool in the bowl, on and off.
  base = std::max(base, furthest / std::ldexp(1.0, kLevels - 1));
  auto levelOf = [&](double reach) {
    int level = 0;
    double c = base;
    while (c < reach && level + 1 < kLevels) {
      c *= 2.0;
      ++level;
    }
    return level;
  };
  static thread_local Scratch<std::vector<int>> headKept, nextKept;
  std::vector<int>& head = headKept;
  std::vector<int>& next = nextKept;
  static thread_local Scratch<std::vector<double>> cellOfKept;
  std::vector<double>& cellOf = cellOfKept;
  const std::uint64_t kSlots = 0xFFF;
  head.assign(static_cast<std::size_t>(kLevels) * (kSlots + 1), -1);
  cellOf.assign(kLevels, 0.0);
  next.assign(lenses.size(), -1);
  unsigned used = 0;   // which levels hold anything, one bit each
  for (std::size_t i = 0; i < lenses.size(); ++i) {
    if (lenses[i].most <= smallest) continue;
    const int L = levelOf(lenses[i].reach);
    used |= 1u << L;
    cellOf[static_cast<std::size_t>(L)] = 2.0 * base * std::ldexp(1.0, L);
  }
  auto slot = [&](long long x, long long y, long long z, int L) {
    return static_cast<std::size_t>(L) * (kSlots + 1) +
           static_cast<std::size_t>(CellHash(x, y, z, kSlots));
  };
  auto cellAt = [&](double v, int L) {
    return ToInt64(std::floor(v / cellOf[static_cast<std::size_t>(L)]));
  };
  for (std::size_t i = 0; i < lenses.size(); ++i) {
    if (lenses[i].most <= smallest) continue;
    const Lens& l = lenses[i];
    const int L = levelOf(l.reach);
    const std::size_t k =
        slot(cellAt(l.p.x, L), cellAt(l.p.y, L), cellAt(l.p.z, L), L);
    next[i] = head[k];
    head[k] = static_cast<int>(i);
  }

  // Whether anything bigger swallows candidate i.
  auto hiddenAt = [&](std::size_t i) {
    Lens& a = lenses[i];
    bool hidden = false;
    for (int L = 0; L < kLevels && !hidden; ++L) {
      if (!(used & (1u << L))) continue;
      // The cell a is in along each axis, and the neighbour on the side of
      // it a is nearer.
      long long lo[3], step[3];
      const double at[3] = {a.p.x, a.p.y, a.p.z};
      for (int k = 0; k < 3; ++k) {
        const double u = at[k] / cellOf[static_cast<std::size_t>(L)];
        lo[k] = ToInt64(std::floor(u));
        step[k] = u - static_cast<double>(lo[k]) < 0.5 ? -1 : 1;
      }
      for (int c = 0; c < 8 && !hidden; ++c) {
        const std::size_t k =
            slot(lo[0] + ((c & 1) ? step[0] : 0), lo[1] + ((c & 2) ? step[1] : 0),
                 lo[2] + ((c & 4) ? step[2] : 0), L);
        for (int j = head[k]; j >= 0 && !hidden;
             j = next[static_cast<std::size_t>(j)]) {
          if (static_cast<std::size_t>(j) == i) continue;
          hidden = covers(lenses[static_cast<std::size_t>(j)], a);
        }
      }
    }
    return hidden;
  };
  std::vector<char>& hiddenBead = f.hiddenBead;
  std::vector<char>& hiddenDrop = f.hiddenDrop;
  hiddenBead.assign(beads.size(), 0);
  hiddenDrop.assign(drops.size(), 0);
  int left = 0;
  if (s.shapeCull) {
    // On threads, every lens is settled first, each by the part that holds
    // it, so the asking reads the lenses and writes nothing another thread
    // reads. On one thread they are settled only when something is near
    // enough to ask, as before; either way a lens settles to the same sizes.
    if (threads) {
      InParts(threads, lenses.size(), 512, [&](std::size_t a, std::size_t b) {
        for (std::size_t i = a; i < b; ++i) settle(lenses[i]);
      });
    }
    static thread_local Scratch<std::vector<char>> hiddenKept;
    std::vector<char>& hidden = hiddenKept;
    hidden.assign(candidates, 0);
    InParts(threads, candidates, 256, [&](std::size_t a, std::size_t b) {
      for (std::size_t i = a; i < b; ++i) hidden[i] = hiddenAt(i) ? 1 : 0;
    });
    for (std::size_t i = 0; i < candidates; ++i) {
      if (!hidden[i]) continue;
      ++left;
      const Lens& a = lenses[i];
      if (a.bead >= 0) hiddenBead[static_cast<std::size_t>(a.bead)] = 1;
      if (a.drop >= 0) hiddenDrop[static_cast<std::size_t>(a.drop)] = 1;
    }
  }

  // Keep clear: a droplet of mist or a loose bead that anything bigger comes
  // near is drawn just so small that it no longer touches it along the
  // surface, and not at all where it would have to shrink to nothing. Its
  // size follows the gap, so as a streak comes up to it, it shrinks with it,
  // and nothing it depends on is a yes or a no. Asked of the lenses the
  // hiding asks, and of the 3 by 3 by 3 cells round it rather than the
  // nearest 2 by 2 by 2: those reach as far as a body reaches, and touching
  // reaches a droplet's width further.
  if (s.keepClear > 0.0) {
    // A body is taken as that much wider than its lens here says, for what
    // the drawing adds (the measured look's sides): on the user's
    // platonic_test_006 over nine frames, mist touching lying water was 332
    // with Keep clear off, 49 at 1, 32 at 1.15, 22 at 1.3 and 19 at 1.5,
    // each step wider costing a band of mist round every streak.
    const double kClearMargin = 1.15;
    if (threads) {
      InParts(threads, lenses.size(), 512, [&](std::size_t a, std::size_t b) {
        for (std::size_t i = a; i < b; ++i) settle(lenses[i]);
      });
    }
    auto clearOf = [&](std::size_t i) {
      Lens& a = lenses[i];
      settle(a);
      double keep = 1.0;
      for (int L = 0; L < kLevels && keep > 0.0; ++L) {
        if (!(used & (1u << L))) continue;
        const double cell = cellOf[static_cast<std::size_t>(L)];
        const long long cx = ToInt64(std::floor(a.p.x / cell));
        const long long cy = ToInt64(std::floor(a.p.y / cell));
        const long long cz = ToInt64(std::floor(a.p.z / cell));
        for (int c = 0; c < 27 && keep > 0.0; ++c) {
          const std::size_t k =
              slot(cx + c % 3 - 1, cy + (c / 3) % 3 - 1, cz + c / 9 - 1, L);
          for (int j = head[k]; j >= 0 && keep > 0.0;
               j = next[static_cast<std::size_t>(j)]) {
            if (static_cast<std::size_t>(j) == i) continue;
            Lens& b = lenses[static_cast<std::size_t>(j)];
            if (b.most <= a.least || Dot(a.n, b.n) < 0.5) continue;
            const Vec3 d = a.p - b.p;
            const double dn = Dot(d, b.n);
            const double dt = Length(d - b.n * dn);
            // Settled before its shift is asked: asked unsettled it was 0
            // on one thread and the real shift on threads, which settle every
            // lens first, so mist and beads shrank differently on the two
            // (found 2026-10-02).
            settle(b);
            if (dt - a.r >= b.most * kClearMargin + b.off + a.off) continue;
            if (b.r <= a.r || dn < -b.h || dn > 2.0 * b.h + 2.0 * a.h) continue;
            const double gap = dt - a.off - b.off - b.r * kClearMargin;
            keep = std::min(keep, std::max(0.0, gap / a.r));
          }
        }
      }
      return keep;
    };
    static thread_local Scratch<std::vector<double>> keepKept;
    std::vector<double>& keep = keepKept;
    keep.assign(candidates, 1.0);
    InParts(threads, candidates, 256, [&](std::size_t a, std::size_t b) {
      for (std::size_t i = a; i < b; ++i) {
        const Lens& l = lenses[i];
        if (l.bead >= 0 && !hiddenBead[static_cast<std::size_t>(l.bead)]) {
          keep[i] = clearOf(i);
        }
      }
    });
    for (std::size_t i = 0; i < candidates; ++i) {
      const Lens& l = lenses[i];
      if (l.bead < 0 || keep[i] >= 1.0) continue;
      readout.beads[static_cast<std::size_t>(l.bead)].radius *= keep[i];
    }
  }

  // A running drop that heads a run is drawn as the end of it; the rest are
  // drawn on their own, last.
  f.headed.assign(drops.size(), 0);
  for (const Filament& run : runs) {
    if (run.atDrop && run.drop >= 0 &&
        run.drop < static_cast<int>(drops.size())) {
      f.headed[static_cast<std::size_t>(run.drop)] = 1;
    }
  }

  // What is drawn, in the order it is drawn, each kind after the one before.
  // A piece that turns out to draw nothing costs nothing; one left out here is
  // water missing, so every test here is asked again where it is drawn.
  f.pieces.clear();
  auto kind = [&](int k, std::size_t n, auto drawn) {
    f.start[static_cast<std::size_t>(k)] = f.pieces.size();
    for (std::size_t i = 0; i < n; ++i) {
      if (drawn(i)) f.pieces.push_back(static_cast<int>(i));
    }
  };
  kind(FrameParts::kRun, runs.size(), [](std::size_t) { return true; });
  kind(FrameParts::kBead, beads.size(), [&](std::size_t i) {
    return !(beads[i].linked || beads[i].radius <= 0.0 || hiddenBead[i]);
  });
  kind(FrameParts::kStill, drops.size(), [&](std::size_t i) {
    return !(drops[i].moving || drops[i].radius <= 0.0 || hiddenDrop[i] ||
             StillDrawnAsHead(drops[i], f.headed[i] != 0));
  });
  kind(FrameParts::kLoose, drops.size(), [&](std::size_t i) {
    return drops[i].moving && drops[i].radius > 0.0 && !f.headed[i];
  });
  f.start[FrameParts::kKinds] = f.pieces.size();
  f.left = left;
  return f;
}

void AppendFrameParts(const FrameParts& f, std::size_t partFrom,
                      std::size_t partTo, Surface* out,
                      MistInstances* mist) {
  const Settings& s = f.s;
  const Mesh& mesh = *f.mesh;
  const Plan& plan = *f.plan;
  const double t = f.t;
  const FrameChannels& channels = f.channels;
  const Posing& posing = f.posing;
  const Mesh* planned = posing.planned;
  const std::vector<Filament>& runs = f.readout.runs;
  const std::vector<Sample>& beads = f.readout.beads;
  const std::vector<Sample>& drops = f.drops;
  const std::vector<char>& hiddenBead = f.hiddenBead;
  const std::vector<char>& hiddenDrop = f.hiddenDrop;
  const std::vector<char>& headed = f.headed;
  // The pieces of kind `k` that are in [partFrom, partTo).
  auto lo = [&](int k) {
    return std::max(partFrom, f.start[static_cast<std::size_t>(k)]);
  };
  auto hi = [&](int k) {
    return std::min(partTo, f.start[static_cast<std::size_t>(k) + 1]);
  };
  auto piece = [&](std::size_t p) {
    return static_cast<std::size_t>(f.pieces[p]);
  };


  // What each piece hands the host besides its shape, filled in behind it:
  // its body and its kind on every triangle it added, and on every point it
  // added the age of the water there and the velocity it moves with. Within
  // `reach` of `head` a point moves with `vel` in full, and from there to
  // twice as far less and less; with no reach, the whole piece moves with it.
  PadChannels(out, channels);
  // On a moving mesh with the points' speeds handed in, every point of a
  // body also moves with the skin under it: under a drop or a bead, the skin
  // where it lies; along a run, the skin under the nearest of its points.
  const bool skinMoves = planned != nullptr && posing.velocity != nullptr &&
                         posing.velocity->size() == mesh.points.size();
  struct Anchor {
    int tri = -1;
    Vec3 pos;
    const Filament* run = nullptr;
  };
  // The index of the point of `run` nearest `p`.
  auto nearestOf = [](const Filament& run, const Vec3& p) {
    std::size_t best = 0;
    double nearest = 1e300;
    for (std::size_t k = 0; k < run.points.size(); ++k) {
      const Vec3 d = p - run.points[k];
      const double d2 = Dot(d, d);
      if (d2 < nearest) {
        nearest = d2;
        best = k;
      }
    }
    return best;
  };
  // `age` is the age of the whole piece, except along a run, where each
  // point takes the age of the nearest point of the run.
  auto label = [&](std::size_t fromPoint, int who, const Vec3& vel,
                   const Vec3& head, double reach, const Anchor& on,
                   WaterKind kind, double age, double share, int src) {
    if (channels.body) out->body.resize(out->tris.size(), who);
    if (channels.kind) out->kind.resize(out->tris.size(), kind);
    if (channels.source) {
      const bool alongRun =
          on.run != nullptr && on.run->shares.size() == on.run->points.size();
      out->sourceOf.resize(out->tris.size(),
                           alongRun ? on.run->source
                                    : (share >= 0.5 ? src : -1));
      out->source.resize(out->points.size(), static_cast<float>(share));
      if (alongRun) {
        for (std::size_t p = fromPoint; p < out->points.size(); ++p) {
          out->source[p] = static_cast<float>(
              on.run->shares[nearestOf(*on.run, out->points[p])]);
        }
      }
    }
    if (channels.age) {
      out->age.resize(out->points.size(), static_cast<float>(age));
      if (on.run != nullptr && on.run->ages.size() == on.run->points.size()) {
        for (std::size_t p = fromPoint; p < out->points.size(); ++p) {
          out->age[p] = static_cast<float>(
              on.run->ages[nearestOf(*on.run, out->points[p])]);
        }
      }
    }
    if (!channels.velocity) return;
    out->velocity.resize(out->points.size());
    if (Length(vel) > 0.0) {
      for (std::size_t p = fromPoint; p < out->points.size(); ++p) {
        const double w =
            reach > 0.0
                ? 1.0 - Smoothstep01((Length(out->points[p] - head) - reach) /
                                     reach)
                : 1.0;
        out->velocity[p] = vel * (w * plan.timeScale);
      }
    }
    if (!skinMoves) return;
    if (on.run == nullptr) {
      const Vec3 skin = PosedVelocity(mesh, *posing.velocity, on.tri, on.pos);
      for (std::size_t p = fromPoint; p < out->points.size(); ++p) {
        out->velocity[p] = out->velocity[p] + skin;
      }
      return;
    }
    const Filament& run = *on.run;
    static thread_local Scratch<std::vector<Vec3>> skins;
    skins.clear();
    for (std::size_t k = 0; k < run.points.size(); ++k) {
      skins.push_back(PosedVelocity(mesh, *posing.velocity,
                                    k < run.tris.size() ? run.tris[k] : -1,
                                    run.points[k]));
    }
    for (std::size_t p = fromPoint; p < out->points.size(); ++p) {
      const std::size_t best = nearestOf(run, out->points[p]);
      if (!skins.empty()) out->velocity[p] = out->velocity[p] + skins[best];
    }
  };
  const bool labelled = channels.velocity || channels.body ||
                        channels.kind || channels.age || channels.source;
  // A bead lying on the surface has no motion of its own, only the skin's;
  // one a fast surface threw off flies with its flight's, in the world, with
  // no skin under it. It was handed out at rest in the air, which no renderer
  // can blur (found on 2026-09-25).
  auto OwnVel = [](const Sample& b) { return b.falling ? b.vel : Vec3{}; };
  auto AnchorOf = [](const Sample& b) {
    return b.falling ? Anchor{-1, b.pos, nullptr} : Anchor{b.tri, b.pos, nullptr};
  };
  // How long ago a loose bead or a mist droplet landed or was laid.
  auto sinceLaid = [&](const Sample& b) {
    if (b.bead < 0) return 0.0;
    const double since = t - plan.beads[static_cast<std::size_t>(b.bead)].t0;
    return since > 0.0 ? since : 0.0;
  };
  // A still drop drawn as a pendant rather than a lens, asked only when the
  // host wants the kind: it is the question AppendBlobSurface asks.
  auto stillKind = [&](const Sample& d) {
    if (!channels.kind) return WaterKind::Drop;
    Vec3 facing;
    bool seated = false;
    const Sample at = SeatedOnFold(mesh, d, s, &facing, &seated);
    return PoseOf(mesh, at, s, false, seated ? &facing : nullptr).hang >
                   kHangsAsPendant
               ? WaterKind::Hanging
               : WaterKind::Drop;
  };
  for (std::size_t p = lo(FrameParts::kRun); p < hi(FrameParts::kRun);
       ++p) {
    const Filament& run = runs[piece(p)];
    const std::size_t from = out->points.size();
    AppendRunSurface(out, mesh, run, StaysBySource(*f.plan, run.drop) ? f.staying : s,
                     HeightOf(f, run.drop), WidthOf(f, run.drop));
    if (!labelled) continue;
    const bool led = run.atDrop && run.drop >= 0 &&
                     run.drop < static_cast<int>(drops.size());
    const Sample* d = led ? &drops[static_cast<std::size_t>(run.drop)] : nullptr;
    Anchor on;
    on.run = &run;
    label(from, run.drop, d ? d->vel : Vec3{}, d ? d->pos : Vec3{},
          d ? 1.5 * d->radius : 0.0, on, WaterKind::Run, 0.0,
          d ? d->share : 0.0, d ? d->source : -1);
  }
  std::vector<MistDrawn>* mistMemo = nullptr;   // asked at the first droplet
  for (std::size_t p = lo(FrameParts::kBead); p < hi(FrameParts::kBead);
       ++p) {
    const std::size_t i = piece(p);
    const Sample& b = beads[i];
    if (b.linked || b.radius <= 0.0 || hiddenBead[i]) continue;
    const std::size_t from = out->points.size();
    // Mist is the loose water nobody laid: a bead with no drop.
    const bool isMist =
        b.bead >= 0 && plan.beads[static_cast<std::size_t>(b.bead)].drop < 0;
    // A droplet a moving skin threw off flies in the world, where a thrown
    // bead flies, and is drawn as one: a drop falling free. Taken for a place
    // on the planned mesh and carried with the triangle it left, it circled
    // with the tire and spiralled out, 0.94 m from its flight on average (the
    // audit of 2026-09-29).
    if (!isMist || b.falling) {
      const int laidBy =
          b.bead >= 0 ? plan.beads[static_cast<std::size_t>(b.bead)].drop : -1;
      AppendBlobSurface(out, mesh, b, s,
                        laidBy >= 0 ? HeightOf(f, laidBy) : 1.0,
                        laidBy >= 0 ? WidthOf(f, laidBy) : 1.0);
      if (labelled) {
        label(from, -1, OwnVel(b), Vec3{}, 0.0, AnchorOf(b),
              isMist ? WaterKind::Mist : WaterKind::Bead, sinceLaid(b),
              b.share, b.source);
      }
      continue;
    }
    // On a moving mesh a droplet is drawn once where it lies on the planned
    // mesh, and carried onto the pose with its triangle every frame after:
    // it lies still on the skin, so its shape is the skin's to move and not a
    // thing to build again. Built again on each pose it cost the dancing
    // character 16 ms a frame, and a droplet on a turning face could switch
    // between a lens and a pendant at the threshold, which is a pop.
    Sample flat;
    const Sample* at = &b;
    if (planned) {
      flat = b;
      flat.pos = PlaceOf(b);
      flat.placed = false;
      at = &flat;
    }
    const Mesh& on = planned ? *planned : mesh;
    auto carry = [&](const Vec3& q) {
      return PosedPlace(*planned, mesh, b.tri, q);
    };
    auto carried = [&](const Instance& in) {
      if (!planned) return in;
      Instance o;
      o.pos = carry(in.pos);
      o.x = carry(in.pos + in.x) - o.pos;
      o.y = carry(in.pos + in.y) - o.pos;
      o.z = carry(in.pos + in.z) - o.pos;
      return o;
    };
    auto carryFrom = [&](std::size_t first) {
      if (!planned) return;
      for (std::size_t k = first; k < out->points.size(); ++k) {
        out->points[k] = carry(out->points[k]);
      }
    };
    // Handed out with the bead it is and, when asked, how fast the skin
    // under it moves, which is how fast it does: it lies still on the skin.
    auto handOut = [&](const Instance& in) {
      mist->droplets.push_back(in);
      mist->id.push_back(b.bead);
      if (channels.velocity) {
        mist->velocity.push_back(
            b.falling ? b.vel * plan.timeScale
            : skinMoves ? PosedVelocity(mesh, *posing.velocity, b.tri, b.pos)
                        : Vec3{});
      }
    };
    if (!mistMemo) mistMemo = MistMemo(plan, on, s, mist != nullptr);
    MistDrawn* memo =
        mistMemo ? &(*mistMemo)[static_cast<std::size_t>(b.bead)] : nullptr;
    if (memo && memo->DrawnFrom(*at)) {
      if (memo->instance) {
        handOut(carried(memo->as));
        continue;
      }
      const int first = static_cast<int>(out->points.size());
      out->points.insert(out->points.end(), memo->points.begin(),
                         memo->points.end());
      for (const std::array<int, 3>& tri : memo->tris) {
        out->tris.push_back({{tri[0] + first, tri[1] + first, tri[2] + first}});
      }
      carryFrom(from);
      if (labelled) {
        label(from, -1, OwnVel(b), Vec3{}, 0.0, AnchorOf(b),
              WaterKind::Mist, sinceLaid(b), 0.0, -1);
      }
      continue;
    }
    const std::size_t triFrom = out->tris.size();
    ++g_mistAfresh;
    // What was just drawn, kept for the frames after this one.
    auto keep = [&](const Instance* as) {
      if (!memo) return;
      memo->known = true;
      memo->pos = at->pos;
      memo->tri = at->tri;
      memo->radius = at->radius;
      memo->onEdge = at->onEdge;
      memo->edge = at->edge;
      memo->instance = as != nullptr;
      memo->points.clear();
      memo->tris.clear();
      if (as) {
        memo->as = *as;
        return;
      }
      memo->points.assign(out->points.begin() + static_cast<std::ptrdiff_t>(from),
                          out->points.end());
      const int first = static_cast<int>(from);
      for (std::size_t k = triFrom; k < out->tris.size(); ++k) {
        const std::array<int, 3>& tri = out->tris[k];
        memo->tris.push_back({{tri[0] - first, tri[1] - first, tri[2] - first}});
      }
    };
    const LensPose pose = PoseOf(on, *at, s, true);
    if (pose.hang > kHangsAsPendant) {
      AppendDripSurface(out, *at, s, pose.facing, pose.hang);
      keep(nullptr);
      carryFrom(from);
      if (labelled) {
        label(from, -1, OwnVel(b), Vec3{}, 0.0, AnchorOf(b),
              WaterKind::Mist, sinceLaid(b), 0.0, -1);
      }
      continue;
    }
    const Section& sc = pose.sc;
    if (mist) {
      const Instance as{sc.centre, sc.frame.across * -sc.wide,
                        sc.frame.away * sc.wide, sc.frame.along * sc.wide};
      handOut(carried(as));
      keep(&as);
      continue;
    }
    // As triangles, mist takes the resolution of the Mist size and not of
    // each droplet's own, so it is the very lens an instance would be. Taken
    // per droplet, the ring count stepped between 5 and 6 across the spread
    // of mist sizes, and stepped again as a droplet shrank away.
    static thread_local Scratch<std::vector<Section>> body;
    body.assign(1, sc);
    EmitSkin(out, &body, SidesFor(s, s.mistRadius), CapsFor(s, s.mistRadius),
             s);
    keep(nullptr);
    carryFrom(from);
    if (labelled) {
      label(from, -1, OwnVel(b), Vec3{}, 0.0, AnchorOf(b),
            WaterKind::Mist, sinceLaid(b), 0.0, -1);
    }
  }
  for (std::size_t p = lo(FrameParts::kStill); p < hi(FrameParts::kStill);
       ++p) {
    const std::size_t i = piece(p);
    const Sample& d = drops[i];
    if (d.moving || d.radius <= 0.0 || hiddenDrop[i] ||
        StillDrawnAsHead(d, headed[i] != 0)) {
      continue;
    }
    const std::size_t from = out->points.size();
    AppendBlobSurface(out, mesh, d, s, 1.0, WidthOf(f, static_cast<int>(i)));
    if (labelled) {
      label(from, static_cast<int>(i), d.vel, d.pos, 0.0, Anchor{d.tri, d.pos},
            stillKind(d), 0.0, d.share, d.source);
    }
  }

  // A running drop that heads no run is drawn on its own.
  //
  // A running drop used to be drawn only as the head of its run, and a run
  // needs a bead still joined to the one before it. A fast drop outruns its
  // links, a drop that has just set off has none yet, and a drop letting go
  // of an overhang leaves its run behind: in all three the drop itself was
  // drawn by nothing. Measured on the platonic object at 250 drops, 10.8 per
  // cent of the drops running on the surface had no skin at their centre, and
  // when a thread did form the drop appeared with it at full size, which is
  // what was reported as a streak popping in and out. Drawn here it is the
  // lens a run with no length closes to, so a thread that forms grows out of
  // a drop that was already there.
  for (std::size_t p = lo(FrameParts::kLoose); p < hi(FrameParts::kLoose);
       ++p) {
    const std::size_t i = piece(p);
    const Sample& d = drops[i];
    if (!d.moving || d.radius <= 0.0 || headed[i]) continue;
    const std::size_t from = out->points.size();
    AppendBlobSurface(out, mesh, d, s, 1.0, WidthOf(f, static_cast<int>(i)));
    if (labelled) {
      // A falling drop flies in the world with the skin's speed already in
      // its own: no skin under it, as a thrown bead (the audit of 2026-09-29).
      label(from, static_cast<int>(i), d.vel, d.pos, 0.0,
            d.falling ? Anchor{-1, d.pos} : Anchor{d.tri, d.pos},
            d.falling ? WaterKind::Falling : WaterKind::Running, 0.0,
            d.share, d.source);
    }
  }
  // Every piece labels what it adds, so this only matters to a part that
  // adds nothing at all.
  PadChannels(out, channels);
}

}  // namespace

std::size_t MistDrawnAfresh() { return g_mistAfresh; }

int AppendFrameSurface(Surface* out, const Mesh& mesh, const Plan& plan,
                       double t, const Settings& given,
                       MistInstances* mist,
                       const FrameChannels& channels, const Posing& posing,
                       const ForParts& threads,
                       const std::vector<SourceStreak>* sourceStreaks,
                       std::uint32_t hidden) {
  // A time that is not a number draws nothing, rather than points that are
  // not numbers either (the audit of 2026-09-24); nor does a plan made on
  // another mesh, whose triangle numbers point anywhere (2026-10-04).
  if (!std::isfinite(t) || !PlanFitsMesh(plan, mesh)) return 0;
  // Join water reads the kind of every triangle, asked for or not, and so
  // does leaving water out by its kind; it is taken off again after, so a
  // host that did not ask gets none.
  const bool join = given.joinWater > 0.0;
  FrameChannels want = channels;
  if (join || hidden != 0) want.kind = true;
  FrameParts f =
      PrepareFrame(mesh, plan, t, given, want, posing, threads, sourceStreaks);
  f.staying = f.s;
  f.staying.shapeTailTaper = 0.0;
  const std::size_t n = f.pieces.size();
  // What is left out goes before the join, so what stays is joined whole
  // (Alex, 2026-10-06, F20).
  auto joined = [&]() {
    if (hidden != 0) LeaveOutKinds(out, hidden);
    if (join) JoinTouchingWater(out, f.s, threads);
    if (!channels.kind) out->kind.clear();
  };
  // Condensation drawn as copies goes with its kind, once every part has
  // handed its copies in.
  const bool noMist = mist != nullptr && (hidden & (1u << static_cast<int>(WaterKind::Mist))) != 0;
  auto noCopies = [&]() {
    if (!noMist) return;
    mist->droplets.clear();
    mist->id.clear();
    mist->velocity.clear();
  };
  if (!threads) {
    AppendFrameParts(f, 0, n, out, mist);
    joined();
    noCopies();
    return f.left;
  }
  // Small parts, because pieces differ a thousandfold: a pool against a mist
  // droplet copied from the frame before.
  const std::size_t part = 32;
  const std::size_t parts = (n + part - 1) / part;
  // Named here, on the caller's thread, as the buffers in PrepareFrame are.
  static thread_local Scratch<std::vector<Surface>> drawnKept;
  static thread_local Scratch<std::vector<MistInstances>> placedKept;
  std::vector<Surface>& drawn = drawnKept;
  std::vector<MistInstances>& placed = placedKept;
  if (drawn.size() < parts) drawn.resize(parts);
  if (placed.size() < parts) placed.resize(parts);
  InParts(threads, n, part, [&](std::size_t a, std::size_t b) {
    Surface& into = drawn[a / part];
    ClearSurface(&into);
    MistInstances& put = placed[a / part];
    put.droplets.clear();
    put.id.clear();
    put.velocity.clear();
    AppendFrameParts(f, a, b, &into, mist ? &put : nullptr);
  });
  JoinSurfaces(out, drawn, parts, want, threads);
  joined();
  if (mist) {
    for (std::size_t k = 0; k < parts; ++k) {
      const MistInstances& got = placed[k];
      mist->droplets.insert(mist->droplets.end(), got.droplets.begin(),
                            got.droplets.end());
      mist->id.insert(mist->id.end(), got.id.begin(), got.id.end());
      mist->velocity.insert(mist->velocity.end(), got.velocity.begin(),
                            got.velocity.end());
    }
  }
  noCopies();
  return f.left;
}

void FrameSkeleton(Skeleton* out, const Mesh& mesh, const Plan& plan, double t,
                   const Settings& given, const Posing& posing,
                   std::uint32_t hidden) {
  *out = Skeleton();
  out->curveStart.push_back(0);
  const FrameParts f = PrepareFrame(mesh, plan, t, given, FrameChannels(), posing, ForParts());
  auto shown = [hidden](WaterKind k) { return (hidden & (1u << static_cast<int>(k))) == 0; };
  // The source a piece is drawn as on the skin: most of its water, or none.
  auto most = [](double share, int source) { return share >= 0.5 ? source : -1; };
  // Velocities per displayed second, as the water's are: the plan's are
  // simulated (the audit of 2026-11-24, F21).
  const double perShown = plan.timeScale;
  auto point = [out, perShown](const Vec3& p, double r, const Vec3& v, WaterKind k, int id, int source) {
    out->pointSource.push_back(source);
    out->points.push_back(p);
    out->pointRadius.push_back(static_cast<float>(r));
    out->pointVelocity.push_back(v * perShown);
    out->pointKind.push_back(k);
    out->pointId.push_back(id);
  };
  auto piece = [&f](std::size_t p) { return static_cast<std::size_t>(f.pieces[p]); };
  auto each = [&f](int k, auto&& fn) {
    for (std::size_t p = f.start[static_cast<std::size_t>(k)]; p < f.start[static_cast<std::size_t>(k) + 1]; ++p) fn(p);
  };
  if (shown(WaterKind::Run)) {
    each(FrameParts::kRun, [&](std::size_t p) {
      const Filament& run = f.readout.runs[piece(p)];
      const std::size_t n = run.points.size();
      for (std::size_t i = 0; i < n; ++i) {
        out->curvePoints.push_back(run.points[i]);
        out->curveRadius.push_back(i < run.radii.size() ? static_cast<float>(run.radii[i]) : 0.0f);
        out->curveWidth.push_back(i < run.widths.size() ? static_cast<float>(run.widths[i]) : 0.0f);
        out->curveAge.push_back(i < run.ages.size() ? static_cast<float>(run.ages[i]) : 0.0f);
      }
      out->curveStart.push_back(static_cast<int>(out->curvePoints.size()));
      out->curveDrop.push_back(run.drop);
      out->curveSource.push_back(run.source);
    });
  }
  each(FrameParts::kBead, [&](std::size_t p) {
    const Sample& b = f.readout.beads[piece(p)];
    const bool isMist = b.bead >= 0 && plan.beads[static_cast<std::size_t>(b.bead)].drop < 0;
    const WaterKind k = isMist ? WaterKind::Mist : WaterKind::Bead;
    // Mist lying on the skin is no source's; thrown, it is drawn as a bead.
    if (shown(k))
      point(b.pos, b.radius, b.falling ? b.vel : Vec3{}, k, b.bead, !isMist || b.falling ? most(b.share, b.source) : -1);
  });
  each(FrameParts::kStill, [&](std::size_t p) {
    const Sample& d = f.drops[piece(p)];
    Vec3 facing;
    bool seated = false;
    const Sample at = SeatedOnFold(mesh, d, f.s, &facing, &seated);
    const WaterKind k = PoseOf(mesh, at, f.s, false, seated ? &facing : nullptr).hang > kHangsAsPendant
                            ? WaterKind::Hanging
                            : WaterKind::Drop;
    if (shown(k)) point(d.pos, d.radius, Vec3{}, k, static_cast<int>(piece(p)), most(d.share, d.source));
  });
  each(FrameParts::kLoose, [&](std::size_t p) {
    const Sample& d = f.drops[piece(p)];
    const WaterKind k = d.falling ? WaterKind::Falling : WaterKind::Running;
    if (shown(k)) point(d.pos, d.radius, d.vel, k, static_cast<int>(piece(p)), most(d.share, d.source));
  });
}

double SoftenShare(int points) {
  if (points < 64) return 0.0;
  if (points >= 128) return 1.0;
  return static_cast<double>(points - 64) / 64.0;
}

void SoftenSurface(Surface* s, double amount, const ForParts& threads) {
  if (!(amount > 0.0) || s->tris.empty()) return;
  const double u = std::min(amount, 1.0);
  const std::size_t np = s->points.size(), nt = s->tris.size();
  auto at = [](int v) { return static_cast<std::size_t>(v); };
  // Every point's neighbours, one per triangle corner it shares an edge
  // with: on a closed body each neighbour comes twice, which weighs them
  // all the same.
  std::vector<int> start(np + 1, 0);
  for (const auto& t : s->tris)
    for (int v : t) start[at(v) + 1] += 2;
  for (std::size_t p = 0; p < np; ++p) start[p + 1] += start[p];
  std::vector<int> next(start.begin(), start.end() - 1);
  std::vector<int> around(at(start[np]));
  for (const auto& t : s->tris)
    for (int c = 0; c < 3; ++c) {
      const std::size_t v = at(t[static_cast<std::size_t>(c)]);
      around[at(next[v]++)] = t[static_cast<std::size_t>((c + 1) % 3)];
      around[at(next[v]++)] = t[static_cast<std::size_t>((c + 2) % 3)];
    }
  // Each neighbour once, so a pass reads half as much.
  std::vector<int> kept(np + 1, 0);
  InParts(threads, np, 4096, [&](std::size_t a, std::size_t b) {
    for (std::size_t p = a; p < b; ++p) {
      std::sort(around.begin() + start[p], around.begin() + start[p + 1]);
      kept[p + 1] = static_cast<int>(std::unique(around.begin() + start[p], around.begin() + start[p + 1]) -
                                     (around.begin() + start[p]));
    }
  });
  for (std::size_t p = 0; p < np; ++p) kept[p + 1] += kept[p];
  {
    std::vector<int> once(at(kept[np]));
    InParts(threads, np, 4096, [&](std::size_t a, std::size_t b) {
      for (std::size_t p = a; p < b; ++p)
        std::copy(around.begin() + start[p], around.begin() + start[p] + (kept[p + 1] - kept[p]), once.begin() + kept[p]);
    });
    around.swap(once);
    start.swap(kept);
  }
  // Each body, the points its triangles join.
  std::vector<int> body(np);
  for (std::size_t p = 0; p < np; ++p) body[p] = static_cast<int>(p);
  auto root = [&](int p) {
    while (body[at(p)] != p) {
      body[at(p)] = body[at(body[at(p)])];
      p = body[at(p)];
    }
    return p;
  };
  for (const auto& t : s->tris) {
    const int a = root(t[0]);
    for (int c = 1; c < 3; ++c) {
      const int b = root(t[static_cast<std::size_t>(c)]);
      if (a != b) body[at(std::max(a, b))] = std::min(a, b);
    }
  }
  for (std::size_t p = 0; p < np; ++p) body[p] = root(static_cast<int>(p));
  // The triangles of each body in a row, and of each point, made once so a
  // pass sums both on every thread in a fixed order.
  std::vector<int> bodyAt(np + 1, 0), pointAt(np + 1, 0);
  for (const auto& t : s->tris) {
    ++bodyAt[at(body[at(t[0])]) + 1];
    for (int v : t) ++pointAt[at(v) + 1];
  }
  for (std::size_t p = 0; p < np; ++p) {
    bodyAt[p + 1] += bodyAt[p];
    pointAt[p + 1] += pointAt[p];
  }
  std::vector<int> ofBody(nt), ofPoint(3 * nt);
  {
    std::vector<int> fb(bodyAt.begin(), bodyAt.end() - 1), fp(pointAt.begin(), pointAt.end() - 1);
    for (std::size_t i = 0; i < nt; ++i) {
      ofBody[at(fb[at(body[at(s->tris[i][0])])]++)] = static_cast<int>(i);
      for (int v : s->tris[i]) ofPoint[at(fp[at(v)]++)] = static_cast<int>(i);
    }
  }
  std::vector<int> bodies;
  for (std::size_t p = 0; p < np; ++p)
    if (bodyAt[p + 1] > bodyAt[p]) bodies.push_back(static_cast<int>(p));
  // A body of fewer points, a droplet of condensation or a small bead, is
  // round already and stays as it is: smoothed, it fell in on itself
  // between two pushes.
  std::vector<int> points(np, 0);
  for (std::size_t p = 0; p < np; ++p) ++points[at(body[p])];
  // Taken hold of over a band of sizes, not at one: at one cut a hanging
  // drop growing past it changed shape in one frame (the audit of
  // 2026-11-24, F22).
  std::vector<double> share(np);
  for (std::size_t p = 0; p < np; ++p) share[p] = SoftenShare(points[at(body[p])]);
  std::vector<double> was(np, 0.0), now(np, 0.0), area(np, 0.0), volume(nt);
  std::vector<Vec3> from = s->points, to(np), face(nt);
  // Each triangle's face, twice its area along its normal, and its share of
  // its body's water; then each body's water and area.
  auto measure = [&](const std::vector<Vec3>& q, std::vector<double>* water) {
    InParts(threads, nt, 8192, [&](std::size_t a, std::size_t b) {
      for (std::size_t i = a; i < b; ++i) {
        const auto& t = s->tris[i];
        face[i] = Cross(q[at(t[1])] - q[at(t[0])], q[at(t[2])] - q[at(t[0])]);
        // Against a point of its own body, not the world's origin: far from
        // the origin each term is the cube of the distance and a droplet's
        // water was rounding noise, which the push threw metres off at a
        // kilometre (the audit of 2026-10-07, H5). A closed body's water is
        // the same against any point.
        const Vec3& c = q[at(body[at(t[0])])];
        volume[i] = Dot(q[at(t[0])] - c, Cross(q[at(t[1])] - c, q[at(t[2])] - c)) / 6.0;
      }
    });
    InParts(threads, bodies.size(), 1024, [&](std::size_t a, std::size_t b) {
      for (std::size_t j = a; j < b; ++j) {
        const std::size_t k = at(bodies[j]);
        double w = 0.0, ar = 0.0;
        for (int m = bodyAt[k]; m < bodyAt[k + 1]; ++m) {
          w += volume[at(ofBody[at(m)])];
          ar += 0.5 * Length(face[at(ofBody[at(m)])]);
        }
        (*water)[k] = w;
        area[k] = ar;
      }
    });
  };
  measure(s->points, &was);
  // One pass: every point to the middle of its neighbours by `by`; with
  // `push`, each body then pushed out along its normals by what it lost, so
  // it keeps its water as it goes and none shrinks away.
  auto pass = [&](double by, bool push) {
    InParts(threads, np, 4096, [&](std::size_t a, std::size_t b) {
      for (std::size_t p = a; p < b; ++p) {
        const int lo = start[p], hi = start[p + 1];
        if (hi == lo || !(share[p] > 0.0)) {
          to[p] = from[p];
          continue;
        }
        Vec3 sum{0.0, 0.0, 0.0};
        for (int k = lo; k < hi; ++k) sum = sum + from[at(around[at(k)])];
        to[p] = from[p] + (sum * (1.0 / (hi - lo)) - from[p]) * (by * share[p]);
      }
    });
    from.swap(to);
    if (!push) return;
    measure(from, &now);
    InParts(threads, np, 4096, [&](std::size_t a, std::size_t b) {
      for (std::size_t p = a; p < b; ++p) {
        const std::size_t k = at(body[p]);
        Vec3 n{0.0, 0.0, 0.0};
        for (int m = pointAt[p]; m < pointAt[p + 1]; ++m) n = n + face[at(ofPoint[at(m)])];
        const double len = Length(n);
        if (area[k] > 0.0 && len > 0.0 && was[k] > 0.0) from[p] = from[p] + n * ((was[k] - now[k]) / area[k] / len);
      }
    });
  };
  // 80 passes at 100: the bumps of fused water gone and the body round, on
  // the user's head (2026-10-07); 40 left the larger bumps.
  const double passes = u * 80.0;
  const int whole = static_cast<int>(std::ceil(passes));
  for (int i = 0; i < whole; ++i) pass(0.5 * std::min(passes - i, 1.0), i % 4 == 3 || i == whole - 1);
  // A push after four passes overshoots by a few per cent; one more, with
  // nothing moved, brings each body back to its water.
  pass(0.0, true);
  s->points.swap(from);
}

void LeaveOutKinds(Surface* s, std::uint32_t hidden) {
  if (hidden == 0 || s->kind.size() != s->tris.size()) return;
  const std::size_t nt = s->tris.size(), np = s->points.size();
  std::vector<int> newPoint(np, -1);
  std::size_t keptTris = 0;
  int keptPoints = 0;
  for (std::size_t t = 0; t < nt; ++t) {
    if ((hidden & (1u << static_cast<int>(s->kind[t]))) != 0) continue;
    std::array<int, 3> tri = s->tris[t];
    for (int& v : tri) {
      int& to = newPoint[static_cast<std::size_t>(v)];
      if (to < 0) to = keptPoints++;
      v = to;
    }
    s->tris[keptTris] = tri;
    MoveTriChannels(s, nt, t, keptTris);
    ++keptTris;
  }
  s->tris.resize(keptTris);
  CutTriChannels(s, nt, keptTris);
  // Points in the order they were first met, as the triangles now name them.
  auto pack = [&](auto& v) {
    if (v.size() != np) return;
    auto kept = v;
    kept.resize(static_cast<std::size_t>(keptPoints));
    for (std::size_t p = 0; p < np; ++p) {
      if (newPoint[p] >= 0) kept[static_cast<std::size_t>(newPoint[p])] = v[p];
    }
    v.swap(kept);
  };
  pack(s->points);
  ForPointChannels([&](auto ch, auto, auto) { pack(s->*ch); });
}

void JoinSurfaces(Surface* out, const std::vector<Surface>& parts,
                  std::size_t count, const FrameChannels& channels,
                  const ForParts& threads) {
  // Where each part starts, so each can be copied in on its own.
  static thread_local Scratch<std::vector<std::size_t>> pointAtKept, triAtKept;
  std::vector<std::size_t>& pointAt = pointAtKept;
  std::vector<std::size_t>& triAt = triAtKept;
  pointAt.assign(count + 1, out->points.size());
  triAt.assign(count + 1, out->tris.size());
  for (std::size_t k = 0; k < count; ++k) {
    pointAt[k + 1] = pointAt[k] + parts[k].points.size();
    triAt[k + 1] = triAt[k] + parts[k].tris.size();
  }
  // A channel asked for is one per point or per triangle of what is there
  // already as well, however that was built.
  PadChannels(out, channels, pointAt[0], triAt[0]);
  out->points.resize(pointAt[count]);
  out->tris.resize(triAt[count]);
  PadChannels(out, channels, pointAt[count], triAt[count]);
  InParts(threads, count, 1, [&](std::size_t a, std::size_t b) {
    for (std::size_t k = a; k < b; ++k) {
      const Surface& part = parts[k];
      const std::size_t p0 = pointAt[k], t0 = triAt[k];
      std::copy(part.points.begin(), part.points.end(),
                out->points.begin() + static_cast<std::ptrdiff_t>(p0));
      const int base = static_cast<int>(p0);
      for (std::size_t i = 0; i < part.tris.size(); ++i) {
        const std::array<int, 3>& tri = part.tris[i];
        out->tris[t0 + i] = {{tri[0] + base, tri[1] + base, tri[2] + base}};
      }
      // A part carries a channel asked for in full, one per point or per
      // triangle, or not at all if it drew nothing.
      auto into = [](const auto& from, auto& to, std::size_t at) {
        std::copy(from.begin(), from.end(),
                  to.begin() + static_cast<std::ptrdiff_t>(at));
      };
      ForPointChannels([&](auto ch, auto, bool FrameChannels::*on) {
        if (channels.*on) into(part.*ch, out->*ch, p0);
      });
      ForTriChannels([&](auto ch, auto, bool FrameChannels::*on) {
        if (channels.*on) into(part.*ch, out->*ch, t0);
      });
    }
  });
}

// A run that fits inside one of its own bodies IS that body.
//
// The skin sweeps a tube through the sections, so where the path turns
// tighter than the tube is wide the sections cut through one another and
// what comes out is a knot of flat shells standing in each other. Reported
// by the user on the tire as drop 181 at frame 0: 32 points and 71.7 mm of
// trail that end 3.2 mm from where they began, drawn 19.9 mm across, with
// every one of its points inside the head and the furthest of them 6.91 mm
// out against a head of 9.96. It read as a blob made of broken glass.
//
// Where the whole run sits inside its widest section, that section IS the
// water: no sweep through the others can add anything to it, and drawing it
// alone is exactly the union of its bodies the skin already claims to be.
// The water is never taken away, only drawn as the one body it occupies.
//
// A ramp and not a switch, which is what every glitch reported by eye has
// turned out to need. It was a switch that said it was a ramp: it asked only
// whether each section's CENTRE lay within the widest section, so when it
// fired the sweep it threw away reached further than the one body kept, by
// 0.4 mm on average and up to 98 per cent of the body's width on the bowl,
// in one frame (the audit of 2026-09-21). Now each section is asked how far
// it REACHES from the widest one's centre, its own width included, and over
// the last quarter of the widest's width the sections are drawn together
// into it; they are one body exactly when nothing reaches past it.
void OneBodyWhereItFitsInOne(std::vector<Section>* body) {
  if (body->size() < 2) return;
  std::size_t fat = 0;
  for (std::size_t i = 1; i < body->size(); ++i) {
    if ((*body)[i].wide > (*body)[fat].wide) fat = i;
  }
  const Section big = (*body)[fat];
  if (!(big.wide > 0.0)) return;
  double reach = 0.0;
  for (const Section& sc : *body) {
    reach = std::max(reach, Length(sc.centre - big.centre) + sc.wide);
  }
  const double band = 0.25;
  const double into = (1.0 + band - reach / big.wide) / band;
  if (into <= 0.0) return;
  if (into >= 1.0) {
    body->assign(1, big);
    return;
  }
  const double k = Smoothstep01(into);
  auto mix = [k](const Vec3& a, const Vec3& b) { return a + (b - a) * k; };
  for (Section& sc : *body) {
    sc.centre = mix(sc.centre, big.centre);
    sc.wide += (big.wide - sc.wide) * k;
    sc.high += (big.high - sc.high) * k;
    sc.lift += (big.lift - sc.lift) * k;
    sc.look += (big.look - sc.look) * k;
    sc.peak += (big.peak - sc.peak) * k;
    sc.left += (big.left - sc.left) * k;
    sc.right += (big.right - sc.right) * k;
    sc.shear = mix(sc.shear, big.shear);
    sc.joined += (big.joined - sc.joined) * k;
    // The frame turned towards the widest one's, squared up again.
    Vec3 along = mix(sc.frame.along, big.frame.along);
    Vec3 away = mix(sc.frame.away, big.frame.away);
    if (Length(along) < 1e-9) along = big.frame.along;
    along = Normalized(along);
    away = AlongSurface(away, along);
    if (Length(away) < 1e-9) {
      sc.frame = big.frame;
      continue;
    }
    sc.frame.along = along;
    sc.frame.away = Normalized(away);
    sc.frame.across = Normalized(Cross(sc.frame.along, sc.frame.away));
  }
}

void AppendRunSurface(Surface* out, const Mesh& mesh, const Filament& run,
                      const Settings& given, double tallnessGiven,
                      double widthGiven) {
  if (run.points.size() < 2 || run.radii.size() != run.points.size()) return;
  // The head drawn as long as its speed makes it. Everything below reads the
  // one length, since Resample cuts the slug finer over the same stretch the
  // slug is drawn on; a copy only when it differs.
  // The head's speed, read once for the length and the lean both.
  // All of it at its drop, and easing out just after the drop has gone.
  const double headShare = HeadShareOf(run);
  const bool headed = headShare > 0.0;
  const double headSpeed =
      headed && (given.shapeBySpeed > 0.0 || given.shapeLean > 0.0)
          ? HeadSpeed(run, given.timeScale)
          : 0.0;
  const Settings* use = &given;
  Settings sped;
  if (given.shapeBySpeed > 0.0 && headed) {
    sped = given;
    sped.shapeHeadLength *= HeadLengthBySpeed(headSpeed, true, given);
    use = &sped;
  }
  const Settings& s = *use;

  double biggest = 0.0;
  for (double r : run.radii) {
    if (r > biggest) biggest = r;
  }
  for (double w : run.widths) {
    if (w > biggest) biggest = w;
  }
  // Drawn broader by Streak width, it takes the sides a body that wide
  // takes, or a wide drop shows its corners; drawn narrower, it keeps its
  // own.
  const double widthness =
      widthGiven >= 0.0 ? widthGiven : StreakWidthOf(s, run.drop);
  const double drawnBiggest = widthness > 1.0 ? biggest * widthness : biggest;
  const int sides = SidesForRun(s, drawnBiggest);
  const int capRings = CapsForRun(s, drawnBiggest);
  const double squash = 1.0 - s.shapeFlatten;

  // Kept between calls. A frame builds one of these for every drop and every
  // droplet on the wall, eleven thousand of them, and each one used to take
  // about nine trips to the heap for vectors it threw away again.
  static thread_local Scratch<Resampled> cut;
  static thread_local Scratch<std::vector<Section>> body;
  cut.clear();
  Resample(run, s, &cut);
  const std::vector<Vec3>& pts = cut.pos;
  const std::vector<Vec3>& places = cut.fixed;
  const std::vector<double>& radii = cut.rad;
  const std::vector<double>& widths = cut.wid;
  const std::vector<int>& tris = cut.tri;
  const std::vector<double>& ages = cut.age;
  std::vector<double>& threadness = cut.whole;
  const std::vector<double>& carried = cut.carry;
  const std::vector<double>& shapeOf = cut.thread;
  const std::size_t n = pts.size();
  // Where each section lies on the planned mesh, for everything fixed to the
  // surface: the points themselves unless the run was moved onto a pose.
  const std::vector<Vec3>& fixedAt = places.size() == n ? places : pts;

  // The measured look needs to know how far each point is from the head,
  // because the pools give way to the slug there.
  const double look = s.shapeLook;
  static thread_local Scratch<std::vector<double>> fromHead;
  double headHalf = 0.0, slug = 0.0;
  if (look > 0.0 && n > 0) {
    fromHead.assign(n, 0.0);
    for (std::size_t k = n - 1; k > 0; --k) {
      fromHead[k - 1] = fromHead[k] + Length(pts[k] - pts[k - 1]);
    }
    headHalf = !run.atDrop && headed
                   ? run.headRadius
                   : (widths[n - 1] > 1e-9 ? widths[n - 1] : radii[n - 1]);
    slug = headed ? SlugLength(headHalf, WholeLength(run), s) : 0.0;
  }

  const double tallness =
      tallnessGiven >= 0.0 ? tallnessGiven : StreakHeightOf(s, run.drop);
  // The body, one section per point.
  body.assign(n, Section());
  for (std::size_t i = 0; i < n; ++i) {
    Section& sc = body[i];
    const double w = widths[i] > 1e-9 ? widths[i] : radii[i];
    sc.frame = FrameAt(mesh, AlongAt(pts, i, w * 0.5), tris[i], pts[i], w);
    // Joined to the one before by as much as the thread between them holds.
    if (i > 0) sc.joined = Carried(std::min(carried[i - 1], carried[i]), s);
    // As wide as whatever wetted it, and only as deep as the water there.
    //
    // A trail is a wetted TRACK, not a thread. Taking its width from the
    // water in it made it a sixth of the width of the drop in front, and the
    // drop then read as a mushroom on a stalk. The section keeps the same
    // area either way, so no water is invented: a round section of radius r
    // and a lens of half-width w are the same amount of water when the lens
    // is r squared over w deep.
    const double wobble = Wobble(fixedAt[i], s);
    sc.wide = w * wobble;
    const double deep = radii[i] * radii[i] / w;
    sc.high = (deep < w ? deep : w) * squash / (wobble > 0.5 ? wobble : 0.5);
    sc.lift = sc.high;
    sc.centre = pts[i] + sc.frame.across * (Sideways(fixedAt[i], s) * w);
    if (look > 0.0) {
      // A trail is a good deal narrower than the drop that laid it, and it
      // pools and thins along its length. The pools fade out inside the
      // slug, whose outline is smooth in the reference.
      // All of it given way where a bead is about to be a droplet on its
      // own, both its links all but gone, drawn at its full water and with
      // no pools. Narrowed there to a third, the last bead of a trail went
      // to three times its width the frame it let go. An end whose one link
      // holds is thread like the rest (Thread::Shape).
      const double th = shapeOf[i];
      const double eff = look * th;
      const double share = 1.0 + (kTrailShare - 1.0) * eff;
      const double base = w * share;
      const double fade =
          (slug > 0.0 ? 1.0 - (1.0 - Smooth(0.25 * slug, 0.45 * slug,
                                             fromHead[i])) *
                                    headShare
                      : 1.0) *
          th;
      const Pool pool = PoolAt(fixedAt[i], base, fade, s);
      sc.wide += (base * pool.width - sc.wide) * eff;
      // Inside the slug the slug says how tall the water is. The trail
      // carries the drop's own water right up to the head, and left at its
      // own height it stood a bump at the nose as tall as the drop:
      // measured, 0.82 mm against the 0.37 the slug asks for there.
      const double own =
          slug > 0.0
              ? 1.0 - (1.0 - Smooth(0.0, 0.6 * slug, fromHead[i])) * headShare
              : 1.0;
      // The look's height goes with the width of the drop that laid the
      // trail, not with the water in it, so a thin film is drawn as a full
      // streak: 25 times its water at the longest Streak length. Held to
      // the water on 2026-09-28 and taken out again the same day, the
      // user's call: the full streak is the look.
      const double tall = w * squash * kTrailHigh * pool.high * own;
      sc.high += (tall - sc.high) * eff;
      sc.lift = sc.high;
      sc.look = look;
      sc.peak = pool.peak * eff;
      sc.left = 1.0 + (pool.left - 1.0) * eff;
      sc.right = 1.0 + (pool.right - 1.0) * eff;
      sc.centre = pts[i] + sc.frame.across * (Sideways(fixedAt[i], s) * base);
    }
    // Flatter or fuller, all but the drop itself, whose nose the head
    // below and SwellHead grow the streak back into.
    if (tallness != 1.0 && !(run.atDrop && i + 1 == n)) {
      sc.high *= tallness;
      sc.lift = sc.high;
    }
  }

  // Thinner towards the far end.
  //
  // Applied before the head swells, so the head keeps its own size whatever
  // this is set to and only the trail behind it is affected.
  //
  // By how long ago the water was laid, over kTaperAge, and not by how far
  // along the run it is. As a share of the run's own length it jumped
  // whenever the run changed length: a trail of 85 mm parted at an expired
  // link, and a point near its far end, tapered to 0.47 of its width, found
  // itself near the head of a 16 mm piece and was tapered to 0.81 in the
  // next frame. The age of a point is the same whatever run it is in.
  if (s.shapeTailTaper > 0.0 && n > 1) {
    for (std::size_t k = 0; k < n; ++k) {
      // Simulated, as the head's speed is (F20).
      const double u = ages[k] * (s.timeScale > 0.0 ? s.timeScale : 1.0) / kTaperAge;
      // Taken off again where the thread is parting, so a bead arrives at
      // the size it is drawn at as a droplet on its own, which is untapered.
      const double thin =
          1.0 - s.shapeTailTaper * (u < 1.0 ? u : 1.0) * shapeOf[k];
      body[k].wide *= thin;
      body[k].high *= thin;
      body[k].lift = body[k].high;
    }
  }

  // The head leans as a still drop does, downhill, and the faster it runs
  // the more it leans the way it goes instead: a running drop's front meets
  // the ground steeper than its back. So a drop that has stopped at the
  // head of its trail stands as the same drop would on its own, upright on
  // level ground, and one that turns from a loose drop into a head does not
  // change its lean. Over the drop itself and fading out behind it, so the
  // trail stands upright.
  if (s.shapeLean > 0.0 && headed && n > 0) {
    const double r = SpeedShare(headSpeed, s);
    const double lean = kMostLean * s.shapeLean * headShare;
    const double g = Length(s.gravity);
    const double w = !run.atDrop
                         ? run.headRadius
                         : (widths[n - 1] > 1e-9 ? widths[n - 1] : radii[n - 1]);
    const double reach = std::max(2.0 * w, slug);
    double back = 0.0;
    for (std::size_t k = n; k-- > 0;) {
      if (k + 1 < n) back += Length(pts[k + 1] - pts[k]);
      if (!(back < reach)) break;
      const Vec3& away = body[k].frame.away;
      const Vec3 down = g > 0.0
                            ? (AlongSurface(s.gravity, away)) * (1.0 / g)
                            : Vec3{};
      const Vec3 way = down + (body[k].frame.along - down) * r;
      body[k].shear = way * (lean * (1.0 - back / reach));
    }
  }

  // Only a run with its drop at the front has a head to swell. A trail lying
  // on its own is headed by whichever bead is newest, and that changes the
  // frame the trail parts or loses a bead: a swell built on it moved with it.
  if (look <= 0.0) {
    if (run.atDrop) SwellHead(&body, s, &threadness);
    Widen(&body, widthness);
    StandAll(&body, s);
    OneBodyWhereItFitsInOne(&body);
    EmitSkin(out, &body, sides, capRings, s);
    return;
  }

  // The head. The lens's own swell is worked out as well and the two are
  // blended by the look, so the control moves between them without a step.
  static thread_local Scratch<std::vector<Section>> lens;
  lens.assign(body.begin(), body.end());
  if (run.atDrop) SwellHead(&lens, s, &threadness);
  const double deep = !run.atDrop
                         ? headHalf
                         : radii[n - 1] * radii[n - 1] / headHalf;
  const double topHigh = (deep < headHalf ? deep : headHalf) * squash;
  const double whole = WholeSlug(headHalf, s);
  // How squeezed the slug is on a run shorter than it. Squeezed all the way,
  // it is one section as wide as the drop, which is the dome a drop with no
  // trail is: so the shape grows out of the drop rather than out of nothing.
  const double full = whole > 0.0 ? slug / whole : 0.0;
  const double unit = slug / kSlugLength;
  for (std::size_t k = 0; k < n; ++k) {
    const double u = unit > 0.0 ? fromHead[k] / unit : 0.0;
    const double fw =
        1.0 + (ReadTable(kSlugWide, kSlugCount, kSlugStep, u) - 1.0) * full;
    const double fh =
        1.0 + (ReadTable(kSlugHigh, kSlugCount, kSlugStep, u) - 1.0) * full;
    Section& sc = body[k];
    if (headed) {
      // Out to nothing where the thread is parting, and at the far end of the
      // run, so the head never reaches past water that is about to go; and
      // by what is left of it once its drop has gone.
      const double hold = threadness[k] * headShare;
      // The slug behind the drop's nose is streak as well, and on most runs
      // it is all the streak there is (median 15 mm against a slug of about
      // 12 widths on the platonic object): Streak height lowers it from the
      // nose's peak on, so only the drop's own nose keeps its height.
      const double flat =
          1.0 + (tallness - 1.0) * Smooth(kSlugStep, 3.0 * kSlugStep, u);
      const double w = sc.wide + (std::max(sc.wide, headHalf * fw) - sc.wide) * hold;
      const double h =
          sc.high + (std::max(sc.high, topHigh * fh * flat) - sc.high) * hold;
      sc.wide = w;
      sc.high = h;
      sc.lift = sc.high;
    }
    const Section& was = lens[k];
    sc.wide = was.wide + (sc.wide - was.wide) * look;
    sc.high = was.high + (sc.high - was.high) * look;
    sc.lift = was.lift + (sc.lift - was.lift) * look;
  }
  Widen(&body, widthness);
  StandAll(&body, s);
  OneBodyWhereItFitsInOne(&body);
  EmitSkin(out, &body, sides, capRings, s);
}

// A drop hanging underneath, drawn as one.
//
// TWO BLOBS IN SPACE, not a profile swept along an axis:
//
//   the patch   a flat disc lying IN the surface, centred on the contact
//   the belly   a ball hanging PLUMB below the contact, pressed against the
//               surface and never pushed inside it
//
// and the water is where their field reaches one value. Measured off a
// reference the user built in Cinema 4D: on a 45 degree overhang the belly
// sits 1.5 drop radii downhill and 1.75 out of the surface, which together is
// straight down, while the patch stays where it is. Those are two different
// places, so no single swept axis can carry both.
//
// Swept along one axis, which is what this was, the whole body rides that
// axis, contact patch and all: on a slope the belly leans out along the
// surface normal instead of hanging, and its lower end ends up inside the
// object. Worse, where the axis runs along the normal the cross-section LIES
// IN the surface, so its flattening points in a direction that does not
// exist, and one ring's rim then spans a millimetre of depth and overlaps
// four others. At 45 degrees the axis turned 25 degrees in a step an eighth
// of the body's own width long, and at 75 it turned 51.
//
// So the body is cut into HORIZONTAL slices instead. Horizontal slices are
// parallel planes: they cannot fold through one another however squat the
// drop gets, which removes that whole family of fault rather than tuning it.
// Each slice is handed on as the engine's own cross-section, a width across
// and a height out of the surface with a seat, so nothing downstream needs to
// know any of this.
//
// The shape depends only on how much the drop hangs, so it is worked out once
// into a table and every drop is a lookup times its own radius. A flat ceiling
// costs what it always did.

// How deep the patch lies in the surface, and how far the two blobs reach
// into each other. The rest of the shape is in Settings, where an artist can
// reach it: hangPatch, hangBelly, hangBellyWide, their Light counterparts and
// hangSink.
const double kPatchThick = 0.30;
const double kHangBlend = 1.15;
// The sag at which the belly is fully there. Below it the belly shrinks with
// the sag as well as sitting closer in, so that a Belly depth of 0 leaves the
// lens ALONE rather than a lens with a ball of full size flush against it.
const double kBellyShow = 0.35;
// Under this much hang the sag fades out, so a surface a few degrees off
// vertical does not suddenly grow a tail where a lens stood.
const double kHangFade = 0.12;
const int kHangRings = 9;         // slices per drop, at full load
// And the fewest, for a drop far from letting go. A light drop is a plain
// lens with nothing under it, so there is no belly to resolve and the rings
// spent on one are triangles for nothing: under a ceiling, drops narrower
// than a millimetre were 54 per cent of a frame's triangles.
const int kHangRingsLeast = 5;
const int kHangSteps = 16;        // rows in the table, over hang 0 to 1
// And columns, over how close the drop is to letting go. A drop far from it
// is mostly patch, one about to drip has the full belly: the same travel the
// shape was judged over in the prototype.
const int kLoadSteps = 6;
// Five sides reads as a pentagonal tube rather than as water, and SidesFor
// puts nearly every hanging body on that floor: measured on the viewer's own
// run, bodies under 1 mm averaged 5.0 sides and those over 4 mm only 9.9. So
// the ring is doubled and given a floor, but it still goes with the size,
// because under an overhang mist is built as triangles rather than instanced
// and is most of the population. Instancing it there is the next thing to do
// about the count.
const int kHangSidesLeast = 10;

struct HangField {
  double C = 1.0, Hc = 1.0, Bb = 1.0, bn = 1.0;
  bool belly = true;
  double k = 1.0, iso = 1.0;
  double s = 0.0, h = 1.0;   // sin and cos of how far the surface is tilted
  double ba = 0.0, bd = 0.0; // the belly, out of the surface and down
  double span = 4.0;
};

// Everything is written in the frame the slices are cut in: `out` square to
// gravity and away from the surface, `side` across, and down. In it the
// surface normal is (s, 0, h) and downhill in the surface is (-h, 0, s).
HangField HangFieldAt(double hang, double load, const Settings& s) {
  const double flatten = s.shapeFlatten, drip = s.shapeDrip;
  HangField f;
  const double h = hang < 0.0 ? 0.0 : (hang > 1.0 ? 1.0 : hang);
  const double L = load < 0.0 ? 0.0 : (load > 1.0 ? 1.0 : load);
  f.h = h;
  f.s = std::sqrt(1.0 - h * h);
  f.C = s.hangPatchLight + (s.hangPatch - s.hangPatchLight) * L;
  f.Hc = kPatchThick;
  if (f.C < 1e-4) f.C = 1e-4;
  f.k = kHangBlend;
  f.iso = Exp(-f.k);
  const double sag = (s.hangBellyLight + (s.hangBelly - s.hangBellyLight) * L) *
                     (drip > 0.0 ? drip : 0.0) * Smoothstep01(h / kHangFade);
  // How much of a belly there is at all. It comes in with the sag, so at no
  // sag the drop is the patch and nothing else.
  const double show = sag < kBellyShow ? sag / kBellyShow : 1.0;
  f.Bb = (s.hangBellyWideLight +
          (s.hangBellyWide - s.hangBellyWideLight) * L) * show;
  f.belly = f.Bb > 1e-3;
  if (!f.belly) f.Bb = 1e-3;
  f.bn = f.Bb * (1.0 - flatten * (1.0 - h));
  // Plumb by that much, except that the object is in the way: on a steep
  // overhang the belly bulges out instead of sinking in.
  const double aN = std::max(sag * h, f.bn);
  const double aT = sag * f.s;
  f.ba = f.s * aN - h * aT;
  f.bd = h * aN + f.s * aT;
  const double biggest = f.C > f.Bb ? f.C : f.Bb;
  f.span = biggest * 1.8 + std::fabs(f.ba) + std::fabs(f.bd) + 0.6;
  return f;
}

double HangValue(const HangField& f, double a, double b, double d) {
  const double pn = a * f.s + d * f.h;
  double pr = a * a + b * b + d * d - pn * pn;
  if (pr < 0.0) pr = 0.0;
  const double uc = pr / (f.C * f.C) + pn * pn / (f.Hc * f.Hc);
  if (!f.belly) return Exp(-f.k * uc);
  const double qa = a - f.ba, qd = d - f.bd;
  const double qn = qa * f.s + qd * f.h;
  double qr = qa * qa + b * b + qd * qd - qn * qn;
  if (qr < 0.0) qr = 0.0;
  const double ub = qr / (f.Bb * f.Bb) + qn * qn / (f.bn * f.bn);
  return Exp(-f.k * uc) + Exp(-f.k * ub);
}

bool HangIn(const HangField& f, double a, double b, double d) {
  return HangValue(f, a, b, d) >= f.iso;
}

double HangHalf(const HangField& f, double a, double d) {
  if (!HangIn(f, a, 0.0, d)) return 0.0;
  double lo = 0.0, hi = f.span;
  if (HangIn(f, a, hi, d)) return hi;
  for (int i = 0; i < 16; ++i) {
    const double m = 0.5 * (lo + hi);
    if (HangIn(f, a, m, d)) lo = m; else hi = m;
  }
  return 0.5 * (lo + hi);
}

double HangEdge(const HangField& f, double into, double outside, double d) {
  for (int i = 0; i < 16; ++i) {
    const double m = 0.5 * (into + outside);
    if (HangIn(f, m, 0.0, d)) into = m; else outside = m;
  }
  return 0.5 * (into + outside);
}

bool HangOccupied(const HangField& f, double d) {
  const int n = 32;
  const double step = 2.0 * f.span / n;
  for (int i = 0; i <= n; ++i) {
    if (HangIn(f, -f.span + step * i, 0.0, d)) return true;
  }
  return false;
}

// One slice, as a cross-section: how wide across, how far out of the surface
// it reaches, and where the middle of that sits.
bool HangSlice(const HangField& f, double d, double* wide, double* high,
               double* lift) {
  const int n = 32;
  const double step = 2.0 * f.span / n;
  double a0 = 0.0, a1 = 0.0;
  bool any = false;
  for (int i = 0; i <= n; ++i) {
    const double a = -f.span + step * i;
    if (HangIn(f, a, 0.0, d)) {
      if (!any) { a0 = a; any = true; }
      a1 = a;
    }
  }
  if (!any) return false;
  const double e0 = HangEdge(f, a0, a0 - step, d);
  const double e1 = HangEdge(f, a1, a1 + step, d);
  double best = 0.0;
  for (int i = 0; i <= n; ++i) {
    const double w = HangHalf(f, e0 + (e1 - e0) * i / n, d);
    if (w > best) best = w;
  }
  *wide = best;
  *lift = 0.5 * (e0 + e1);
  *high = 0.5 * (e1 - e0);
  return true;
}

struct HangRing {
  double depth = 0.0, wide = 0.0, high = 0.0, lift = 0.0;
};

// Every number the pendant table is built from, Sink in among them: a slider
// moving rebuilds it. The whole Settings, as MistMemo keys by, would build it
// again for every source with its own streak height; eight by hand and Sink
// in a second static was one list kept in two places (the audit of
// 2026-11-24, F98).
constexpr int kHangKeys = 9;

struct HangTable {
  double key[kHangKeys] = {-1, -1, -1, -1, -1, -1, -1, -1, -1};
  HangRing rows[kHangSteps + 1][kLoadSteps + 1][kHangRings];
};

void HangKey(const Settings& s, double out[kHangKeys]) {
  out[0] = s.shapeFlatten;       out[1] = s.shapeDrip;
  out[2] = s.hangPatch;          out[3] = s.hangPatchLight;
  out[4] = s.hangBelly;          out[5] = s.hangBellyLight;
  out[6] = s.hangBellyWide;      out[7] = s.hangBellyWideLight;
  out[8] = s.hangSink;
}

void BuildOneHangRow(HangRing* row, const HangField& f, double sink) {
  {
    // How far the water reaches above and below the contact, which is always
    // wet, bounded first so the search cannot wander off the body.
    double top = 0.0, bot = 0.0, a, b, m;
    a = 0.0; b = -(f.C * f.s + f.Hc + 0.4);
    for (int j = 0; j < 18; ++j) {
      m = 0.5 * (a + b);
      if (HangOccupied(f, m)) a = m; else b = m;
    }
    top = a;
    a = 0.0; b = f.bd + f.Bb + 0.4;
    for (int j = 0; j < 18; ++j) {
      m = 0.5 * (a + b);
      if (HangOccupied(f, m)) a = m; else b = m;
    }
    bot = a;

    // The end slices are taken a little inside the tip rather than at it, and
    // keep the width they really have there. Forced to zero instead, all of a
    // ring's points land on one spot and the fan that closes it is that many
    // slivers between two points: twenty-one degenerate triangles at each end
    // of every drop.
    const double inset = (bot - top) * 0.004;

    // The rings sit evenly down the drop, bunched at both ends so the tips
    // close round rather than pointed. This is the distribution the shape was
    // judged at, and it matters: spread by the CONTOUR instead, the same nine
    // rings resolve a waist and a belly that these cut smoothly across, and
    // the drop reads as two lumps on a stalk rather than as one body.
    for (int k = 0; k < kHangRings; ++k) {
      const double u = 0.5 - 0.5 * Cos(kPi * k / (kHangRings - 1));
      const double d = top + (bot - top) * u;
      const bool end = (k == 0 || k == kHangRings - 1);
      double w = 0.0, hg = 0.0, lf = 0.0;
      HangSlice(f, k == 0 ? d + inset : (end ? d - inset : d), &w, &hg, &lf);
      row[k].depth = d;
      // The ends sit ON the body's own tips, at no width: EmitSkin closes a
      // body with a pole one full ring-width beyond the last section, so an
      // end that keeps the width it has just inside the tip buys a cone that
      // long on top of the drop. Measured, that made a ceiling drop 3.67
      // units long against the 1.81 it should be, at the same width.
      row[k].wide = end ? 0.0 : w;
      row[k].high = end ? 0.0 : hg;
      row[k].lift = lf;
    }

    // Hung UNDER the surface rather than half sunk into it. The patch is a
    // disc lying in the surface, so half of it is above the contact and a host
    // hides that half: what is left below is a brim on a stalk, which is what
    // the user reported from the viewer while the same body exported as an
    // object looked right. The engine's own lens sits ON the surface for the
    // same reason, `lift = high`, so this only brings the two into line.
    const double lift = top + sink * (bot - top);
    for (int k = 0; k < kHangRings; ++k) row[k].depth -= lift;

    // Scaled so a drop of radius r holds the water a ball of radius r does,
    // whatever shape the hang has given it.
    double vol = 0.0;
    for (int k = 1; k < kHangRings; ++k) {
      const double dh = row[k].depth - row[k - 1].depth;
      const double a0 = kPi * row[k - 1].wide * row[k - 1].high;
      const double a1 = kPi * row[k].wide * row[k].high;
      vol += dh * (a0 + a1 + std::sqrt(a0 * a1)) / 3.0;
    }
    const double scale =
        vol > 1e-12 ? Cbrt((4.0 / 3.0) * kPi / vol) : 1.0;
    for (int k = 0; k < kHangRings; ++k) {
      row[k].depth *= scale;
      row[k].wide *= scale;
      row[k].high *= scale;
      row[k].lift *= scale;
    }
  }
}

void BuildHangTable(HangTable* t, const Settings& s) {
  const double sink = s.hangSink;
  for (int i = 0; i <= kHangSteps; ++i) {
    for (int j = 0; j <= kLoadSteps; ++j) {
      BuildOneHangRow(t->rows[i][j],
                      HangFieldAt(static_cast<double>(i) / kHangSteps,
                                  static_cast<double>(j) / kLoadSteps, s),
                      sink);
    }
  }
  HangKey(s, t->key);
}

const HangTable& HangShape(const Settings& s) {
  static thread_local HangTable t;
  double want[kHangKeys];
  HangKey(s, want);
  bool same = true;
  for (int i = 0; same && i < kHangKeys; ++i) same = t.key[i] == want[i];
  if (!same) BuildHangTable(&t, s);
  return t;
}

void AppendDripSurface(Surface* out, const Sample& blob, const Settings& s,
                       const Vec3& away, double hang) {
  // Wider across and shorter down by the wobble, the same water.
  const double w = Wobble(PlaceOf(blob), s);
  const double r = blob.radius * w;
  const double rDown = blob.radius * TallerBy(w);
  const double g = Length(s.gravity);
  const Vec3 down = g > 0.0 ? s.gravity * (1.0 / g) : away;
  const double h = hang < 0.0 ? 0.0 : (hang > 1.0 ? 1.0 : hang);

  // The frame the slices are cut in. `out` is the way out of the surface
  // square to gravity; under a flat ceiling there is no such direction and
  // the section is round anyway, so any perpendicular will do.
  Vec3 outward = AlongSurface(away, down);
  if (Length(outward) < 1e-9) {
    const Vec3 any = std::fabs(down.x) < 0.9 ? Vec3{1.0, 0.0, 0.0}
                                             : Vec3{0.0, 1.0, 0.0};
    outward = AlongSurface(any, down);
  }
  Frame frame;
  frame.along = down;
  frame.away = Normalized(outward);
  frame.across = Normalized(Cross(down, frame.away));

  // How close this drop is to letting go, which is the engine's own sum:
  // a drop falls when its weight beats what the surface holds it by, the
  // weight going with the cube of the radius and the hold with the square.
  // At 1 it is about to drip and has the full belly; far below it is mostly
  // patch. Nothing new is decided here, it is the same ratio AskLetGo uses.
  double load = 0.0;
  if (blob.radius > 0.0 && s.edgeGrip > 0.0) {
    load = MassFromRadius(blob.radius) * g * h /
           (s.edgeGrip * kPi * blob.radius * blob.radius);
    if (load > 1.0) load = 1.0;
  }

  const HangTable& tab = HangShape(s);
  const double x = h * kHangSteps;
  int i0 = static_cast<int>(x);
  if (i0 < 0) i0 = 0;
  if (i0 > kHangSteps - 1) i0 = kHangSteps - 1;
  const double fh = x - i0;
  const double y = load * kLoadSteps;
  int j0 = static_cast<int>(y);
  if (j0 < 0) j0 = 0;
  if (j0 > kLoadSteps - 1) j0 = kLoadSteps - 1;
  const double fl = y - j0;

  // How many of the table's rings this drop is worth. The two ends are always
  // among them, so the body still closes on its own tips.
  int rings = kHangRingsLeast +
              static_cast<int>(load * (kHangRings - kHangRingsLeast) + 0.5);
  if (rings < 2) rings = 2;
  if (rings > kHangRings) rings = kHangRings;

  static thread_local Scratch<std::vector<Section>> body;
  body.assign(rings, Section());
  for (int n = 0; n < rings; ++n) {
    const int k = static_cast<int>(
        static_cast<double>(n) * (kHangRings - 1) / (rings - 1) + 0.5);
    const HangRing& a = tab.rows[i0][j0][k];
    const HangRing& b = tab.rows[i0 + 1][j0][k];
    const HangRing& c = tab.rows[i0][j0 + 1][k];
    const HangRing& d = tab.rows[i0 + 1][j0 + 1][k];
    const auto mix = [&](double pa, double pb, double pc, double pd) {
      return (pa + (pb - pa) * fh) +
             ((pc + (pd - pc) * fh) - (pa + (pb - pa) * fh)) * fl;
    };
    Section& sc = body[static_cast<std::size_t>(n)];
    sc.frame = frame;
    sc.centre = blob.pos +
                down * (mix(a.depth, b.depth, c.depth, d.depth) * rDown);
    sc.wide = mix(a.wide, b.wide, c.wide, d.wide) * r;
    sc.high = mix(a.high, b.high, c.high, d.high) * r;
    sc.lift = mix(a.lift, b.lift, c.lift, d.lift) * r;
    // The streak cross-section is for a streak. A lone drop is round.
    sc.look = 0.0;
    sc.sinks = false;
  }
  int sides = 2 * SidesFor(s, blob.radius);
  if (sides < kHangSidesLeast) sides = kHangSidesLeast;
  if (sides > kMostSides) sides = kMostSides;
  // Smoothing does not get to touch this one.
  //
  // `shapeNarrow` is a floor on how fast a body may narrow along its length,
  // imposed in EmitSkin because on a RUN four separate passes write a
  // section's width and contradict one another: neighbouring beads came out
  // 8.00, 0.19, 2.43 and 0.17 mm across. A hanging drop's profile is not an
  // accident of four passes, it is the shape itself, and it narrows sharply
  // on purpose where the patch meets the belly.
  //
  // Left on, at the shipped Smoothing of 100 it widens every ring up to the
  // patch: measured, the profile 0.00 0.60 1.00 0.46 0.49 0.48 0.38 0.21 0.00
  // came out 0.00 0.99 0.99 1.00 0.99 0.98 0.97 0.96 0.95 0.95 0.00, which is
  // a tube with a point at each end. It also widened the two end rings off
  // zero, which put EmitSkin's closing pole a full ring-width beyond the tip
  // and added a cone on top of that. Reported from the viewer as a spinning
  // top, and it is why the same body looked right exported as an object and
  // wrong on the screen.
  Settings plain = s;
  plain.shapeNarrow = 0.0;
  // The slices already close to nothing at both ends, so no dome is added:
  // one cap ring is AddDome's do-nothing, and the pole lands on the tip.
  EmitSkin(out, &body, sides, 1, plain);
}

LensPose PoseOf(const Mesh& mesh, const Sample& blob, const Settings& s,
                bool whole, const Vec3* facing) {
  // A drop with no trail is a run with no length, so it goes through the same
  // cross-section and the same domes. Nothing here may be its own shape, or a
  // drop would change material the moment it stopped moving.
  // Which way the surface faces under it. On a fold that is the bisector and
  // not either face, and all three of the things below have to agree on it:
  // which way the drop is laid out, whether it hangs, and the section itself.
  LensPose pose;
  UnderOnce under;   // both questions below ask at blob.tri, pos and radius
  pose.facing = facing != nullptr
                    ? *facing
                    : SurfaceAt(mesh, blob.tri, blob.pos, Vec3{}, blob.radius,
                                blob.onEdge, blob.edge, &under);
  const bool onMesh =
      blob.tri >= 0 && blob.tri < static_cast<int>(mesh.normals.size());
  Vec3 along{0.0, 1.0, 0.0};
  if (onMesh) {
    const Vec3 up = pose.facing;
    Vec3 flat = AlongSurface(along, up);
    if (Length(flat) < 1e-9) {
      const Vec3 any = AnyAcross(up);
      flat = AlongSurface(any, up);
    }
    along = Normalized(flat);
  }
  // Hanging underneath rather than lying on top? The same quantity that
  // decides whether it lets go decides how much it is drawn out: the part of
  // gravity pulling it OFF the surface, which is nothing on a vertical wall
  // and all of it on a flat underside.
  if (s.shapeDrip > 0.0 && onMesh) {
    const double g = Length(s.gravity);
    const double hang = g > 0.0 ? Dot(s.gravity, pose.facing) / g : 0.0;
    pose.hang = hang > 1.0 ? 1.0 : hang;
  }

  // Straight to one cross-section. A droplet has no length to resample and no
  // head to swell, so running it through the spline and the taper was work
  // thrown away: eleven thousand of them a frame cost 11 ms doing it and 4
  // doing this.
  //
  // ONE section, not two. The two used to sit two microns apart, which is a
  // band of triangles across nothing, and the whole droplet was then those
  // two rings and a spike at each end. The same triangles spent on a second
  // dome ring instead buy a body that is round.
  Section& sc = pose.sc;
  sc.frame = FrameAt(mesh, along, blob.tri, blob.pos, blob.radius,
                     blob.onEdge, blob.edge, &under);
  const double wobble = whole ? Wobble(PlaceOf(blob), s)
                              : LensWobble(Wobble(PlaceOf(blob), s));
  sc.wide = blob.radius * wobble;
  sc.high = (whole ? sc.wide : blob.radius * TallerBy(wobble)) *
            (1.0 - s.shapeFlatten);
  StandsNoTaller(&sc.wide, &sc.high, s);
  NoSteeperThanHalfBall(&sc.wide, &sc.high, s);
  sc.lift = sc.high;
  // On a fold, seated on BOTH faces rather than on the bisector alone.
  //
  // A body is lifted off the surface by its own half-height, which seats it
  // exactly on flat ground. On a fold that height is measured along the
  // bisector, so a body on a square edge still has a quarter of itself
  // inside each face and the faces cut it off flat: reported by the user on
  // the eaves as a drop sliced along the edge, and it is the shape of every
  // body that stands on a fold. Tangent to both faces the lift is
  // sqrt(high^2 + (wide tan a)^2), with a the angle between the bisector and
  // either face, which is the half-height again at a = 0.
  if (blob.onEdge && blob.edge >= 0 && onMesh) {
    const double cosA =
        Dot(pose.facing, mesh.normals[static_cast<std::size_t>(blob.tri)]);
    if (cosA > 1e-3 && cosA < 1.0) {
      // Held to a turn of 63 degrees either side. Past that the two faces
      // nearly fold back on each other, which on a scan is a sliver and not
      // a ridge, and tangent to both the lift ran to a thousand widths: a
      // spike 300 mm out of the skull, found by `--glitches`.
      const double tanA =
          std::min(std::sqrt(1.0 - cosA * cosA) / cosA, kMostFoldTan);
      const double across = sc.wide * tanA;
      sc.lift = std::sqrt(sc.high * sc.high + across * across);
    }
  }
  // A lens, always: a body that hangs is drawn by AppendDripSurface.
  sc.look = s.shapeLook;
  sc.centre = blob.pos +
              sc.frame.across * (Sideways(PlaceOf(blob), s) * blob.radius);
  // Leaning downhill, which is gravity along the surface. Its length is the
  // sine of the slope, so the lean fades out to nothing on level ground
  // rather than having to choose a direction there.
  if (s.shapeLean > 0.0 && onMesh) {
    const double g = Length(s.gravity);
    if (g > 0.0) {
      const Vec3 down =
          (AlongSurface(s.gravity, pose.facing)) * (1.0 / g);
      sc.shear = down * (kMostLean * s.shapeLean);
    }
  }
  return pose;
}

// How many sides a drop in the air is cut with at least: a ring turning
// 18 degrees a face.
constexpr int kFallingSides = 20;

// A drop held on a fold whose one face faces down, drawn hanging from that
// face as the plan holds it (SeatOnFold): off the edge into that face by as
// much as its patch reaches at its widest, so what of it is sunk into the
// face stays clear of the other, and turned from the fold's bisector towards
// that face, both by how much more that face faces down. Drawn on the
// bisector it hung 45 degrees askew with its flat patch across the corner,
// and taken wholly to the one face it jumped across the edge whenever a
// turning object swapped which face that was (the user's platonic_test_004,
// 2026-09-28). `facing` is where it faces, for PoseOf; anything else is
// handed back as it is, with `*seated` false.
Sample SeatedOnFold(const Mesh& mesh, const Sample& blob, const Settings& s,
                    Vec3* facing, bool* seated) {
  if (seated != nullptr) *seated = false;
  if (!blob.onEdge || blob.edge < 0 || blob.falling || blob.tri < 0 ||
      blob.tri >= static_cast<int>(mesh.tris.size()) || !(blob.radius > 0.0)) {
    return blob;
  }
  const double g = Length(s.gravity);
  if (!(g > 0.0)) return blob;
  // As wide as its patch is drawn at its load, the ratio AppendDripSurface
  // draws it by, and as much wider again as the irregularity can make it.
  double load = s.edgeGrip > 0.0 ? MassFromRadius(blob.radius) * g /
                                       (s.edgeGrip * kPi * blob.radius * blob.radius)
                                 : 1.0;
  load = std::clamp(load, 0.0, 1.0);
  const double noise =
      s.shapeNoise > 0.0 && s.shapeNoiseScale > 0.0 ? s.shapeNoise : 0.0;
  const double reach = 1.25 * (1.0 + noise) * blob.radius *
                       (s.hangPatchLight + (s.hangPatch - s.hangPatchLight) * load);
  const FoldSeat seat =
      SeatOnFold(mesh, blob.tri, blob.edge, blob.pos, s.gravity, reach);
  if (!seat.seated) return blob;
  Sample at = blob;
  at.tri = seat.tri;
  at.pos = seat.pos;
  at.onEdge = false;
  at.edge = -1;
  if (facing != nullptr) *facing = seat.facing;
  if (seated != nullptr) *seated = true;
  return at;
}

void AppendBlobSurface(Surface* out, const Mesh& mesh, const Sample& given,
                       const Settings& s, double tallness,
                       double widthness) {
  Vec3 facing;
  bool seated = false;
  const Sample blob = SeatedOnFold(mesh, given, s, &facing, &seated);
  LensPose pose = PoseOf(mesh, blob, s, false, seated ? &facing : nullptr);
  // A drop falling free has let go of the surface, and nothing presses it
  // flat or holds it up any more, so it rounds out as it leaves: by the time
  // it is two of its own sizes from the triangle it left, it is a ball on the
  // side of that surface it was on. It used to be drawn against that
  // triangle for the whole of its fall, flattened along it or hanging from
  // it as a pendant, 121 mm below after five frames; and rounded at once it
  // switched shape the frame it let go and sank half into the wall it left.
  //
  // And nothing of the surface goes with it into the air. Its size, where
  // it stands and how it leans are the surface's irregularity asked where
  // the drop is, which is right for water lying on the surface and wrong for
  // a drop crossing that field at a metre a second: asked afresh every frame
  // it was a new size every frame, 54, 11, 23, 53, 18 mm3 for a drop of 53
  // falling off the user's wedge (platonic_test_003, drop 149, frames 78 to
  // 82). In the air it is its own water, round, where it is.
  if (blob.falling) {
    double free = 1.0;
    if (blob.tri >= 0 && blob.tri < static_cast<int>(mesh.tris.size())) {
      const std::array<int, 3>& v =
          mesh.tris[static_cast<std::size_t>(blob.tri)];
      const Vec3 near = ClosestOnTri(
          blob.pos, mesh.points[static_cast<std::size_t>(v[0])],
          mesh.points[static_cast<std::size_t>(v[1])],
          mesh.points[static_cast<std::size_t>(v[2])]);
      // Its middle starts a radius off the surface (StartFalling).
      const double away = std::max(0.0, Length(blob.pos - near) - blob.radius);
      free =
          blob.radius > 0.0 ? Smoothstep01(away / (2.0 * blob.radius)) : 1.0;
    }
    // A whole body from the moment it lets go, closed all round: an
    // ellipsoid as wide as the lens it was and as tall as that lens stands,
    // its underside reaching into the surface where the lens's did, rounding
    // into a ball about where the drop is as it leaves. A lens is drawn as
    // its top alone, the surface being its underside, and carried into the
    // air that was a flat face with a sharp rim down one side of every
    // falling drop (the user's paddle wheel, drop 562: 81 degrees between two
    // faces at its rim, and from 3.4 to 6.4 mm off its own middle at 4.9).
    const Section& sc = pose.sc;
    const double wide = sc.wide + (blob.radius - sc.wide) * free;
    const double tall = sc.high + (blob.radius - sc.high) * free;
    // Seated on the surface by its own height while it is near, so its
    // underside touches the surface and never dips into it, and about its
    // middle once clear, which starts a radius off the surface.
    // A lens the surface's irregularity drew taller than the drop's radius
    // keeps its underside on the surface until it is clear.
    const double seat = tall > blob.radius ? tall - blob.radius
                                           : (tall - blob.radius) * (1.0 - free);
    const Vec3 middle = blob.pos + sc.frame.away * seat;
    const int around = std::max(SidesFor(s, blob.radius), kFallingSides);
    const int up = std::max(4, around / 2);
    const int base = static_cast<int>(out->points.size());
    auto at = [&](double x, double y, double z) {
      return middle + sc.frame.across * (x * wide) + sc.frame.away * (y * tall) +
             sc.frame.along * (z * wide);
    };
    out->points.push_back(at(0.0, 1.0, 0.0));
    for (int j = 1; j < up; ++j) {
      const double a = kPi * j / up;
      for (int k = 0; k < around; ++k) {
        const double b = 2.0 * kPi * k / around;
        out->points.push_back(at(Sin(a) * Cos(b), Cos(a), Sin(a) * Sin(b)));
      }
    }
    out->points.push_back(at(0.0, -1.0, 0.0));
    const int bottom = static_cast<int>(out->points.size()) - 1;
    auto ring = [&](int j, int k) { return base + 1 + (j - 1) * around + (k % around); };
    // Wound to face outwards, as every body of water is.
    for (int k = 0; k < around; ++k) {
      out->tris.push_back({{base, ring(1, k), ring(1, k + 1)}});
    }
    for (int j = 1; j + 1 < up; ++j) {
      for (int k = 0; k < around; ++k) {
        out->tris.push_back({{ring(j, k), ring(j + 1, k), ring(j, k + 1)}});
        out->tris.push_back({{ring(j, k + 1), ring(j + 1, k), ring(j + 1, k + 1)}});
      }
    }
    for (int k = 0; k < around; ++k) {
      out->tris.push_back({{bottom, ring(up - 1, k + 1), ring(up - 1, k)}});
    }
    return;
  }
  if (pose.hang > kHangsAsPendant) {
    AppendDripSurface(out, blob, s, pose.facing, pose.hang);
    return;
  }
  static thread_local Scratch<std::vector<Section>> body;
  body.assign(1, pose.sc);
  if (tallness != 1.0) {
    // Lowered by what it loses, so it stays seated as it was, on a fold too.
    body[0].lift -= body[0].high * (1.0 - tallness);
    body[0].high *= tallness;
  }
  if (widthness != 1.0) {
    // As wide as the streak it lies in or left, at its height, and no
    // steeper than half a ball for it, as a run's head is held.
    body[0].wide *= widthness;
    if (StandsNoTaller(&body[0].wide, &body[0].high, s)) body[0].lift = body[0].high;
  }
  // Broader, with the sides a body that wide takes, as a run's.
  const double drawn = widthness > 1.0 ? blob.radius * widthness : blob.radius;
  EmitSkin(out, &body, SidesFor(s, drawn), CapsFor(s, drawn), s);
}

// The lens is laid out the way FrameAt lays out a section, with the surface
// facing +y and the lens running along +z, so across is along x away, which
// is -x. An instance's axes are therefore minus across, away and along, each
// the size of the lens: a pure turn and a size, never a mirror.
Surface MistLens(const Settings& s) {
  Surface out;
  std::vector<Section> body(1);
  Section& sc = body[0];
  sc.frame.along = Vec3{0.0, 0.0, 1.0};
  sc.frame.away = Vec3{0.0, 1.0, 0.0};
  sc.frame.across = Cross(sc.frame.along, sc.frame.away);
  sc.wide = 1.0;
  sc.high = 1.0 - s.shapeFlatten;
  sc.lift = sc.high;
  sc.look = s.shapeLook;
  // One lens for every droplet, drawn at each one's own size, so its
  // underside goes as deep as Embed asks of a droplet of the Mist size.
  // ponytail: a droplet smaller or bigger than that goes a share shallower or
  // deeper than the same droplet as triangles, until Embed passes its width.
  Settings unit = s;
  unit.embedDepth = s.mistRadius > 0.0 ? s.embedDepth / s.mistRadius : 0.0;
  EmitSkin(&out, &body, SidesFor(s, s.mistRadius), CapsFor(s, s.mistRadius),
           unit);
  return out;
}

Surface BuildRunSurface(const Mesh& mesh, const Filament& run,
                        const Settings& s) {
  Surface out;
  AppendRunSurface(&out, mesh, run, s);
  return out;
}

Surface BuildBlobSurface(const Mesh& mesh, const Sample& blob,
                         const Settings& s) {
  Surface out;
  AppendBlobSurface(&out, mesh, blob, s);
  return out;
}


// Closes a piece drawn as its top alone: every point of it not on its rim is
// copied where `mirrored` puts it, under the ground it lies on, and every
// triangle again, turned round, on the copies, sharing the rim. So every edge
// is between exactly two triangles and the piece is a closed body whatever
// the ground under it does. Drawn as a top alone, a pool or a streak whose
// rim stood off a bent surface opened a crack to see inside: on the user's
// paddle wheel 2.8 mm beside its blades (platonic_test_003, frame 6,
// drops 596, 572, 668 and 642), and every splash streak was such a top.
// Each channel a point or triangle carries is carried with its copy.
void CloseBelow(Surface* out, std::size_t fromPoint, std::size_t fromTri,
                const std::function<Vec3(std::size_t)>& mirrored) {
  const std::size_t points = out->points.size();
  const std::size_t tris = out->tris.size();
  if (tris <= fromTri) return;
  std::unordered_map<std::uint64_t, int> edges;
  edges.reserve(3 * (tris - fromTri));
  const auto key = [](int a, int b) {
    return (static_cast<std::uint64_t>(std::min(a, b)) << 32) |
           static_cast<std::uint32_t>(std::max(a, b));
  };
  for (std::size_t t = fromTri; t < tris; ++t) {
    for (int k = 0; k < 3; ++k) {
      ++edges[key(out->tris[t][static_cast<std::size_t>(k)],
                  out->tris[t][static_cast<std::size_t>((k + 1) % 3)])];
    }
  }
  std::vector<char> rim(points - fromPoint, 0);
  for (const auto& [e, count] : edges) {
    if (count != 1) continue;
    rim[static_cast<std::size_t>(e >> 32) - fromPoint] = 1;
    rim[static_cast<std::size_t>(e & 0xffffffffu) - fromPoint] = 1;
  }
  // Every point copied, a point of the rim where it stands and the rest
  // under the ground, and the rim stitched to its copy: sharing the rim
  // instead, an edge across the piece between two points of its rim, as at
  // the tip of a streak, was drawn a third and fourth time.
  for (std::size_t i = fromPoint; i < points; ++i) {
    out->points.push_back(rim[i - fromPoint] ? out->points[i] : mirrored(i));
  }
  // Each copy carries what its point carries.
  ForPointChannels([&](auto ch, auto, auto) {
    auto& v = out->*ch;
    if (v.size() != points) return;
    for (std::size_t i = fromPoint; i < points; ++i) v.push_back(v[i]);
  });
  const int shift = static_cast<int>(points - fromPoint);
  // The triangle each one added is like, which it carries what of.
  static thread_local Scratch<std::vector<std::size_t>> likeKept;
  std::vector<std::size_t>& likes = likeKept;
  likes.clear();
  auto add = [&](int a, int b, int c, std::size_t like) {
    out->tris.push_back({{a, b, c}});
    likes.push_back(like);
  };
  for (std::size_t t = fromTri; t < tris; ++t) {
    const std::array<int, 3> tr = out->tris[t];
    add(tr[0] + shift, tr[2] + shift, tr[1] + shift, t);
    // Each edge of the rim, in the direction this triangle runs it, closed
    // to its copy by a band running it the other way.
    for (int k = 0; k < 3; ++k) {
      const int u = tr[static_cast<std::size_t>(k)];
      const int v = tr[static_cast<std::size_t>((k + 1) % 3)];
      if (edges[key(u, v)] != 1) continue;
      add(v, u, u + shift, t);
      add(v, u + shift, v + shift, t);
    }
  }
  ForTriChannels([&](auto ch, auto, auto) {
    auto& v = out->*ch;
    if (v.size() != tris) return;
    for (std::size_t like : likes) v.push_back(v[like]);
  });
}

}  // namespace drippy
