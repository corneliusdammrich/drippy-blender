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

// What the engine's own code, its tests and its harness share, and a host
// never needs.
//
// The public headers say what a host calls: the settings, the mesh, the plan,
// the readouts and the frame surface. Everything here is how those work
// inside, and it is kept out of them so that a plugin author reading the
// public headers sees the API and nothing else, and so that an internal
// helper is never a promise to anyone outside.
#pragma once

#include "drippy_core.h"
#include "drippy_mesh.h"
#include "drippy_physics.h"
#include "drippy_shape.h"

#include <algorithm>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

namespace drippy {

// A plan is two stages that read nothing of each other: the water, and the
// splashes laid on top of it. Each has a key of its own, so a plan whose
// water key matches can hand its water on while only the splashes are
// planned again, and the other way round. `all` is PlanKey. All three are 0
// with a frame of the motion that could not be read.
struct PlanKeys {
  std::uint64_t all = 0, water = 0, splash = 0;
};
PlanKeys PlanKeysChecked(const Mesh& m, const Settings& s,
                         const MeshMotion* motion, const RainOverTime* rain,
                         int* badFrame, bool readSamples = true,
                         const SourceList* sources = nullptr,
                         std::uint64_t meshPart = 0, std::uint64_t sourcesPart = 0);

// PlanKey, and which frame of the motion it could not read, or -1. BuildPlan
// reads every frame through this once, which is what reports a bad one.
std::uint64_t PlanKeyChecked(const Mesh& m, const Settings& s,
                             const MeshMotion* motion,
                             const RainOverTime* rain, int* badFrame,
                             bool readSamples = true,
                             const SourceList* sources = nullptr,
                             std::uint64_t meshPart = 0, std::uint64_t sourcesPart = 0);

// The share of the rain at `t`, in display seconds: the curve's value at the
// frame nearest t, as RainOverTime describes. 1 without a curve.
double RainShareAt(const RainOverTime* rain, const Settings& s, double t);

// A slot's place in the queue for rain, in [0, 1): while the share of the
// rain is above it, the slot is filled again when its water goes, and while
// it is not, the slot waits. Drawn from its own seed, so no drop's dice move.
double RainRank(std::uint64_t seed, int slot);
// The same, for a mist slot.
double MistRank(std::uint64_t seed, int slot);

// Water, treated as a sphere of density 1000 kg/m^3.
double RadiusFromMass(double mass);
double MassFromRadius(double radius);
// Whether a shedding body can shed another piece of drip size `one`: it is
// bigger than one and holds at least one and a half pieces' water. Below
// that it stops shedding, and so merges again (ShedTooMuch).
bool KeepsShedding(double radius, double mass, double one);
// Two drops merging into one: the water adds, the momentum is shared by it,
// and the velocity is laid back into the plane of the survivor's face `n`,
// since the two may have stood on differently angled faces.
struct Merged {
  double mass = 0.0;
  Vec3 vel;
};
Merged MergeWater(double massA, const Vec3& velA, double massB,
                  const Vec3& velB, const Vec3& n);

// The part of gravity that lies in the triangle's plane.
Vec3 TangentForce(const Mesh& m, int tri, const Vec3& gravity, double mass);

// Whether the surface is still holding a drop in place.
//
// One contact, one adhesion, and it has to resist the pull ALONG the surface
// and the pull OUT of it at the same time, so they share a budget:
//
//   (F_t / F_t_max)^2 + (F_n / F_n_max)^2 <= 1
//
// On a vertical wall the normal pull is zero and this is simply the tangential
// pull against the hold, which is all it ever was.
bool IsHeldInPlace(double tangentForce, double normalForce, double radius,
                   double holdCoeff, double gripCoeff, double coupling);

// The radius at which holding and gravity balance on a vertical surface.
// The contact line holds the drop until gravity along the surface beats it,
// and holding grows with the radius while gravity grows with its cube, so
// this crosses over at one size: below it a drop never moves at all,
// whatever else is set.
double SlidingRadius(double holdCoeff, double gravity);

// The size at which a hanging drop lets go. Not a threshold that was chosen:
// it is where weight overtakes adhesion, and it follows from the grip alone.
double DetachRadius(double edgeGrip, double gravity);

// How far the surface under a drop points against gravity: 1 straight up, 0
// on a wall, and 0 on an underside because a clamped quantity is what every
// caller wants. A drop pinned on a fold is asked about the FOLD and not about
// either of the faces that meet there, for the same reason letting go is.
double UpnessAt(const Mesh& m, int tri, int edgeLocal, const Vec3& gravity);


// The radius of a standing drop after `dt` seconds of rain on `patch` square
// metres of ground, or on its own footprint where that is the larger.
double RainedOnPatch(double radius, double dt, double patch, const Settings& s);

struct Motion {
  Vec3 vT;            // terminal velocity
  double tau = 0.0;   // time constant
};

Motion MotionOnTri(const Vec3& force, double mass, double drag);
Vec3 VelAt(const Vec3& v0, const Motion& mo, double dt);
Vec3 PosAt(const Vec3& p0, const Vec3& v0, const Motion& mo, double dt);

// Walks the closed-form trajectory in coarse probes until it leaves the
// triangle, then bisects. Returns tMax when it never leaves.
double FindExitTime(const Mesh& m, int tri, const Vec3& p0, const Vec3& v0,
                    const Motion& mo, double tMax);

// Which edge of tri the point p has fallen outside of. Returns the most
// violated one, or -1 when p is still inside.
int ExitEdge(const Mesh& m, int tri, const Vec3& p);

// Rotates a velocity from one triangle's plane into its neighbour's, about
// the edge they share. Speed is preserved.
Vec3 TransferVelocity(const Mesh& m, int fromTri, int toTri, int edge,
                      const Vec3& vel);

// Which beads a swept run is drawing at t, indexed by bead. The one question
// this module has got wrong most often is which of the two ways a bead is
// being drawn, and there is no way to ask it from the outside: a Filament
// carries points, not bead numbers. A bead that changes its mind between
// frames changes size, so this is what a flicker measurement needs.
void WhichBeadsAreInARun(const Plan& plan, double t, std::vector<char>* out);

// Which way the surface faces under a drop, where the drop is on a FOLD: the
// bisector of the two faces meeting at edge `local` of `tri`.
Vec3 FoldNormal(const Mesh& m, int tri, int local);

// Where a body held on the fold at edge `local` of `tri` hangs, as the plan
// holds it there (AskLetGo, from the face that faces down the most): moved
// off the edge into that face by `reach` times how much more that face faces
// down than the other, and facing between the fold's bisector and that face
// by the same share. So it hangs wholly under a level overhang, sits on the
// edge where both faces face down alike, and never jumps as a turning object
// swaps which face that is. `seated` is false where neither face faces down.
// How far off a fold, in radii, the plan takes a body hanging under it to
// be (SeatOnFold's `reach`): its patch, 1.27 radii as it ships, widened by
// the shape's irregularity, 0.3 as it ships, and a margin; the skin's
// SeatedOnFold, which may read those, reaches about as far.
constexpr double kSeatReach = 2.0;

struct FoldSeat {
  bool seated = false;
  int tri = -1;
  Vec3 pos;
  Vec3 facing;
};
FoldSeat SeatOnFold(const Mesh& m, int tri, int local, const Vec3& pos,
                    const Vec3& gravity, double reach);

// The fold test's limit, from Settings::edgeAngle: how much further from
// gravity a face may point than the one before it before water will not
// follow it round.
double FoldLimit(const Settings& s);

// Does going from a face whose normal points `fromDown` along gravity to one
// that points `toDown` turn away from gravity by more than the fold limit?
// The one overhang test, used by the crossing, the corner and the fold check.
bool TurnsAway(double fromDown, double toDown, const Settings& s);

// The unit direction along edge `local` of `tri`, turned to point downhill,
// and the edge's length. Zero when the edge has no length.
Vec3 FoldDirection(const Mesh& m, int tri, int local, const Vec3& gravity,
                   double* length);

// Which way the surface faces under a drop off a fold, as far as the plan is
// concerned: the surface under the whole drop, across detail finer than it.
Vec3 SurfaceUnder(const Mesh& m, int tri, const Vec3& at, double radius);

// Gravity along the surface `under` a drop, carried in its own triangle.
Vec3 PullAlong(const Mesh& m, int tri, const Vec3& under, const Vec3& gravity,
               double mass);

// UpnessAt for a normal already in hand.
double UpnessFacing(const Vec3& n, const Vec3& gravity);

// Whether the surface under a drop still holds it on, or it lets go and
// falls: the part of its weight pulling it off the surface against the grip
// left over its contact patch. `under` is the surface under the drop off a
// fold; on a fold the fold itself is asked. `grip` scales the hold and
// `keep` is the share of it sliding can never spend, a drop's own (GripOf).
struct LetGo {
  double pull = 0.0;    // gravity along the surface normal, out of it
  double weight = 0.0;  // the drop's weight pulling it off
  double held = 0.0;    // what the grip can still hold
  bool Pulls() const { return pull > 0.0 && weight > held; }
};
LetGo AskLetGo(const Mesh& m, const Settings& s, int tri, int edgeLocal,
               const Vec3& under, bool onMesh, double radius, double mass,
               double grip = 1.0, double keep = 0.0);

// The whole slug of a head `half` wide, before a short run squeezes it.
double WholeSlug(double half, const Settings& s);

// How far back from a run's head its swell or slug reaches, which is what a
// moving drop reshapes as it goes. `lengthBy` is Shape by speed's factor,
// HeadLengthBySpeed, and goes on the slug alone, as the skin draws it: on the
// whole reach it excused a slow head for a stretch the skin never drew (the
// audit of 2026-09-24).
double HeadReach(double headHalfWidth, const Settings& s,
                 double lengthBy = 1.0);

// The surface character at a place on the planned mesh, roughly -1 to 1:
// how hard it holds, which way it nudges, and with Settings::surfaceFilm how
// much water a passing drop leaves there.
double Character(const Settings& s, const Vec3& pos);

// How fast the drop at the head of `run` has come, in metres per displayed
// second: the length of run behind it laid in the last half second.
// Read from the ages the run already carries, so it needs nothing from the
// plan, and it eases down to nothing while a drop that has stopped sits at
// the end of its trail. 0 for a trail with no drop at its head.
// In metres a simulated second: `timeScale` turns the run's displayed ages
// into simulated time (the audit of 2026-11-24, F20).
double HeadSpeed(const Filament& run, double timeScale = 1.0);
// How much Softening takes hold of a body of points points: none under 64,
// in full from 128, linearly between (SoftenSurface; the audit of
// 2026-11-24, F22).
double SoftenShare(int points);

// The names in the stage lists of drippy_settings.cpp (only the splashes read,
// the splashes read too, the plan reads at times) that are no setting of the
// table, comma separated; empty when every one is (the audit of 2026-11-24,
// F30).
std::string StageListsNameSettings();

// How many mist droplets this thread has drawn rather than copied from what
// it drew before, since it started: how well the drawn-mist memo keeps.
std::size_t MistDrawnAfresh();

// The curvature a drop actually feels, spread out to reach `reach` metres
// from a fold instead of one triangle.
//
// A polygonal surface carries ALL of its curvature on its creases, so the raw
// per-point field is a spike one triangle wide: the same shape at two
// tessellations would then behave differently, which is not a property any
// surface has. Spreading it makes the reach a length. It is a length the
// caller owns rather than the mesh, because it is the capillary length of the
// water and travels with Scale.
std::vector<double> SpreadCurvature(const Mesh& m, double reach);

// How water stands on the mesh, worked out once per plan: every point's
// height against gravity, how much ground facing up it carries, and whether
// it is on an open border, where water runs off.
struct Ground {
  std::vector<double> height;
  std::vector<double> area;    // a third of each face round it, times its upness
  // `area` times the height that third really stands at, its face's middle:
  // what the ground under a point holds, told apart from what counting it
  // level at the point's own height says it holds.
  std::vector<double> lift;
  std::vector<char> border;
  // Where rain landing at each point runs to: the low point its steepest way
  // down ends at. And how much ground facing up drains to each low point,
  // counted as `area` is, which is zero at a point nothing drains to.
  std::vector<int> sink;
  std::vector<double> catchment;
  // The first step of that way down from each point, -1 at a low point or
  // off ground facing up.
  std::vector<int> next;
  // Level ground that drains at its edge: `drains` for every point of a top
  // dead level with a point from which the ground falls away and off the
  // object, and `toEdge` the next point on the shortest way along it to
  // there, -1 at that point itself. A flat floor inside a rim reaches no
  // such point and is a hollow's.
  std::vector<char> drains;
  std::vector<int> toEdge;
};

Ground BuildGround(const Mesh& m, const Vec3& gravity);

// Where the ground under a resting body cannot hold it.
// Ground counts as one level top where its points stand at the same height
// to a tenth of a micrometre.
// ponytail: a top level only to the eye, a scan, drains by its slope instead.
constexpr double kLevelTop = 1e-7;

struct Spill {
  bool spills = false;
  int past = -1;       // the first point the water falls away to beyond its lip
  double grade = 0.0;  // how steeply, as a share of gravity: 1 off a border
};

// Floods the ground under a body of water, lowest first, from the lowest
// point within `reach` of `at` on triangle `tri`, with `volume` of water that
// stands `stand` high. It fits when the water covers the flooded ground and
// none is left; it spills when the flood climbs over a lip and the ground
// beyond falls away by more than the water stands high, or reaches an open
// border.
//
// Lowest first and then nearest first, so on ground that is dead level the
// flood is a disc and not a row of the mesh's own numbering.
Spill SpillFrom(const Mesh& m, const Ground& g, int tri, const Vec3& at,
                double reach, double volume, double stand);

// SpeedShare, where a speed sits between Slow below and Fast above, is in
// drippy_physics.h, which the plan and the skin both read.

// How much longer or shorter than Settings::shapeHeadLength the head of
// `run` is drawn for its speed: 1 with Shape by speed off. What anything
// that has to know where a head ends hands HeadReach. The second form takes
// a head's speed already read, and whether the run has its drop.
double HeadLengthBySpeed(const Filament& run, const Settings& s);
double HeadLengthBySpeed(double speed, bool atDrop, const Settings& s);

// Free fall against the air, as the readout replays it.
Motion FallThroughAir(const Settings& s);

// Is the drop in this slot still the one that was there at `since`?
bool SameDropSince(const Plan& plan, int drop, double since, double t);

// Takes what water a bead still holds at `when`, on the plan's clock, into
// drop `drop`, and ends the bead over `window` from there. Returns false, and
// takes nothing, when another drop has taken it already; water goes once.
//
// A bead that was drying held less than it was laid with, and it goes from
// what it held rather than from the drying window it had: left with that
// window, a bead taken 0.12 s from now read as having shrunk over the 5.4 s
// before, from before its trail was let go, and for 9063 of 40354 beads taken
// on the standard wall, from before it was laid.
bool TakeBead(Bead* b, int drop, double when, double window,
              double beadAbsorb, double* mass);

// How far a trail's water reaches to stay joined: to the drop at its head,
// and to the bead before it. Three bead spacings of the width that laid it.
double JoinReach(const Plan& plan, const Bead& b);

// How much of itself a bead is at t, from 1 whole down to 0 gone: whole
// until it dries or is taken, down its drying window, and from wherever it
// was when a drop took it down to nothing by its end. Everything that asks
// how big a bead is asks this, so a bead never changes size in one frame.
double BeadShare(const Plan& plan, const Bead& b, double t);
// The same with the plan's short window given, for use while planning.
double BeadShareWith(const Bead& b, double t, double beadAbsorb);

// How big a bead is drawn at t.
double BeadSizeAt(const Plan& plan, const Bead& b, double t);

// How wide the water that laid a bead was, which is how wide the skin draws
// the thread through it while it holds: its track, or where it has none, its
// own size. The skin, the reach a trail joins by and the wet map all ask
// this, so none of them restates it.
inline double TrackWidth(const Bead& b) { return b.track > 0.0 ? b.track : b.radius; }

// The widest the readout draws a stretch of a drop: the larger of its two
// ends, since every ramp EvaluateOne runs goes between them, and a landing
// only ever draws it smaller. What the wet map wets a stretch as.
inline double WidestDrawn(const Segment& g) { return std::max(g.radius, g.radius1); }

// How many segments go round a cross-section of something this size.
//
// A bead is a speck a couple of pixels across and a drop is the thing being
// looked at, and giving them the same ring costs almost everything: at 250
// drops the loose beads were 3353 of 3455 surfaces and nine tenths of the
// triangles. Scaled by size they cost a fifth of that and look no different.
int SidesFor(const Settings& s, double radius);

// The same, for the rings that close each end.
int CapsFor(const Settings& s, double radius);

// And what a swept RUN gets, which is never less than a mean sized body.
//
// The size reduction above is right for a loose droplet: it is a compact body
// closed by its own domes, and one facet on it is one short edge with nothing
// to compare it against. A run shows the SAME ring down its whole length, so
// one facet is a straight line the length of the streak, which is what reads
// as low poly. Measured at the default quality, a streak 1.8 mm across came
// out a six sided prism closed by a two ring dome.
//
// It is here rather than inside AppendRunSurface because a reader of the
// skin has to be able to work out where one ring ends and the next begins,
// and two tests were doing that by calling SidesFor themselves. A rule that
// lives in two places is a rule that drifts.
int SidesForRun(const Settings& s, double biggest);
int CapsForRun(const Settings& s, double biggest);

// How wide the streak of the drop in slot `drop` and the drop itself are
// drawn, as a share: Streak width varied by Width varies, or the width of
// the flow source the slot is one of where `streaks` gives it its own. `s` is
// what the skin draws with (SkinSettings). The skin and the wet map both
// ask it, so the map is as wide as the water drawn.
double DrawnWidthOf(const Plan& plan, const Settings& s,
                    const std::vector<SourceStreak>* streaks, int drop);

// Sweeps one run and closes both ends, appending to whatever is already
// there. `mesh` is the surface the water is on, used only to look up which
// way the wall faces under each point.
//
// Appending rather than returning, because a frame is one buffer and hundreds
// of these: building each into its own Surface and copying it in cost more
// than building it did.
// `tallness` and `widthness`, where not negative, are how tall the run
// stands and how wide it and its drop are drawn as a share, in place of what
// Streak height and Streak width make of its drop (a flow source's own).
void AppendRunSurface(Surface* out, const Mesh& mesh, const Filament& run,
                      const Settings& s, double tallness = -1.0,
                      double widthness = -1.0);

// The same for a single drop or bead. It shares every rule with the run above
// and cannot be its own shape, or a drop would change material the moment it
// stopped moving. `tallness` draws a lens lying on the surface that much
// flatter or fuller: a bead left by a streak, as flat as that streak; and
// `widthness` that much narrower or broader: a drop, or a bead, as wide as
// its streak. A hanging or falling drop keeps its shape.
void AppendBlobSurface(Surface* out, const Mesh& mesh, const Sample& blob,
                       const Settings& s, double tallness = 1.0,
                       double widthness = 1.0);

// The first `count` of `parts` onto the end of `out`, in order, each part's
// triangles moved on to where its points land and its `channels` with it,
// the copying spread over `threads`. What a call that drew its pieces on
// several threads uses to put them back together as one thread would have.
void JoinSurfaces(Surface* out, const std::vector<Surface>& parts,
                  std::size_t count, const FrameChannels& channels,
                  const ForParts& threads);

// The same two on their own, for a caller that wants just the one.
Surface BuildRunSurface(const Mesh& mesh, const Filament& run,
                        const Settings& s);

// The same skin around a single drop or bead: a flattened lens sitting on the
// wall. This is the one-point case of the above and shares its cross-section,
// so a resting drop and the head of a running one cannot look like different
// materials.
Surface BuildBlobSurface(const Mesh& mesh, const Sample& blob,
                         const Settings& s);

// Splashes: the model of one, ported from viewer/prototype_splash.html, which
// is what the user judged. See drippy_splash.h.

// How fast rain of diameter `d` metres falls, in m/s: Gunn and Kinzer's
// terminal velocities, recalled and to be checked against the source.
double RaindropSpeed(double d);
// How long the crown of a raindrop of `d` metres stands, physically, before
// any Crown duration stretches it.
double CrownLife(double d);

// One impact's crown in its own frame: y out of the surface, x the direction
// the raindrop was going along it, which is downhill. Metres and physical
// seconds throughout.
struct Crown {
  double d = 0.0;        // the raindrop's diameter
  double vn = 0.0;       // how fast it hit, into the surface and along it
  double vt = 0.0;
  double we = 0.0;       // Weber number into the surface
  double life = 0.0;     // how long it stands, physically
  double hmax = 0.0;     // how tall its tallest side stands
  double splash = 0.0;   // how far the downhill side splashes, 0 to 1
  double back = 0.0;     // and the uphill side
  double tanFlare = 0.0; // how far its wall leans out
  double wob = 0.0;      // the phase of its unevenness round the rim
  double keep = 1.0;     // how much of it the surface has room for
  // How many times its physical life it lives (Settings::splashDuration).
  // Everything here is in the crown's own time, which runs this many times
  // slower than the world's; the world's time is divided by it on the way in.
  double stretch = 1.0;
  int spikes = 0;
  struct Spike {
    double th = 0.0;     // where round the rim, 0 downhill
    double len = 0.0;    // how long, as a share of the longest
    double wide = 0.0;   // how wide at its foot
    double splash = 0.0; // how far its side splashes
  };
  std::vector<Spike> spike;

  // The natural crown (Settings::splashNatural): its rim uneven and beaded,
  // one side weak, its wall rippled, and round fingers leaning out in place
  // of the spikes, each born on its own. Everything below is drawn only then.
  bool natural = false;
  double rRef = 0.0;     // the rim's radius half way up, half way through
  struct Harmonic {
    int n = 0;
    double a = 0.0, p = 0.0;
  };
  std::vector<Harmonic> harm;  // the rim's height round it
  int beads = 0;               // how many beads the rim breaks into
  double beadP = 0.0, beadP2 = 0.0;
  double weakTh = 0.0, weakW = 0.0, weakDepth = 0.0;  // the side that stays low
  double footP2 = 0.0, footP3 = 0.0;  // the foot, not quite round
  double rippleP = 0.0;
  struct Finger {
    double strength = 0.0;  // 0 to 1, most near 0: most short, few long
    double th = 0.0;        // where round the rim
    double len = 0.0;       // how long, as the spikes' len
    double a = 0.0;         // the shaft's radius
    double F = 0.0;         // the foot's radius, where it flares into the rim
    double lam = 0.0;       // how high the foot flares
    double out = 0.0;       // how far it leans out
    double curl = 0.0;      // how far it curls out the longer it gets
    double u0 = 0.0, rise = 0.0, u1 = 0.0;  // when it grows and goes, of life
    double splash = 0.0;
  };
  std::vector<Finger> finger;
};

// The crown a raindrop of `d` makes, hitting at `vn` into the surface and
// `vt` along it. Draws its spikes from `rng`, and after them, for a natural
// crown, everything that makes it one.
Crown MakeCrown(double d, double vn, double vt, Rng& rng, bool natural = false);
// How tall it stands at `t` after the impact, before any side is lowered.
double CrownHeight(const Crown& c, double t);
// How tall the side `th` round the rim stands, as a share of the tallest.
double CrownSide(const Crown& c, double th);
// Its radius at the foot, and how far downhill it has slid, at `t`.
double CrownBase(const Crown& c, double t);
double CrownDrift(const Crown& c, double t);
// How far out from the impact it reaches over its life, foot, drift, flare
// and its longest spike, in metres.
double CrownReach(const Crown& c);
// How fast it goes on average, in metres per physical second: how far from
// the impact any of it gets, out along the ground and up its wall and
// spikes, over its life. No point of it is handed out faster (velocity);
// its shape is the speed of a moment, 5 to 12 m/s as it is born and falls
// in, which any renderer drew as a fan many times longer than it moves.
double CrownPace(const Crown& c);
// How far spike `k` stands out above the rim at `t`.
double SpikeLength(const Crown& c, int k, double t);
// How high the rim stands at `th` round it at `t`, before the spikes: the
// crown's height, its unevenness and how far that side splashes.
double CrownRim(const Crown& c, double th, double t);
// How far the rim stands out above its own height at `th`: the spikes there.
double CrownEdge(const Crown& c, double th, double t);
// The point of the crown's wall at `th` round it and `h` up it, where the rim
// there stands `H` high, at `t`.
Vec3 CrownPoint(const Crown& c, double th, double h, double H, double t);
// The tip of spike `k` at `t`.
Vec3 SpikeTip(const Crown& c, int k, double t);

// The crown an impact the plan recorded makes, the same every time it is
// asked, with how much room the surface had for it.
Crown CrownOf(const SplashImpact& i, bool natural = false,
              double stretch = 1.0);
// A point of a crown's own frame in the plan's space.
Vec3 FromCrown(const SplashImpact& i, const Vec3& local);

// Where a splash droplet is `dt` simulated seconds after it left.
Vec3 SplashDropAt(const SplashDrop& d, const Vec3& gravity, double dt);
// How long the air takes to slow a splash droplet, in simulated seconds: the
// time constant of its closed-form flight, for a droplet of `radius` leaving
// at `speed` under gravity of strength `pull`.
double SplashAirTime(double radius, double speed, double pull);
Vec3 SplashDropVel(const SplashDrop& d, const Vec3& gravity, double dt);

// How a triangle got from one sample of a moving mesh to the next, read as
// a turn about an axis and a slide along it, which is how a rigid body moves
// from one pose to another, with whatever the triangle changed shape by
// besides taken in a straight line. A wheel turning 52 degrees between two
// frames is followed round its arc exactly, where a line through its corners
// cut the chord and a curve through four samples came within 3 degrees.
struct TriangleScrew {
  bool turns = false;
  Vec3 axis;         // unit, where it turns
  double angle = 0;  // radians from the one sample to the next
  Vec3 from[3];      // the corners at the first sample
  Vec3 centre0;      // their middle there
  Vec3 swing;        // from the axis to that middle, square to the axis
  Vec3 slide;        // how far it moves along the axis
  Vec3 bend[3];      // what each corner does besides, over the whole step
};
TriangleScrew ScrewOf(const Vec3 from[3], const Vec3 to[3]);
// Corner `k` at `f` from 0 to 1 between the two samples, and how fast it
// goes, per sample.
Vec3 ScrewCorner(const TriangleScrew& s, int k, double f, Vec3* perSample);
// How fast the triangle turns, per sample: its axis times its angle.
Vec3 ScrewSpin(const TriangleScrew& s);
// How a point at `a`, `b` and `c` at three samples in a row is accelerating
// at `b`, per sample squared: off the circle through the three, the pull in
// towards its middle that going round it takes and the change of speed
// along it, each step read as under half a turn; along a straight line, the
// second difference. Exact for a point turning at a steady rate.
Vec3 CirclePull(const Vec3& a, const Vec3& b, const Vec3& c);

// How many places round an impact its crown's foot is glued to: this many
// directions, at this many distances out to the reach `PlaceFeet` is given.
// Sixteen directions miss about 0.02 mm of the curve of the test tire's tread
// under a 4.5 mm drop's crown, eight would miss 0.06
// (docs/research/research-splash-moving.md).
constexpr int kSplashFootAround = 16;
constexpr int kSplashFootRings = 3;

// How high the skin stands over a crown's plane at the square `rho2` of a
// distance out along one direction, from the places its foot is glued to
// that way: `out2` the square of each place's distance out, ring by ring,
// never falling, and `h` its height. A straight line in the square of the
// distance from nothing at the impact through each place, and on past the
// last along the last piece. A piece the walk could not lengthen, having
// gone over an edge and down, has no slope: over it the height steps, and
// past it the last piece with a length goes on.
double FootHeightAt(const double out2[kSplashFootRings], const double h[kSplashFootRings], double rho2);

// How far a surface may be from a falling drop, or a splash droplet, that
// it is found to meet, beyond the drop's own size and half the piece of
// fall, which is a straight line where the fall is not. 2 mm at the engine's
// own drop sizes and in proportion to them otherwise, so it moves with
// Global Scale: it was a fixed 2 mm at every scale (the audit of
// 2026-09-24). A splash droplet goes by the biggest raindrop, since the
// splash stage's settings keep no drop size of the water's.
inline double LandsNear(const Settings& s) {
  static const Settings defaults;
  return 0.002 * (s.radiusMean / defaults.radiusMean);
}
inline double SplashLandsNear(const Settings& s) {
  static const Settings defaults;
  return 0.002 * (s.splashBiggest / defaults.splashBiggest);
}

// The outer foot of the crown of `im` at display time `t`, every point of it
// as a frame draws it: on the pose `posing` hands, glued to the skin. For the
// tests that ask whether it stands on the surface.
std::vector<Vec3> SplashCrownFoot(const Mesh& mesh, const Plan& plan,
                                  const SplashImpact& im, double t,
                                  const Settings& given, const Posing& posing);

// How long a splash droplet is followed looking for somewhere to land, in
// simulated seconds; one that has found nothing by then fades in the air.
constexpr double kSplashFlight = 1.0;

class PoseSource;
class RainExposure;

// How far the skin's pull and turning have moved the point `local` of a
// crown, in its own frame, `since` seconds of the crown's own life after the
// impact (Crown duration draws that life slower, not further), in
// the plan's space: nothing at the foot, which the film holds, and all of it
// at the rim, going with how much of the crown still stands there.
Vec3 CrownBend(const SplashImpact& im, const Crown& c, const Vec3& local,
               double since);

// Records every raindrop landing over the plan's range, and every droplet it
// throws, into `plan`: see Settings::splashAmount. `exposure` is how much of
// the rain reaches a point at a moment, 0 to 1, as the mist is asked it.
// `pose`, on a moving mesh, aims each crown by the pose it lands on, with
// the rain coming at it less the skin's own speed, and launches each droplet
// into the world; null on a mesh standing still. Droplets launched into the
// world are left unlanded, for the caller to land on the pose of the moment
// (`Plan::splashSpan` then counts only the rest).
// `shared` is a tree over `m` as it is to land the droplets on, or null to
// build one: on a skull building it is 130 ms, so a caller that has one
// hands it over. Reads nothing of the water and writes nothing into it.
// A raindrop the water landed: a slot's new drop arriving whole, so not water
// out of a full hollow, which swells in from nothing, and not a slot left
// empty while it does not rain. In the order they land, ties by drop.
struct SplashLanding {
  double at = 0.0;       // display seconds, the segment's t0
  int tri = -1;
  Vec3 place;            // the segment's p0, in the planned space
  double diameter = 0.0; // the raindrop that is its water, 2 * radius
  int drop = -1;
  int seg = -1;
  // A falling drop of the water landing rather than a raindrop, and how fast
  // it came, in the space it fell in (Settings::splashLanding).
  bool fall = false;
  Vec3 fell;
};
std::vector<SplashLanding> RainLandings(const Plan& plan);
// Every falling drop of the water that came down on the surface again: the
// stretch it lands with, and the speed at the end of its fall.
std::vector<SplashLanding> FallLandings(const Plan& plan);

// How much of a freshly landed drop's water is drawn at display time `t`,
// `seg` being any stretch of that drop: 0 at its splash's strike, 1 once the
// crown has gone and wherever the landing threw no crown.
double LandingShare(const Plan& plan, int seg, double t);

// Where one drop is at time t, as EvaluateFrame has it, asking no other drop.
Sample EvaluateOne(const Plan& plan, int drop, double t);
// Makes `Plan::splashLandings` from `Plan::splashes`: after planning and after
// reading a plan, which does not carry it.
void IndexSplashLandings(Plan* plan);

void PlanSplashes(
    const Mesh& m, const Settings& s, const RainOverTime* rain,
    const std::function<double(const SurfacePoint&, double)>& exposure,
    PoseSource* pose, const TriangleTree* shared, Plan* plan);

// What one part of the splash planning asks: how much of the rain reaches a
// place at a moment, and on a moving mesh the pose. Both may keep state
// between questions, a tree fitted to the pose last asked and the samples
// last read, so a part keeps one to itself while it runs; no answer depends
// on that state, only how fast it comes.
//
// Typed since the audit of 2026-09-24: the pose was reached through three
// callbacks and kept alive by an untyped pointer.
struct SplashAsk {
  std::function<double(const SurfacePoint&, double)> exposure;
  // Where a moving mesh stands: the crown aimed by the pose it lands on,
  // with the rain coming at it less the skin's own speed. Null on a mesh
  // standing still.
  PoseSource* pose = nullptr;
  // The object moves at all: droplets fly in the world with the skin's
  // speed, and the skin bends the crown.
  bool everMoves = false;
  // What the part asks, owned by it while it runs.
  std::unique_ptr<PoseSource> ownPose;
  std::unique_ptr<RainExposure> ownSky;
};

// Asked on the calling thread between pieces of a stage of the plan with the
// share of that stage done, 0 to 1; false stops it. Empty asks nothing.
using StageProgress = std::function<bool(double)>;

// The share of the free raindrops kept in each tenth of a second of the
// display clock (PlanSplashes' buckets), from bucket `first` on; a bucket
// before it, the rain before the shot whose beads lie in its first frames,
// takes the first one's, and one after the list 1. One share for the whole plan, from its
// busiest moment, made the splashes of a frame depend on how far the plan
// reached, so the viewport's preview showed other crowns than the bake (the
// audit of 2026-10-07, H4). Each bucket's share comes from what stands in
// that bucket, which only what landed before its end decides: a plan to N
// draws the splashes of a longer plan up to N.
struct SplashShares {
  long long first = 0;
  std::vector<double> share;
  double At(long long bucket) const {
    if (share.empty()) return 1.0;
    const long long k = bucket < first ? 0 : bucket - first;
    return k < static_cast<long long>(share.size()) ? share[static_cast<std::size_t>(k)] : 1.0;
  }
};

// PlanSplashes with the planning spread over `threads`: each tenth of a
// second of rain is its own, from dice of its own, so each is planned on
// its own with a SplashAsk from `ask` and they are joined in order. The same
// splashes to the bit on any number of threads. False when `progress`
// stopped it, and then the splashes are left empty.
// `landings` are the raindrops the water landed (RainLandings), each struck
// as a splash where rain reaches it, in place of a free one (2026-09-25).
bool PlanSplashes(const Mesh& m, const Settings& s, const RainOverTime* rain,
                  const std::function<std::unique_ptr<SplashAsk>()>& ask,
                  const TriangleTree* shared, Plan* plan,
                  const std::vector<SplashLanding>& landings,
                  const ForParts& threads,
                  const StageProgress& progress = StageProgress(),
                  const SplashShares& shares = SplashShares());

// The shares of the free raindrops `plan`'s splashes may keep, from `was`,
// the shares they were planned with: each tenth of a second where crowns
// and streaks stand more than 2 million triangles by more than a tenth
// thinned by as much as they do there, every other as it was (the user,
// 2026-10-05; per tenth of a second since the audit of 2026-10-07, H4).
// `changed` says whether any was. Counted as they were drawn at Density as
// the engine has it, before they were drawn at half of it (SplashQuality),
// and with droplets as instances, so a drawing setting moves no plan; read
// thirty times a display second.
SplashShares NextSplashShares(const Plan& plan, const Settings& s, const SplashShares& was, bool* changed);

// The ceilings both take: raindrops a display second on one object, and
// triangles of splashes standing at once.
constexpr double kSplashMostPerSecond = 2000.0;
constexpr double kSplashMostTriangles = 2e6;

// How many triangles `plan`'s splashes stand at each step of a thirtieth of
// a display second from `plan.t0`, and at their busiest, counted as
// NextSplashShares counts them (Big Surface measures a splash by it).
std::vector<double> SplashStandingProfile(const Plan& plan, const Settings& s);
double SplashStanding(const Plan& plan, const Settings& s);

// The two splash passes on an object that moves, in drippy_splash.cpp: every
// droplet that flies in the world landed on the pose of the moment it comes
// down, and every bead a splash left thrown off again by the rule lying
// water obeys. `another` makes a pose of its own for a part of the work on
// another thread. False when `progress` stopped them.
class PoseSource;
bool LandSplashDrops(const Mesh& m, const Settings& s, PoseSource* pose,
                     const std::function<std::unique_ptr<PoseSource>()>& another,
                     const ForParts& threads, Plan* plan,
                     const StageProgress& progress);
bool ThrowSplashBeads(const Mesh& m, const Settings& s, PoseSource* pose,
                      const std::function<std::unique_ptr<PoseSource>()>& another,
                      const ForParts& threads, Plan* plan,
                      const StageProgress& progress);
// After every droplet has landed: where each smears to (Settings::
// splashStreaks), from how flat and which way it landed, and when running
// water took each bead or streak up (Settings::splashTaken), from the trail
// beads the water laid over it after it landed. Reads the water, never
// changes it.
void SmearAndTakeSplashBeads(const Mesh& m, const Settings& s, PoseSource* pose,
                             Plan* plan);
// What each crown's foot sweeps away as it spreads: the water's mist and
// loose beads into Plan::splashClears, earlier splash droplets into their
// own `swept` (Settings::splashClears).
void SweepUnderCrowns(const Settings& s, Plan* plan);

// The splash stage of BuildPlan, on a plan whose water is finished, in
// drippy_splash.cpp: the raindrops the water landed struck as splashes, the
// splashes planned again with fewer free raindrops where they would stand
// too many triangles (NextSplashShares), on an object that moves their
// droplets landed and their beads thrown off on its pose, and where each
// smears to. `ss` are the splash settings (SplashSettings), `pose` the
// plan's pose or null, `posed` another of it for a part of the work on
// another thread, and `splashPart` the bar's share of pass `part` of
// `parts`. False when the bar stopped it.
bool PlanSplashStage(const Mesh& m, const Settings& ss, const RainOverTime* rain,
                     PoseSource* pose,
                     const std::function<std::unique_ptr<PoseSource>()>& posed,
                     const ForParts& threads,
                     const std::function<StageProgress(int part, int parts)>& splashPart,
                     Plan* plan);

// Working objects a part of the work borrows while it runs and gives back,
// so a part on any thread has one to itself and they stay warm from one part
// to the next: a pose keeps the samples it has read, a tree the pose it was
// fitted to. One is made when none is free, so there are never more than
// parts run at once.
template <class T>
class Borrowed {
 public:
  explicit Borrowed(std::function<std::unique_ptr<T>()> make)
      : make_(std::move(make)) {}
  template <class Use>
  void With(Use use) {
    std::unique_ptr<T> one;
    {
      std::lock_guard<std::mutex> hold(m_);
      if (!free_.empty()) {
        one = std::move(free_.back());
        free_.pop_back();
      }
    }
    if (!one) one = make_();
    use(*one);
    std::lock_guard<std::mutex> hold(m_);
    free_.push_back(std::move(one));
  }

 private:
  std::function<std::unique_ptr<T>()> make_;
  std::mutex m_;
  std::vector<std::unique_ptr<T>> free_;
};

// Loose water lying on a moving skin, a trail bead, a mist droplet or a
// splash bead, and the one rule by which it leaves the skin
// (Settings::throwOff): at the first sample the water weighs more than the
// surface holds it by, asked with the force it feels there, AND the same
// pose standing still would not have thrown it. The second half is what
// makes it free and safe: on an object that does not accelerate the two are
// the same question, so the answer is never yes. ThrowOffLooseWater and
// ThrowSplashBeads both ask it here; each had its own copy of the rule, down
// to the same notes (the audit of 2026-11-24, F33).
//
// Every piece of water is its own question at a sample, so they are asked
// in parts, each part borrowing an Asker: a pose of its own and its own notes
// of what a triangle's water feels, asked once a sample at the triangle's
// middle, and the force it would feel standing still only when the first
// says it goes. The same whoever asks, so the notes are only speed.
class SkinThrows {
 public:
  class Asker {
   public:
    Asker(const Mesh& m, const Settings& s, std::unique_ptr<PoseSource> pose);
    ~Asker();
    Asker(const Asker&) = delete;
    Asker& operator=(const Asker&) = delete;
    // Whether water `radius` across lying on triangle `tri` at `at` leaves
    // the skin at `sample`. If it does, where it flies from and at what
    // speed, per SIMULATED second, as a launched drop's is: the skin's own
    // speed there is what throws it. `middle` is the triangle's middle,
    // where what its water feels is asked.
    bool Leaves(int sample, int tri, const Vec3& middle, const Vec3& at,
                double radius, Vec3* from, Vec3* vel);
    PoseSource& Pose() { return *pose_; }

   private:
    const Mesh& m_;
    double timeScale_;
    std::unique_ptr<PoseSource> pose_;
    std::vector<Vec3> feltNow_, feltStill_;
    std::vector<int> feltAt_, feltStillAt_;
    // Made once and given a new gravity per question rather than copied per
    // piece of water, a Settings being 664 bytes.
    Settings asMoving_, asStanding_;
  };

  SkinThrows(const Mesh& m, const Settings& s,
             const std::function<std::unique_ptr<PoseSource>()>& another);
  // Which of the samples 0 to `lastSample` anything accelerates at, each its
  // own question, asked in parts on `threads`: only there can water leave.
  std::vector<char> Accelerating(const ForParts& threads, int lastSample);
  // `use(Asker&)` with an Asker of its own, for a part of the work.
  template <class Use>
  void With(Use use) { askers_.With(use); }

 private:
  Borrowed<Asker> askers_;
};

// Working memory kept between calls on one thread, so a frame does not go to
// the heap thousands of times for vectors it throws away again. Every such
// buffer is declared `static thread_local Scratch<...>`, which files it where
// ReleaseThreadScratch finds it, so no one place has to list them all and a
// new one cannot be forgotten.
class ScratchBase {
 public:
  ScratchBase();
  virtual ~ScratchBase();
  ScratchBase(const ScratchBase&) = delete;
  ScratchBase& operator=(const ScratchBase&) = delete;
  virtual void Release() = 0;
};

template <class T>
class Scratch : public T, public ScratchBase {
 public:
  void Release() override { T().swap(*this); }
};

// A flag per bead that costs nothing to clear: a bead is marked while its
// entry holds this pass's stamp. Cleared the plain way, four tables the size
// of every bead the plan holds were written on every frame, which is more
// than the frame's live beads cost and grows with the length of the shot.
class Marks : public ScratchBase {
 public:
  void Release() override {
    std::vector<std::uint32_t>().swap(marks_);
    stamp_ = 0;
  }
  void Begin(std::size_t size) {
    if (marks_.size() < size) marks_.resize(size, 0);
    if (++stamp_ == 0) {
      std::fill(marks_.begin(), marks_.end(), 0u);
      stamp_ = 1;
    }
  }
  void Set(std::size_t i) { marks_[i] = stamp_; }
  bool operator[](std::size_t i) const { return marks_[i] == stamp_; }

 private:
  std::vector<std::uint32_t> marks_;
  std::uint32_t stamp_ = 0;
};


// Closes a piece of `out` drawn as its top alone, the points from `fromPoint`
// and the triangles from `fromTri`: its points off its rim copied where
// `mirrored` says, under the ground, and its triangles again on the copies,
// turned round. See drippy_shape.cpp.
void CloseBelow(Surface* out, std::size_t fromPoint, std::size_t fromTri,
                const std::function<Vec3(std::size_t)>& mirrored);

}  // namespace drippy
