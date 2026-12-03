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

#include "drippy_settings.h"
#include "drippy_fields.h"
#include "drippy_internal.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <string>

namespace drippy {

namespace {

const double kNone = std::numeric_limits<double>::infinity();

}  // namespace

// One line per field of Settings, in the order they are declared. A field
// that is not here cannot be scaled, set from the harness or checked, so the
// size check below stops the build when one is added and left out.
#define DRIPPY_SETTING(field, flag, power, stage, lo, hi)                   \
  SettingSpec {                                                             \
    flag, power, Stage::stage, lo, hi,                                      \
        [](const Settings& s) { return static_cast<double>(s.field); },     \
        [](Settings& s, double v) {                                         \
          s.field = static_cast<decltype(s.field)>(v);                      \
        }                                                                   \
  }

// Flatten is a Plan value although the skin is what draws it: the plan
// floods the ground with a body's water as high as it is drawn (PourFrom).
// Depth (`poolstand`) is the skin's alone since the pools went (2026-10-02).
const std::vector<SettingSpec>& SettingsTable() {
  static const std::vector<SettingSpec> table = {
      DRIPPY_SETTING(scale, "scale", 0, Plan, 1e-6, 1e6),
      DRIPPY_SETTING(dropCount, "drops", 0, Plan, 0, 1e7),
      // The floors and ceilings on this and on surfacescale, pickup, speed
      // and fps keep planning bounded, and each was measured running away
      // without them (the audit of 2026-09-24): a drop of a tenth of a
      // micrometre with mist searched 6e10 grid cells for one droplet, a
      // surface feature near nothing cut a stretch at every fraction of it,
      // a pickup of 1200 searched a cube of cells growing with its cube, and
      // a speed of a million or a frame rate of a thousandth rained for
      // twenty thousand seconds. Each is far outside any slider and scene.
      DRIPPY_SETTING(radiusMean, "radius", 1, Plan, 1e-5, kNone),
      DRIPPY_SETTING(radiusSpread, "spread", 0, Plan, 0, 1),
      DRIPPY_SETTING(gravity.x, "gravityx", 0, Plan, -kNone, kNone),
      DRIPPY_SETTING(gravity.y, "gravityy", 0, Plan, -kNone, kNone),
      DRIPPY_SETTING(gravity.z, "gravityz", 0, Plan, -kNone, kNone),
      DRIPPY_SETTING(holdCoeff, "hold", 2, Plan, 0, kNone),
      DRIPPY_SETTING(holdDynamic, "holddynamic", 0, Plan, 0, kNone),
      DRIPPY_SETTING(holdSteady, "holdsteady", 0, Plan, 0, 1),
      DRIPPY_SETTING(holdSteadyUpTo, "holdsteadyupto", 0, Plan, 0, kNone),
      DRIPPY_SETTING(surface, "surface", 0, Plan, 0, kNone),
      // 1 mm: on the wall at 20 drops, 3702 segments at the default 30 mm,
      // 12407 at 1 mm and 143195 at 0.1 mm, so a tenth of a millimetre is
      // already forty times the plan.
      DRIPPY_SETTING(surfaceScale, "surfacescale", 1, Plan, 1e-3, kNone),
      DRIPPY_SETTING(surfaceSteer, "surfacesteer", 0, Plan, 0, kNone),
      DRIPPY_SETTING(curveSteer, "curvesteer", 0, Plan, 0, kNone),
      DRIPPY_SETTING(surfaceDetail, "surfacedetail", 0, Plan, 0, kNone),
      DRIPPY_SETTING(surfacePatchy, "surfacepatchy", 0, Plan, 0, kNone),
      DRIPPY_SETTING(surfaceFilm, "surfacefilm", 0, Plan, 0, 1),
      DRIPPY_SETTING(speckSpacing, "speckspacing", 1, Plan, 0, kNone),
      DRIPPY_SETTING(speckSize, "specksize", 1, Plan, 0, kNone),
      DRIPPY_SETTING(speckStrength, "speckstrength", 0, Plan, 0, kNone),
      DRIPPY_SETTING(trailPickup, "pickup", 0, Plan, 0, 10),
      DRIPPY_SETTING(shapeQuality, "quality", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeDrip, "drip", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangPatch, "hangpatch", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangPatchLight, "hangpatchlight", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangBelly, "hangbelly", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangBellyLight, "hangbellylight", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangBellyWide, "hangbellywide", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangBellyWideLight, "hangbellywidelight", 0, Skin, 0, kNone),
      DRIPPY_SETTING(hangSink, "hangsink", 0, Skin, 0, 0.45),
      DRIPPY_SETTING(shapeCull, "cull", 0, Skin, 0, 1),
      DRIPPY_SETTING(shapeSides, "shapesides", 0, Skin, 0, 1e4),
      DRIPPY_SETTING(shapeCapRings, "shapecaps", 0, Skin, 0, 1e4),
      DRIPPY_SETTING(shapeFlatten, "shapeflatten", 0, Plan, 0, 1),
      DRIPPY_SETTING(poolStand, "poolstand", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeNoise, "shapenoise", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeNoiseScale, "shapenoisescale", 1, Skin, 0, kNone),
      DRIPPY_SETTING(shapeTailTaper, "tailtaper", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeNarrow, "narrow", 0, Skin, 0, 1),
      DRIPPY_SETTING(shapeHeadBlend, "headblend", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeLook, "look", 0, Skin, 0, 1),
      DRIPPY_SETTING(shapePools, "pools", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeHeadLength, "headlength", 0, Skin, 0, kNone),
      DRIPPY_SETTING(shapeBySpeed, "headspeed", 0, Skin, 0, 1),
      DRIPPY_SETTING(shapeLean, "lean", 0, Skin, 0, 1),
      DRIPPY_SETTING(shapeLetGo, "letgo", 0, Skin, 0, 1),
      DRIPPY_SETTING(streakHeight, "streakheight", 0, Skin, 0.1, 3),
      DRIPPY_SETTING(streakHeightVary, "streakheightvary", 0, Skin, 0, 1),
      DRIPPY_SETTING(streakWidth, "streakwidth", 0, Skin, 0.1, 3),
      DRIPPY_SETTING(streakWidthVary, "streakwidthvary", 0, Skin, 0, 1),
      DRIPPY_SETTING(embedDepth, "embed", 0, Skin, 0, 0.05),
      DRIPPY_SETTING(keepClear, "keepclear", 0, Skin, 0, 1),
      // Applied after Scale, as the splash sizes below: the slider's 3 mm
      // at Scale 1000 per cent (the audit of 2026-10-04).
      DRIPPY_SETTING(joinWater, "joinwater", 1, Skin, 0, 0.03),
      DRIPPY_SETTING(joinDetail, "joindetail", 0, Skin, 0.25, 4),
      DRIPPY_SETTING(tiles, "tiles", 0, Plan, 0, 1),
      DRIPPY_SETTING(tilesPerM2, "tilespm2", 0, Plan, 0, 1e5),
      DRIPPY_SETTING(tileWidth, "tilewidth", 0, Plan, 0.1, 100),
      DRIPPY_SETTING(tileVariants, "tilevariants", 0, Plan, 1, 32),
      DRIPPY_SETTING(tileFlatness, "tileflatness", 0, Plan, 0, 45),
      DRIPPY_SETTING(tileInstances, "tileinstances", 0, Skin, 0, 1),
      DRIPPY_SETTING(showZones, "showzones", 0, Skin, 0, 1),
      DRIPPY_SETTING(adaptive, "adaptive", 0, Skin, 0, 1),
      DRIPPY_SETTING(softening, "softening", 0, Skin, 0, 1),
      DRIPPY_SETTING(wholeSurface, "wholesurface", 0, Plan, 0, 1),
      DRIPPY_SETTING(mistCount, "mist", 0, Plan, 0, 1e7),
      DRIPPY_SETTING(mistRadius, "mistsize", 1, Plan, 0, kNone),
      DRIPPY_SETTING(mistFalloff, "mistfalloff", 0, Plan, 0, 1),
      DRIPPY_SETTING(mistRefill, "mistrefill", 0, Plan, 0, kNone),
      DRIPPY_SETTING(warmup, "warmup", 0, Plan, 0, kNone),
      DRIPPY_SETTING(holdCoupling, "holdcoupling", 0, Plan, 0, kNone),
      DRIPPY_SETTING(rain, "rain", 1, Plan, 0, kNone),
      DRIPPY_SETTING(overflow, "overflow", 0, Plan, 0, kNone),
      DRIPPY_SETTING(poolFill, "fill", 0, Plan, 0, 1),
      DRIPPY_SETTING(throwOff, "throwoff", 0, Plan, 0, 1),
      DRIPPY_SETTING(landAgain, "landagain", 0, Plan, 0, 1),
      DRIPPY_SETTING(breakUp, "breakup", 0, Plan, 0, 1),
      DRIPPY_SETTING(standCap, "standcap", 0, Skin, 0, 1),
      DRIPPY_SETTING(splashLanding, "splashlanding", 0, Plan, 0, 1),
      DRIPPY_SETTING(trailDrawBack, "drawback", 1, Plan, 0, kNone),
      DRIPPY_SETTING(wetSlip, "wetslip", 0, Plan, 0, kNone),
      DRIPPY_SETTING(wetLife, "wetlife", 0, Plan, 0, kNone),
      DRIPPY_SETTING(wetReach, "wetreach", 1, Plan, 0, kNone),
      DRIPPY_SETTING(wetSteer, "wetsteer", 0, Plan, 0, kNone),
      DRIPPY_SETTING(dragPerRadius, "drag", 0, Plan, 0, kNone),
      DRIPPY_SETTING(timeScale, "speed", 0, Plan, 1e-3, 100),
      DRIPPY_SETTING(fps, "fps", 0, Plan, 1, 1e4),
      DRIPPY_SETTING(frameStart, "framestart", 0, Plan, -1e7, 1e7),
      DRIPPY_SETTING(frameEnd, "frames", 0, Plan, -1e7, 1e7),
      DRIPPY_SETTING(seed, "seed", 0, Plan, 0, kNone),
      DRIPPY_SETTING(merge, "merge", 0, Plan, 0, 1),
      DRIPPY_SETTING(mergeSteps, "mergesteps", 0, Plan, 0, 1e6),
      DRIPPY_SETTING(maxRadius, "maxradius", 1, Plan, 0, kNone),
      DRIPPY_SETTING(mergeBlend, "mergeblend", 0, Plan, 0, kNone),
      DRIPPY_SETTING(trailFilm, "film", 1, Plan, 0, kNone),
      DRIPPY_SETTING(trailKeepsWater, "keepwater", 0, Plan, 0, 1),
      DRIPPY_SETTING(dripsVanish, "dripsvanish", 0, Plan, 0, 1),
      DRIPPY_SETTING(trailSpacing, "spacing", 0, Plan, 1e-3, kNone),
      DRIPPY_SETTING(trailVary, "trailvary", 0, Plan, 0, 1),
      DRIPPY_SETTING(trailLife, "traillife", 0, Plan, 0, kNone),
      DRIPPY_SETTING(filamentLife, "filament", 0, Plan, 0, kNone),
      DRIPPY_SETTING(ribbonWetness, "ribbonwet", 0, Plan, 0, kNone),
      DRIPPY_SETTING(threadBySpeed, "threadspeed", 0, Plan, 0, 1),
      DRIPPY_SETTING(speedSlow, "speedslow", 1, Plan, 0, kNone),
      DRIPPY_SETTING(speedFast, "speedfast", 1, Plan, 0, kNone),
      DRIPPY_SETTING(beadHalf, "half", 0, Plan, 0, 1),
      DRIPPY_SETTING(trailMotionTolerance, "motiontol", 0, Plan, 0, kNone),
      DRIPPY_SETTING(headingTolerance, "headingtol", 0, Plan, 0, 180),
      DRIPPY_SETTING(edgeAngle, "edgeangle", 0, Plan, 0, 180),
      DRIPPY_SETTING(edgeGrip, "edgegrip", 1, Plan, 0, kNone),
      DRIPPY_SETTING(gripVary, "gripvary", 0, Plan, 0, 1),
      DRIPPY_SETTING(levelRunoff, "levelrunoff", 0, Plan, 0, 1),
      DRIPPY_SETTING(dryTops, "drytops", 0, Plan, 0, 1),
      DRIPPY_SETTING(edgeGather, "edgegather", 0, Plan, 0, kNone),
      DRIPPY_SETTING(fallLife, "falllife", 0, Plan, 0, kNone),
      DRIPPY_SETTING(spawnFade, "spawnfade", 0, Plan, 0, kNone),
      DRIPPY_SETTING(unfedShare, "unfed", 0, Plan, 0, 1),
      DRIPPY_SETTING(wetMapDry, "wetmapdry", 0, Skin, 0, kNone),
      DRIPPY_SETTING(wetMapReach, "wetmapreach", 0, Skin, 0, 2),
      DRIPPY_SETTING(splashAmount, "splashes", 0, Plan, 0, 1e6),
      DRIPPY_SETTING(splashDroplets, "splashdroplets", 0, Plan, 0, 10),
      DRIPPY_SETTING(splashDropletSize, "splashdropletsize", 0, Plan, 0.1, 10),
      DRIPPY_SETTING(splashFalling, "splashfalling", 0, Skin, 0, 1),
      // Lengths like every other, so Scale makes them k times bigger too.
      // They were held to 0.3 to 10 mm, and the range is applied after
      // Scale, so the biggest crown stopped growing from Global Scale 223
      // per cent (the audit of 2026-09-21).
      DRIPPY_SETTING(splashSmallest, "splashsmallest", 1, Plan, 1e-7, kNone),
      DRIPPY_SETTING(splashBiggest, "splashbiggest", 1, Plan, 1e-7, kNone),
      // Plan stage although only the drawing reads how long a bead lies: the
      // splashes before the first frame are planned for as long as a bead
      // can still be lying at it, and only the splash stage plans again for
      // it (the audit of 2026-09-24).
      DRIPPY_SETTING(splashStay, "splashstay", 0, Plan, 0, 60),
      // Plan stage: the droplets leave from the fingers.
      DRIPPY_SETTING(splashNatural, "splashnatural", 0, Plan, 0, 1),
      // Plan stage: the droplets leave at moments of the crown's life.
      DRIPPY_SETTING(splashDuration, "splashduration", 0, Plan, 0.1, 20),
      // Plan stage: where a landed droplet smears to and what the crown's
      // foot tears into are planned with the splashes; the rest is drawing.
      DRIPPY_SETTING(splashStreaks, "splashstreaks", 0, Plan, 0, 1),
      DRIPPY_SETTING(smearLength, "smearlength", 0, Plan, 0, 4),
      DRIPPY_SETTING(smearTail, "smeartail", 0, Skin, 0.1, 1),
      DRIPPY_SETTING(smearTime, "smeartime", 0, Skin, 0.001, 0.2),
      DRIPPY_SETTING(smearWidth, "smearwidth", 0, Skin, 0.1, 5),
      DRIPPY_SETTING(rimStreaks, "rimstreaks", 0, Plan, 0, 1),
      DRIPPY_SETTING(rimAmount, "rimamount", 0, Plan, 0, 4),
      DRIPPY_SETTING(rimLength, "rimlength", 0, Plan, 0.1, 5),
      DRIPPY_SETTING(rimSize, "rimsize", 0, Plan, 0.1, 5),
      // Plan stage: a crown sweeps the beads that can still be lying, as long
      // as Beads stay at its most varied (SweepUnderCrowns). Marked Skin, the
      // viewer planned with 0 and drew with 90 and swept other beads than
      // Cinema 4D (platonic_test_005, frame 30, 2026-09-28).
      DRIPPY_SETTING(splashStayVaries, "splashstayvaries", 0, Plan, 0, 0.95),
      DRIPPY_SETTING(splashTaken, "splashtaken", 0, Plan, 0, 1),
      DRIPPY_SETTING(splashEdge, "splashedge", 0, Plan, 0, 90),
      DRIPPY_SETTING(splashClears, "splashclears", 0, Plan, 0, 1),
      DRIPPY_SETTING(splashAvoidsWater, "splashavoids", 0, Plan, 0, 1),
  };
  return table;
}

#undef DRIPPY_SETTING

// Counted rather than sized, so a member added where Settings had padding
// stops the build too, which a size check let through (the audit of
// 2026-09-24). When this fails a field was added to Settings or taken out of
// it: put it in the table above, then set the count here to what the
// compiler now says.
static_assert(FieldCount<Settings>() == 140,
              "a Settings field was added or removed: add it to "
              "SettingsTable in drippy_settings.cpp");

// Every entry by the power of Scale it goes with. The two thresholds move with
// the water rather than staying put: a drop starts to slide at
// sqrt(3 h / 4 pi rho g), so the hold goes with the square, and it lets go at
// 3 grip / 4 rho g, so the grip goes straight.
Settings AtScale(const Settings& in) {
  Settings s = in;
  // As Validated has it: not a number is the default, and below the range
  // its bottom. Not a number was taken for the bottom, a millionth.
  const double k = !std::isfinite(in.scale) ? 1.0
                   : in.scale > 1e-6       ? (in.scale < 1e6 ? in.scale : 1e6)
                                           : 1e-6;
  if (k == 1.0) return s;
  s.scale = 1.0;                    // folded in, so it cannot be applied twice
  for (const SettingSpec& e : SettingsTable()) {
    if (e.power == 0) continue;
    e.set(s, e.get(s) * Pow(k, e.power));
  }
  return s;
}

Settings Validated(const Settings& in) {
  static const Settings fallback;
  Settings s = in;
  for (const SettingSpec& e : SettingsTable()) {
    const double v = e.get(s);
    double safe = std::isfinite(v) ? v : e.get(fallback);
    if (safe < e.lo) safe = e.lo;
    if (safe > e.hi) safe = e.hi;
    // Only what changed is written back, so a value the table cannot hold
    // exactly, a seed above 2^53, comes through as it was.
    if (safe != v) e.set(s, safe);
  }
  return s;
}

namespace {

std::uint64_t Mix(std::uint64_t h, const void* data, std::size_t size) {
  return Fnv1a(h, data, size);
}

}  // namespace

double RainShareAt(const RainOverTime* rain, const Settings& s, double t) {
  if (rain == nullptr || rain->share.empty()) return 1.0;
  double f = std::floor(t * s.fps + 0.5);
  if (!(f >= s.frameStart)) f = s.frameStart;   // before, or not a number
  if (f > s.frameEnd) f = s.frameEnd;
  std::size_t k = static_cast<std::size_t>(f - s.frameStart);
  if (k >= rain->share.size()) k = rain->share.size() - 1;
  const double v = rain->share[k];
  if (v != v) return 1.0;
  return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
}

// A Plan setting that only splashes read: Amount, Droplets and the smallest
// and biggest drop. Moving one plans the splashes again and leaves the water.
// Read here alone, so not in drippy_settings.h (the audit of 2026-11-24, F101).
// The names the stage lists below hold: by name, so each is held to the table
// by StageListsNameSettings, where a misspelt one was ignored (the audit of
// 2026-11-24, F30).
const char* const kOnlySplashes[] = {"splashes", "splashdroplets", "splashdropletsize", "splashsmallest",
                                    "splashbiggest", "splashstay", "splashstayvaries", "splashnatural",
                                    "splashduration", "splashstreaks", "smearlength", "rimstreaks",
                                    "rimamount", "rimlength", "rimsize", "splashtaken", "splashedge",
                                    "splashclears", "splashavoids", "splashlanding"};
const char* const kSplashesAlsoRead[] = {"scale", "gravityx", "gravityy", "gravityz", "speed", "fps",
                                        "framestart", "frames", "seed", "falllife", "throwoff", "hold",
                                        "holdcoupling", "edgegrip", "wholesurface", "drytops"};
// Read by the plan only while Thread by speed is on, only in Big Surface, and
// not in Big Surface (ReadByThePlan).
const char* const kReadWithThreadBySpeed[] = {"speedslow", "speedfast"};
const char* const kReadInBigSurface[] = {"tilespm2", "tilewidth", "tilevariants", "tileflatness"};
const char* const kNotReadInBigSurface[] = {"wholesurface"};

template <std::size_t N>
bool Named(const SettingSpec& e, const char* const (&names)[N]) {
  for (const char* n : names)
    if (std::strcmp(e.name, n) == 0) return true;
  return false;
}

bool OnlySplashesRead(const SettingSpec& e) {
  for (const char* n : kOnlySplashes) {
    if (std::strcmp(e.name, n) == 0) return true;
  }
  return false;
}

Settings SplashSettings(const Settings& s) {
  // Everything splashes are planned from besides their own (the settings
  // OnlySplashesRead names, and every one of the skin's): when and
  // how fast the shot runs, which way is down, which shower it is, and how
  // a bead a splash left is thrown off again and fades, which is AskLetGo's
  // hold, coupling and grip as much as Throw off's. Without those three a
  // bead came off by the engine's default grip whatever the scene's, and
  // unscaled (the audit of 2026-09-24). And whether flat tops stay dry,
  // which keeps the raindrops' crowns off them too (the user, 2026-10-07):
  // left out, every crown still landed there (the audit fixes of
  // 2026-10-07, TestNoSplashOnFlatTops).
  static const Settings fallback;
  Settings out = fallback;
  for (const SettingSpec& e : SettingsTable()) {
    // The seed is copied whole below: through a double it is undefined past
    // what a double holds (the audit of 2026-09-24).
    if (std::strcmp(e.name, "seed") == 0) continue;
    bool keep = e.stage == Stage::Skin || OnlySplashesRead(e);
    for (const char* n : kSplashesAlsoRead) keep = keep || std::strcmp(e.name, n) == 0;
    if (keep) e.set(out, e.get(s));
  }
  out.seed = s.seed;   // whole: a seed above 2^53 is not a double
  return out;
}

namespace {

// Whether the plan reads this setting at all, given the others: the two
// thresholds of Thread by speed are read by the plan only while it is on,
// and moving them planned the water again with it off (the audit of
// 2026-09-24).
bool ReadByThePlan(const SettingSpec& e, const Settings& s) {
  if (!(s.threadBySpeed > 0.0) && Named(e, kReadWithThreadBySpeed)) return false;
  // Big Surface's own are read only in that mode: hidden in Standard, one
  // moved there planned the same water again (the second review of
  // 2026-10-05).
  // Big Surface always rains on the whole surface (BuildPlan).
  if (s.tiles > 0.0 && Named(e, kNotReadInBigSurface)) return false;
  if (!(s.tiles > 0.0) && Named(e, kReadInBigSurface)) return false;
  return true;
}

// The Plan settings of `table` that `keep` says, each by its NAME and its
// value, and only where the value is not the engine's default and the plan
// reads it; and the seed whole. By its place in the table and every one of
// them, a setting added at its default moved every key, so every plan saved
// before an update was planned again (the audit of 2026-09-24). A setting
// at its default is by the house rule the water before it existed, so
// leaving it out is exact.
template <class Keep>
std::uint64_t SettingsKey(const std::vector<SettingSpec>& table,
                          const Settings& s, Keep keep) {
  static const Settings defaults;
  std::uint64_t h = kFnvStart;
  for (const SettingSpec& e : table) {
    if (e.stage != Stage::Plan || std::strcmp(e.name, "seed") == 0 || !keep(e) ||
        !ReadByThePlan(e, s)) {
      continue;
    }
    const double v = e.get(s), d = e.get(defaults);
    if (std::memcmp(&v, &d, sizeof v) == 0) continue;
    h = Mix(h, e.name, std::strlen(e.name) + 1);
    h = Mix(h, &v, sizeof(v));
  }
  // Whole, because a seed above 2^53 does not survive being a double.
  return Mix(h, &s.seed, sizeof(s.seed));
}

// What the plan is made on besides the settings: the mesh, the rain curve
// and every sample of the motion, each sample checked as it is read. A motion
// with a key of the host's is keyed by it instead of by its points, and its
// samples are read only where `readSamples` asks, which BuildPlan does and
// NeedsReplan does not.
std::uint64_t MeshPart(const Mesh& m) {
  std::uint64_t h = kFnvStart;
  if (!m.points.empty()) {
    h = Mix(h, m.points.data(), m.points.size() * sizeof(m.points[0]));
  }
  if (!m.tris.empty()) {
    h = Mix(h, m.tris.data(), m.tris.size() * sizeof(m.tris[0]));
  }
  // Where the rain lands, only where it is not everywhere (RainOnlyOn), so a
  // key of a mesh as BuildMesh made it is the key it always was.
  if (RainedAreas(m)) {
    const std::vector<double>& rained = RainPrefix(m);
    h = Mix(h, rained.data(), rained.size() * sizeof(rained[0]));
  }
  return h;
}

std::uint64_t InputsKeyChecked(const Mesh& m, const Settings& s,
                               const MeshMotion* motion,
                               const RainOverTime* rain, int* badFrame,
                               bool readSamples, const SourceList* sources,
                               std::uint64_t meshPart, std::uint64_t sourcesPart) {
  *badFrame = -1;
  std::uint64_t h = meshPart != 0 ? meshPart : MeshPart(m);
  // Every share the plan reads, as it reads it, so a value that is not a
  // number keys as the 1 it is read as.
  if (rain != nullptr && !rain->share.empty()) {
    for (int f = s.frameStart; f <= s.frameEnd; ++f) {
      const double v = RainShareAt(rain, s, static_cast<double>(f) / s.fps);
      h = Mix(h, &v, sizeof(v));
    }
  }
  // Every source, with every value it is made of; nothing at all without one,
  // so a key without sources is the key it always was.
  if (sources != nullptr) {
    // Big Surface plans no flow source (BuildPlan): none moves its key. Every
    // value of every source as one number, handed in where a host kept it
    // (SourcesKeyPart, F109).
    if (!(s.tiles > 0.0) && !sources->sources.empty()) {
      const std::uint64_t part = sourcesPart != 0 ? sourcesPart : SourcesKeyPart(*sources);
      h = Mix(h, &part, sizeof(part));
    }
    // Water arriving from outside, every value of each; nothing without any.
    for (const Arrival& a : sources->arrivals) {
      h = Mix(h, &a.t, sizeof(a.t));
      h = Mix(h, &a.tri, sizeof(a.tri));
      h = Mix(h, &a.pos, sizeof(a.pos));
      h = Mix(h, &a.radius, sizeof(a.radius));
      h = Mix(h, &a.vel, sizeof(a.vel));
      if (a.falling) {
        const double one = 1.0;
        h = Mix(h, &one, sizeof(one));
        h = Mix(h, &a.from, sizeof(a.from));
      }
    }
  }
  if (motion == nullptr || !motion->pointsAt) return h;
  // Every sample the plan reads, and each one checked as it is: the number
  // of points, and every point a triangle uses being a number.
  const int n = motion->Subframes();
  if (n > 1) h = Mix(h, &n, sizeof(n));
  const bool keyed = motion->key != 0;
  if (keyed) {
    h = Mix(h, &motion->key, sizeof(motion->key));
    if (!readSamples) return h;
  }
  std::vector<Vec3> pts;
  for (int f = s.frameStart; f <= s.frameEnd; ++f) {
   for (int sub = 0; sub < (f < s.frameEnd ? n : 1); ++sub) {
    pts.clear();
    bool ok = motion->pointsAt(f, sub, &pts) && pts.size() == m.points.size();
    for (std::size_t t = 0; ok && t < m.tris.size(); ++t) {
      for (int v : m.tris[t]) {
        const Vec3& p = pts[static_cast<std::size_t>(v)];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(p.z)) {
          ok = false;
        }
      }
    }
    if (!ok) {
      *badFrame = f;
      return 0;
    }
    if (keyed) continue;
    h = Mix(h, &f, sizeof(f));
    if (sub > 0) h = Mix(h, &sub, sizeof(sub));
    if (!pts.empty()) h = Mix(h, pts.data(), pts.size() * sizeof(pts[0]));
   }
  }
  return h;
}

std::uint64_t Joined(std::uint64_t settings, std::uint64_t inputs) {
  const std::uint64_t h = Mix(settings, &inputs, sizeof(inputs));
  return Mix(h, &kWaterVersion, sizeof(kWaterVersion));
}

}  // namespace

std::string StageListsNameSettings() {
  std::string missing;
  auto check = [&](const char* n) {
    for (const SettingSpec& e : SettingsTable())
      if (std::strcmp(e.name, n) == 0) return;
    missing += missing.empty() ? n : std::string(", ") + n;
  };
  for (const char* n : kOnlySplashes) check(n);
  for (const char* n : kSplashesAlsoRead) check(n);
  for (const char* n : kReadWithThreadBySpeed) check(n);
  for (const char* n : kReadInBigSurface) check(n);
  for (const char* n : kNotReadInBigSurface) check(n);
  return missing;
}

std::uint64_t PlanSettingsKey(const std::vector<SettingSpec>& table,
                              const Settings& s) {
  return SettingsKey(table, s, [](const SettingSpec&) { return true; });
}

std::uint64_t MeshKeyPart(const Mesh& m) { return MeshPart(m); }

// Every member of a source is keyed below, or said not to move the water:
// one added stops the build here (F34).
static_assert(FieldCount<Source>() == 13, "a Source member was added: key it in SourcesKeyPart");

std::uint64_t SourcesKeyPart(const SourceList& sources) {
  std::uint64_t h = 1469598103934665603ull;
  for (const Source& src : sources.sources) {
    const int mode = static_cast<int>(src.mode);
    h = Mix(h, &mode, sizeof(mode));
    h = Mix(h, &src.flow, sizeof(src.flow));
    h = Mix(h, &src.followsTrack, sizeof(src.followsTrack));
    h = Mix(h, &src.startFrame, sizeof(src.startFrame));
    h = Mix(h, &src.endFrame, sizeof(src.endFrame));
    h = Mix(h, &src.seed, sizeof(src.seed));
    h = Mix(h, &src.spread, sizeof(src.spread));
    h = Mix(h, &src.dropSize, sizeof(src.dropSize));
    // Cling only where it is set, so a key without it is the key it was.
    if (src.cling > 0.0) h = Mix(h, &src.cling, sizeof(src.cling));
    // The overrides only where one is set, so a key without them is the
    // key it was.
    if (src.streaksStay > 0.0) {
      const double one = 1.0;
      h = Mix(h, &one, sizeof(one));
    }
    if (src.runSpeed >= 0.0 || src.streakLength >= 0.0) {
      h = Mix(h, &src.runSpeed, sizeof(src.runSpeed));
      h = Mix(h, &src.streakLength, sizeof(src.streakLength));
    }
    const std::size_t n = src.strength.size();
    h = Mix(h, &n, sizeof(n));
    if (n > 0) h = Mix(h, src.strength.data(), n * sizeof(src.strength[0]));
  }
  return h != 0 ? h : 1;
}

PlanKeys PlanKeysChecked(const Mesh& m, const Settings& given,
                         const MeshMotion* motion, const RainOverTime* rain,
                         int* badFrame, bool readSamples,
                         const SourceList* sources, std::uint64_t meshPart, std::uint64_t sourcesPart) {
  const Settings s = Validated(AtScale(given));
  PlanKeys k;
  const std::uint64_t inputs =
      InputsKeyChecked(m, s, motion, rain, badFrame, readSamples, sources, meshPart, sourcesPart);
  if (*badFrame >= 0) return k;
  const std::vector<SettingSpec>& table = SettingsTable();
  // The splash stage's version in the keys that cover the splashes, not in
  // the water's (F05).
  k.all = Mix(Joined(PlanSettingsKey(table, s), inputs), &kSplashVersion, sizeof(kSplashVersion));
  k.water = Joined(SettingsKey(table, s, [](const SettingSpec& e) {
                     return !OnlySplashesRead(e);
                   }),
                   inputs);
  // The splashes strike where the water lands its raindrops, so they are
  // planned again whenever the water is (2026-09-25).
  k.splash = Mix(Joined(Joined(PlanSettingsKey(table, SplashSettings(s)), inputs), k.water), &kSplashVersion,
                 sizeof(kSplashVersion));
  return k;
}

std::uint64_t PlanKeyChecked(const Mesh& m, const Settings& given,
                             const MeshMotion* motion,
                             const RainOverTime* rain, int* badFrame,
                             bool readSamples, const SourceList* sources,
                             std::uint64_t meshPart, std::uint64_t sourcesPart) {
  return PlanKeysChecked(m, given, motion, rain, badFrame, readSamples,
                         sources, meshPart, sourcesPart)
      .all;
}

std::uint64_t PlanKey(const Mesh& m, const Settings& given,
                      const MeshMotion* motion, const RainOverTime* rain,
                      const SourceList* sources, std::uint64_t meshPart, std::uint64_t sourcesPart) {
  int bad = -1;
  // A motion with a key is not read here: the key says it has not changed.
  return PlanKeyChecked(m, given, motion, rain, &bad, false, sources, meshPart, sourcesPart);
}

bool NeedsReplan(const Plan& plan, const Mesh& m, const Settings& s,
                 const MeshMotion* motion, const RainOverTime* rain,
                 const SourceList* sources, std::uint64_t meshPart, std::uint64_t sourcesPart) {
  return plan.cancelled || plan.badFrame >= 0 ||
         plan.key != PlanKey(m, s, motion, rain, sources, meshPart, sourcesPart);
}

Settings SkinSettings(const Plan& plan, const Settings& given) {
  const Settings s = Validated(AtScale(given));
  Settings out = plan.settings;
  for (const SettingSpec& e : SettingsTable()) {
    // A plan setting the plan did not read is not in its key, so the plan
    // is kept when it moves, and the skin has to read the host's: Slow below
    // and Fast above for Shape by speed while Thread by speed is off (the
    // review of 2026-09-24).
    if (e.stage == Stage::Skin || !ReadByThePlan(e, plan.settings)) {
      e.set(out, e.get(s));
    }
  }
  return out;
}

const SettingSpec* FindSetting(const char* name) {
  for (const SettingSpec& e : SettingsTable()) {
    if (std::strcmp(e.name, name) == 0) return &e;
  }
  return nullptr;
}

bool SameSettings(const Settings& a, const Settings& b) {
  for (const SettingSpec& e : SettingsTable()) {
    const double x = e.get(a);
    const double y = e.get(b);
    if (std::memcmp(&x, &y, sizeof x) != 0) return false;
  }
  return true;
}

}  // namespace drippy
