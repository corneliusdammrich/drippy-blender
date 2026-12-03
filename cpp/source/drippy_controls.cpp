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

#include "drippy_controls.h"

#include <algorithm>
#include <cmath>

namespace drippy {

namespace {

// How long "forever" is for Streaks stay: longer than any shot, and short
// enough that a time plus it keeps its fractions of a frame.
constexpr double kStaysForever = 1e6;  // s

struct Control {
  const char* id;
  void (*apply)(Settings&, double);
};

// The two a flow source may take its own of besides Streaks stay
// (SourceOverrides), named once for their rows below and for it.
const char* const kRunSpeed = "runspeed";
const char* const kStreakLength = "streaklength";

// In the order the viewer lists them. A slider's value is in the slider's own
// units, which are what the artist reads next to it: tenths of a millimetre,
// per cent, and so on.
const Control kControls[] = {
    {"scale", [](Settings& s, double v) { s.scale = v / 100.0; }},
    {"amount", [](Settings& s, double v) { s.dropCount = ToInt(v); }},
    {"radius", [](Settings& s, double v) { s.radiusMean = v * 1e-4; }},
    {"speed", [](Settings& s, double v) { s.timeScale = v; }},
    // How fast water runs down a surface, against the engine's own: the
    // viscous friction a running drop feels, which its speed goes with
    // inversely; falling, splashes and the clock stay (the user, 2026-09-27).
    {kRunSpeed,
     // At least 1 per cent: 0 divided by nothing, and the infinity it made
     // was put back to the engine's own by Validated, so 0 ran at 100.
     [](Settings& s, double v) {
       s.dragPerRadius = Settings{}.dragPerRadius / (std::max(v, 1.0) / 100.0);
     }},
    // How much drops differ in how long they cling before they drip, so they
    // do not all let go at one line (the user, 2026-09-28).
    {"gripvary", [](Settings& s, double v) { s.gripVary = v / 100.0; }},
    {"streakheight", [](Settings& s, double v) { s.streakHeight = v / 100.0; }},
    {"streakheightvary",
     [](Settings& s, double v) { s.streakHeightVary = v / 100.0; }},
    {"streakwidth", [](Settings& s, double v) { s.streakWidth = v / 100.0; }},
    {"streakwidthvary",
     [](Settings& s, double v) { s.streakWidthVary = v / 100.0; }},
    {"levelrunoff", [](Settings& s, double v) { s.levelRunoff = v; }},
    {"drytops", [](Settings& s, double v) { s.dryTops = v; }},
    {"embed", [](Settings& s, double v) { s.embedDepth = v / 1000.0; }},
    {"keepclear", [](Settings& s, double v) { s.keepClear = v; }},
    {"joinwater", [](Settings& s, double v) { s.joinWater = v / 1000.0; }},
    {"joindetail", [](Settings& s, double v) { s.joinDetail = v / 100.0; }},
    // Big Surface (docs/superpowers/specs/2026-10-05-big-surface-design.md):
    // Mode, Amount per square metre, Tile width in metres, Variants,
    // Flatness in degrees, Output (0 Instances, 1 Geometry) and Show zones.
    {"bigsurface", [](Settings& s, double v) { s.tiles = v != 0.0 ? 1.0 : 0.0; }},
    {"permetre", [](Settings& s, double v) { s.tilesPerM2 = v; }},
    {"tilewidth", [](Settings& s, double v) { s.tileWidth = v; }},
    {"variants", [](Settings& s, double v) { s.tileVariants = v; }},
    {"flatness", [](Settings& s, double v) { s.tileFlatness = v; }},
    {"tileoutput", [](Settings& s, double v) { s.tileInstances = v != 0.0 ? 0.0 : 1.0; }},
    {"showzones", [](Settings& s, double v) { s.showZones = v != 0.0 ? 1.0 : 0.0; }},
    {"adaptive", [](Settings& s, double v) { s.adaptive = v / 100.0; }},
    {"softening", [](Settings& s, double v) { s.softening = v / 100.0; }},
    // Sources Only (Alex and the user, 2026-10-06, F03), Whole Surface the
    // other way round: on, only the flow sources give water.
    {"sourcesonly", [](Settings& s, double v) { s.wholeSurface = v != 0.0 ? 0.0 : 1.0; }},
    // A tick box: off, nothing falls and water that would goes quietly where
    // it stands (the user, 2026-09-30).
    {"fallingdrops",
     [](Settings& s, double v) { s.dripsVanish = v != 0.0 ? 0.0 : 1.0; }},
    {"quality", [](Settings& s, double v) { s.shapeQuality = v / 100.0; }},
    {"head", [](Settings& s, double v) { s.shapeHeadBlend = v / 100.0; }},
    {"warmup", [](Settings& s, double v) { s.warmup = v; }},
    {"rain", [](Settings& s, double v) { s.rain = v * 1e-5; }},
    {"pickup", [](Settings& s, double v) { s.trailPickup = v / 100.0; }},
    // How far a drop gets before it bleeds out. Logarithmic, so that 50 is
    // the engine's own film, and the right way round: more slider is a
    // LONGER streak, which is LESS film, because the film is what bleeds a
    // drop out. The film does not change how wide a streak is drawn, which
    // is its drop's width, and named Streak thickness for a day it read
    // backwards (the user, 2026-09-28). How long the streak holds together
    // is Breaks up after, no longer multiplied by this.
    {kStreakLength,
     [](Settings& s, double v) {
       s.trailFilm = 1.1e-4 * Pow(2.0, (50.0 - v) / 25.0);
     }},
    // How long a fresh streak holds together before it pinches into beads,
    // in seconds: the thread's life, said as the time it is (2026-09-28).
    {"breakafter", [](Settings& s, double v) { s.filamentLife = v; }},
    {"taper", [](Settings& s, double v) { s.shapeTailTaper = v / 100.0; }},
    {"traillife", [](Settings& s, double v) { s.trailLife = v; }},
    {"unfed", [](Settings& s, double v) { s.unfedShare = v / 100.0; }},
    {"ribbon", [](Settings& s, double v) { s.ribbonWetness = v / 100.0; }},
    {"threadspeed", [](Settings& s, double v) { s.threadBySpeed = v / 100.0; }},
    {"drawback", [](Settings& s, double v) { s.trailDrawBack = v / 1000.0; }},
    {"vary", [](Settings& s, double v) { s.trailVary = v / 100.0; }},
    {"look", [](Settings& s, double v) { s.shapeLook = v / 100.0; }},
    {"pools", [](Settings& s, double v) { s.shapePools = v / 100.0; }},
    {"headlength", [](Settings& s, double v) { s.shapeHeadLength = v / 100.0; }},
    {"headspeed", [](Settings& s, double v) { s.shapeBySpeed = v / 100.0; }},
    {"speedslow", [](Settings& s, double v) { s.speedSlow = v / 1000.0; }},
    {"speedfast", [](Settings& s, double v) { s.speedFast = v / 1000.0; }},
    {"lean", [](Settings& s, double v) { s.shapeLean = v / 100.0; }},
    {"letgo", [](Settings& s, double v) { s.shapeLetGo = v / 100.0; }},
    // At 0 nothing is limited at all, and above it the limit tightens by a
    // factor of twenty across the slider.
    {"smoothing",
     [](Settings& s, double v) {
       s.shapeNarrow = v > 0.0 ? Pow(0.05, v / 100.0) : 0.0;
     }},
    // What a bead joined on one side only is drawn at: 0 the weaker of its
    // two links, which collapses the last bead of a run to the bare water in
    // it, and 100 the mean of them.
    {"joinends", [](Settings& s, double v) { s.beadHalf = v / 100.0; }},
    {"drip", [](Settings& s, double v) { s.shapeDrip = v / 100.0; }},
    {"hangpatch", [](Settings& s, double v) { s.hangPatch = v / 100.0; }},
    {"hangpatchlight",
     [](Settings& s, double v) { s.hangPatchLight = v / 100.0; }},
    {"hangbelly", [](Settings& s, double v) { s.hangBelly = v / 100.0; }},
    {"hangbellylight",
     [](Settings& s, double v) { s.hangBellyLight = v / 100.0; }},
    {"hangbellywide",
     [](Settings& s, double v) { s.hangBellyWide = v / 100.0; }},
    {"hangbellywidelight",
     [](Settings& s, double v) { s.hangBellyWideLight = v / 100.0; }},
    {"hangsink", [](Settings& s, double v) { s.hangSink = v / 100.0; }},
    {"mist", [](Settings& s, double v) { s.mistCount = ToInt(v); }},
    {"mistsize", [](Settings& s, double v) { s.mistRadius = v * 1e-4; }},
    {"mistfalloff", [](Settings& s, double v) { s.mistFalloff = v / 100.0; }},
    {"surface", [](Settings& s, double v) { s.surface = v / 100.0; }},
    {"surfacesteer", [](Settings& s, double v) { s.surfaceSteer = v / 100.0; }},
    {"detail", [](Settings& s, double v) { s.surfaceDetail = v / 100.0; }},
    {"patchy", [](Settings& s, double v) { s.surfacePatchy = v / 100.0; }},
    {"surfacefilm", [](Settings& s, double v) { s.surfaceFilm = v / 100.0; }},
    {"specks", [](Settings& s, double v) { s.speckSpacing = v / 1000.0; }},
    {"kink", [](Settings& s, double v) { s.speckStrength = v / 100.0; }},
    {"hollow", [](Settings& s, double v) { s.curveSteer = v / 100.0; }},
    {"edgegather", [](Settings& s, double v) { s.edgeGather = v / 100.0; }},
    {"poolstand", [](Settings& s, double v) { s.poolStand = v / 100.0; }},
    {"overflow", [](Settings& s, double v) { s.overflow = v / 100.0; }},
    {"fill", [](Settings& s, double v) { s.poolFill = v / 100.0; }},
    {"steady", [](Settings& s, double v) { s.holdSteady = v / 100.0; }},
    {"steadyupto", [](Settings& s, double v) { s.holdSteadyUpTo = v / 100.0; }},
    {"cling", [](Settings& s, double v) { s.holdCoupling = v / 100.0; }},
    {"wetdry", [](Settings& s, double v) { s.wetMapDry = v; }},
    {"wetreach", [](Settings& s, double v) { s.wetMapReach = v / 100.0; }},
    // 100 on the slider is 2000 impacts a second on a square metre facing
    // the open sky, a heavy shower of the drops big enough to splash.
    {"splashes", [](Settings& s, double v) { s.splashAmount = v * 20.0; }},
    {"splashdroplets",
     [](Settings& s, double v) { s.splashDroplets = v / 100.0; }},
    {"splashdropletsize",
     [](Settings& s, double v) { s.splashDropletSize = v / 100.0; }},
    {"splashfalling", [](Settings& s, double v) { s.splashFalling = v; }},
    {"splashsmallest",
     [](Settings& s, double v) { s.splashSmallest = v * 1e-4; }},
    {"splashbiggest", [](Settings& s, double v) { s.splashBiggest = v * 1e-4; }},
    {"splashstay", [](Settings& s, double v) { s.splashStay = v / 10.0; }},
    {"splashnatural", [](Settings& s, double v) { s.splashNatural = v; }},
    {"splashduration",
     [](Settings& s, double v) { s.splashDuration = v / 100.0; }},
    // Splash streaks (2026-09-27).
    {"splashstreaks", [](Settings& s, double v) { s.splashStreaks = v; }},
    {"smeartail", [](Settings& s, double v) { s.smearTail = v / 100.0; }},
    {"smeartime", [](Settings& s, double v) { s.smearTime = v / 1000.0; }},
    {"rimstreaks", [](Settings& s, double v) { s.rimStreaks = v; }},
    // The three a customer sets (the user, 2026-09-27): how many streaks the
    // crown's foot tears, and how long and how thick every splash streak is,
    // a landed droplet's and a torn one's alike.
    {"splashstreakamount", [](Settings& s, double v) { s.rimAmount = v / 100.0; }},
    {"splashstreaklength", [](Settings& s, double v) {
       s.smearLength = v / 100.0;
       s.rimLength = v / 100.0;
     }},
    {"splashstreakwidth", [](Settings& s, double v) {
       s.smearWidth = v / 100.0;
       s.rimSize = v / 100.0;
     }},
    {"splashstayvaries",
     [](Settings& s, double v) { s.splashStayVaries = v / 100.0; }},
    {"splashtaken", [](Settings& s, double v) { s.splashTaken = v; }},
    {"splashedge", [](Settings& s, double v) { s.splashEdge = v; }},
    {"splashclears", [](Settings& s, double v) { s.splashClears = v; }},
    {"splashavoids", [](Settings& s, double v) { s.splashAvoidsWater = v; }},
    // Water too big to hold together in the air breaks up (2026-09-27).
    {"breakup", [](Settings& s, double v) { s.breakUp = v; }},
    {"standcap", [](Settings& s, double v) { s.standCap = v; }},
    {"splashlanding", [](Settings& s, double v) { s.splashLanding = v; }},
};

// What each control opens at for a customer, looked up by id, so the order
// is only for reading: roughly that of kControls, the look of a hanging drop
// together, then the three that act on what the others made, which
// FromControls applies last whatever their place here.
const ControlValue kShipped[] = {
    {"scale", 100},       {"amount", 250},       {"radius", 15},
    {"speed", 1},         {"quality", 80},       {"head", 2000},
    {"runspeed", 100},
    // Grip varies 25, a first value for the user to judge (2026-09-28): on a
    // sphere with Streaks stay the drips start from 0 to 50 degrees under
    // the equator, where at 0 all of them start on it.
    {"gripvary", 25},
    // Streak height 60 and Height varies 50, first values for the user to
    // judge (2026-09-29): every streak flatter than it was, each its own
    // amount, from 30 to 60 per cent of the full height.
    {"streakheight", 60}, {"streakheightvary", 50},
    // Streak width and Width varies (the user, 2026-11-29): as the engine
    // has them, so nothing is drawn otherwise until the artist moves them.
    {"streakwidth", 100}, {"streakwidthvary", 0},
    // Water runs off level tops at their edge (the user, 2026-09-29).
    {"levelrunoff", 1},
    // Embed 5 mm, the user's own example of 2026-09-29: every underside a
    // half ball deep, which no body of water reaches past.
    {"embed", 5},
    // Keep clear on, for refraction (the user, 2026-09-29): to be judged.
    {"keepclear", 1},
    // Join water off as it ships until every join is closed onto the water
    // it replaced; 1 mm is the meniscus the user judged in the prototype
    // (2026-09-30), to be tried by hand.
    {"joinwater", 0},     {"joindetail", 100},
    // Big Surface off as it ships. Its own values: 2 bodies a square metre
    // (the user, 2026-10-06, as many as Standard lands; 50 when first built
    // on 2026-10-05), strips a metre wide, four showers each, faces within
    // 5 degrees, copies as instances.
    {"bigsurface", 0},    {"permetre", 2},       {"tilewidth", 1},
    {"variants", 4},      {"flatness", 5},       {"tileoutput", 0},
    // Show zones off: Houdini's alone since 2026-10-07, which shows it on
    // its Visualize tab and turns it on there; nothing else draws zones.
    {"showzones", 0},
    // Adaptive 50, a first value for the user to judge (2026-10-02): joined
    // water thinned where it is flat to within 0.15 mm.
    {"adaptive", 50},
    // Softening, a first value of nothing: the user judges it (2026-10-07).
    {"softening", 0},
    {"sourcesonly", 0},
    {"warmup", 3},       {"rain", 8},           {"pickup", 120},
    // Streak length 200 and Breaks up after 2 s, the user's of 2026-09-28:
    // long streaks that hold together a while and then bead.
    {"streaklength", 200}, {"taper", 60},        {"breakafter", 2},
    {"traillife", 12},    {"unfed", 45},         {"ribbon", 11},
    {"threadspeed", 50},
    {"drawback", 80},     {"vary", 82},          {"look", 100},
    {"pools", 100},       {"headlength", 100},   {"headspeed", 100},
    {"speedslow", 30},    {"speedfast", 100},    {"lean", 100},
    {"letgo", 100},
    {"smoothing", 100},   {"joinends", 50},      {"drip", 110},
    {"mist", 12000},
    // The shape of a hanging drop, as the user dialled it in on 2026-09-20.
    // A light drop is a much tighter patch than a heavy one, 40 against 127,
    // while both sag about the same; the variance is in the patch, not in the
    // belly. Sink in at 40 buries most of the patch and leaves the water
    // reading as wetted rather than stuck on.
    {"hangpatch", 127},   {"hangpatchlight", 40},
    {"hangbelly", 23},    {"hangbellylight", 19},
    {"hangbellywide", 100}, {"hangbellywidelight", 10},
    {"hangsink", 40},
    // Rain shadow at 95, the user's call of 2026-09-21: the stipple lies where
    // rain reaches, as the splashes do. The engine's own is 0.
    {"mistsize", 4},      {"mistfalloff", 95},    {"surface", 35},
    {"surfacesteer", 35}, {"detail", 50},        {"patchy", 70},
    {"surfacefilm", 100},
    {"specks", 4},        {"kink", 500},         {"hollow", 0},
    {"edgegather", 60},   {"poolstand", 140},
    {"overflow", 100},    {"fill", 100},         {"steady", 100},
    {"steadyupto", 100},  {"cling", 100},        {"wetdry", 10},
    {"wetreach", 50},
    // Splashes off on a new object in every host (the user and Alex,
    // 2026-10-06): the artist switches them on. The first Amount was 25, set
    // on 2026-09-21; the rest at the prototype's own values.
    {"splashes", 0},     {"splashdroplets", 100},  {"splashdropletsize", 100},
    {"splashfalling", 1}, {"splashsmallest", 10}, {"splashbiggest", 45},   {"splashstay", 15},
    // The natural crown, chosen by the user on 2026-09-26.
    {"splashnatural", 1},
    // Crown duration 1000, the user's of 2026-09-28: every crown lives ten
    // times its physical life, so a frame catches it.
    {"splashduration", 1000},
    // Splash streaks, as the user set them in the prototype on 2026-09-27,
    // and Thickness 50 as he set it in Cinema 4D the same day.
    {"splashstreaks", 1}, {"smeartail", 45},     {"smeartime", 15},
    {"rimstreaks", 1},    {"splashstreakamount", 200},
    {"splashstreaklength", 100},                 {"splashstreakwidth", 50},
    {"splashstayvaries", 90},                    {"splashtaken", 1},
    {"splashedge", 30},   {"splashclears", 1},  {"splashavoids", 1},
    {"breakup", 1},    {"standcap", 1},       {"splashlanding", 1},
    {"streaks", 1},       {"roughness", 100},    {"streaksstay", 0},
    // Falling drops off on a new object (the user and Alex, 2026-10-06): a
    // drop that would let go shrinks away where it hangs.
    {"fallingdrops", 0},
    // No water on flat tops off as it ships (F17, 2026-10-06), a tick box.
    {"drytops", 0},
};

// The three that act on what the others made, and so come after all of them.
const char* const kStreaks = "streaks";
const char* const kRoughness = "roughness";
const char* const kStreaksStay = "streaksstay";

}  // namespace

Settings FromControls(const std::vector<ControlValue>& values,
                      const Settings& base) {
  Settings s = base;
  for (const Control& c : kControls) {
    for (const ControlValue& v : values) {
      if (v.id == c.id) c.apply(s, v.value);
    }
  }
  for (const ControlValue& v : values) {
    // One Roughness drives the five numbers that make a drop wander, and
    // multiplies them, so at 100 they are what their own controls say. Not
    // the size of the features, which would make them bigger rather than
    // rougher, and not the speck spacing, a distance that would have to run
    // backwards. The push is held at half a drop's weight, past which a drop
    // is steered rather than falling and nothing has been measured.
    if (v.id == kRoughness) {
      const double k = v.value / 100.0;
      s.surface *= k;
      s.surfaceSteer = std::fmin(s.surfaceSteer * k, 0.5);
      s.surfaceDetail *= k;
      s.surfacePatchy *= k;
      s.speckStrength *= k;
    }
    // Streaks stay: the look of blood running down. A thread never parts,
    // the drop keeps its water so the streak is as wide at its far end as at
    // the drop, and no streak dries, draws back into its drop or tapers
    // with age. Water crossing it passes over and takes only mist.
    if (v.id == kStreaksStay && v.value != 0.0) {
      s.trailKeepsWater = 1.0;
      s.filamentLife = kStaysForever;
      s.trailLife = kStaysForever;
      s.trailDrawBack = 0.0;
      s.shapeTailTaper = 0.0;
    }
    // A switch and not the end of a slider: no Streak length means no trail
    // at all, because its short end is the SHORTEST streak.
    if (v.id == kStreaks && v.value == 0.0) s.trailFilm = 0.0;
  }
  return s;
}

double StreakLengthOfThickness(double t) {
  const double v = 50.0 - 3.0 * (t - 50.0);
  return v < 0.0 ? 0.0 : (v > 200.0 ? 200.0 : v);
}

std::vector<ControlValue> ShippedControls() {
  return std::vector<ControlValue>(std::begin(kShipped), std::end(kShipped));
}

Settings ShippedSettings() { return FromControls(ShippedControls()); }

const std::vector<ControlLook>& ControlLooks() {
  static const std::vector<ControlLook> looks = {
    {"scale",
     "Global Scale",
     "one", "Scene",
     "How big all the water is against the object. Everything moves with"
         " it: the drops, the trails, the stipple, and the sizes at which "
         "water starts to slide and at which it lets go.",
     10, 1000, 10, true, "", {}},
    {"amount",
     "Amount",
     "one", "Water",
     "How many bodies of water are on the surface at once. More is "
         "denser rain and a slower plan.",
     0, 1500, 10, true, "", {}},
    {"radius",
     "Drop size",
     "one", "Water",
     "How big a drop is, in tenths of a millimetre. Bigger drops draw "
         "wider streaks, and they carry further before they bleed out, so "
         "the streaks get longer too.",
     3, 60, 1, true, "", {}},
    {"speed",
     "Global Time Scale",
     "one", "Scene",
     "How fast the whole thing runs. Below 1 is slow motion: the water "
         "behaves exactly the same, it just takes longer to do it.",
     0.1, 4, 0.1, true, "", {}},
    {"quality",
     "Density",
     "one", "Scene",
     "How finely the water is built. Lower is faster to play back, "
         "higher is for rendering. Below 15, straight and even stretches "
         "of a streak are built from fewer rings.",
     1, 400, 1, true, "", {}},
    {"adaptive",
     "Adaptive",
     "one", "Scene",
     "How far joined water is thinned where it is flat: fewer, larger "
         "triangles across a broad sheet, while its rims and curves stay "
         "fine. Only acts with Fuse on.",
     0, 100, 1, true, "", {}},
    {"softening",
     "Softening",
     "one", "Scene",
     "Smooths the whole water's mesh, as a smoothing deformer does: "
         "lumps, dents and hard edges melt away, while each body keeps its "
         "size, its place and its polygons. 0 is off; 100 is very smooth.",
     0, 100, 1, true, "", {}},
    {"embed",
     "Embed (mm)",
     "one", "Scene",
     "How deep the underside of the water reaches into the object, in "
         "millimetres, so a renderer with refraction never finds the two a "
         "hair apart. Never deeper than half the water's own width: a "
         "streak 1.5 mm wide goes 0.75 mm deep however high this is, and only "
         "big drops reach the full value. What stands above the surface does "
         "not change.",
     0, 40, 0.1, true, "", {}},
    {"bigsurface",
     "Mode",
     "one", "Scene",
     "Standard plans the whole object. Big Surface plans one strip of each "
         "flat stretch of a big still object, a wall, a roof, a slope, and "
         "copies it across, so dense rain on many square metres plans in a "
         "fraction of the time and the cache stays small. The rest of the "
         "object is planned as ever, and water still grows as it runs down. "
         "On a moving object nothing is copied.",
     0, 1, 1, true, "choice", {"Standard", "Big Surface"}},
    {"permetre",
     "Amount per m\xc2\xb2",   // m squared, as UTF-8 bytes on every compiler
     "one", "Water",
     "How many bodies of water are on each square metre at once, in Big "
         "Surface in place of Amount, so the rain is as dense on a big object "
         "as on a small one.",
     0, 2000, 1, true, "", {}},
    {"tilewidth",
     "Tile width (m)",
     "one", "Scene",
     "How wide each copied strip is across the slope, in metres. Wider "
         "repeats less and plans more.",
     0.25, 10, 0.05, true, "", {}},
    {"variants",
     "Variants",
     "one", "Scene",
     "How many different strips are planned for each slope, each its own "
         "shower, so neighbouring strips differ. More repeats less and plans "
         "more.",
     1, 16, 1, true, "", {}},
    {"flatness",
     "Flatness",
     "one", "Scene",
     "How many degrees the faces of one flat stretch may differ by to be "
         "copied. A stretch has to lie in one plane as well.",
     0, 30, 0.5, true, "", {}},
    {"tileoutput",
     "Output",
     "one", "Scene",
     "Instances hands each strip out once and places it where it is copied, "
         "light on memory for big objects. Geometry hands every copy out as "
         "triangles of the water, as Standard does.",
     0, 1, 1, true, "choice", {"Instances", "Geometry"}},
    {"showzones",
     "Show zones",
     "one", "Scene",
     "Draws the border of each zone that is copied in the viewport, so you "
         "see what Big Surface tiles and what it plans in full.",
     0, 1, 1, true, "check", {}},
    {"joinwater",
     "Fuse (mm)",
     "one", "Scene",
     "Where two streaks or drops overlap they are drawn as one body of "
         "water, with a rounded fillet of this radius where they meet, so a "
         "renderer with refraction finds no surface inside the water. 0 "
         "draws each on its own, overlapping.",
     0, 3, 0.1, true, "", {}},
    {"joindetail",
     "Fuse resolution",
     "one", "Scene",
     "How finely Fuse rebuilds the water, in per cent: 200 builds it "
         "on a grid half as wide, sharper and slower with more polygons; 50 "
         "on one twice as wide, softer and faster. 100 is a fifth of a "
         "drop's radius.",
     25, 400, 5, true, "", {}},
    {"head",
     "Head swell",
     "two", "Drops",
     "How far back along its own trail a drop swells. This is the "
         "difference between a ball stuck on a stick and a teardrop.",
     10, 2000, 10, true, "", {}},
    {"warmup",
     "Warmup",
     "one", "Scene",
     "How long it has already been raining when frame 0 starts, so "
         "nothing grows in from nothing. Water gathering on flat ground "
         "needs about thirty seconds of it.",
     0, 60, 1, true, "", {}},
    {"sourcesonly",
     "Sources Only",
     "one", "Scene",
     "On, only the flow sources give water: no rain, no condensation and no "
         "splashes of its own. Off, the rain and the sources together.",
     0, 1, 1, true, "check", {}},
    {"rain",
     "Growth",
     "one", "Scene",
     "How fast water that is standing still grows in the rain. At 0 a "
         "drop that stops is stopped for the rest of the shot. Keyed, it "
         "also sets how much new water arrives over the shot.",
     0, 40, 1, true, "", {}},
    {"wetdry",
     "Wet dries",
     "two", "Scene",
     "How long a place stays wet once the water on it has gone, in "
         "seconds. The ground stays dark well after a streak has dried or "
         "been taken",
     0, 60, 1, true, "", {}},
    {"wetreach",
     "Wet reach",
     "two", "Scene",
     "How far beyond the water the ground is wet, in per cent of the "
         "water's own width, fading out across it",
     0, 200, 5, true, "", {}},
    {"pickup",
     "Picks up",
     "two", "Drops",
     "How far a drop reaches to take in water already lying in its path."
         " Apart from drying out, this is the only thing that ever clears "
         "old water away.",
     0, 300, 5, true, "", {}},
    {"breakup",
     "Breaks up in air",
     "two", "Drops",
     "A body of water too big to hold together in the air, such as a puddle"
         " thrown off a turning wheel, breaks up into drops as it leaves the "
         "surface. Off, it falls as one ball.",
     0, 1, 1, true, "check", {}},
    {"standcap",
     "Tall water spreads",
     "two", "Drops",
     "No water stands taller than Depth, however steep the surface under it:"
         " more water spreads wider and flatter as a film, and no drop stands"
         " steeper than half a ball. Off, a big body on a slope is drawn as a"
         " dome.",
     0, 1, 1, true, "check", {}},
    {"streaklength",
     "Streak length",
     "one", "Water",
     "How far a drop runs before it has bled out into its own trail, so "
         "how long its streak can get. At the top a drop keeps nearly all "
         "its water and crosses the whole object. How long the streak stays "
         "one piece before it pinches into droplets is Breaks up after; for "
         "long unbroken streaks turn both up (200 and about 20 s).",
     0, 200, 1, true, "", {}},
    {"breakafter",
     "Breaks up after (s)",
     "one", "Water",
     "How long a fresh streak holds together before it pinches into a row "
         "of separate droplets, in SECONDS: at 24 frames a second, 1 is 24 "
         "frames. It starts where the drop passed, so the far end of a "
         "streak goes first. Thread by speed, in Advanced, lets fast drops "
         "hold longer and slow ones less. Streaks stay overrides it.",
     0, 30, 0.05, true, "", {}},
    {"streaksstay",
     "Streaks stay",
     "one", "Water",
     "Streaks that never break up, never get thinner and never dry: the "
         "drop keeps its water as it runs, so every streak is as wide at "
         "its far end as at the drop, and it stays where it was laid. The "
         "look of blood running down. Water crossing a streak passes over "
         "it and takes only condensation. Not how rain behaves, and the plan grows over the shot "
         "since nothing goes away.",
     0, 1, 1, true, "check", {}},
    {"fallingdrops",
     "Drops let go",
     "one", "Water",
     "Drops that let go of an overhang or run off an edge and fall. Off, "
         "nothing falls: such a drop shrinks away where it hangs instead, "
         "so the object keeps only its streaks, drops and condensation, and nothing "
         "lands or splashes below it.",
     0, 1, 1, true, "check", {}},
    {"drytops",
     "No water on flat tops",
     "one", "Water",
     "No water forms where the surface faces straight up, within 10 "
         "degrees: no raindrops or splashes land there and nothing lying "
         "there is fed by the rain, so the water forms on the walls and "
         "slopes. Condensation still lies there. Water running onto a flat "
         "top from elsewhere stays water.",
     0, 1, 1, true, "check", {}},
    {"runspeed",
     "Run speed",
     "one", "Water",
     "How fast water runs down the surface, in per cent: 200 runs about "
         "twice as fast, 50 half as fast. Unlike Global Time Scale, only the running "
         "changes: falling drops, splashes and everything else keep their "
         "pace. Faster water also leaves the object sooner.",
     25, 400, 5, true, "", {}},
    {"gripvary",
     "Grip varies",
     "one", "Water",
     "How much drops differ in how well they cling, in per cent. At 0 "
         "every drop of a size lets go at the same steepness, so on a round "
         "object the drips all start at one line. Higher, some drops let go "
         "sooner and others run on further underneath before they drip.",
     0, 100, 1, true, "", {}},
    {"streakheight",
     "Streak height",
     "one", "Water",
     "How tall a streak stands off the surface, in per cent: lower is a "
         "flatter film, higher a fuller rivulet. The drop at its head keeps"
         " its own height, and the beads a streak breaks into are as flat "
         "as the streak. Only the look changes, not where the water runs.",
     10, 300, 5, true, "", {}},
    {"streakheightvary",
     "Height varies",
     "one", "Water",
     "How much streaks differ in height, in per cent. At 0 every streak "
         "stands at Streak height; at 50 each one stands somewhere between "
         "half of it and all of it, its own amount in every frame.",
     0, 100, 5, true, "", {}},
    {"streakwidth",
     "Streak width",
     "one", "Water",
     "How wide a streak and its drop are drawn, in per cent: lower is "
         "thinner, higher broader, at the height they stand. Lying drops "
         "and the beads a streak breaks into are as wide as the streak; "
         "hanging and falling drops keep their shape. Only the look "
         "changes, not where the water runs.",
     10, 300, 5, true, "", {}},
    {"streakwidthvary",
     "Width varies",
     "one", "Water",
     "How much streaks differ in width, in per cent. At 0 every streak is "
         "drawn at Streak width; at 50 each one somewhere between half of it "
         "and all of it, its own amount in every frame and apart from its "
         "height.",
     0, 100, 5, true, "", {}},
    {"streaks",
     "Leave streaks",
     "one", "Water",
     "Off leaves the drops and takes away every trail behind them. It is"
         " a switch and not the end of Streak length, because the short "
         "end of that slider is the shortest streak and not no streak at "
         "all.",
     0, 0, 1, false, "check", {}},
    {"taper",
     "Tail taper",
     "one", "Water",
     "How much narrower a streak is at its far end than where it was laid, "
         "in per cent: low, a long streak stays thick to its end; high, it "
         "runs out thin. How long it lasts is Breaks up after.",
     0, 95, 5, true, "", {}},
    {"traillife",
     "Dry out",
     "two", "Trail",
     "How long water lasts where no drop ever runs over it again, in "
         "SECONDS. It is not a length and turning it up does not make "
         "streaks longer: it makes old water lie about for longer. Above "
         "about the length of the shot nothing ever goes and every abandoned"
         " streak freezes; low down, the beads of an old trail wink out one "
         "after another in the order they were laid, which reads as a wave "
         "travelling along the old path. Both are wrong and neither is what "
         "this should be",
     1, 60, 1, true, "", {}},
    {"unfed",
     "Unfed",
     "two", "Trail",
     "How long water that nothing is feeding lasts, as a share of how "
         "long fed water lasts. At 100 an abandoned streak lasts exactly as "
         "long as any other water, which means it lies there unchanged for "
         "the rest of most shots. Lower and it thins away as a WHOLE while "
         "its links part, so it turns into droplets on the way out instead "
         "of winking out bead by bead",
     0, 100, 5, true, "", {}},
    {"ribbon",
     "Stays a ribbon",
     "two", "Trail",
     "How wet the ground must already be for a thread over it never to "
         "pinch at all. Above this a trail stays joined for as long as it "
         "lasts, which is what a rivulet is.",
     2, 100, 1, true, "", {}},
    {"threadspeed",
     "Thread by speed",
     "two", "Trail",
     "How much a streak's unbroken length follows how fast its drop "
         "runs. Slow drops leave a row of separate droplets sooner, fast "
         "ones a thread that holds longer before it beads. Drops halfway "
         "between Slow below and Fast above keep what Breaks up after gives "
         "them. At 100 a slow drop leaves droplets straight away. At 0 every"
         " thread holds for the same time.",
     0, 100, 1, true, "", {}},
    {"drawback",
     "Draws itself in",
     "two", "Trail",
     "How fast a trail nobody is feeding any more is pulled back into "
         "the drop at its front. The drop grows by exactly what it takes.",
     0, 300, 5, true, "", {}},
    {"vary",
     "Irregular",
     "two", "Trail",
     "How uneven a trail is, from evenly spaced beads all of one size up"
         " to a scatter. The gap and the size are jittered separately.",
     0, 90, 1, true, "", {}},
    {"look",
     "Look",
     "two", "Shape",
     "Which shape a streak is drawn in, from the plain lens the engine "
         "always built up to the shape measured off a material that is known"
         " to render well.",
     0, 100, 5, true, "", {}},
    {"pools",
     "Trail pooling",
     "two", "Shape",
     "How strongly a trail pools and thins along its length. At 0 it is "
         "an even width all the way back.",
     0, 200, 10, true, "", {}},
    {"headlength",
     "Head length",
     "two", "Shape",
     "How long the slug at the head of a streak is, against the length "
         "measured off the reference material.",
     20, 200, 10, true, "", {}},
    {"headspeed",
     "Shape by speed",
     "two", "Shape",
     "How much a running drop's shape follows how fast it goes. Slow "
         "drops are drawn as short round beads, fast ones as long pointed "
         "teardrops, as sliding drops are measured to look. At 0 every "
         "running drop has the same shape.",
     0, 100, 1, true, "", {}},
    {"speedslow",
     "Slow below",
     "two", "Shape",
     "The speed in millimetres a second below which a running drop "
         "counts as slow: drawn round, and with a thread that parts sooner "
         "when Thread by speed is on.",
     1, 200, 1, true, "", {}},
    {"speedfast",
     "Fast above",
     "two", "Shape",
     "The speed in millimetres a second above which a running drop "
         "counts as fast: drawn long and pointed, and with a thread that "
         "holds longer when Thread by speed is on.",
     2, 500, 1, true, "", {}},
    {"lean",
     "Leans downhill",
     "two", "Shape",
     "How much a drop leans the way it goes. A drop on a slope is fuller"
         " at its downhill front and thinner at its back, and a running "
         "drop's front is steeper, more so the faster it runs. Where it "
         "touches the surface does not move. At 0 every drop is symmetric.",
     0, 100, 1, true, "", {}},
    {"letgo",
     "Gentle parting",
     "two", "Shape",
     "How gently a streak lets go of a bead pinching off its end. At 0 "
         "the streak stays smooth up to the bead until the moment it parts "
         "and then snaps thin in one frame. Higher, it thins while the "
         "thread pinches instead, so the bead stands out on a thinning "
         "thread for a while and nothing jumps. At 100 it thins over the "
         "whole pinch.",
     0, 100, 1, true, "", {}},
    {"smoothing",
     "Smoothing",
     "two", "Shape",
     "How gradually a body of water is allowed to narrow along its own "
         "length. Higher blends a fat head into the thin trail behind it, so"
         " neither end reads as a bead on a stalk. 0 is off.",
     0, 100, 5, true, "", {}},
    {"joinends",
     "Thread ends",
     "two", "Shape",
     "How wide a streak stays where the thread has parted on one side. 0"
         " draws that end at the bare water in it, which is a bead on the "
         "end of a wide wet track; higher carries the track's own width into"
         " the end. 100 reads the two sides as equal.",
     0, 100, 5, true, "", {}},
    {"drip",
     "Hangs down",
     "two", "Shape",
     "How far a drop hanging underneath is drawn out into a pendant. On "
         "anything facing up or sideways this does nothing at all.",
     0, 300, 10, true, "", {}},
    {"hangpatch",
     "Contact width",
     "two", "Shape",
     "How wide the patch a heavy hanging drop wets is, against the "
         "drop's own radius. That is the lens you see at the top of it.",
     60, 300, 1, true, "", {}},
    {"hangpatchlight",
     "Contact width, light",
     "two", "Shape",
     "The same for a drop far from letting go. Below Contact width it "
         "makes a small drop a tighter lens than a big one.",
     40, 300, 1, true, "", {}},
    {"hangbelly",
     "Belly depth",
     "two", "Shape",
     "How far the belly of a heavy hanging drop sags below the contact, "
         "against the drop's own radius. At 0 the belly sits flush and you "
         "are left with the lens and a slight bulge; high enough and it "
         "necks off into two bodies.",
     0, 300, 1, true, "", {}},
    {"hangbellylight",
     "Belly depth, light",
     "two", "Shape",
     "The same for a drop far from letting go. The gap between the two "
         "is how much a drop changes shape as it fills.",
     0, 200, 1, true, "", {}},
    {"hangbellywide",
     "Belly width",
     "two", "Shape",
     "How wide the belly of a heavy hanging drop is, against the drop's "
         "own radius.",
     20, 200, 1, true, "", {}},
    {"hangbellywidelight",
     "Belly width, light",
     "two", "Shape",
     "How wide the belly is on a drop far from letting go. Below Belly "
         "width it makes a light drop a slimmer bulb than a heavy one.",
     10, 200, 1, true, "", {}},
    {"hangsink",
     "Sink in",
     "two", "Shape",
     "How far a hanging drop sits INTO the surface, as a share of its "
         "own height. At 0 it only touches, which reads as a ball stuck on; "
         "higher buries the lens and leaves the belly.",
     0, 45, 1, true, "", {}},
    {"mist",
     "Amount",
     "one", "Condensation",
     "The stipple of small droplets rain leaves everywhere. 0 takes them"
         " away entirely.",
     0, 40000, 500, true, "", {}},
    {"mistsize",
     "Size",
     "one", "Condensation",
     "How big one of those droplets is. Far below the size at which "
         "water would start to run, so a droplet stays where it lands until "
         "something picks it up.",
     1, 15, 1, true, "", {}},
    {"mistfalloff",
     "Rain shadow",
     "one", "Condensation",
     "How much the stipple gathers where rain can actually land. At 0 it"
         " lies evenly everywhere, including under an overhang; turned up, a"
         " wall gets about half as much as a top and an underside gets none.",
     0, 100, 5, true, "", {}},
    {"keepclear",
     "Keep clear",
     "one", "Condensation",
     "Condensation and loose beads never touch a streak or a drop: "
         "where water comes near one it is drawn smaller, just clear of it, "
         "and where water covers it, it is gone. For a renderer with "
         "refraction, which draws two touching bodies of one material wrong.",
     0, 1, 1, true, "check", {}},
    {"surface",
     "Unevenness",
     "two", "Surface",
     "How uneven the surface is, 0 being a mathematically perfect plane."
         " It both holds a drop back and pushes it sideways, which is what "
         "makes water wander instead of running straight down.",
     0, 100, 1, true, "", {}},
    {"surfacesteer",
     "Surface push",
     "two", "Surface",
     "How hard the unevenness of the surface pushes a running drop "
         "sideways, against gravity pulling it down. Above about half, a "
         "drop would be steered rather than fall.",
     0, 50, 1, true, "", {}},
    {"detail",
     "Fine detail",
     "two", "Surface",
     "How much fine detail rides on top of the big unevenness. One scale"
         " of bumps alone can only make one kind of movement, and a real "
         "wall has several.",
     0, 100, 1, true, "", {}},
    {"patchy",
     "Uneven wear",
     "two", "Surface",
     "How much that fine detail varies from place to place, so the wall "
         "has calm stretches and busy ones rather than the same texture "
         "everywhere.",
     0, 100, 1, true, "", {}},
    {"surfacefilm",
     "Patchy wetting",
     "two", "Surface",
     "How much the patches where drops stick harder also keep more of "
         "the water that runs over them, and the slippery patches less. "
         "Streaks run on thin over one patch and thick over the next, so the"
         " surface looks unevenly clean. At 0 the water leaves the same film"
         " everywhere.",
     0, 100, 1, true, "", {}},
    {"specks",
     "Specks",
     "two", "Surface",
     "Small spots on the surface, like dirt or limescale on glass, that "
         "a running drop is shoved round to one side of. This is what puts "
         "hard sideways kinks into a streak. How far apart they are in "
         "millimetres; 0 is none",
     0, 20, 0.5, true, "", {}},
    {"kink",
     "Speck kick",
     "two", "Surface",
     "How hard a speck shoves a drop sideways as it passes. Above 100 "
         "the drop is pushed more sideways than down for that moment, which "
         "is what puts hard kinks in a streak.",
     0, 1000, 25, true, "", {}},
    {"hollow",
     "Hollow",
     "two", "Surface",
     "How strongly water is drawn into a hollow and pushed off a ridge",
     0, 100, 1, true, "", {}},
    {"edgegather",
     "Gather",
     "two", "Surface",
     "How long an edge holds water before letting it move on, as a share"
         " of the size at which a hanging drop falls. At 100 an edge never "
         "lets go and water can only hang there until it drops off. Lower it"
         " and a drop gathers on the edge, then moves on: along the edge "
         "where that pulls harder, or round it and on down the surface",
     0, 100, 5, true, "", {}},
    {"poolstand",
     "Depth",
     "one", "Water",
     "How deep water can stand before it spreads out flatter instead: no "
         "drop stands taller than half of it. 140 is the physical value for "
         "water; lower makes big drops flatter, higher lets them stand up as "
         "domes.",
     10, 400, 10, true, "", {}},
    {"levelrunoff",
     "Runs off level tops",
     "two", "Surface",
     "Water that has grown too big to stay on a level or nearly level top "
         "runs to the nearest edge and over it, down the side. Off, such a "
         "top keeps every drop that lands on it and they pile up there. A "
         "hollow keeps its water either way.",
     0, 0, 1, false, "check", {}},
    {"overflow",
     "Overflow",
     "two", "Surface",
     "How hard water pours off ground that cannot hold it. A body lying "
         "on a shelf or in a hollow too small for it runs out over the "
         "lowest point of the rim instead of growing where it lies. Small "
         "drops still cling. 0 is off and is what the engine did before this"
         " existed.",
     0, 100, 5, true, "", {}},
    {"fill",
     "Fill",
     "two", "Surface",
     "How much of the rain falling into a hollow runs down to the water "
         "lying at its bottom. At 100 all of it arrives, and a bowl fills "
         "until it runs over its lowest rim. At 0 still water gets only the "
         "rain that falls on it, which is what the engine did before this "
         "existed.",
     0, 100, 5, true, "", {}},
    {"steady",
     "Steadies",
     "two", "Surface",
     "How much the surface pushes back against the PULL on a drop rather"
         " than against the way it is already going. At 0 a slow drop "
         "zigzags every frame, because what it resists is frozen for a whole"
         " frame.",
     0, 100, 1, true, "", {}},
    {"steadyupto",
     "Steady up to",
     "two", "Surface",
     "The drop size at which the steadying stops being applied, against "
         "the average drop. Big drops never zigzag in the first place, and "
         "this is what leaves them their wander.",
     0, 250, 5, true, "", {}},
    {"cling",
     "Clings underneath",
     "two", "Surface",
     "How much the pull out of a surface eats into what is left to hold "
         "a drop from sliding along it. This is why water runs off an "
         "overhang sooner than off a wall.",
     0, 100, 1, true, "", {}},
    {"roughness",
     "Roughness",
     "one", "Surface",
     "How much the surface pushes a running drop around. 100 is the "
         "surface as it is; below that the water runs straighter, above it "
         "wanders and kinks more. It scales five things at once and the "
         "Advanced block still holds each of them.",
     0, 200, 5, true, "", {}},
    {"splashes",
     "Amount",
     "one", "Splashes",
     "How many raindrops land on the object and splash, as impacts a "
         "second on a square metre facing the open sky, 20 for every step of"
         " the slider. A wall gets half as many as a top, and an underside "
         "none. 0 is no splashes at all. A whole object takes at most 2000 a "
         "second, so a big ground plane stays light to plan.",
     0, 100, 1, true, "", {}},
    {"splashdroplets",
     "Droplets",
     "one", "Splashes",
     "How many droplets each crown throws from its spikes and at the "
         "moment of contact, in per cent of what the prototype threw.",
     0, 300, 5, true, "", {}},
    {"splashdropletsize",
     "Droplet size",
     "one", "Splashes",
     "How big the droplets a crown throws are, in per cent of their natural "
         "size for the raindrop; the crown and how many it throws stay as they"
         " are. Bigger droplets also land as bigger beads and streaks, and fly"
         " a little further.",
     25, 300, 5, true, "", {}},
    {"splashfalling",
     "Impact drop",
     "one", "Splashes",
     "Whether the drop coming in to land is drawn. It grows from nothing "
         "over the last few centimetres of its fall, so nothing pops in. "
         "Turn it off where the scene has rain of its own.",
     0, 1, 1, true, "check", {}},
    {"splashsmallest",
     "Smallest drop",
     "one", "Splashes",
     "The smallest raindrop, in tenths of a millimetre, and so the "
         "smallest crown. Below about a millimetre a drop throws no crown, "
         "only a low ring, so raising this to 15 or 20 gives fewer, bolder "
         "splashes.",
     5, 60, 1, true, "", {}},
    {"splashbiggest",
     "Biggest drop",
     "one", "Splashes",
     "The biggest raindrop, in tenths of a millimetre, and so the "
         "biggest crown: a crown is about eight of its drop across. Sizes "
         "run from Smallest drop to this, many small and few large.",
     5, 60, 1, true, "", {}},
    {"splashstay",
     "Beads stay",
     "two", "Splashes",
     "How long a droplet that landed lies as a bead before it has soaked"
         " away, in tenths of a second. It shrinks away over the last 0.3 s "
         "of that.",
     0, 60, 1, true, "", {}},
    {"splashduration",
     "Crown duration",
     "one", "Splashes",
     "How long a crown lives, in per cent of the life a real one of its "
         "size has: about 17 ms at a 4 mm drop, so at 24 fps a frame catches "
         "only some of them. Above 100 every crown rises and falls in more "
         "slowly, and its droplets leave from it later; at 250 a frame at 24 "
         "fps catches every big one.",
     100, 1000, 5, true, "", {}},
    {"splashnatural",
     "Natural crown",
     "two", "Splashes",
     "A crown as water makes one: an uneven, beaded rim, one side lower, "
         "and round fingers that lean out and rise each at its own time. Off, "
         "every crown is the same ideal shape. A natural crown has about "
         "three times the points.",
     0, 1, 1, true, "check", {}},
    {"splashstreaks",
     "Splash streaks",
     "two", "Splashes",
     "A splash droplet that lands at a flat angle smears into a short streak,"
         " its round head away from the impact and its tail towards it. Off, "
         "every droplet lies as a round bead.",
     0, 1, 1, true, "check", {}},
    {"smeartail",
     "Smear tail",
     "two", "Splashes",
     "How thick a splash streak's tail stays, in per cent of its head.",
     10, 100, 5, true, "", {}},
    {"smeartime",
     "Smear time",
     "two", "Splashes",
     "How long a landing droplet takes to smear out, in milliseconds.",
     1, 200, 1, true, "", {}},
    {"rimstreaks",
     "Rim streaks",
     "two", "Splashes",
     "As a crown falls in, its foot tears at its fingers into short tongues "
         "of water that slide out: a star of streaks round the impact.",
     0, 1, 1, true, "check", {}},
    {"splashstreakamount",
     "Amount",
     "one", "Splash streaks",
     "How many streaks a crown's foot tears as it falls in, in per cent of "
         "one at each of its fingers; above 100 the ground between them gets "
         "its share too.",
     0, 400, 10, true, "", {}},
    {"splashstreaklength",
     "Length",
     "one", "Splash streaks",
     "How long the splash streaks are, in per cent: a droplet landing flat "
         "and a streak the crown's foot tore alike.",
     10, 400, 10, true, "", {}},
    {"splashstreakwidth",
     "Thickness",
     "one", "Splash streaks",
     "How thick the splash streaks are, in per cent: a droplet landing flat "
         "and a streak the crown's foot tore alike.",
     10, 400, 10, true, "", {}},
    {"splashstayvaries",
     "Beads vary",
     "two", "Splashes",
     "How much each splash bead's and streak's own time differs from Beads "
         "stay, in per cent, so they dry one by one rather than all at once.",
     0, 95, 5, true, "", {}},
    {"splashtaken",
     "Taken by water",
     "two", "Splashes",
     "A splash bead or streak that running water crosses after it landed is"
         " taken up into it, as a trail's beads are. Off, it lies until it "
         "dries.",
     0, 1, 1, true, "check", {}},
    {"splashedge",
     "Streak edge",
     "two", "Splashes",
     "How sharply the surface has to fold, in degrees, for a splash streak to"
         " stop there instead of running over it. A cube's or a platonic's "
         "edges stop it; a smooth or scanned organic surface does not. 0 lets"
         " a streak run over every edge.",
     0, 90, 1, true, "", {}},
    {"splashclears",
     "Crown clears",
     "two", "Splashes",
     "A crown's foot sweeps away the condensation, the loose beads and the splash "
         "beads it passes over, each as its wall reaches it, and leaves a clean"
         " ring. Streaks and lying drops stay.",
     0, 1, 1, true, "check", {}},
    {"splashlanding",
     "Landing drops splash",
     "two", "Splashes",
     "A drop of the water falling onto the surface, off an overhang or "
         "thrown off something turning, throws a crown where it lands fast "
         "enough for a drop its size, as a raindrop does. It needs no rain "
         "there and takes nothing from Amount.",
     0, 1, 1, true, "check", {}},
    {"splashavoids",
     "Crown avoids water",
     "two", "Splashes",
     "No crown stands through water or in another crown: where a streak, a "
         "drop, a bead or a crown is while a crown would live, the raindrop "
         "splashes somewhere free instead. Off, a crown can stand through the "
         "water or the crown beside it.",
     0, 1, 1, true, "check", {}},
  };
  return looks;
}

std::vector<ControlValue> SourceOverrides(const Source& src) {
  std::vector<ControlValue> own;
  if (src.runSpeed >= 0.0) own.push_back({kRunSpeed, src.runSpeed});
  if (src.streakLength >= 0.0) own.push_back({kStreakLength, std::min(src.streakLength, 200.0)});
  if (src.streaksStay > 0.0) own.push_back({kStreaksStay, 1.0});
  return own;
}

std::vector<std::string> ControlIds() {
  std::vector<std::string> ids;
  for (const Control& c : kControls) ids.emplace_back(c.id);
  ids.emplace_back(kStreaks);
  ids.emplace_back(kRoughness);
  ids.emplace_back(kStreaksStay);
  return ids;
}

}  // namespace drippy
