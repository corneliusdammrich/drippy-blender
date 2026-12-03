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

#include "drippy_host_controls.h"

#include <algorithm>

#include <string>
#include <utility>

namespace drippy::host {

const std::vector<Exposed>& ExposedControls() {
  using K = ExposedKind;
  using S = Section;
  constexpr ShownIn all = ShownIn::Both;
  constexpr ShownIn standard = ShownIn::Standard;
  constexpr ShownIn big = ShownIn::BigSurface;
  static const std::vector<Exposed> exposed = {
      // Big Surface (docs/superpowers/specs/2026-10-05-big-surface-design.md):
      // Mode on top of Global.
      {"bigsurface", K::Choice, S::Global},
      {"speed", K::Value, S::Global},
      {"scale", K::Value, S::Global, all, 0.0, true},
      {"seed", K::Scene, S::Global, all, 0.0, false, "Seed", "Another seed is another shower of the same rain.", 0.0,
       999.0},
      {"quality", K::Value, S::Meshing},
      {"softening", K::Value, S::Meshing, all, 0.0, true},
      {"adaptive", K::Value, S::Meshing, all, 0.0, true},
      {"joinwater", K::Value, S::Meshing},
      {"joindetail", K::Value, S::Meshing, all, 0.0, true},
      {"embed", K::Value, S::Meshing},
      {"tilewidth", K::Value, S::BigSurface, big},
      {"variants", K::Whole, S::BigSurface, big},
      {"flatness", K::Value, S::BigSurface, big},
      {"tileoutput", K::Choice, S::BigSurface, big},
      {"sourcesonly", K::Check, S::FluidTop},
      {"rain", K::Value, S::Fluid},
      // Amount per m2 stands in Amount's place in Big Surface.
      {"amount", K::Whole, S::Fluid, standard},
      {"permetre", K::Whole, S::Fluid, big},
      {"radius", K::Value, S::Fluid},
      {"streaks", K::Check, S::Fluid},
      {"streaklength", K::Value, S::Fluid},
      {"breakafter", K::Value, S::Fluid},
      {"streaksstay", K::Check, S::Fluid},
      {"fallingdrops", K::Check, S::Fluid},
      {"drytops", K::Check, S::Fluid},
      {"runspeed", K::Value, S::Fluid, all, 0.0, true},
      {"gripvary", K::Value, S::Fluid, all, 0.0, true},
      {"streakheight", K::Value, S::Fluid, all, 0.0, true},
      {"streakheightvary", K::Value, S::Fluid, all, 0.0, true},
      {"streakwidth", K::Value, S::Fluid, all, 0.0, true},
      {"streakwidthvary", K::Value, S::Fluid, all, 0.0, true},
      {"taper", K::Value, S::Fluid, all, 0.0, true},
      {"roughness", K::Value, S::Fluid, all, 0.0, true},
      {"poolstand", K::Value, S::Fluid},
      {"mist", K::Whole, S::Condensation},
      {"mistsize", K::Value, S::Condensation},
      {"mistfalloff", K::Value, S::Condensation},
      {"keepclear", K::Check, S::Condensation},
      {"splashes", K::Value, S::Splashes},
      {"splashdroplets", K::Value, S::Splashes, all, 0.0, true},
      {"splashdropletsize", K::Value, S::Splashes, all, 0.0, true},
      {"splashfalling", K::Check, S::Splashes},
      {"splashsmallest", K::Value, S::Splashes},
      {"splashbiggest", K::Value, S::Splashes},
      {"splashduration", K::Value, S::Splashes, all, 0.0, true},
      {"splashstreakamount", K::Value, S::SplashStreaks, all, 0.0, true},
      {"splashstreaklength", K::Value, S::SplashStreaks, all, 0.0, true},
      {"splashstreakwidth", K::Value, S::SplashStreaks, all, 0.0, true},
      {"warmup", K::Value, S::Cache},
      {"subframes", K::Scene, S::Cache, all, 1.0, false, "Subframes",
       "How often a moving surface is read per frame when it is baked.", 1.0, 8.0},
      {"wetreach", K::Value, S::WetSettings, all, 0.0, true},
      {"wetdry", K::Value, S::WetSettings},
  };
  return exposed;
}

const char* SectionLabel(Section s) {
  switch (s) {
    case Section::Global: return "Global";
    case Section::Meshing: return "Meshing";
    case Section::BigSurface: return "Big Surface";
    case Section::FluidTop: return "Fluid";
    case Section::Fluid: return "Fluid";
    case Section::Condensation: return "Condensation";
    case Section::Splashes: return "Splashes";
    case Section::SplashStreaks: return "Splash streaks";
    case Section::Cache: return "Cache";
    case Section::WetSettings: return "Wet Settings";
  }
  return "";
}

std::vector<const Exposed*> InSection(Section s) {
  std::vector<const Exposed*> out;
  for (const Exposed& e : ExposedControls())
    if (e.section == s) out.push_back(&e);
  return out;
}

const std::vector<Preset>& Presets() {
  static const std::vector<Preset> presets = [] {
    // What is the object's own and no part of a look.
    const std::vector<std::string> own{"scale",     "seed",      "subframes", "bigsurface", "permetre",
                                       "tilewidth", "variants",  "flatness",  "tileoutput",
                                       "sourcesonly"};
    Preset water{"water", "Water", {}};
    for (const Exposed& e : ExposedControls()) {
      if (e.kind == ExposedKind::Scene) continue;
      if (std::find(own.begin(), own.end(), e.id) != own.end()) continue;
      water.values.push_back({e.id, OpensAt(e)});
    }
    // Blood running down, as the look of the user's head scene: streaks that
    // stay and run slow and thick, no stipple and no splash. First values.
    Preset blood{"blood", "Blood", water.values};
    const std::vector<ControlValue> thick{{"streaksstay", 1.0}, {"runspeed", 50.0},  {"radius", 20.0},
                                          {"gripvary", 40.0},   {"taper", 20.0},     {"streakheight", 80.0},
                                          {"mist", 0.0},        {"splashes", 0.0},   {"fallingdrops", 0.0}};
    for (ControlValue& v : blood.values) {
      for (const ControlValue& t : thick) {
        if (v.id == t.id) v.value = t.value;
      }
    }
    return std::vector<Preset>{water, blood};
  }();
  return presets;
}

double OpensAt(const Exposed& e) {
  if (e.kind == ExposedKind::Scene) return e.opens;
  for (const ControlValue& v : ShippedControls()) {
    if (v.id == e.id) return v.value;
  }
  return 0.0;
}

const ControlLook* LookOf(const std::string& id) {
  static const std::vector<ControlLook> scene = [] {
    std::vector<ControlLook> rows;
    for (const Exposed& e : ExposedControls()) {
      if (e.kind != ExposedKind::Scene) continue;
      ControlLook look;
      look.id = e.id;
      look.label = e.label != nullptr ? e.label : e.id;
      look.tip = e.tip != nullptr ? e.tip : "";
      look.min = e.min;
      look.max = e.max;
      look.step = 1.0;
      rows.push_back(look);
    }
    return rows;
  }();
  for (const ControlLook& look : ControlLooks())
    if (look.id == id) return &look;
  for (const ControlLook& look : scene)
    if (look.id == id) return &look;
  return nullptr;
}

Settings SettingsFromExposed(const std::vector<ControlValue>& values, std::uint64_t seed) {
  Settings s = FromControls(values, ShippedSettings());
  s.seed = seed;
  return s;
}

Values ValuesFrom(const std::function<double(const Exposed&)>& valueOf) {
  Values v;
  for (const Exposed& e : ExposedControls()) {
    const double value = valueOf(e);
    if (e.kind != ExposedKind::Scene)
      v.controls.push_back({e.id, value});
    else if (std::string(e.id) == "seed") {
      // A double cast straight to an unsigned is undefined below 0 and past
      // its range, and MSVC and Apple Silicon part there: held to the seed's
      // range (0 up), then through ToInt64, as MSVC x64 makes it everywhere;
      // not a number is 0.
      const long long whole = ToInt64(value > e.max ? e.max : value);
      v.seed = whole > 0 ? (std::uint64_t)whole : 0;
    }
    else if (std::string(e.id) == "subframes")
      v.subframes = (int)value;
  }
  return v;
}

Settings SettingsOf(const Values& v, const Vec3& gravity) {
  Settings s = SettingsFromExposed(v.controls, v.seed);
  s.gravity = gravity;
  s.fps = v.fps;
  s.frameStart = v.frameStart;
  s.frameEnd = v.frameEnd;
  return s;
}

Settings AtControls(const Values& v, const Vec3& gravity, const std::vector<ControlValue>& at) {
  Values there = v;
  for (ControlValue& c : there.controls)
    for (const ControlValue& a : at)
      if (c.id == a.id) c.value = a.value;
  return SettingsOf(there, gravity);
}

Source MakeSource(const SourceControls& c, std::vector<float> strength) {
  Source s;
  s.strength = std::move(strength);
  s.mode = c.stream ? SourceMode::Stream : SourceMode::Drip;
  s.flow = c.flow * c.strength;
  s.followsTrack = c.follows;
  s.startFrame = c.startFrame;
  s.endFrame = c.endFrame;
  s.seed = (std::uint64_t)c.seed + 1u;
  s.spread = c.spread;
  s.dropSize = c.dropSize;
  // Its own of the Drippy object's values, in the controls' units.
  s.runSpeed = c.ownRunSpeed ? c.runSpeed * 100.0 : -1.0;
  s.streakLength = c.ownLength ? c.length : -1.0;
  s.streaksStay = c.streaksStay ? 1.0 : 0.0;
  s.cling = c.cling;
  return s;
}

SourceStreak SourceStreakOf(const SourceControls& c) {
  SourceStreak s;
  s.height = c.ownHeight ? c.height : -1.0;
  s.width = c.ownWidth ? c.width : -1.0;
  return s;
}

namespace {
// A whole number from a value a host hands in, held to an int's range: out
// of it, or not a number, the conversion is undefined (cpp/CLAUDE.md).
int WholeOf(double v) {
  if (!(v > -2147483648.0)) return v == v ? -2147483647 - 1 : 0;
  if (!(v < 2147483647.0)) return 2147483647;
  return (int)v;
}
}  // namespace

const std::vector<SourceLook>& SourceLooks() {
  using K = SourceKind;
  // In the order every host lists them, the Source tag's (tdrippysource.res),
  // with its strength first, which Cinema 4D shows under the Sources list.
  static const std::vector<SourceLook> looks = {
      {"strength", nullptr, "strength", "Strength", K::Value, 0.0, 100.0 * kSourceStrengthMost, true,
       "Its Flow scaled, as the slider under Cinema 4D's Sources list.", nullptr, false, {},
       [](const SourceControls& c) { return c.strength; }, [](SourceControls& c, double v) { c.strength = v; }},
      {"stream", "mode", "mode", "Mode", K::Choice, 0.0, 1.0, false,
       "Drip: a drop swells at the source, runs off when heavy enough, the next swells. Stream: drops come out "
       "one close behind another.",
       nullptr, false, {"Drip", "Stream"}, [](const SourceControls& c) { return c.stream ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.stream = v != 0.0; }},
      {"flow", nullptr, "flow", "Flow", K::Value, 0.0, 100.0, false,
       "How much water a second: in Drip how fast the drop grows, in Stream how many drops come out.", nullptr,
       false, {}, [](const SourceControls& c) { return c.flow; }, [](SourceControls& c, double v) { c.flow = v; }},
      {"follows", nullptr, "follows", "Follows track", K::Value, 0.0, 100.0, true,
       "At 0 its drops run as the rain's do; at 100 they keep to the wet track before them.", nullptr, false, {},
       [](const SourceControls& c) { return c.follows; }, [](SourceControls& c, double v) { c.follows = v; }},
      {"spread", nullptr, "spread", "Spread", K::Value, 0.0, 100.0, true,
       "How much of its polygons the water comes out of: at 0 the lowest one alone.", nullptr, false, {},
       [](const SourceControls& c) { return c.spread; }, [](SourceControls& c, double v) { c.spread = v; }},
      {"dropsize", nullptr, "drop_size", "Drop size", K::Value, 100.0, 250.0, true,
       "How big a drop grows at the source before it sets off.", nullptr, false, {},
       [](const SourceControls& c) { return c.dropSize; }, [](SourceControls& c, double v) { c.dropSize = v; }},
      {"cling", nullptr, "cling", "Cling", K::Value, 0.0, 100.0, true,
       "How far its water keeps to the surface rather than dripping off: at 100 it never lets go and runs on "
       "under an overhang, one streak from the source to its end; the look is the same otherwise.",
       nullptr, false, {}, [](const SourceControls& c) { return c.cling; },
       [](SourceControls& c, double v) { c.cling = v; }},
      {"start", nullptr, "start", "Start", K::Frame, 0.0, 0.0, false, "The frame water starts coming out.", nullptr,
       false, {}, [](const SourceControls& c) { return (double)c.startFrame; },
       [](SourceControls& c, double v) { c.startFrame = WholeOf(v); }},
      {"end", nullptr, "end", "End", K::Frame, 0.0, 0.0, false, "The frame it stops.", nullptr, false, {},
       [](const SourceControls& c) { return (double)c.endFrame; },
       [](SourceControls& c, double v) { c.endFrame = WholeOf(v); }},
      {"seed", nullptr, "seed", "Seed", K::Whole, 0.0, 999999.0, false,
       "Another seed is another run of drops from the same source.", nullptr, false, {},
       [](const SourceControls& c) { return (double)c.seed; }, [](SourceControls& c, double v) { c.seed = WholeOf(v); }},
      {"ownrunspeed", nullptr, "own_run_speed", "Own Run speed", K::Check, 0.0, 1.0, false, "", nullptr, true, {},
       [](const SourceControls& c) { return c.ownRunSpeed ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.ownRunSpeed = v != 0.0; }},
      {"runspeed", nullptr, "run_speed", "Run speed", K::Value, 25.0, 400.0, true,
       "Its own Run speed, apart from the Drippy object's.", "ownrunspeed", true, {},
       [](const SourceControls& c) { return c.runSpeed; }, [](SourceControls& c, double v) { c.runSpeed = v; }},
      {"ownlength", nullptr, "own_length", "Own Streak length", K::Check, 0.0, 1.0, false, "", nullptr, true, {},
       [](const SourceControls& c) { return c.ownLength ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.ownLength = v != 0.0; }},
      {"length", nullptr, "length", "Streak length", K::Value, 0.0, 200.0, false,
       "Its own Streak length, apart from the Drippy object's.", "ownlength", true, {},
       [](const SourceControls& c) { return c.length; }, [](SourceControls& c, double v) { c.length = v; }},
      {"ownheight", nullptr, "own_height", "Own Streak height", K::Check, 0.0, 1.0, false, "", nullptr, true, {},
       [](const SourceControls& c) { return c.ownHeight ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.ownHeight = v != 0.0; }},
      {"height", nullptr, "height", "Streak height", K::Value, 10.0, 300.0, true,
       "Its own Streak height, apart from the Drippy object's.", "ownheight", true, {},
       [](const SourceControls& c) { return c.height; }, [](SourceControls& c, double v) { c.height = v; }},
      {"ownwidth", nullptr, "own_width", "Own Streak width", K::Check, 0.0, 1.0, false, "", nullptr, true, {},
       [](const SourceControls& c) { return c.ownWidth ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.ownWidth = v != 0.0; }},
      {"width", nullptr, "width", "Streak width", K::Value, 10.0, 300.0, true,
       "Its own Streak width, apart from the Drippy object's.", "ownwidth", true, {},
       [](const SourceControls& c) { return c.width; }, [](SourceControls& c, double v) { c.width = v; }},
      {"streaksstay", nullptr, "streaks_stay", "Streaks stay", K::Check, 0.0, 1.0, false,
       "Its streaks never break up, thin, dry or draw back.", nullptr, true, {},
       [](const SourceControls& c) { return c.streaksStay ? 1.0 : 0.0; },
       [](SourceControls& c, double v) { c.streaksStay = v != 0.0; }},
  };
  return looks;
}

double SourceHeldOpens(const SourceLook& l) { return l.get(SourceControls()); }

double SourceShownOpens(const SourceLook& l) { return l.percent ? SourceHeldOpens(l) * 100.0 : SourceHeldOpens(l); }

SourceControls SourceControlsOf(const std::function<double(const SourceLook&)>& held) {
  SourceControls c;
  for (const SourceLook& l : SourceLooks()) l.set(c, held(l));
  return c;
}

std::uint64_t SourceControlsKey(std::uint64_t h, const SourceControls& c) {
  for (const SourceLook& l : SourceLooks()) {
    const double v = l.get(c);
    const unsigned char* b = reinterpret_cast<const unsigned char*>(&v);
    for (std::size_t k = 0; k < sizeof(v); ++k) h = (h ^ b[k]) * 1099511628211ull;
  }
  return h;
}

namespace {
constexpr std::uint32_t Bit(WaterKind k) { return 1u << static_cast<int>(k); }
}  // namespace

const OutputSwitch kOutputSwitches[kOutputSwitchCount] = {
    {"showstreaks", "Streaks", Bit(WaterKind::Run) | Bit(WaterKind::Bead)},
    {"showdrops", "Drops", Bit(WaterKind::Drop) | Bit(WaterKind::Running)},
    {"showhanging", "Hanging drops", Bit(WaterKind::Hanging)},
    {"showfalling", "Falling drops", Bit(WaterKind::Falling)},
    {"showcondensation", "Condensation", Bit(WaterKind::Mist)},
    {"showsplashes", "Splashes", Bit(WaterKind::Splash) | Bit(WaterKind::Raindrop)},
};

std::uint32_t HiddenKinds(const std::function<bool(int)>& on) {
  std::uint32_t hidden = 0;
  for (int k = 0; k < kOutputSwitchCount; ++k) {
    if (!on(k)) hidden |= kOutputSwitches[k].kinds;
  }
  return hidden;
}

const char* const kKindNames[kKindCount] = {"streaks", "drops", "hanging",      "puddles",  "running",
                                    "falling", "beads", "condensation", "splashes", "raindrops"};
const char* const kKindIds[kKindCount] = {"streaks", "drops", "hanging", "puddles",  "running",
                                  "falling", "beads", "mist",    "splashes", "raindrops"};
const char* const kKindNamesBefore[kKindCount] = {"Streaks", "Drops", "Hanging", "Puddles",  "Running",
                                          "Falling", "Beads", "Mist",    "Splashes", "Raindrops"};

float DropValue(std::uint32_t id) {
  std::uint32_t x = id * 0x9E3779B9u;
  x ^= x >> 16;
  x *= 0x85EBCA6Bu;
  x ^= x >> 13;
  x *= 0xC2B2AE35u;
  x ^= x >> 16;
  return (float)(x >> 8) / 16777216.0f;
}

float AgeShare(double age) {
  const double a = age / kAgeFull;
  return (float)(a < 0.0 ? 0.0 : (a > 1.0 ? 1.0 : a));
}

const std::vector<std::string>& OffInBigSurfaceIds() {
  static const std::vector<std::string> ids{
      // Planned no other way: it always rains on the whole surface, and no
      // flow source is planned (BuildPlan).
      "sourcesonly", "sources", "sourcemap",
      // Not drawn: a splash in Big Surface leaves no streaks and is not
      // shown coming in (TileSplashes).
      "splashfalling", "splashstreakamount", "splashstreaklength", "splashstreakwidth",
      // Not worth it: joined within each strip and cut at its column, open
      // where it is cut, and the slowest thing a frame can do.
      "joinwater", "joindetail", "adaptive"};
  return ids;
}

const std::vector<GreyRule>& GreyRules() {
  static const std::vector<GreyRule> rules = [] {
    std::vector<GreyRule> r{
        // Nothing a streak does without streaks.
        {"streaklength", "streaks", 0.0},
        {"streaksstay", "streaks", 0.0},
        {"breakafter", "streaks", 0.0},
        {"taper", "streaks", 0.0},
        // A streak that stays never breaks up.
        {"breakafter", "streaksstay", 1.0},
        // Adaptive thins joined water, and with Join water at 0 there is
        // none (Alex, 2026-10-06, F26: "it does nothing").
        {"adaptive", "joinwater", 0.0},
        {"joindetail", "joinwater", 0.0},
        // With Sources Only on only the sources give water, each with its
        // own Streaks stay (F16).
        {"streaksstay", "sourcesonly", 1.0},
    };
    // And everything only the rain makes (F15): no raindrops, so no
    // Amount, no Growth, no mist, no splashes, and nothing for No water on
    // flat tops to keep off.
    for (const char* id : {"rain", "amount", "permetre", "drytops", "mist", "mistsize", "mistfalloff", "keepclear",
                           "splashes", "splashdroplets", "splashdropletsize", "splashfalling", "splashsmallest",
                           "splashbiggest", "splashduration", "splashstreakamount", "splashstreaklength",
                           "splashstreakwidth"}) {
      r.push_back({id, "sourcesonly", 1.0});
    }
    return r;
  }();
  return rules;
}

bool GreyedOut(const std::string& id, const std::function<double(const std::string&)>& valueOf) {
  for (const GreyRule& r : GreyRules()) {
    if (id == r.id && valueOf(r.by) == r.is) return true;
  }
  return false;
}

bool OffInBigSurface(const std::string& id) {
  for (const std::string& k : OffInBigSurfaceIds()) {
    if (k == id) return true;
  }
  return false;
}

}  // namespace drippy::host
