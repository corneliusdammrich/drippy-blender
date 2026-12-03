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

// The controls every host shows, and the names and values every host hands
// out with the water. One list for all hosts, the user's rule since
// 2026-10-04: Blender and Houdini show what Cinema 4D shows, no Advanced
// control more. How a control looks (label, range, tooltip) is the engine's
// ControlLooks; how a host stores it is the host's.
#pragma once

#include "drippy.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace drippy::host {

enum class ExposedKind {
  Value,   // a number, in the control's own units
  Whole,   // a whole number
  Check,   // a tick box: the control's "on" value, or 0
  Choice,  // one of the names its ControlLook has, stored as 0, 1, ...
  Scene,   // a whole number the engine has no control for; the host applies
           // it itself (Seed into the settings, Subframes into the motion)
};

// Where a control stands on the tabs every host shows, as Cinema 4D's
// odrippy.res lays them out: Blender and Houdini build their panels from it,
// and c4d/tests/check_description.py holds the .res to it, so where a
// control sits is said once (the audit of 2026-11-24, F71).
enum class Section {
  Global,         // the Global tab, under Mode
  Meshing,        // Global's Meshing section
  BigSurface,     // Global's Big Surface section
  FluidTop,       // the Fluid tab, above its sections
  Fluid,          // the Fluid tab's own section
  Condensation,
  Splashes,
  SplashStreaks,
  Cache,
  WetSettings,    // Texture Bake's Wet Settings
};
constexpr int kSectionCount = 10;

// The name every host gives a section: a tab's or a heading's.
const char* SectionLabel(Section s);

// In which Mode a control is shown: Amount in Standard alone, Amount per m2
// and Big Surface's own in Big Surface alone, the rest in both.
enum class ShownIn { Both, Standard, BigSurface };

struct Exposed {
  const char* id;     // the engine's control id, or the scene value's name
  ExposedKind kind;
  Section section = Section::Global;
  ShownIn shown = ShownIn::Both;
  double opens = 0.0;   // Scene rows only
  // Shown as a percentage, as Cinema 4D shows it (UNIT PERCENT); the value is
  // the engine's either way.
  bool percent = false;
  // A Scene row's look, which no ControlLook has: its label, its tooltip and
  // the range it is held to, as Cinema 4D's odrippy.res holds it, so every
  // host shows the same (the audit of 2026-11-24, F115).
  const char* label = nullptr;
  const char* tip = nullptr;
  double min = 0.0, max = 0.0;
};

// Every exposed control, once, in the order Cinema 4D's tabs list them,
// section by section.
const std::vector<Exposed>& ExposedControls();

// The controls of section `s`, in their order.
std::vector<const Exposed*> InSection(Section s);

// Whether a host greys `id` out in Big Surface (the user, 2026-10-06: what
// stays must make sense for filling a big surface fast): what Big Surface
// does not do or ignores, Whole Surface, the splash streaks and the falling
// raindrop it does not draw, Join water and Adaptive; and two that are no
// control: "sources", the Sources tab's list, and "sourcemap", the Source
// map with its name. Every host the same; the values stay as they are.
bool OffInBigSurface(const std::string& id);
const std::vector<std::string>& OffInBigSurfaceIds();

// A control greyed out while another control holds a value, because it then
// does nothing: `id` while `by` is `is`, in the engine's units (a tick box 0
// or 1). Every host greys out by these and no rule of its own, beside Big
// Surface's (OffInBigSurface); a control under several is greyed out by any.
struct GreyRule {
  const char* id;
  const char* by;
  double is;
};
const std::vector<GreyRule>& GreyRules();

// Whether `id` is greyed out, `valueOf` giving any control's value by id.
bool GreyedOut(const std::string& id, const std::function<double(const std::string&)>& valueOf);

// A preset (Alex and the user, 2026-10-06, F10): a look an artist picks with
// one click, the value of every control of the look, so applying one sets
// the same water whatever was set before; the object's own values, its
// scale, seed, mode and sources, are not the look and stay.
struct Preset {
  const char* id;
  const char* label;
  std::vector<ControlValue> values;
};
// Water, what ships, and Blood: first values, to be dialled in by the user.
const std::vector<Preset>& Presets();

// What a control opens at: what ships (ShippedControls), or a Scene row's
// own value.
double OpensAt(const Exposed& e);

// How control `id` looks: its ControlLook, or for a Scene row one made of
// the row's own label, tooltip and range, a whole number in steps of 1; null
// for an id that is neither. What every host builds a control's field from;
// it lives as long as the program.
const ControlLook* LookOf(const std::string& id);

// The settings the controls make, on top of what ships, so a control not
// exposed stays at what ships; FromControls knows no seed, which is handed
// straight to the setting of that name, as the viewer does.
Settings SettingsFromExposed(const std::vector<ControlValue>& values, std::uint64_t seed);

// The controls of a Drippy object as a host reads them, each in the engine's
// units, and the scene's values: what every host makes its settings from, so
// the rule is said once (the audit of 2026-11-24, F74).
struct Values {
  std::vector<ControlValue> controls;
  std::uint64_t seed = 0;
  int subframes = 1;
  double fps = 24.0;
  int frameStart = 0;
  int frameEnd = 240;
};

// `valueOf` asked once for every exposed control, in the engine's units:
// the controls, and Seed and Subframes, the two scene values among them. The
// frames and the frame rate are the host's to set.
Values ValuesFrom(const std::function<double(const Exposed&)>& valueOf);

// The settings they make: what ships, the controls on top, the scene's
// values, and gravity in the object's space.
Settings SettingsOf(const Values& v, const Vec3& gravity);

// The same with the controls of `at` at their values there, the rest as `v`
// holds them: a bake's settings where a keyed control runs at another value
// than the one of the moment (BakeMotion::atControls).
Settings AtControls(const Values& v, const Vec3& gravity, const std::vector<ControlValue>& at);

// A flow source as a host shows it (the Cinema 4D Source tag and its entry
// in the Sources list; docs/superpowers/specs/2026-09-30-flow-sources-design.md):
// each value as Cinema 4D stores it, a percentage as a share (0.5 for 50).
// The most a flow source's Strength goes to, 1000 per cent of its Flow, in
// every host (Alex, 2026-10-06, F24; 200 per cent before).
constexpr double kSourceStrengthMost = 10.0;

struct SourceControls {
  bool stream = false;        // Mode: Drip or Stream
  double flow = 50.0;         // 0 to 100
  double strength = 1.0;      // its slider under the Sources list, 1 for 100 per cent
  double follows = 0.5;       // Follows track
  double spread = 1.0;
  double dropSize = 1.0;      // 1 to 2.5
  int startFrame = 0, endFrame = 1 << 30;
  int seed = 0;
  bool ownRunSpeed = false;
  double runSpeed = 1.0;      // a share; the engine takes per cent
  bool ownLength = false;
  double length = 200.0;      // Streak length, 0 to 200
  bool ownHeight = false;
  double height = 0.6;        // Streak height, a share
  bool ownWidth = false;
  double width = 1.0;         // Streak width, a share
  bool streaksStay = false;
  double cling = 0.0;         // Cling, a share (F23, 2026-10-06)
};

// The engine's source from them, with `strength` one value per triangle the
// host hands BuildMesh (1 where water comes out).
Source MakeSource(const SourceControls& c, std::vector<float> strength);

// Its own Streak height and Streak width, drawing only
// (FrameRequest::sourceStreaks), each -1 for the Drippy object's.
SourceStreak SourceStreakOf(const SourceControls& c);

// How a flow source's control is held and shown.
enum class SourceKind {
  Value,    // a number
  Whole,    // a whole number
  Check,    // a tick box, 0 or 1
  Choice,   // one of `labels`, stored as 0, 1, ...
  Frame,    // a frame; what it opens at is the host's scene's own
};

// One control of a flow source, as every host shows it: the one table of
// them, from which each host builds its fields, reads them and fills
// SourceControls, as ExposedControls is for the Drippy object's (the audit
// of 2026-11-24, F72).
struct SourceLook {
  // The key a host's list of sources holds the value under (the Drippy
  // Source node's detail dictionaries, a Houdini scene's cached geometry
  // keeps them, and the Blender module's), never renamed.
  const char* id;
  // Houdini's parameter of it, and Blender's property, both kept by every
  // scene saved and never renamed; null where it is `id`.
  const char* parm;
  const char* prop;
  const char* label;
  SourceKind kind;
  // The range as shown, a percentage in per cent.
  double min, max;
  // Shown as a percentage and held as a share (Cinema 4D's UNIT PERCENT).
  bool percent;
  const char* tip;
  // The tick box this value is greyed out without, an override's, or null.
  const char* onlyWith;
  // Under the Overrides heading.
  bool overrides;
  std::vector<std::string> labels;   // a Choice's names
  // Its value in SourceControls, as held.
  double (*get)(const SourceControls&);
  void (*set)(SourceControls&, double);
};
const std::vector<SourceLook>& SourceLooks();

// What it opens at as held: SourceControls' own default (a Frame's is the
// host's own scene's).
double SourceHeldOpens(const SourceLook& l);
// What it opens at as shown: a percentage in per cent.
double SourceShownOpens(const SourceLook& l);

// The controls from each row's value as held, `held` asked once a row of
// SourceLooks; the one reading every host makes of a source.
SourceControls SourceControlsOf(const std::function<double(const SourceLook&)>& held);

// A hash of every value of `c`, row by row of SourceLooks: what a host keys
// a source's controls with, so it follows the reader by construction (F50).
std::uint64_t SourceControlsKey(std::uint64_t h, const SourceControls& c);

// The Output switches every host shows (Alex, 2026-10-06, F20): each
// hands out kinds of water, all on as a new object opens; off, those kinds are
// left out of the frame before Join water joins the rest. Streaks carry the
// loose beads a streak leaves, Drops the running drops no streak follows,
// Splashes the incoming raindrops.
struct OutputSwitch {
  const char* id;      // the host's own name for it
  const char* label;
  std::uint32_t kinds; // a bit per WaterKind
};
constexpr int kOutputSwitchCount = 6;
extern const OutputSwitch kOutputSwitches[kOutputSwitchCount];
// The kinds left out by the switches that are off: `on(k)` says whether
// switch k of kOutputSwitches is on.
std::uint32_t HiddenKinds(const std::function<bool(int)>& on);

// How many kinds of water there are (WaterKind), the size of every list by kind
// below and in a host: one number, so a kind added is added everywhere (the
// audit of 2026-11-24, F143).
constexpr int kKindCount = kWaterKinds;
// The name a selection or group of each kind of water opens with, by
// WaterKind, lower case and one word each (the user, 2026-10-01); Mist's is
// condensation since 2026-10-06 (F06).
extern const char* const kKindNames[kKindCount];
// What they were called before 2026-10-01, for a scene saved then.
extern const char* const kKindNamesBefore[kKindCount];
// A host's parameter names of each kind, never renamed, so a scene keeps
// what it holds whatever the kind is called (Houdini's outgroupmist).
extern const char* const kKindIds[kKindCount];

// The age at which the Age map reaches 1.
constexpr double kAgeFull = 10.0;

// A value from 0 to 1 that stays with a number: the same drop the same value
// in every frame, neighbouring numbers far apart (the Drop ID map; a splash
// droplet's number is offset by 0x80000000, apart from the drops').
float DropValue(std::uint32_t id);

// How long the water at a point has lain, 0 fresh, 1 at kAgeFull seconds.
float AgeShare(double age);

}  // namespace drippy::host
