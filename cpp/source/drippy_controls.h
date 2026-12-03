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

// The controls a person sets, and the engine settings they make.
//
// A control is what an artist moves: Streak length, Roughness, Drop size, in
// the units a slider has. A setting is what the engine reads: the film left
// per metre, five separate numbers that make a drop wander, a radius in
// metres. The mapping between them used to live in the viewer's page as
// expressions, so a plugin would have had to say it all again; here it is
// said once, for the viewer, Cinema 4D and Blender alike.
#pragma once

#include "drippy_core.h"

#include <string>
#include <vector>

namespace drippy {

// One control at one value, by the id the viewer and a plugin use.
struct ControlValue {
  std::string id;
  double value;
};

// The settings these controls make, starting from `base`: a control not given
// leaves what `base` has. An id this does not know is ignored, and
// ControlIds says which it knows.
//
// Roughness multiplies the five surface controls it drives rather than
// replacing them, so at its opening value of 100 they are exactly what they
// were. Streaks off takes the film to nothing, whatever Streak length says.
Settings FromControls(const std::vector<ControlValue>& values,
                      const Settings& base = Settings());

// Every id FromControls knows, in the order it applies them.
std::vector<std::string> ControlIds();

// The Drippy object's controls a flow source takes its own of, as
// FromControls takes them: its Run speed and Streak length where it has its
// own, Streaks stay where it is on (Source); empty for none. Planning makes
// a source's own settings from these once, on top of the object's (the
// audit of 2026-11-24, F34). Its Streak height and Streak width draw
// only, and are handed with the frame (FrameRequest::sourceStreaks).
std::vector<ControlValue> SourceOverrides(const Source& src);

// What every control opens at for a customer: the look the user judged and
// signed off in the viewer on 2026-09-19, which a plugin starts from so that
// Cinema 4D looks exactly like the viewer.
//
// Not the same as the engine's own defaults in `Settings`, and deliberately
// so: those are what every measurement the project is held to is taken at,
// `--glitches`, `--pops` and the fingerprints, and moving them would take
// the calibration with them. Smoothing is the plainest case, 100 here and 0
// there. `viewer/test_controls.py` holds the viewer's own sliders to these.
std::vector<ControlValue> ShippedControls();

// The settings those controls make, which is what a plugin hands the engine
// before the artist has touched anything.
Settings ShippedSettings();

// How a control is shown: what the artist reads, where it sits, its tooltip,
// its range and step in the slider's own units, and for a tick box or a
// slider whose values have names, which. The viewer's panel is printed from
// these (`drippy_run --controlsjson`), and a plugin's interface files are to
// be made from them, so what a control says is said once, here: it lived
// only in viewer/controls.json, a copy the Cinema 4D and Blender interfaces
// would each have made again (the audit of 2026-09-24).
struct ControlLook {
  std::string id;
  std::string label;
  std::string tier;   // "one" on the front page, "two" in Advanced
  std::string group;
  std::string tip;
  double min = 0.0, max = 0.0, step = 1.0;
  bool hasRange = true;   // Streaks, a tick box with no range, has none
  std::string kind;       // "check" for a tick box, empty for a slider
  std::vector<std::string> labels;   // a name for each value, when it has
};

// For a host opening a scene saved on 2026-09-28 with Streak thickness,
// which stood in Streak length's place for a day: the same film running the
// other way, and this is the Streak length that leaves the same film.
double StreakLengthOfThickness(double t);

// One per control ControlIds knows, in the order the viewer lists them.
const std::vector<ControlLook>& ControlLooks();

}  // namespace drippy
