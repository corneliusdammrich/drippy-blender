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

// Every setting, once: its name, how it goes with Scale, whether it moves the
// water or only how it is drawn, and the range a host may hand in.
//
// Scaling, the harness's flags, the viewer's allowlist and the checking of
// what a host hands in all read this one list. Each of them used to keep its
// own, and a setting said four times over is how one of them ended up doing
// nothing.
#pragma once

#include "drippy_core.h"

#include <cstdint>
#include <vector>

namespace drippy {

// When a value takes part: in planning where the water goes, or only in how
// it is drawn from the plan. A change to a Skin value needs no new plan.
enum class Stage { Plan, Skin };

struct SettingSpec {
  const char* name;  // the harness flag, without "--"
  // How it goes with Scale: as a length (1), as the square of one (2), or
  // not at all (0). A speed along the surface is a length a second.
  int power;
  Stage stage;
  // The range a host may hand in. Outside it the value is brought to the
  // nearest end; a value that is not a number at all takes the default.
  double lo, hi;
  double (*get)(const Settings&);
  void (*set)(Settings&, double);
};

const std::vector<SettingSpec>& SettingsTable();

// The entry with this name, or nullptr.
const SettingSpec* FindSetting(const char* name);


// The settings as splashes are planned from them: every setting they do not
// read at its default. Planned from this, splashes cannot read the water's
// settings, so a plan's splashes can be kept while the water is planned
// again whatever setting moved. TestSplashesReadOnlyTheirSettings holds that
// nothing splashes need was left out.
Settings SplashSettings(const Settings& s);

// Every setting the same, to the bit. What the skin drew for one set of
// settings may be kept and copied only while the settings are these.
bool SameSettings(const Settings& a, const Settings& b);

// Which water this engine plans, in every plan key. Raise it whenever a
// change moves a plan fingerprint: a plan kept beside a scene is shown for
// as long as its key matches, and without it a newer plugin showed an older
// build's water until a slider was touched (the review of 2026-09-24).
// fingerprints.py refuses to save a baseline whose plans moved while this
// stayed where it was.
//
// 2: mist no longer stops landing at the end of the range, and a droplet
// nothing picks up ends at a fixed far time rather than one past the range
// (2026-09-25).
// 3: the natural crown ships, its droplets leaving from its fingers
// (2026-09-26).
// 4: a finger leans no higher than it grows, so its droplets leave from
// another tip; a crown was thrown 35 km across the scene (2026-09-26).
// 5: a splash throws as many droplets as its crown is big, none from a
// drop of a millimetre (2026-09-26).
// 6: Crown duration, a setting at 1 that moves no water; but a plan file
// holds every setting by name, so every plan's bytes moved (2026-09-26).
// 7: a raindrop the water lands where rain reaches strikes as a splash, and
// the drop grows out of its crown's floor (2026-09-25, onto main 2026-09-26).
// 8 to 10: the wet spot, taken out again on 2026-09-27; 11 so no plan made
// with it is read back as one without.
// 12: splash droplets land as streaks, the crown's foot tears streaks, and
// running water takes them up; a plan's splash bytes moved (2026-09-27).
// 13: a splash streak stops at a fold, and Streak edge is a setting; a plan
// file holds every setting by name, so every plan's bytes moved (2026-09-27).
// 14: splash streaks ship at Thickness 50, the user's (2026-09-27).
// 15: a crown's foot sweeps the mist and loose beads it spreads over away;
// the plan carries what it swept (2026-09-27).
// 16: no crown stands through water, and Crown avoids water is a setting;
// a plan file holds every setting by name, so every plan's bytes moved
// (2026-09-27).
// 17: a crown asks room for its foot and the wall up to the water beside it,
// not for its whole reach, so big crowns find room again (2026-09-27).
// 18: Droplet size is a setting; a plan file holds every setting by name, so
// every plan's bytes moved, and no drawn frame (2026-09-27).
// 19: a raindrop turned away from water tries 256 dry places, not 16, so
// Amount holds as an object gets wet (2026-09-27).
// 20: water too big for one body sheds and breaks up (breakUp), a falling
// drop of the water that lands fast splashes (splashLanding), and three new
// settings are held by name (2026-09-27).
// 21: water stands on ground only where nothing beside it falls away, and
// what a spilling hollow keeps is up to its lip (2026-09-27).
// 22: a drop letting go falls from its middle and heads no trail, and no
// body grows past one and a half drops that drip (2026-09-28).
// 23: water a body sheds merges with what it touches at once (2026-09-28).
// 24: a drop lets go while its size eases between two, so a body shedding
// on an edge falls instead of growing there for good; Streaks stay's
// keepwater is held by name (2026-09-28).
// 25: a body sheds clear of itself and behind it when it runs, a body
// without the ground's lips to ask is capped as any, spares are eight times
// the rain's, a piece breaking up in the air grows out of the body, a fall
// eases to its size before it fades, and the plan counts what break-up did
// (2026-09-28).
// 26: a body sheds only while half a drop stays, a corner's row goes on
// out until it is clear of every body, and the drawing looks ahead as far
// as a thread's life says (2026-09-28).
// 27: Crown duration ships at 1000, the user's (2026-09-28).
// 28: level ground above a fall holds its drops again; only ground that
// stands higher than the point it is counted at is refused there (the
// user's cube_test_001, 2026-09-28).
// 29: the first round of the life cycle audit: no pool on an open slope,
// Streaks stay makes no water, a fall that splashes lands whole, glides and
// hanging drops keep their clock, shed drops reach as far as they are drawn,
// a splash droplet landing on a streak is taken (2026-09-28).
// 30: its second round: a hanging drop draws its thread back, a link holds
// at most a thread's life past its own, a drop squeezed onto a ridge runs
// along it, thrown and swept mist comes back, a landing resets shedding
// (2026-09-28).
// 31: the user's three calls on the life cycle audit: a bottom edge drips
// as an overhang does, rain lands and feeds where it reaches, a crown may
// stand on a streak older than 2 s (2026-09-28).
// 32: a crown is bent by a moving skin on its own clock, so its droplets
// leave as a stretched crown's do in slow motion (2026-09-28).
// 33: a bead drawn back already is passed over by a drop running past
// rather than asked for again; the water is the same to the bit, only the
// plan's count of refused takes moved (2026-09-28).
// 34: from the branch's review: rain on still water is asked again at each
// sample of a moving mesh, and a streak is fresh to a crown no longer than
// Breaks up after (2026-09-28).
// 35: a body hanging under a fold touches, and lets go, from where it is
// drawn hanging under the overhang (SeatOnFold) (2026-09-28).
// 36: a shed drop is not taken back by its body while it grows in and a
// while after, and a body far over the size sheds as many as it is over,
// up to sixteen a step (2026-09-28).
// 37: Grip varies ships at 25: each drop clings its own amount, so drips do
// not all start at one line (2026-09-28).
// 38: the audit of 2026-09-29: splash beads taken by water in the warmup,
// a raindrop born no bigger than a body may be, the plan stepped on the
// simulated clock and thread speed read on it, splashes held to 2000
// impacts a second.
// 39: Level runoff ships on: water too big for a level top runs to its edge
// and over (2026-09-29).
// 40: Streak height and Height varies, two drawing settings; no water
// moved, but a plan carries every setting by name (2026-09-29).
// 41: the lowest corner of a closed body is no hollow, so Fill no longer
// gathers a plank's rain into the drops on it; Puddles off as it ships
// (2026-09-29).
// 42: Embed, a new setting a plan carries by name; the underside of water
// 5 mm into the surface as it ships, at most half the water's width
// (2026-09-29).
// 43: Keep clear, mist and loose beads drawn just clear of lying water,
// on as it ships (2026-09-29).
// 44: a streak whose drop has gone keeps the drop's head and drains it
// over half a second, rather than losing it in a frame (2026-09-29).
// 49: Join water, a new drawing setting a plan carries by name; off as it
// ships, so no water moved (2026-09-30).
// 50: a plan says which sources' streaks stay (Plan::sourceStays, plan
// format 15); no water moved (2026-10-01).
// 51: Crown avoids water keeps crowns apart too: a raindrop whose crown
// would stand in another still alive falls elsewhere (2026-10-02).
// 52: a level top holds its water still: an open border is a lip at its own
// height rather than a fall, and Level runoff pushes nothing on a dead level
// top but a body whose rim reaches the edge; no fingerprint scene moved
// (2026-10-02).
// 53: a lying drop takes a quarter of the wobble, so drops of one width
// stand nearly one height; every skin moved, no plan (2026-10-02).
// 54: Adaptive, a new drawing setting a plan carries by name; it thins only
// joined water, off in every fingerprint scene, so no water moved
// (2026-10-02).
// 55: the pools taken out, with Puddle, Flat pooling and the full hollow:
// a plan names four settings fewer and keeps no hollow tally, so every plan
// fingerprint moved; with Puddles off, which ships, no water moved
// (2026-10-02).
// 56: the contact grid sized by the drops in it and its pairs taken in one
// order, so every plan with falls is another shower of the same rain; a
// plan knows its mesh's size and SplashImpact::footReach is gone (plan
// format 17); a still at Warmup 0 has water (2026-10-04).
// 57: a crown's foot reads no slope over a ring its walk could not
// lengthen, which set a crown's droplets off from 11 km away on the skull;
// skull-viewer and bowl-viewer moved (FootHeightAt, 2026-10-04).
// 58: splashes planned with fewer free raindrops where their crowns and
// streaks would stand more than about 2 million triangles in a frame
// (SplashShare, NextSplashShares since 66), so a kept plan of a big object is planned again; no
// fingerprint moved (2026-10-05).
// 59: Big Surface, seven new settings a plan carries by name, and a plan's
// tiles after its settings (plan format 18); every plan fingerprint moved
// with the names, no skin or attrs did, so no water moved (2026-10-05).
// 60: with Break up a body over what one may be takes nothing in, by a
// merge, a pickup or the rain, and one drawn down from a bigger size takes
// no rain until it is drawn at its own; a body on a level top had grown to
// 31 cm3 (Alex's scene, 2026-10-06). The three -viewer scenes moved.
// 61: Splashes and Falling drops off as they ship (the user and Alex,
// 2026-10-06); the three -viewer scenes moved.
// 62: No water on flat tops (dryTops, F17, 2026-10-06), a setting a plan
// carries by name; every plan fingerprint moved with the name, no skin or
// attrs did, so no water moved.
// 63: Join resolution (joinDetail, F05, 2026-10-06), a setting a plan
// carries by name; every plan fingerprint moved with the name, no skin or
// attrs did.
// 64: condensation lies on flat tops with No water on flat tops (the user,
// 2026-10-07); a plan kept with it on is planned again.
// 65: Softening (softening, the user, 2026-10-07), a setting a plan carries
// by name; every plan fingerprint moved with the name, no skin or attrs did.
// 66: the splash budget per tenth of a second (NextSplashShares, the audit of
// 2026-10-07, H4), so a plan to a frame draws the splashes a longer plan
// draws there; a big object's splashes are planned anew. splash-viewer's
// plan moved; Softening against a body's own point (H5), fuse-viewer's skin.
// 67: with Falling drops off a drop that would let go or run off an open edge
// shrinks away over spawnFade before its slot is handed on (the audit of
// 2026-11-24, F02), and a plan handed back keeps its crown sweep (F03); the
// five -viewer scenes with water moved, which ship Falling drops off.
// 68: a body too small to shed stops shedding and merges again (F15), a
// raindrop's cap is the world's gravity's (F16), thrown mist waiting for rain
// lands once it is back (F18), Breaks up after 0 still dries unfed trails
// (F79), a fall breaking up still fades out (F81), a fed drop's stretch ends
// where feeding does (F82); the -viewer scenes moved but tower-viewer.
// 69: splashes: a smear on a moving skin asks the skin's own normal (F04), a
// still of one frame has splashes (F19), a bead gone before its throw is not
// thrown (F23), a falling drop near a crown is measured in posed space (F88);
// no fingerprint scene plans splashes on a moving object, so none moved but
// with the version, and a kept plan with splashes is planned again.
// 70: Big Surface hands on only water that left its zone, not rain landed
// past it (F25); tower-viewer's Tile width fits, so it did not move.
// 71: a plan's fingerprint no longer holds the table of settings, so adding a
// setting moves no plan (the audit of 2026-11-24, F05); every plan hash moved
// once with it.
// 72: a Big Surface plan's strips and splashes go into its fingerprint as their
// content too, naming no setting (the final review of 2026-11-25); only
// tower-viewer's plan hash moved, its skin and attrs to the bit.
constexpr std::uint32_t kWaterVersion = 72;

// The splash stage's own version: raise it, not kWaterVersion, when a change
// moves only the splashes, so a plan kept beside a scene keeps its water and
// plans its splashes again (the audit of 2026-11-24, F05). The water key holds
// kWaterVersion, the splash key both. Under 1000.
constexpr std::uint32_t kSplashVersion = 1;

// Both as one number, which goes up when either does: what the harness's
// --waterversion prints and the fingerprint baseline keeps.
constexpr std::uint32_t kPlanVersion = kWaterVersion * 1000 + kSplashVersion;

// The part of a plan's key the settings make, over `table`: each Plan
// setting that differs from the engine's default, by name and value, and
// the seed. PlanKey reads it over SettingsTable; the tests over a table with
// a row taken out, which is a build that did not have that setting yet.
std::uint64_t PlanSettingsKey(const std::vector<SettingSpec>& table,
                              const Settings& s);

}  // namespace drippy
