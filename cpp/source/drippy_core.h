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

// The moving part: settings, one drop, the recorded plan, and the two entry
// points BuildPlan and EvaluateFrame.
//
// Units are SI everywhere: metres, kilograms, seconds. A 1.5 mm drop is
// 0.0015. This matters because the physics constants are real.
#pragma once

#include "drippy_math.h"
#include "drippy_mesh.h"

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

namespace drippy {

struct Settings {
  // How big all the water is, as a multiple. 1 leaves everything as written
  // below.
  //
  // It scales the WATER and never the object: drop sizes, the film, the
  // stipple, how far a bead is felt, the size of the unevenness, the noise on
  // the skin, and the two holds, so that the size at which a drop starts to
  // slide and the size at which one lets go move with everything else. A
  // surface stays whatever size it is.
  //
  // Times are left alone. Bigger drops run faster because they are heavier,
  // which is the physics doing its job, and Speed is the control for that.
  //
  // It is applied ONCE, with AtScale, to the settings as a whole before
  // anything reads them: both the plan and the skin read them, so a
  // multiplier hidden inside one of them would be missing from the other.
  // BuildPlan, PlanKey and SkinSettings apply it themselves, and AtScale sets
  // it back to 1, so a host that applies it first changes nothing.
  double scale = 1.0;

  int dropCount = 2000;
  double radiusMean = 0.0015;    // m
  double radiusSpread = 0.6;     // 0 = all identical, 1 = mean +/- mean
  Vec3 gravity{0.0, -9.81, 0.0};
  double holdCoeff = 0.05;       // N per metre of contact line
  // The surface keeps resisting once a drop is running, less than it did at
  // rest. Kaneda's alpha_d < alpha_s. Without it a drop that shrinks past the
  // sliding size would carry on for ever, because nothing would slow it down:
  // viscous drag alone only caps its speed, it never brings it to a stop.
  double holdDynamic = 0.7;      // fraction of holdCoeff while moving
  // How much that resistance pushes back against the PULL on a drop rather
  // than against the way it is already going, from 0 for entirely the latter
  // up to 1 for entirely the former. At 0 this does nothing at all.
  //
  // It exists because the latter swings. The direction a stretch of path
  // resists is frozen for the life of that stretch, and a stretch lasts one
  // step of the water's own clock, a thirtieth of a second, so the resistance
  // cancels whichever way the drop is going and leaves whatever part of the
  // pull was sideways to take over; on the next step that sideways direction
  // is the one being cancelled, and the drop is sent back. A negative
  // feedback with a step of delay always oscillates.
  //
  // Measured on the platonic object: a drop held a perfectly steady half a
  // millimetre a frame and turned 75 degrees on every one of them, and its
  // path turned LESS over six frames than over one, which is a pendulum and
  // not a meander. At 1 the same population turns 0.0 degrees a frame.
  //
  // The same arithmetic says why it was so violent. The sideways push is
  // about a tenth of gravity, worth seven degrees of lean; it only ever
  // reached seventy five because the resistance had cancelled nearly all of
  // gravity and left that tenth alone in the field. So the meander on the
  // wall today IS the swing, and turning this up takes both. What replaces it
  // is a lean worth exactly what Surface and its steer say it is.
  //
  // The swing is size selective by itself, because a drop is pulled by its
  // volume and held by its width: measured, small drops turn 38.7 degrees a
  // frame and big ones 3.8. So it is handed to the small drops, by size, with
  // holdSteadyUpTo below. A ramp on how near the balance a drop is, which is
  // the quantity that decides whether it swings at all, was tried first and
  // does not separate them: linear cures both and takes the big drops' gentle
  // wander with it, while squared and cubed cure neither.
  //
  // Not free, and not yet the default for that reason: it changes how readily
  // a drop parks, so it moves how much the rain carries the wall and how much
  // a drop clears as it goes.
  double holdSteady = 0.0;
  // The drop size at which it stops being asked for, as a multiple of the
  // mean drop. Below it a drop gets it in full, above it not at all, with a
  // short blend across so that a drop growing through the size does not step.
  // At 0 no drop is smaller than it and nothing gets it at all, whatever
  // holdSteady says.
  //
  // It has to be a switch and not a slope, and that is measured rather than
  // chosen. A swing is damped or it is not: asked for in proportion to how
  // near a drop stands to the balance, the cure at full strength took the big
  // drops' wander with it while a squared or cubed version of the same ramp
  // cured nobody at all. There is no half of this that buys half a result, so
  // the only useful curve is one that hands each drop the whole thing or none
  // of it.
  double holdSteadyUpTo = 1.0;   // multiples of radiusMean

  // How uneven the surface is, 0 being a mathematically perfect plane. One
  // control doing two jobs from one field: it varies how hard the surface
  // holds a drop, so some are pinned where others run, and its slope pushes a
  // running drop sideways, which is the meander. Glass is near zero, rough
  // plaster near one.
  double surface = 0.35;
  // The size of the features in that unevenness, in metres.
  double surfaceScale = 0.03;
  // How hard the slope of the field pushes, relative to gravity along the
  // surface. Above about a half a drop would be steered rather than fall.
  double surfaceSteer = 0.35;
  // How strongly water is drawn into a hollow and pushed off a ridge, as a
  // fraction of gravity along the surface.
  //
  // This is surface tension rather than gravity. A modelled groove already
  // channels water without it, because the pull along the surface points into
  // the groove from both flanks; what this adds is the part that works even
  // where gravity is not pointing that way. Its reach is the shape of the
  // mesh: the curvature of a polygonal surface sits on its creases, so the
  // pull is felt about one triangle out from a fold.
  double curveSteer = 0.0;
  // How much fine detail rides on top of the big features, from 0 for one
  // clean wave up to 1. A single scale can only make one kind of movement,
  // and a real drop does several: a long slow wave, a sudden short hook, and
  // stretches of both at once. This stacks smaller copies of the same field
  // on the big one to get them.
  //
  // It is not free. The path is replayed from a force that is held still for
  // a stretch, so a field that wiggles faster has to be cut into shorter
  // stretches, and the plan grows accordingly. Measured on the standard case
  // of 600 drops over 200 frames: 0 gives 99k segments in 432 ms, 0.5 gives
  // 111k in 538 ms, and 1.0 gives 145k in 631 ms.
  double surfaceDetail = 0.5;
  // How much the amount of that detail varies from place to place, from 0 for
  // the same texture everywhere up to 1. This is what gives the wall calm
  // stretches and busy ones instead of uniform wobble.
  double surfacePatchy = 0.7;
  // How much the same patches that grip harder also keep more of a passing
  // drop's water, and the slippery ones less: the film a drop leaves is
  // `trailFilm` times 1 + this times the character there. So a streak runs
  // on thin over one patch and thick over the next, in the patches that
  // already make drops stick and turn (Kaneda 1993, Jonsson). 0 leaves one
  // film everywhere, as before.
  double surfaceFilm = 0.0;

  // Specks: small spots scattered over the surface, like dirt or limescale on
  // glass, that a running drop catches on and is shoved round to one side of.
  // The smooth character above can only make a drop wander; a speck makes it
  // step sideways and carry on, which is the hard kink a real streak has
  // every few widths.
  //
  // How far apart they are, in metres. 0 is no specks at all, and nothing
  // about the plan changes.
  double speckSpacing = 0.0;
  // How far a speck reaches, in metres, on top of half the drop's radius.
  double speckSize = 0.0015;
  // How hard a speck shoves a drop sideways, as a multiple of gravity along
  // the surface. Above 1 the drop is pushed more sideways than down while it
  // passes, which is what makes the step read as a kink and not a bend.
  // This is for a drop of the mean size; a bigger one is shoved by the square
  // of how much smaller the mean is, because a speck catches a drop's edge and
  // gravity pulls its volume. Measured against the reference depth map, 4 mm
  // apart at 5 gives the same path angles: 11 degrees typically and 32 at a
  // kink, against 12 and 33.
  double speckStrength = 5.0;

  // How far a drop reaches to pick up water that is already lying there, as a
  // multiple of its own radius. This is the only thing that ever takes a bead
  // away, which is why a trail can simply be left to lie: nothing has to
  // guess how long water survives on a wall, the next drop along decides. At
  // 0 nothing is picked up and beads only ever expire by age.
  double trailPickup = 1.2;

  // The skin, all of it read only when something builds geometry.
  //
  // How finely everything is built, as a multiple. It scales the ring round a
  // cross-section, the rings that close an end, and how readily a length of
  // trail is cut into more pieces, so one number trades detail against how
  // much geometry a frame is. Measured at 250 drops: 1.0 is about 520k
  // triangles a frame, 0.6 about 210k, 0.4 about 120k.
  //
  // This is the control that decides whether a host can play the result back.
  double shapeQuality = 0.8;

  // How far a drop hanging underneath is drawn out into a pendant, as a
  // multiple of its own radius. On a surface that faces up or sideways this
  // does nothing: water there is held flat by its own surface tension and is
  // a lens. Underneath, surface tension is the only thing holding it on and
  // gravity pulls it into a bulb on a narrow neck, which is what a drip is.
  //
  // It blends with how far the surface has turned over, so an underside at
  // forty five degrees is half way between the two.
  double shapeDrip = 1.0;

  // The shape of a hanging drop, in units of the drop's own radius. It is two
  // blobs: a patch lying IN the surface at the contact, and a belly hanging
  // plumb below it. Each has a value for a drop about to let go and one for a
  // drop far from it, and the drop's own load picks between them, so a heavy
  // drop has the belly and a light one is almost all patch.
  double hangPatch = 1.27;            // how wide the patch is, about to drip
  double hangPatchLight = 0.40;       // and far from it
  double hangBelly = 0.23;            // how far the belly sags, about to drip
  double hangBellyLight = 0.19;       // and far from it
  double hangBellyWide = 1.00;        // how wide the belly is, about to drip
  double hangBellyWideLight = 0.10;   // and far from it
  // How far the whole drop sits INTO the surface, as a share of its own
  // height. At 0 its topmost point just touches and it stands proud, which
  // reads as a ball stuck on rather than as water wetting the surface.
  double hangSink = 0.40;

  // Whether a lens entirely inside another body is left out.
  //
  // It shows nothing from outside, but its surface is still there INSIDE the
  // water, and a shader that refracts draws every one of them: that is where
  // black edges and flicker come from. Measured at 250 drops it is 682 of
  // them a frame, worth 21k triangles, and finding them costs about 6 ms
  // against a 14 ms frame. Worth it for a render, worth turning off for a
  // preview.
  bool shapeCull = true;

  // How many segments go round a cross-section, at quality 1.
  int shapeSides = 10;
  // How many rings close each end. The cap is what makes a drop: it is a dome
  // of the radius recorded there, so where a run ends at a drop the cap is
  // the drop and nothing else has to be modelled.
  int shapeCapRings = 3;
  // How far the cross-section is squashed towards the wall, from 0 for a round
  // tube up to almost 1 for a smear. Water on a wall is a flattened lens held
  // by its contact angle; a round tube reads as wire and buries half of itself
  // in the surface.
  double shapeFlatten = 0.55;
  // How deep water can stand before it spreads out instead, as a multiple of
  // the size at which a hanging drop lets go (Depth): no body stands taller
  // than half of it, and the water it holds spreads it wider
  // (`standCap`, StandsNoTaller).
  //
  // A body of water has a maximum depth however wide it gets: gravity
  // flattens it as soon as it is deeper than the capillary length and it
  // goes sideways instead. A multiple of `DetachRadius`, which is already
  // the capillary length of water, 2.71 mm at the defaults, so this travels
  // with Scale and with grip. 1.4 is the physical value for water, from
  // 2 * Lc * sin(theta / 2) at a 90 degree contact angle.
  double poolStand = 1.4;
  // How irregular the skin is, as a fraction of the radius. It varies the
  // section and nudges it sideways, never along the wall normal: pushed along
  // the normal, which is what a displacer does, it would lift the water off
  // the wall in places and bury it in others.
  double shapeNoise = 0.3;
  // The size of that irregularity, in metres.
  double shapeNoiseScale = 0.01;
  // How much narrower a trail is at its far end than where it was laid, from
  // 0 for even all the way back up to 1. The width a trail is drawn at comes
  // from the drop that wetted it, and a drop is at its biggest when it sets
  // off, so left alone a streak is if anything WIDER at the top than at the
  // bottom. This is the knob that says otherwise.
  double shapeTailTaper = 0.6;

  // How fast the drawn surface of a body may narrow, as a fall in width per
  // unit of length along it. 0 is off, which is what it always did.
  //
  // This is the rule the whole mushroom head is a breach of: a rounded cap
  // closing a tube is as wide as the last section it sits on, so a section
  // much wider than the one behind it puts a bead on a stalk. Every cure
  // upstream of here was defeated by a later pass writing the width again -
  // the base section, the look's pools, the tail taper and the head's swell
  // each write it, so a limit applied at any one of them is undone by the
  // next. Applied to the finished cross-sections instead, nothing can come
  // after it.
  //
  // It is a dilation and never an erosion: it can only ever RAISE a section
  // towards a fatter neighbour, so a shape that already obeys the rule is
  // untouched and no peak is ever cut down. That is what keeps the look.
  // Left OFF. Turning it up cures the mushroom heads and breaks the rule that
  // the surface may not jump, and the two are governed by the same reach: see
  // the curve at the foot of
  // docs/superpowers/specs/2026-09-18-mushroom-heads.md.
  double shapeNarrow = 0.0;

  // How far back along its own trail a drop swells, as a multiple of its
  // width. This is the difference between a ball on a stick and a teardrop.
  // At 1 the drop is its own length and the trail steps out of it; at 20, the
  // default, the swell runs the whole length of a streak and the two are one
  // shape with no transition to find.
  double shapeHeadBlend = 20.0;

  // Which shape a streak is drawn in, from 0 for the lens this module has
  // always built up to 1 for the shape measured off a depth map that is known
  // to render well (`testfiles/streak_depth*.tif`). In between is a blend, so
  // the two can be compared on the same frame without a jump.
  //
  // At 1: a cross-section that rises from the wall at a slant and peaks off
  // centre instead of a lifted ellipse with vertical sides; a trail that
  // alternates between thin threads and wide pools at a rhythm fixed on the
  // surface; and a head drawn as a long slug with a narrow nose, widest well
  // behind the drop and tallest a little ahead of that. Only the skin changes:
  // where water goes is exactly what it was.
  double shapeLook = 0.0;
  // How strongly a trail pools and thins under `shapeLook`, as a multiple of
  // the measured amount. 0 leaves the trail an even width.
  double shapePools = 1.0;
  // How long the slug at the head is under `shapeLook`, as a multiple of the
  // measured length, which is about twelve times the head's width.
  double shapeHeadLength = 1.0;
  // How much a running drop's head follows its speed. Measured on sliding
  // drops (Podgorski 2001, Snoeijer 2007): slow, the outline is round;
  // faster, the rear draws out into a corner and then a point, while the
  // front stays round. Here that is the slug drawn shorter below `speedSlow`
  // and longer above `speedFast`. Needs the measured look, `shapeLook`, to
  // show. 0 draws every head alike, as before.
  double shapeBySpeed = 0.0;
  // How far a drop leans the way it goes. A drop on a slope meets the ground
  // steeper at its downhill front than at its uphill back (advancing and
  // receding angles, Kaneda 1993: 70 and 50 degrees about 60), so it looks
  // weighted downhill; a running drop's front is steeper than its back, the
  // more so the faster it goes. Where it touches the surface does not move,
  // only its top. 0 is the symmetric lens, as before.
  double shapeLean = 0.0;
  // How gently a streak lets go of a bead that is pinching off its end. The
  // union and Smoothing widen a thin thread up to a fat bead joined to it,
  // which is what cures a mushroom head, and while that is carried whole to
  // the frame the link parts, the thread falls back to its own width at once:
  // reported by the user as drop 10 on skull_over_platonic jumping at frame
  // 188. Above 0 the width is carried whole only while the link holds more
  // than this share of itself, and eases out below it, so the jump becomes a
  // few frames of the bead standing out as a bead on a thinning thread.
  // Measured on the wall with Smoothing on: 833 jumping cells at 0, 75 at
  // 0.03, 62 at 0.1, 0 at 1/3; the ends fatter than what they sit on 0 to 3
  // per cent at 0, 10 to 13, 14 to 21 and 26 to 28 per cent, and 33 to 35 at
  // 1, which is what they are without Smoothing. Drop 10 itself only stops
  // jumping at 1: its skin 669, 838, 402 mm2 over frames 186 to 188 at 0,
  // 542, 663, 385 at 1/3 and 454, 448, 365 at 1. It is the either-or of
  // Smoothing, a fat end or a jump, and which the user wants is his to say.
  // 0 is as before.
  double shapeLetGo = 0.0;
  // How tall a streak stands off the surface, as a share of what it would
  // be: below 1 a flatter film, above it a fuller rivulet. Its head, the
  // drop, keeps its own height and the streak grows into it through the
  // slug, and a bead left when the streak breaks up is drawn as flat as the
  // streak it came from. Drawing only: where water goes does not change.
  double streakHeight = 1.0;
  // How much that differs from drop to drop: each drop's streak stands at
  // streakHeight times 1 - streakHeightVary * u, u its own number from 0 to
  // 1, the same in every frame. 0 draws every streak alike.
  double streakHeightVary = 0.0;
  // How wide a streak and its drop are drawn, as a share of what they would
  // be: below 1 thinner, above it broader, at the height they stand. The
  // drop at its head, a drop lying or running on its own and the beads a
  // streak breaks into are as wide as the streak; a hanging and a falling
  // drop keep their own shape. No lying body stands steeper than half a
  // ball for it (NoSteeperThanHalfBall), so a narrowed drop at that limit
  // comes out a little wider and flatter. The wet map and Keep clear take
  // the width as drawn. Drawing only: where water goes does not change.
  double streakWidth = 1.0;
  // How much that differs from drop to drop: each drop is drawn at
  // streakWidth times 1 - streakWidthVary * u, u its own number from 0 to 1,
  // the same in every frame and apart from the one Height varies draws.
  double streakWidthVary = 0.0;
  // How deep, in metres, the underside of lying and running water and of
  // mist reaches into the surface, so a renderer never finds the water and
  // the object a hair apart (the user, 2026-09-29, for refraction in Octane).
  // Never deeper than half the water's own width, a half ball under it, so
  // it cannot come out of the object at an edge the water does not reach
  // over. The water above the surface is untouched. 0 is as before: a
  // quarter of the water's height (kUnderside).
  double embedDepth = 0.0;
  // Mist and loose beads drawn smaller where lying water comes near, just so
  // small that they no longer touch it, and gone where it covers them, so a
  // renderer with refraction never finds two bodies of one material inside
  // each other (the user, 2026-09-29). By how close the water is, not by
  // time, so it is a ramp wherever the water moves smoothly. Drawing only:
  // the water is planned as before. 0 is as before; 1 on.
  double keepClear = 0.0;
  // Touching bodies of lying and running water drawn as one (Join water):
  // each group of touching streaks and drops is drawn again whole as one
  // closed body on a grid in space, and the crease where two bodies meet is
  // rounded over this radius, in metres. For a renderer with refraction, which
  // draws every face of one body inside another (the user, 2026-09-30;
  // drippy_join.cpp). Drawing only. 0 is as before (the audit of 2026-11-24,
  // F105).
  double joinWater = 0.0;
  // How fine Join water rebuilds the water: its grid a fifth of a drop's
  // radius divided by this, so 2 is a grid half as wide, finer and slower,
  // and 0.5 one twice as wide (Alex, 2026-10-06, F05). Drawing only; 1 is
  // as before.
  double joinDetail = 1.0;
  // Big Surface (docs/engine/big-surface.md): a big still object planned as
  // strips copied across its flat stretches, the rest in full. 1 on, 0 the
  // object planned whole as before; on a moving object nothing is copied.
  double tiles = 0.0;
  // With Big Surface on, how many bodies of water a square metre holds at
  // once, in place of dropCount, which counts them on the whole object.
  double tilesPerM2 = 50.0;
  // How wide a strip is across the fall line, in metres of the object, not
  // of the water: Scale leaves it.
  double tileWidth = 1.0;
  // How many strips are planned for each slope, each its own shower.
  double tileVariants = 4.0;
  // How many degrees the faces of one flat stretch may differ by.
  double tileFlatness = 5.0;
  // Drawing only: the copies handed out as instances of each strip drawn
  // once (Frame::tiles) rather than as triangles of the surface.
  double tileInstances = 0.0;
  // Drawing only, read by a host: show where the object is copied.
  double showZones = 0.0;
  // How far joined water is thinned where it is flat (Adaptive): the grid's
  // triangles merged into fewer, larger ones wherever that moves the surface
  // by less than a share of the grid, so the rims and the curves stay as
  // fine as before and a broad sheet costs a fraction of them. 0 to 1;
  // drawing only. 0 is as before.
  double adaptive = 0.0;
  // How far the water's mesh is smoothed where it is drawn (Softening, the
  // user, 2026-10-07; SoftenSurface): lumps and creases melt, each body
  // keeping its water, its place and its triangles. 0 to 1; drawing only.
  // 0 is as before.
  double softening = 0.0;
  // Whether the rain gives water all over the object: raindrops, mist and
  // the rain's own crowns. 0 leaves only the water of the sources handed to
  // BuildPlan (docs/superpowers/specs/2026-09-30-flow-sources-design.md). 1 is as before.
  double wholeSurface = 1.0;

  // The stipple of small droplets rain leaves everywhere, whether anything
  // ran past or not. How many of them are on the surface at once.
  //
  // A separate population from the drops, and much cheaper, because one of
  // these has no path: it is a place, a size and a time, and it sits there
  // until a passing drop takes it or it dries. A drop needs a trajectory and
  // a slot in the plan, which is what Amount costs.
  //
  // Without it the only water on the wall is what something ran over, so a
  // wall reads as a few streaks on dry glass rather than as rain.
  int mistCount = 12000;
  // How big those droplets are, in metres. Far below the size at which water
  // starts to slide, or they would not be sitting there.
  double mistRadius = 0.00035;
  // How much the mist gathers where the rain can actually reach, from 0 to 1.
  //
  // At 0 it lies evenly over everything, undersides and sheltered corners
  // included. Turned up, it moves to the surfaces rain falls on: a face
  // pointing up gets the most, a vertical wall about half as much, and an
  // underside or anything under an overhang none at all. The Amount stays the
  // amount; it is moved, not taken away.
  //
  // Rain falls against gravity's direction. Shelter is asked of a small cone
  // of lines looking up rather than one, so the edge of an overhang's shadow
  // is soft rather than a ruled line.
  double mistFalloff = 0.0;
  // The beat a mist slot lands on, in simulated seconds. A droplet a drop
  // picks up is replaced on its slot's next beat, not at once: replaced at
  // once, three times as many landed a frame and the drops found more water
  // than the wall used to hold. 12 is the life mist used to have, so a slot
  // lands no more often than it used to and is empty for no longer.
  double mistRefill = 12.0;

  // Whether a fast moving surface throws its lying water off, 0 for no.
  //
  // A running drop has always felt the skin it is on, because the force it is
  // stepped with is world gravity less the skin's acceleration under it. Mist
  // and trail beads never moved at all: a droplet lay until a drop picked it
  // up and a bead until it dried. So a spinning wheel flung its drops away
  // and kept its stipple and its streaks, which is the wrong picture.
  //
  // There is no strength here and nothing to tune. A bead leaves at the first
  // moment its weight beats what the surface holds it by, which is the same
  // question a drop asks every step, so the size at which water flies off
  // travels with `edgeGrip` exactly as the size at which a drop drips does.
  // At the mist's own 0.35 mm that is 76 m/s2, and the spread of mist sizes
  // puts it between 47 and 190, so the coarse droplets go first.
  //
  // It costs nothing without a motion, and nothing on a sample where the
  // whole object accelerates less than the smallest droplet on it needs.
  // See docs/superpowers/specs/2026-09-20-thrown-off-water-design.md.
  double throwOff = 1.0;

  // Whether a drop falling off the object can come down on it again. A drop
  // that lets go falls whole, and where its fall meets the surface from its
  // own side it lands there and runs on as water on that surface: off a
  // brow onto a cheek, or off one object onto another joined with it. Once
  // it has passed below the object it fades out over `fallLife` as before.
  // Nothing to tune, like `throwOff`; at 0 every fall fades from the moment
  // it starts and passes through whatever is below, as it always did.
  // On an object that moves, it lands on the pose it meets, and only where
  // it is closing on it, so a drop thrown off a turning wheel is not caught
  // again by the tread it has just left.
  double landAgain = 1.0;

  // Whether a body of water more than one and a half times the size of a
  // drop that drips (DetachRadius, where the hold of a surface loses to the
  // weight) breaks up, as no such body holds together. On the surface it
  // sheds drops of that size at its downhill rim, or along an inside corner
  // as a row, a few a step, until it is one itself; in the air it breaks
  // the moment it leaves the surface into pieces that come out of it,
  // hidden inside it, and drift apart at the speed surface tension gives
  // drops their size. A paddle wheel's pocket of rain tipped over as one body
  // of 8 ml, 25 mm across, and fell as one ball, which read as gel (the
  // user's platonic_test_003, 2026-09-27). 0 keeps every body whole, as it
  // always was.
  double breakUp = 0.0;

  // Whether no body of water is drawn standing taller than water stands on
  // level ground, `poolStand` (Depth), whichever way the ground under it
  // faces: more water than a drop is spread wider and flatter, a film, and
  // never stands up as a dome. On a tilting paddle wheel a 12 mm body stood
  // 24 mm high on ground facing sideways and read as gel (the user's
  // platonic_test_003, 2026-09-27). Drawing only: the plan is untouched.
  // 0 draws a big body on a slope as the dome it always was.
  double standCap = 0.0;

  // How long it has been raining before the first frame, in simulated
  // seconds. The drops themselves are scattered over the wall at frame 0 and
  // already moving, but their TRAILS start from nothing, so without this the
  // first second or two is streaks growing in rather than rain that has been
  // going for a while. Lead time is planned and never drawn: it costs the
  // pass, not the shot.
  double warmup = 5.0;

  // How much the pull OUT of a surface eats into what is left to resist
  // sliding ALONG it, from 0 for two separate budgets up to 1 for one shared.
  //
  // There is one contact and it has one adhesion, and under an overhang that
  // adhesion is already busy holding the drop on at all, so there is less of
  // it left to stop the drop sliding. Water creeps along an underside and
  // then goes; it does not cling there exactly as hard as it would on a wall,
  // which is what it did before this existed.
  //
  // On a vertical wall the pull out of the surface is zero, so this can do
  // nothing there whatever it is set to.
  double holdCoupling = 1.0;

  // How fast a resting drop grows in the rain, in metres of radius a second.
  // This is what keeps the wall alive: a drop that has run out of water sits
  // and collects until it is heavy enough to go again. At 0 a drop that stops
  // is stopped for the rest of the shot.
  double rain = 8e-5;

  // How hard water pours off ground that cannot hold it, as a share of the
  // pull of the ground it pours onto.
  //
  // A resting body floods the ground under it, lowest first, with its own
  // water. Where that runs away over a lip before it is all used, the ground
  // cannot hold the body, and it feels the pull of the grade beyond the lip.
  // A drop is otherwise a point that asks which way the ground faces under it,
  // and on a level spot nothing pulls: reported on the skull as a drop 16 mm
  // across lying in an eye socket on a shelf that holds 6 mm3 before it spills
  // into the opening behind, growing for as long as it rained.
  //
  // The lip's pull is blended with the drop's own: all of it on level ground,
  // none of it where the ground under the drop is already as steep as the
  // grade beyond the lip, and only as far as that ground faces up. So a plain
  // slope, a wall and an underside are left exactly as they were, and pinning
  // still decides whether the pull moves anything, which is what keeps small
  // drops put. docs/superpowers/specs/2026-09-18-overflow-design.md has the two
  // forms that were built first and why they were wrong.
  // 0 never floods anything and is what the engine did before this existed.
  double overflow = 0.0;

  // How much of the rain falling into a hollow runs down to the water lying
  // at its bottom, as a share of it.
  //
  // A still body gets the rain on its own footprint, and nothing that falls
  // further up the hollow's sides: measured in a bowl, the body at its bottom grew from 5.3 mm to 5.7 in
  // two seconds while the drops running down to it lost nearly all their
  // water to trails on the way, and no pool ever formed. Rain on ground that
  // faces up runs downhill, so every point drains to a low point, and a body
  // lying in one gets the rain of everything that drains there, shared with
  // any other body lying in the same one.
  //
  // At 1 all of it arrives, which is the physical ceiling. The engine's rain
  // is heavy on purpose, so that drops are seen to grow, and a whole hollow
  // collecting it fills fast. 0 is what the engine did before this existed.
  double poolFill = 0.0;

  // How fast a trail that is no longer being fed is drawn back into the drop
  // at the front of it, in metres of trail a second.
  //
  // Water does not go anywhere on a wall. A drop stops, and the thread behind
  // it is no longer fed, so surface tension pulls it back along itself from
  // the far end and it ends up in the drop, which grows by exactly what the
  // thread was carrying. The mass is conserved bead by bead: what the drop
  // gains is what the trail loses.
  //
  // At 0 the trail is left where it lies until something runs over it, which
  // is what it did before this existed. The clock is still there underneath
  // as the backstop for ground nothing revisits.
  // 80 mm of thread a second: a hand's length of streak is gone in about a
  // second and a quarter, which reads as being pulled in rather than as
  // fading. Measured at 250 drops, it also puts 200 drops back in motion
  // against 167, because a drop that has taken its own thread is heavy
  // enough to set off again.
  double trailDrawBack = 0.08;   // m/s

  // How much easier a drop finds ground that water has already been over:
  // its hold is lowered by this share of the wetness where it stands. The
  // wetness is read from the beads laid around it (`BeadField`), not stored
  // per triangle, so it does not depend on how finely the mesh is cut. It
  // only affects how easily a drop moves, never where it is able to go (the
  // audit of 2026-11-24, F105).
  double wetSlip = 0.5;
  // How long wetness takes to fade, in simulated seconds.
  double wetLife = 6.0;
  // How far a bead makes its presence felt, in metres. This is the width of
  // a track: a drop passing within it is drawn onto one. Measured: it peaks
  // around here. Narrower and drops never feel each other, wider and every
  // track blurs into the next.
  double wetReach = 0.012;
  // How strongly it is drawn, as a fraction of gravity. Sideways only, and
  // scaled by how much wetter it is over there, both of which were learned
  // the hard way from the per-triangle attempt that had to be removed.
  double wetSteer = 0.6;
  // Viscous friction, kg/(s*m). The drag a drop feels grows with its radius
  // (Nakata et al. 2012), not with its volume, so this is per metre of radius
  // rather than an absolute figure. Getting that wrong makes terminal speed
  // scale with the cube of the radius instead of the square, and large drops
  // then rocket down the surface.
  double dragPerRadius = 1.65;   // kg/(s*m)
  double timeScale = 1.0;        // artist speed multiplier
  double fps = 30.0;
  int frameStart = 0;
  int frameEnd = 300;
  std::uint64_t seed = 1;

  // Merging. Drops that touch become one, the larger absorbing the smaller.
  bool merge = true;
  // Contacts are looked for once a step of the water's own clock, a
  // thirtieth of a simulated second, and judged over the whole step, so a
  // pair that crossed inside it is still found. Above zero, each step is cut
  // into this many; there is no control for it, and it is for tests.
  int mergeSteps = 0;          // 0 = one step a thirtieth of a second
  // A runaway guard, not a shaping control. Before trails existed it was
  // what stopped a drop growing for ever, set at the capillary length; now
  // the trail bleeds a drop as fast as it collects and growth settles on its
  // own at around 4 mm, so this sits far out of the way and should never be
  // what a result is shaped by.
  double maxRadius = 0.050;    // m

  // How long a merge takes to resolve visually, in simulated seconds.
  // Real coalescence at this scale takes milliseconds, so physically the
  // instant version is the correct one. This is a look control, not physics:
  // it only smooths what is drawn, never what the drop does. Zero reproduces
  // the instant behaviour exactly.
  // A blend has to be longer than the rhythm that starts it. Contacts are
  // resolved once a step, a thirtieth of a second, so every merge begins on a
  // step boundary, and one that lasts two steps reads as a jump however
  // smooth its curve is:
  // measured, the worst size change a frame is 1.39 at 0.08 s and 1.06 at
  // 0.12, against 1.18 back when contacts were resolved five times a frame.
  double mergeBlend = 0.12;    // s
  // Thickness of the film a running drop leaves behind, in metres. This one
  // number sets how far a drop gets before it stalls: the mass it loses per
  // step of travel is the film times the width it wets, which is its own
  // width, so the SQUARE of its radius falls linearly with distance and it
  // covers pi * (r0^2 - rSlide^2) / film before it stops. A drop's reach
  // therefore grows with the square of its size, without that being a rule
  // anywhere. Zero switches trails off.
  double trailFilm = 1.1e-4;     // m
  // Whether a drop keeps its own water as it lays its trail: the trail is
  // laid as thick as the film says, but the drop does not shrink by it, so
  // it runs on at its size until it falls off or is held, and the streak
  // behind it is as wide at its far end as at the drop. The look of blood
  // running down (Streaks stay, 2026-09-28). 0 is water that is conserved,
  // as it always was.
  double trailKeepsWater = 0.0;
  // Whether water that would leave the surface goes quietly instead: a drop
  // letting go of an overhang, or running off an open edge, shrinks away
  // where it stands rather than falling (Falling drops off, the user,
  // 2026-09-30). Nothing falls, so nothing lands and no landing splashes.
  // 0 falls, as it always did.
  double dripsVanish = 0.0;
  // How far apart beads are laid down, as a fraction of the drop's radius.
  double trailSpacing = 1.5;
  // How irregular the trail is, from 0 for evenly spaced beads of one size up
  // to 1. It jitters the gap and the size separately, so a wide gap does not
  // always mean a fat bead. Mass is still conserved exactly: whatever one
  // bead takes is missing from the next, which is also why turning this up
  // does not make a trail heavier or lighter, only less tidy.
  double trailVary = 0.82;
  // How long a bead lasts if nothing ever comes to take it, in simulated
  // seconds. This is evaporation, and it is the backstop rather than the
  // mechanism: what normally removes a bead is the next drop running over it.
  // It has to exist because a wall genuinely does fill up. On a busy wall the
  // pickup does almost all of it, measured at 92 per cent of beads taken and
  // 8 per cent expired; on a sparse one the traffic never revisits most of
  // the wall and this is what keeps the count bounded.
  //
  // A bead does not shrink over this time. It sits at the size it was laid
  // and then goes in a moment, because water on a wall does not deflate.
  double trailLife = 12.0;      // s
  // How long a fresh trail stays one piece before it pinches into beads.
  // Zero draws beads only, which is what there was before this existed.
  double filamentLife = 0.35;  // s
  // How wet a place has to be for a thread over it never to pinch at all.
  // Above this the trail stays joined for as long as it lasts, which is what
  // a rivulet is: too much water going over for a thread to break.
  double ribbonWetness = 0.11;
  // How much a thread's life follows its drop's speed. A slow drop's trail
  // breaks into droplets almost at once; above a speed a sliding drop leaves
  // a rivulet from its tip that holds before it beads (Podgorski 2001). The
  // life is filamentLife times 1 + this times (2 SpeedShare - 1), so a drop
  // halfway between speedSlow and speedFast keeps what Streak length gives
  // it, a slow one less and a fast one more. 0 is one life for every
  // thread, as before.
  double threadBySpeed = 0.0;
  // The speeds, in metres per displayed second, below which a running drop
  // counts as slow and above which as fast, for everything that goes with a
  // drop's speed. The median and the 90th percentile of the moving speed on
  // the flat wall at the shipped settings, 2026-09-24 (`--physics`); on the
  // skull most drops run slower, 5 and 30 to 90 mm/s.
  double speedSlow = 0.03;
  double speedFast = 0.1;
  // How a bead joined on one side only reads: 0 takes the weaker of its two
  // links, which is what there was, and 1 takes the mean of them.
  //
  // The weaker of the two is why the last bead of a run collapses to the
  // bare water in it: one of its links is gone, so the min is nothing
  // however whole the other one is. A bead with a live thread on one side
  // and nothing on the other is not a loose droplet, it is the bulb at the
  // end of a thread, and the mean says so. Both terms are ramps in time, so
  // either reading is continuous.
  double beadHalf = 0.5;
  // A segment carries one trajectory, worked out from the drop's size at its
  // start, and the readout replays exactly that. Shedding a trail changes the
  // size continuously, so the segment has to end once the size has drifted
  // this far, or what is read back stops matching what was simulated.
  // Smaller is more faithful at proportionally more segments.
  double trailMotionTolerance = 0.02;
  // The same idea for the heading: a segment carries the direction the
  // surface was resisting, and ends once the drop has turned this far from
  // it, in degrees. The error this allows is small, because the resistance
  // is a fraction of gravity and only its sideways part is wrong. Too tight
  // a value is expensive rather than wrong: steering turns a drop by more
  // than a couple of degrees over any stretch, so at 2.5 degrees every
  // stretch ended a segment and the plan grew eighty fold.
  double headingTolerance = 5.0;    // degrees

  // How far a surface may turn away from gravity, in degrees, before water
  // stops following it round and hangs on the corner instead. Zero switches
  // overhangs off and drops run round any fold, as they did before.
  double edgeAngle = 60.0;
  // How strongly a hanging drop is held, in newtons per square metre of
  // contact. Weight grows with the cube of the radius and this with its
  // square, so it fixes a SIZE at which a drip lets go rather than that size
  // having to be written down anywhere: r = 3 * grip / (4 * rho * g).
  // The default puts that size at the capillary length of water, 2.71 mm,
  // which is where surface tension stops being able to hold a drop up.
  double edgeGrip = 35.4;
  // How much that hold differs from drop to drop, so drops on one slope do
  // not all let go at the same line (the user, 2026-09-28, on a sphere with
  // Streaks stay, where every drop let go on the equator). Each drop's hold
  // for letting go is edgeGrip times (1 + gripVary) to the power of a number
  // from -1 to 1 of its own, and sliding may spend all of it but gripVary
  // times the square of another number from 0 to 1 of its own (GripOf).
  // Zero is the old plan.
  double gripVary = 0.0;
  // Whether water too big for level ground runs off at its edge (the user,
  // 2026-09-29): a body on a top too gentle for it to slide, and near the
  // size a body may be, feels that top tilted kRunoffTilt towards the
  // nearest place the ground falls away, so it runs there and over. Without
  // it such a body neither ran nor could grow: it shed pieces that sat too,
  // and a level top held every drop that landed on it (the life cycle audit
  // of 2026-09-28, finding 1). A level top that drains at its edge is no
  // hollow then either. Zero is the old plan.
  double levelRunoff = 0.0;
  // No water forms on a flat top (Alex and the user, 2026-10-06, F17): a
  // face looking up within kDryTopDegrees of straight up gets no rain, so no
  // raindrop lands there, no splash, and no still water there is fed; water
  // running onto it from elsewhere is still water. Condensation still lies
  // there (the user, 2026-10-07). A tick box; 0 is as before.
  double dryTops = 0.0;
  // How long an edge holds water before letting it move on, as a fraction of
  // the size at which a hanging drop lets go.
  //
  // ONE number for the whole of what an edge does, and it is a fraction of
  // another size rather than a force, which is the point. A force has to be
  // re-tuned for every object and every drop size, because holding grows with
  // the width and weight with its cube; a fraction of the size that falls
  // travels with all of them, so one setting reads the same on a windowsill
  // and on a boulder.
  //
  // It also makes the cycle certain instead of hoped for. Below 1 a drop is
  // free BEFORE it is heavy enough to fall, so a streak that stops at an edge
  // must become a drop, gather, and then move on again. At 1 it is never free
  // and can only hang there until it drops off, which is what an edge did
  // before any of this. At 0 an edge holds nothing and water runs round every
  // fold, which is what `edgeAngle` at 0 does by another route.
  //
  // That last sentence was written here before the code did it: until
  // 2026-09-20 the release was guarded on this being above zero, so 0 and 1
  // both meant an edge that never lets go, by two different routes. An artist
  // pulling Gather down to get less gathering got the most there is. The
  // guard is gone and 0 now means what this comment always said.
  //
  // The bottom of the range saturates and that is the physics rather than a
  // guard: at 0.25 a quarter of the size that drips is already smaller than
  // most drops arriving at an edge, so they are free the moment they get
  // there, exactly as at 0.
  //
  // Three separate controls stood here first, for holding, for creeping along
  // a fold and for crossing it, and they were the wrong shape: three numbers
  // describing one thing, none of them meaning anything on its own, and no
  // setting of them that was right on two objects.
  double edgeGather = 0.6;
  // How long a drop that has let go takes to fade out as it falls, in
  // simulated seconds, once it can land on nothing any more: it has passed
  // below the object. Until then it falls whole, and where its fall meets
  // the object it lands there and runs on.
  double fallLife = 0.7;

  // How long a drop takes to fade away and its replacement to appear, in
  // simulated seconds. Measured rather than chosen: at 0.08 s, which is two
  // frames at 30 fps, a drop was still a quarter of its size on its last
  // visible frame while the replacement was already visible somewhere else,
  // and two visible dots in two places read as one dot that moved sideways.
  // At 0.4 s what is left at the swap is smaller than an average bead, so it
  // is no longer the most visible thing on the wall.
  double spawnFade = 0.4;      // s

  // How long water that nothing is feeding lasts, as a share of how long fed
  // water lasts.
  //
  // A trail is water being topped up while its drop is ahead of it laying
  // more. Once the drop has gone, nothing tops it up and, on ground no drop
  // ever crosses again, nothing removes it either: measured on a skull, 278
  // of 317 streaks at the last frame had no drop and the water in them was
  // 11.35 s old at the median, on a shot of 6.67 s. Every one of those is a
  // streak lying there doing nothing.
  //
  // At 1 unfed water lasts exactly as long as fed water, which is what the
  // engine did before this existed. Lower and an abandoned trail thins away,
  // as a WHOLE rather than bead by bead: they are given one end between them
  // and one window to shrink over, so the trail gets thinner everywhere at
  // once and the links part along the way, which turns it into droplets while
  // it goes. Bead by bead was built first and it is the wave described above.
  double unfedShare = 0.45;

  // The wet map: how wet the object itself is where water has been, for a
  // host to darken and gloss it by. See drippy_wet.h. Both only change what
  // is read out, never the water.
  //
  // How long a place takes to dry once the water on it has gone, in
  // simulated seconds. The ground stays dark well after a streak has dried
  // or been taken, which is the point of the map.
  double wetMapDry = 10.0;
  // How far beyond the water the ground is wet, as a share of the water's
  // own width: water wets a margin round itself, and the map fades out
  // across it rather than stopping at a hard edge.
  double wetMapReach = 0.5;

  // Splashes: raindrops landing on the object, each a crown that rises and
  // falls back, droplets shed from its spikes, and those droplets lying as
  // beads until they soak away. A layer on top of the water: nothing here is
  // read by the water or writes into it, so the plan's drops, trails and
  // mist are identical with splashes on or off. See
  // docs/superpowers/specs/2026-09-21-splashes-design.md.
  //
  // How many land, as impacts a second on a square metre facing the open
  // sky. Rain reaches a face as it reaches the mist: a wall gets half as many
  // as a top, and an underside or anything under an overhang none. 0 is no
  // splashes at all, and is the engine's own default so that everything this
  // project measures is measured without them. A whole object takes at most
  // 2000 impacts a second (PlanSplashes).
  double splashAmount = 0.0;
  // How many droplets each crown throws, as a multiple of the prototype's.
  double splashDroplets = 1.0;
  // How big each droplet a crown throws is, as a multiple of the size the
  // prototype gave it for its raindrop; the crown and how many it throws
  // stay as they are. A bigger droplet also lands as a bigger bead or streak
  // and the air slows it less (the user, 2026-09-27).
  double splashDropletSize = 1.0;
  // Whether the raindrop coming in is drawn, 0 for no. It grows from
  // nothing over the last stretch of its fall, so nothing pops in.
  double splashFalling = 1.0;
  // The smallest and the biggest raindrop, in metres of diameter, and so the
  // smallest and the biggest crown: a crown is about eight of its drop across.
  // Sizes run between the two, many small and few large, as the prototype's
  // shower did. Below about a millimetre a drop throws no crown at all, only
  // a low ring. Set the wrong way round they are taken the right way round.
  double splashSmallest = 0.001;
  double splashBiggest = 0.0045;
  // How long a droplet that landed lies as a bead before it has soaked away,
  // in display seconds, shrinking over the last 0.3 s of it.
  double splashStay = 1.5;
  // Whether a crown is the natural one, 1, or the ideal one, 0: its rim
  // uneven and beaded, one side low, its wall rippled, and round fingers
  // leaning out, born each at its own time, in place of the spikes,
  // with the droplets leaving from them. Chosen by the user in
  // viewer/prototype_crown_shape.html on 2026-09-26. It costs a crown about
  // three times the points.
  double splashNatural = 0.0;
  // How many times its physical life a crown lives, 1 for the life a crown
  // of its size has: at 2 every crown rises, stands and falls in twice as
  // slowly, its droplets leaving from it at the same moments of its life,
  // and flying, landing and lying as real droplets do. The same at every
  // frame rate. A crown lives 17 ms at 4 mm, so at 24 fps a frame catches a
  // big one about four times in ten; the user asked for it on 2026-09-26.
  double splashDuration = 1.0;
  // A splash droplet lands as a short streak smeared away from its impact,
  // its round head out and its tail towards it, as long as it came in flat
  // (viewer/prototype_splash_streaks.html, signed off by the user on
  // 2026-09-27). 0 lays it as a round bead, as it always was.
  double splashStreaks = 0.0;
  double smearLength = 1.0;   // how far it smears, as a share of the look signed off
  double smearTail = 0.45;    // how thick its tail stays, a share of its head
  double smearTime = 0.015;   // how long the smear takes, physical seconds
  double smearWidth = 1.0;    // how thick a smeared streak is drawn, a share of its bead
  // And the crown's foot, as it falls in, tears at its fingers into short
  // tongues of water that slide out: a star of streaks round the impact.
  double rimStreaks = 0.0;
  double rimAmount = 2.0;     // how many, a share of one a finger
  double rimLength = 1.0;     // and how long and how big, as signed off
  double rimSize = 1.0;
  // How much each lying bead's own time differs from Beads stay, so they
  // dry one by one: 0 is every bead at Beads stay, as it always was.
  double splashStayVaries = 0.0;
  // A bead or streak a splash left is taken up by water that runs over it
  // after it landed, as a trail bead is. 0 leaves it lying.
  double splashTaken = 0.0;
  // How far the ground may fold, in degrees, before a splash streak stops at
  // it rather than running over it: the faces of an icosahedron meet at 42,
  // a scanned skull turns a few degrees over a millimetre however noisy its
  // triangles. 0 lets a streak run over every edge.
  double splashEdge = 30.0;
  // A crown's foot, spreading out, sweeps away the mist, the loose beads and
  // the splash beads it passes over, each as the wall reaches it, leaving a
  // clean ring under the crown (the user, 2026-09-27). 0 leaves them lying.
  double splashClears = 0.0;
  // No crown stands where water is drawn at any moment of its life: an
  // impact whose crown would reach a streak, a drop or a bead lying there
  // then is not made, and a drop the water lands there lands silently (the
  // user, 2026-09-27). 0 lets a crown stand through water.
  double splashAvoidsWater = 0.0;
  // A falling drop of the water that lands, off an overhang or thrown off a
  // wheel, splashes as a raindrop does where it meets the surface fast
  // enough: where its speed into the surface, less the surface's own, passes
  // the splash threshold of a drop its size, K = We^1/2 Re^1/4 above 57.7
  // (Mundo, Sommerfeld and Tropea 1995), which a 4 mm drop reaches at about
  // 1 m/s. It needs no rain where it lands, and takes nothing from Amount,
  // which is the rain's (the user, 2026-09-27). 0 lands every fall silently.
  double splashLanding = 0.0;
};

// One stretch of a drop's life on a single triangle. Everything needed to
// answer "where was it at time t" without replaying anything before it.
struct Segment {
  int tri = -1;
  // Which edge of `tri` the fold is, when `onEdge` below is set, and -1
  // otherwise. Carried rather than found again from the geometry. Next to
  // `tri` because it fits in the padding there: a segment is 250 thousand
  // times whatever it costs.
  int edge = -1;
  double t0 = 0.0;
  double t1 = 0.0;
  Vec3 p0;
  Vec3 v0;
  Vec3 vT;
  double tau = 0.0;
  double radius = 0.0;
  // Drawn radius at t1. Negative means constant, which is the usual case.
  // A merge or a respawn is the only thing that ramps it.
  double radius1 = -1.0;
  // True when the ramp above is an appearing or disappearing drop rather than
  // a drop that is merely changing size. Those fade along a cubic curve, and
  // the readout has to replay that curve rather than draw a straight line
  // between the ends: on a fade lasting a few frames the straight line was
  // 0.23 mm out on a 3 mm drop, which is a drop that is arithmetically gone
  // still being drawn. A cubic is straight in its own cube root, so replaying
  // it exactly costs one flag and no extra numbers.
  bool cubeRamp = false;
  // True when the WATER in this drop grows at a steady rate rather than its
  // radius doing so, which is what a drop collecting its whole patch of
  // ground does. The radius is then the cube root of a straight line, and a
  // straight line between the ends is 1.85 mm out at the middle on a drop
  // growing 1 mm to 8 mm, which is a whole small drop.
  //
  // A resting drop rests in ONE segment however long it sits, by design, so
  // ending the segment early is not available and the readout has to replay
  // the curve. `cubeRamp` wins where both are set: a fade is short and is
  // what it has always been.
  bool volumeRamp = false;
  // Set while a drop is on its way out, whether absorbed by another or run
  // off the surface. The glide needs no special case: it is a straight line,
  // which the trajectory below already expresses with a zero time constant.
  bool fading = false;
  // Set while a drop is falling free, having let go of an overhang. It is
  // off the surface, so `tri` no longer means anything for it.
  bool falling = false;
  bool resting = false;
  // True when this segment begins a replacement drop rather than continuing
  // the previous one. It is the one place a drop's path is allowed to jump.
  bool replaced = false;
  // Set while the water is ON a fold, whether it is running along one or
  // standing still on it. The skin needs it: on a fold the surface normal is
  // ambiguous, so the section has to sit on the bisector of the two faces
  // rather than on either one, and a drop drawn against one face has half its
  // lens hanging over the edge with nothing under it.
  //
  // Standing and running are told apart by `resting`, and the difference
  // matters: a test that says nothing is on a fold with edge running off
  // means nothing RUNS along one. Gathering on one happens at every setting.
  bool onEdge = false;
  // On a falling stretch: the drop let go because its weight beat what the
  // surface held it by, which is a drop hanging, and not because it ran off
  // an edge. It leaves its trail at once, even at the instant it lets go
  // where it still stands where it hung. See CollectRuns.
  bool letGo = false;
};
// The plan is mostly segments, a 103 MB plan at the standard case and a
// 158 MB scene for a default sphere baked over 60 frames: a field added here
// grows every plan, every baked scene and every Alembic file by its share.
// Measure the plan before raising this (the guard went with a pool test on
// 2026-10-02 and came back with the audit of 2026-10-04).
static_assert(sizeof(Segment) <= 128,
              "a segment grew: measure the plan before deciding that is fine");

// A drop of water left behind on the surface. It never moves: it sits where
// it was laid down and shrinks away. The chain of them behind a running drop
// is the streak, and the mass in them is exactly what the drop lost.
struct Bead {
  int tri = -1;
  // Which drop took this bead's water, or -1 while nobody has. Planning
  // bookkeeping: water is taken once, whether a drop ran over it or drew its
  // own thread back into itself. Next to `tri` because it fits in the
  // padding there.
  int takenBy = -1;
  Vec3 pos;
  double t0 = 0.0;      // laid down
  double t1 = 0.0;      // gone
  // The size it was laid at. What it is drawn at later is BeadSizeAt: this
  // size until it dries or is taken, and then down to nothing by t1.
  double radius = 0.0;
  // How wide the drop that laid this was. The water in a trail is a wetted
  // TRACK, as wide as whatever wetted it and only a film deep, not a thin
  // round thread: drawn from the volume alone a trail came out a sixth of the
  // width of the drop in front of it, and the drop read as a mushroom on a
  // stalk. Kept here because only the moment it was laid knows it.
  double track = 0.0;
  // The bead this drop laid just before this one, and how long the two stay
  // one piece. A thin thread of water is unstable and pinches into separate
  // drops, which is why a trail is beads at all; this is how long it takes.
  int prev = -1;
  // And the one after it, which is what lets a trail be walked from its far
  // end towards the drop. Only the drawing needs `prev`; drawing a trail BACK
  // needs to start at the end nothing is holding on to.
  int next = -1;
  double linkUntil = 0.0;
  // How long this bead takes to shrink away at the end of its life, or 0 to
  // take the plan's own figure.
  //
  // Water being TAKEN goes in a moment, which is what `beadAbsorb` is for: a
  // drop runs over a bead and the bead is gone. Water that nothing is feeding
  // any more is a different thing and looks wrong going the same way, because
  // the beads of an old trail then wink out one after another in the order
  // they were laid, and that reads as a wave travelling along the path the
  // drop took. The whole trail has to thin at once instead, which means one
  // window as long as the drying itself.
  double dryOver = 0.0;
  // When that drying ends, which is when the bead is gone unless a drop takes
  // it first. `t1` is where it goes; this is where it was going.
  double dryEnd = 0.0;
  // When a drop took this bead's water, read only while `takenBy` says one
  // did: display times are negative in the warmup. From here it goes from the
  // size it had to nothing by `t1`, whatever it was doing before, and until
  // here it was doing exactly that: a take rewrites what happens after it and
  // nothing before it.
  double takenAt = -1.0;
  // What its drawn size is multiplied by, the trail's variety. Rolled once,
  // when it is laid, from the drop that laid it and its number in that
  // drop's trail, or from its mist slot and landing: it used to be rolled
  // from the bead's place in the list of every bead in the plan, so a change
  // to the mist reshuffled the size of every trail bead on the wall.
  //
  // Only the DRAWN size, never `radius`. Fed into the wetness field, a random
  // size had drops chasing single fat beads instead of following a track:
  // bundling fell from 1.27x to 1.02x, which is no bundling at all.
  double jitter = 1.0;
  int drop = -1;        // whose trail this is
  // Which mist slot this droplet fills, or -1 for a trail bead. A slot is
  // filled again when a drop picks its droplet up, and only then.
  int mist = -1;
  // Where this bead's flight is recorded in `Plan::flung`, or -1 for water a
  // surface never threw off, which is all of it on an object standing still.
  //
  // In a side table rather than here because the three values a flight needs
  // are 56 bytes and almost no bead ever flies: on the flat wall none does.
  int flung = -1;
  // How much of this water came out of a flow source, 0 for rain to 1, and
  // which source gave most of it, -1 for none (docs/superpowers/specs/2026-09-30-flow-sources-design.md), as the
  // drop that laid it had them. Mist is rain's.
  float share = 0.0f;
  int source = -1;
};

// A bead a fast surface threw off, and everything reading it back needs.
// See `Settings::throwOff`.
struct FlungWater {
  // When it left, in display seconds.
  double at = 0.0;
  // Where it left from and how fast, in WORLD space, the skin's own speed
  // there being what throws it. World space and not a place on the planned
  // mesh, because by the time the droplet is seen the triangle it left has
  // turned away: on the tire's tread a frame later that is 30 mm.
  Vec3 from;
  Vec3 vel;
};

// A raindrop landing on the object, for its splash. See Settings::splashAmount
// and drippy_splash.h. Everything here is a place on the mesh the plan was
// made on, as the rest of the plan is.
struct SplashImpact {
  double at = 0.0;       // when it lands, in display seconds
  int tri = -1;          // on which triangle
  // Where the droplets it threw are in `Plan::splashDrops`.
  int firstDrop = 0;
  int dropCount = 0;
  Vec3 place;            // where on it
  // The crown's own frame: out of the surface, and along it the way the
  // raindrop was going, which is downhill.
  Vec3 normal;
  Vec3 along;
  // How fast the raindrop came in, m/s, as the skin met it: its fall less
  // the skin's own speed on a moving mesh.
  Vec3 rain;
  double diameter = 0.0; // the raindrop's, in metres
  // How much of its crown the surface around it has room for: 1 on flat
  // ground, less where it turns away within the crown's reach, down to 0.
  double keep = 1.0;
  std::uint64_t seed = 0;
  // The segment of `Plan::segs` whose raindrop this is, where the water
  // landed a drop here and the splash is its arrival; -1 for a splash of the
  // rain alone. The readout grows that drop out of this crown's floor.
  int seg = -1;
  // A falling drop of the water landing rather than a raindrop. It lands
  // whole: no drop grows out of its crown and no raindrop is drawn coming
  // in, since the drop itself is that (Settings::splashLanding).
  bool fall = false;
  // Where the places its crown's foot is glued to start in
  // `Plan::splashFeet`, or -1 where the ground under it is flat and stays
  // so, which draws the crown in its own plane exactly as it always was.
  int firstFoot = -1;
  // What the skin does to the crown over its short life, in the planned
  // space of its triangle, both nothing on an object standing still: the
  // pull the skin's acceleration adds to what it would feel standing still,
  // per simulated second squared, and how fast the skin turns, in radians
  // per simulated second. Taken at the impact and held for the crown's life.
  Vec3 pull;
  Vec3 spin;
};

// A place on the planned mesh round an impact, which the foot of its crown is
// glued to: the skin under the crown, wherever the skin is at the moment
// drawn, so the foot stands on a curved or a bending surface rather than in
// the plane of the one triangle the raindrop landed on.
struct SplashFootPlace {
  int tri = -1;
  Vec3 pos;
};

// A droplet a splash threw. Its flight is gravity against the drag of the
// air, in closed form from where and how fast it left.
struct SplashDrop {
  double at = 0.0;       // when it left its spike, in display seconds
  double grow = 0.0;     // when it began to swell on the spike
  // When it landed, or never, for one that flew on: infinitely late, since
  // any time is a landing time, those before the first frame included. It
  // was -1, and a droplet landing before the first frame was read as flying
  // on and drawn falling through the object for the rest of its second.
  double land = std::numeric_limits<double>::infinity();
  Vec3 from;             // where it left, in the plan's space
  Vec3 vel;              // and how fast, m/s
  double radius = 0.0;
  double drag = 0.0;     // the air's time constant on it, in seconds
  int spike = -1;        // which spike, or -1 for the spray thrown at contact
  int tri = -1;          // where it landed
  Vec3 lies;
  // Whether it flies in world space: on an object that moves, from the
  // moment it leaves its spike, with the skin's speed of that moment, as
  // thrown-off water does. `from` and `vel` are then the world's, and the
  // droplet is drawn where its flight puts it rather than carried by the
  // triangle it left; `lies` stays a place on the planned mesh.
  bool world = false;
  // When the skin threw it off again after it landed, or never, infinitely
  // late, as `land`: on an object
  // that moves, a bead goes at the first moment the water it holds weighs
  // more than the surface holds it by, the rule lying water obeys. From
  // there it flies in the world, from `thrownFrom` at `thrownVel` with the
  // air's time constant `thrownDrag`, and never lands a second time.
  double thrown = std::numeric_limits<double>::infinity();
  Vec3 thrownFrom;
  Vec3 thrownVel;
  double thrownDrag = 0.0;
  // Where it smears to once it has landed, from `lies` along the surface of
  // `tri` in the planned space: its head goes that far out and its tail stays
  // at `lies`. Nothing where it lies as a round bead (Settings::splashStreaks).
  Vec3 smear;
  // A streak the crown's foot tore at a finger as it fell in, rather than a
  // droplet that flew: it lies from `land`, where it appears, and never flew.
  bool rim = false;
  // When running water took it up, or never, infinitely late: it goes over
  // the plan's beadAbsorb from then (Settings::splashTaken).
  double taken = std::numeric_limits<double>::infinity();
  // When a later crown's foot reached it and swept it away, over `sweepOver`
  // display seconds, or never (Settings::splashClears).
  double swept = std::numeric_limits<double>::infinity();
  double sweepOver = 0.0;
};

// A bead of the water, mist or loose, a crown's foot swept away: from `at`,
// over `over` display seconds (Settings::splashClears).
struct SplashClear {
  int bead = -1;
  double at = 0.0;
  double over = 0.0;
  // Mist fades back in from here, over `over`, as rain lands a droplet in
  // its slot again; never for anything else.
  double back = std::numeric_limits<double>::infinity();
};

// The recording. Segments are grouped per drop and ordered in time, so a
// lookup is a binary search inside one drop's range.
// What a plan made with Big Surface draws its copies from (drippy_tiles.h).
struct PlanTiles;

struct Plan {
  std::vector<Segment> segs;
  std::vector<int> dropOffset;  // size dropCount + 1
  double t0 = 0.0;
  double t1 = 0.0;
  // Segment times are DISPLAY seconds, but the trajectory maths runs in
  // SIMULATED seconds. EvaluateFrame multiplies by this to convert.
  double timeScale = 1.0;
  int dropCount = 0;
  // How many triangles the mesh it was made on has. Its records name
  // triangles by number, which mean nothing on another mesh: drawn on one
  // with fewer, the splashes read past its end and crashed (the audit of
  // 2026-10-04). PlanFitsMesh asks it, and the readout draws nothing on a
  // mesh it does not fit.
  int meshTris = 0;
  // What water too big for one body did (Settings::breakUp), counted
  // because a size cap that quietly does nothing looks exactly like one that
  // holds: on the user's wedge 628 of 1606 shed drops were placed touching
  // the body and merged straight back into it, every step, for a second and
  // more (the audit of 2026-09-28).
  struct BreakUpTally {
    int shed = 0;         // drops a body on the surface shed
    int noRoom = 0;       // steps a body could shed nowhere clear of itself
    int noSpare = 0;      // times the spare slots ran out, on the surface or in the air
    int mergedBack = 0;   // shed drops that merged into the body that shed them
  };
  // What happened while planning, counted for the harness and the tests
  // to read. Not the water: nothing that draws reads these, and they are
  // grouped apart from it so a host can tell which is which (the audit of
  // 2026-09-24).
  struct Stats {
    int mergeCount = 0;
    int detachCount = 0;
    // Falling drops that came down on the object again and ran on.
    int landCount = 0;
    // Steps given up because a drop crossed between triangles again and again
    // without covering any ground. See CrossedNowhere.
    //
    // Counted because the cure and the disease look the same from outside: a
    // plan that is the right size either never met one or was saved from a
    // great many, and only this number says which. On a skull it fires 1854
    // times and saves 216 million segments; on the platonic object it fires not
    // once and the plan is identical to the bit.
    int creaseCount = 0;
    // Stretches of path the walk could not start, because the drop stood
    // outside its own triangle and so was leaving it the moment it began. A
    // health count, not a defect once the drop is put back: see StepMoving.
    int strandedCount = 0;
    // Times a drop reached for water another drop had already taken, and was
    // refused. It used to be given the water a second time: 5 beads on the
    // standard wall, drawn back into one drop and picked up by another.
    int retakes = 0;
    // Drops that ran along a fold and then came back off it onto a face.
    //
    // Counted because without it the feature can be half built and still look
    // right: the drips alone would pass, and the cycle a drop lives through
    // would still run one way only, which is the whole reason for the work.
    int edgeReturnCount = 0;
    BreakUpTally breakUp;
  };
  Stats stats;
  // Planning was stopped by the host before it finished, and nothing in
  // this plan is to be read.
  bool cancelled = false;
  // The frame a motion could not give, or gave with the wrong number of
  // points or with a point of a triangle that is not a number, or -1.
  // Nothing in the plan is to be read when it is set.
  int badFrame = -1;
  // Made on a moving mesh. Its positions are then places on the mesh it was
  // planned on, to be moved onto the pose of the moment before they are
  // drawn (PoseSamples, PoseRuns), except a falling drop's, which is in world
  // space already.
  bool moving = false;

  // What built it: the settings as planning saw them, after Validated, and a
  // key over every one of them that moves the water and over the mesh. A
  // host keeps a plan and asks NeedsReplan when anything changes; the skin
  // takes everything that moves the water from here, so a frame cannot be
  // drawn with sizes the plan was not made with.
  Settings settings;
  std::uint64_t key = 0;
  // The keys of its two stages, the water and the splashes on top of it, so
  // a new plan can take either from this one. See BuildPlan's `reuse`.
  std::uint64_t waterKey = 0, splashKey = 0;

  // Ordered by t0. No bead of a trail lives longer than beadLife, so the
  // live trail beads at any moment are a window and the readout does not
  // have to scan them all.
  std::vector<Bead> beads;
  double beadLife = 0.0;
  // Every mist slot's droplets in the order they landed, as indexes into
  // `beads`: those of slot k are mistBeads[mistOffset[k]] up to
  // mistBeads[mistOffset[k + 1]]. A slot holds one droplet at a time, so the
  // one lying at any moment is its last landing before it.
  //
  // Mist lies for the whole shot, and found by walking back from the moment
  // asked, as trail beads are, a frame walked every droplet the shot had
  // ever landed: reading frame 3990 of a long shot cost ten times frame 10.
  // Empty when the plan has no mist, and then any mist bead there is is
  // walked with the trails.
  std::vector<int> mistOffset;
  std::vector<int> mistBeads;
  // One entry per bead a moving surface threw off, named by `Bead::flung`.
  // Empty on an object that stands still.
  std::vector<FlungWater> flung;
  // Every raindrop that landed and every droplet its splash threw, in the
  // order they landed. A side table the water never reads: see
  // Settings::splashAmount. Empty with splashes off.
  std::vector<SplashImpact> splashes;
  std::vector<SplashDrop> splashDrops;
  // The places each crown's foot is glued to, `kSplashFootAround` directions
  // by `kSplashFootRings` distances per impact that has them: see
  // SplashImpact::firstFoot.
  std::vector<SplashFootPlace> splashFeet;
  // The water's beads crowns swept away, by bead, one each: planned with the
  // splashes, so the water's own beads are never changed.
  std::vector<SplashClear> splashClears;
  // The splashes the water's own raindrops made, as indexes into `splashes`
  // ordered by their segment (SplashImpact::seg), so the readout finds a
  // drop's landing with one search.
  std::vector<int> splashLandings;
  // The longest any splash lasts after its raindrop landed, until its last
  // droplet lands or flies out of reach, in display seconds.
  double splashSpan = 0.0;
  // How long a bead takes to go once something has taken it, in display
  // seconds. Until then it sits at the size it was laid.
  double beadAbsorb = 0.0;
  // How long a thread takes to pinch off, in display seconds. A thread does
  // break, and that is water rather than a fault, but it used to break with
  // the last bead either in the sweep or out of it and nothing in between,
  // so the end of a streak jumped forward by a whole bead at a time. Over
  // this window the thread thins down to the bead's own size first, so when
  // it finally parts there is nothing left to jump.
  double beadPinch = 0.0;
  // The slots of the sources, after the rain's and the spare ones: those of
  // source k are sourceFrom + sourceOffset[k] up to sourceFrom +
  // sourceOffset[k + 1]. sourceFrom is dropCount and the offsets empty
  // without sources.
  int sourceFrom = 0;
  std::vector<int> sourceOffset;
  // Per source, 1 where its streaks stay (Source::streaksStay), for the
  // skin, which draws no taper on them. Empty without sources.
  std::vector<int> sourceStays;
  // The stretches holding water from a flow source, by index into `segs` in
  // order, with how much of their water came from one, 0 for rain to 1, and
  // which source gave most of it, -1 for none. A stretch not listed is rain.
  // A side table rather than in Segment, which is 128 bytes with no room
  // left and 250 thousand of them; empty without sources. Read through
  // SegmentShare.
  std::vector<int> shareSeg;
  std::vector<float> shareOf;
  std::vector<int> shareSource;
  // Made with Big Surface (Settings::tiles): this plan is the object less
  // its zones, with the water its strips hand on, and the strips, zones and
  // columns its copies are drawn from (drippy_tiles.h). Null otherwise.
  std::shared_ptr<const PlanTiles> tiles;
};

// Whether `plan` was made on a mesh with as many triangles as `mesh`, the
// one test every reader of a plan makes before it names a triangle.
inline bool PlanFitsMesh(const Plan& plan, const Mesh& mesh) {
  return plan.meshTris == static_cast<int>(mesh.tris.size());
}

// How much of the water of stretch `seg` came out of a flow source, 0 for
// rain to 1, and in `source` which source gave most of it, -1 for none.
double SegmentShare(const Plan& plan, int seg, int* source);

struct Sample {
  Vec3 pos;
  double radius = 0.0;
  // The triangle it is standing on, so whatever draws it can look up which
  // way the wall faces. Water on a wall is a flattened lens, not a ball, and
  // the flattening is along that normal.
  int tri = -1;
  bool moving = false;
  // Falling free, off the surface: `tri` is the triangle it let go of and
  // says nothing about which way it is drawn.
  bool falling = false;
  // And fell from hanging rather than off an edge: see Segment::letGo.
  bool letGo = false;
  // How fast it is going, where it is.
  Vec3 vel;
  // Set on a bead that one of the swept runs is already drawing, so it must
  // not also be drawn as a loose sphere. It is answered by the run builder
  // itself and nowhere else: when the two were worked out separately they
  // disagreed, and a bead both of them let go of was water that simply
  // vanished off the wall.
  bool linked = false;
  // Standing on a FOLD rather than on one of the faces that meet there.
  //
  // Both of the things a surface decides for a drop are wrong without it. It
  // is drawn against the face it happens to name, so half its lens hangs over
  // the edge and it stands in the air; and whether it falls is asked of that
  // same face, so a drop pinned on the front of a sill is asked about a
  // vertical surface, which pulls it off with a force of exactly nothing, and
  // it grows for ever without ever being able to let go.
  bool onEdge = false;
  // Which edge of `tri` the fold is, when `onEdge` is set; -1 otherwise.
  int edge = -1;
  // Which bead in the plan this is, where it is one. Beads never move and
  // their indexes never change, so this is the one stable name a bead has,
  // and anything that follows water from frame to frame needs it: without it
  // a thread breaking into its beads reads as the water vanishing, when it is
  // lying right there.
  //
  // Minus one for a drop, for mist, and for anything that is not a bead.
  int bead = -1;
  // Where it lies on the mesh the plan was made on, once PoseSamples has
  // moved `pos` onto a pose; until then `pos` is that place. Anything fixed
  // to the surface rather than to the water, the skin's irregularity above
  // all, is asked here, so on a moving mesh it stays on the skin instead of
  // swimming through the water as the skin moves.
  Vec3 place;
  bool placed = false;
  // The share of source water and the source of most of it (SegmentShare).
  double share = 0.0;
  int source = -1;
};

// Where a sample lies on the planned mesh: see Sample::place.
inline const Vec3& PlaceOf(const Sample& s) { return s.placed ? s.place : s.pos; }


// Gives back the working memory this thread keeps between calls. The engine
// keeps it so that a frame is not built out of thousands of trips to the
// heap, and after a large object it can be tens of megabytes; a host that is
// done with Drippy for a while calls this on each thread that used it. The
// next call on that thread simply builds it up again. A host that lends the
// engine its threads (ForParts) calls it on each of those as well.
void ReleaseThreadScratch();

// A host's threads, lent to the engine.
//
// The engine starts no threads of its own: Cinema 4D and Blender each have a
// job system, and a plugin that starts threads behind it fights it for the
// cores. So a call that has work which splits into independent pieces takes
// one of these, and the host runs `body(from, to)` over every range of the n
// pieces, `part` at a time, on whatever threads it has, returning once all
// are done. Any order and any number of threads give the same answer to the
// bit: the engine only splits work whose pieces do not depend on each other,
// and joins them in order itself.
//
// Keep the threads alive between calls. Each keeps working memory from one
// call to the next, the mist it has already drawn among it, and a frame on
// threads started afresh every time was slower than one on a single thread.
// Empty, everything runs in order on the calling thread.
using ForParts = std::function<void(
    std::size_t n, std::size_t part,
    const std::function<void(std::size_t from, std::size_t to)>& body)>;

// `body` over [0, n) in parts of `part`, on `threads` if there are any.
inline void InParts(const ForParts& threads, std::size_t n, std::size_t part,
                    const std::function<void(std::size_t, std::size_t)>& body) {
  if (n == 0) return;
  if (threads) {
    threads(n, part, body);
  } else {
    body(0, n);
  }
}

// The settings with `scale` folded into every length. Apply once, then use
// the result everywhere: the engine does not apply it for you, because the
// skin reads these too.
Settings AtScale(const Settings& s);

// A copy with every value a host could hand in made safe: each one brought
// into the range `SettingsTable` gives it, so speed and frame rate are above
// zero and counts are not negative, and anything that is not a number at all
// replaced by its default. A value already in range comes back untouched.
// BuildPlan applies it first.
Settings Validated(const Settings& s);

// The two stages of a plan: the water, then the splashes on top of it.
enum class PlanStage { Water, Splashes };

// How far planning has got, and a way to stop it.
struct PlanProgress {
  // Called once a step with the share done, 0 to 1. Returning false stops
  // planning; the plan then comes back empty with `cancelled` set.
  std::function<bool(double)> report;
  // Where planning stands, for a host's log, if set: the water says the
  // display time a step takes it to (negative while it rains in the warmup,
  // the end of the range last), the splashes the share of their stage done.
  // Setting it changes nothing about the plan.
  std::function<void(PlanStage stage, double value)> at;
  // Big Surface makes several plans, its strips one by one and then the
  // rest of the object: called as piece `piece` of `pieces` begins, the rest
  // last, for a host to say which. `report` is one share over all of them.
  std::function<void(int piece, int pieces)> piece;
};

// How a mesh moves over the frame range: the same triangles, with every
// point where it is at each frame, in world space.
//
// The mesh handed to BuildPlan with it is the one the plan is made on, and
// any pose of those triangles will do; a host hands the pose at the first
// frame. Everything the plan records is a place on that mesh, which is what
// makes the water stay on the skin however the skin moves: see
// docs/superpowers/specs/2026-09-19-moving-meshes-design.md.
struct MeshMotion {
  // Fills `points` with where every point of the mesh is at `frame` plus
  // `sub` of `subframes` of a frame, as many and in the same order as
  // Mesh::points. `sub` is 0 for a whole frame and always 0 at the last
  // frame of the range. Asked for any sample of the range, in any order and
  // more than once, so a host hands a baked cache rather than evaluating its
  // scene on demand. False where it cannot. With threads lent to BuildPlan it
  // is asked from several of them at once, which reading a cache allows.
  std::function<bool(int frame, int sub, std::vector<Vec3>* points)> pointsAt;

  // How many samples of the motion a frame has, 1 for whole frames only.
  //
  // What throws a drop off a moving arm is the arm's acceleration, and one
  // taken from whole frames misses what happens between them: a shake at
  // 12 Hz filmed at 30 fps is felt at 57 per cent of its strength. With more
  // samples a drop feels the skin that many times a frame. It costs where
  // the skin moves differently from one sample to the next and nowhere
  // else. At 1 the plan is exactly what it was before this existed.
  int subframes = 1;

  // The host's own identity for this motion, 0 for none. Nonzero, it stands
  // in the plan key for every point of every sample, so NeedsReplan does not
  // read the samples: on the dancer that was 140 ms of every 172 a host
  // spent asking (the audit of 2026-09-24). A host that gives one has to
  // change it whenever any sample changes; BuildPlan still reads and checks
  // every sample.
  std::uint64_t key = 0;

  // `subframes` within what the engine takes: 1 to 64.
  int Subframes() const {
    return subframes < 1 ? 1 : (subframes > 64 ? 64 : subframes);
  }
};

// How much it is raining, frame by frame: a share of the rain the settings
// describe, from 0 for none to 1 for all of it, one value per frame of the
// range, frameStart first. The plan reads it, never the readout, so rain that
// eases off lands fewer drops and feeds the still ones less, while water
// already on the surface runs, rests and dries as it always did.
//
// Empty is all of the rain throughout. A frame past the end reads the last
// value, a value that is not a number reads as 1, and anything else is held
// within 0 and 1. The rain before the first frame is the first frame's.
struct RainOverTime {
  std::vector<double> share;
};

// A flow source's own Streak height and Streak width, each a share (1 is
// 100 per cent), negative for the Drippy object's. Drawing only, so it is
// handed with the frame (FrameRequest::sourceStreaks), never planned; each
// varies by Height varies and Width varies as the object's does.
struct SourceStreak {
  double height = -1.0;
  double width = -1.0;
  bool operator==(const SourceStreak& o) const {
    return height == o.height && width == o.width;
  }
  bool operator!=(const SourceStreak& o) const { return !(*this == o); }
};

// Water that comes out of part of the mesh, a nosebleed for instance: a
// host's Source tag (docs/superpowers/specs/2026-09-30-flow-sources-design.md). It swells out of its faces from
// nothing, so it throws no crown, and from then on is water like any other.
// Rain shadow and the rain's Growth do not reach it; Flow alone says how much
// it gives.
enum class SourceMode { Drip, Stream };
struct Source {
  // A strength per face as the host handed its faces to BuildMesh, read
  // through Mesh::hostFace, 0 where nothing comes out. Faces past the end are
  // 0. Where a drop comes out is drawn by area times strength.
  std::vector<float> strength;
  // Drip: a drop swells at the source, runs off when heavy enough, the next
  // swells. Stream: drops come out one close behind another.
  SourceMode mode = SourceMode::Drip;
  // How much water a second, the artist's 0 to 100: in Drip how fast the
  // drop at the source grows, in Stream how many drops come out a second.
  double flow = 50.0;
  // 0: its drops run as the rain's do. 1: they keep to the wet track before
  // them.
  double followsTrack = 0.5;
  // The frames it gives water between, both included. Nothing before, also
  // not in the warmup; what it gave runs on after.
  int startFrame = 0;
  int endFrame = 1 << 30;
  // Its own dice, so adding or taking away another source changes nothing
  // of this one's water.
  std::uint64_t seed = 1;
  // The Drippy object's values this source's water takes its own of, in the
  // controls' units, each negative for none: Run speed in per cent, Streak
  // length 0 to 200. For every drop that comes out of it, its whole life.
  // How tall and wide its streaks are drawn is drawing only:
  // FrameRequest::sourceStreaks.
  double runSpeed = -1.0;
  double streakLength = -1.0;
  // Streaks stay for this source's water alone, the look of blood running
  // down (2026-10-01): its streaks never break up, dry, draw back or taper,
  // its drops keep their water as they run, and water crossing them passes
  // over. 0 leaves it to the Drippy object's Streaks stay, which covers all
  // water, this source's too.
  double streaksStay = 0.0;
  // How much of its selection the water comes out of, 0 to 1: at 1 all of
  // it, by area times strength; below, only the faces within that share of
  // the selection's reach of its lowest face; at 0 that face alone, where
  // blood leaves a nostril.
  double spread = 1.0;
  // How big a drop grows at the source before it sets off, as a multiple of
  // the size it would run at there, 1 to 2.5: it clings that much harder
  // while it is fed, so fewer, bigger drops come out of the same Flow; never
  // past what one body may hold, where it sets off whatever this says.
  double dropSize = 1.0;
  // Cling, 0 to 1 (Alex and the user, 2026-10-06, F23): how far its water
  // keeps to the surface rather than letting go. Its hold is divided by one
  // less this, so at 1 it never drips off an overhang and runs on under it,
  // one streak from the source to its end; the look is the same otherwise.
  // Water that runs off an open edge still goes. 0 is as before.
  double cling = 0.0;
};
// Water put on the object from outside the plan: a body arriving at `t`
// display seconds on triangle `tri` at `pos`, `radius` big and moving at
// `vel`, per display second, along the surface. What Big Surface hands on
// where a strip's water leaves its zone (drippy_tiles.h); it runs on as
// rain's water does.
struct Arrival {
  double t = 0.0;
  int tri = -1;
  Vec3 pos;
  double radius = 0.0;
  Vec3 vel;
  // Falling: it let go at `from` on `tri` and is in the air at `pos`, a drop
  // that dripped off a strip's foot; it falls on and lands where the object
  // below catches it, as a drop letting go of the object does.
  bool falling = false;
  Vec3 from;
};

struct SourceList {
  std::vector<Source> sources;
  // In the order they arrive. Empty: the plan without them to the bit.
  std::vector<Arrival> arrivals;
};

// One forward pass over the frame range, recording everything.
//
// With a motion, water feels the pose of each frame: which way is down on
// each face, and the skin's own acceleration, which is what throws drops off
// a swinging arm. Without one, or with one that never moves, the plan is
// exactly what it would be on the mesh standing still. With a rain curve, the
// rain comes and goes as it says; with none, or one at 1 throughout, the plan
// is exactly what it would be without it.
//
// With `reuse`, the plan these settings replace: whichever of its two stages,
// the water and the splashes on top of it, was made from the same inputs is
// handed on as it is and only the other is planned, so moving a splash
// control does not plan the water again and moving a water control does not
// plan the splashes. The result is the plan built from nothing, to the bit.
//
// With `threads`, work that splits into independent pieces is spread over
// the host's threads, again to the bit. See ForParts.
Plan BuildPlan(const Mesh& m, const Settings& s,
               const PlanProgress* progress = nullptr,
               const MeshMotion* motion = nullptr,
               const RainOverTime* rain = nullptr,
               const Plan* reuse = nullptr,
               const ForParts& threads = ForParts(),
               const SourceList* sources = nullptr);

// A key over every setting that moves the water, as Validated makes it, over
// the mesh's points and triangles, over every frame of a motion and every
// share of a rain curve. Zero where the motion cannot give a frame.
// `meshPart`, when not 0, is MeshKeyPart(m) worked out before: a host keeps
// it with an object that does not change, so asking whether a plan still
// fits hashes no point (the audit of 2026-10-07, H8).
std::uint64_t PlanKey(const Mesh& m, const Settings& s,
                      const MeshMotion* motion = nullptr,
                      const RainOverTime* rain = nullptr,
                      const SourceList* sources = nullptr,
                      std::uint64_t meshPart = 0, std::uint64_t sourcesPart = 0);

// The flow sources' part of PlanKey, every value of every source in sources's
// list (not the arrivals): handed in as sourcesPart, it stands for them, so a
// host that keeps it with its object hashes no strength per triangle at every
// frame (the audit of 2026-11-24, F109). Never 0.
std::uint64_t SourcesKeyPart(const SourceList& sources);

// The mesh's part of PlanKey: its points, its triangles and where the rain
// lands on it.
std::uint64_t MeshKeyPart(const Mesh& m);

// Does going from the plan's settings to these, or to this mesh, motion or
// rain, need a new plan? A change to how the water is only drawn does not.
bool NeedsReplan(const Plan& plan, const Mesh& m, const Settings& s,
                 const MeshMotion* motion = nullptr,
                 const RainOverTime* rain = nullptr,
                 const SourceList* sources = nullptr,
                 std::uint64_t meshPart = 0, std::uint64_t sourcesPart = 0);

// The settings the skin draws with: the plan's own for everything that moves
// the water, the caller's for everything that only draws it.
Settings SkinSettings(const Plan& plan, const Settings& s);

// Stateless. Costs the same at any t.
std::vector<Sample> EvaluateFrame(const Plan& plan, double t);

// The beads alive at t, in no particular order. Stateless, like EvaluateFrame.
std::vector<Sample> EvaluateBeads(const Plan& plan, double t);

// One unbroken stretch of trail: an ordered run of points from its tail to
// the drop at its head, each with the thickness there.
//
// A run, not a list of pairs. Water is rendered with refraction, and every
// joint between two separately built pieces is a break in the surface normal
// that refraction turns into a visible ring. So this is the input to ONE
// swept surface along the whole run, tapering towards the tail.
struct Filament {
  // The drop that laid this run. Whether that drop is still at its head is
  // `atDrop`: a trail lies on the surface whatever happens to its drop, so
  // one whose drop has fallen, been absorbed or been handed on is still a
  // run, headed by its newest bead.
  int drop = -1;
  std::vector<Vec3> points;    // tail first, drop last
  std::vector<double> radii;   // same length, the water there
  std::vector<double> widths;  // same length, how wide the track is there
  // Same length, how long ago the water there was laid, in display seconds:
  // 0 at the drop. The one thing about a point on a trail that changes
  // smoothly whatever happens to the run it is in, which is why the taper
  // is read from it. Left empty by a caller that builds a run by hand, which
  // then gets no taper.
  std::vector<double> ages;
  // Same length, the share of source water there (SegmentShare), and the
  // source of most of the run's water where that is more than half, or -1.
  // Left empty by a caller that builds a run by hand.
  std::vector<double> shares;
  int source = -1;
  // One shorter: how whole the link between point k and point k + 1 still is,
  // from 1 down to 0 at the moment it parts. The skin necks the stretch
  // between the two in by it, so a thread pinches in the middle and parts at
  // nothing rather than the tube between two beads going out whole. Left
  // empty by a caller that builds a run by hand, which then never necks.
  std::vector<double> links;
  std::vector<int> tris;       // same length, the wall under each point
  // Is the drop still at the head of this thread?
  //
  // False for a trail whose drop has gone: it let go and fell, it was
  // absorbed, or its slot was handed to a new drop somewhere else. The water
  // in the trail is lying on the surface and none of that moves it, so the
  // thread is still a thread and is drawn, headed by its newest bead.
  //
  // Anything that wants to say "the dome that closes this run IS the drop"
  // has to ask this first, because for these runs it closes a bead instead.
  bool atDrop = true;
  // For a run whose drop has just gone: how much of that drop's head it
  // still draws, 1 the moment the drop leaves and down to 0 over
  // kHeadDrains; 0 for every other run. The head is a look (the slug behind
  // the drop, its lean and its length by speed), and dropped the frame the
  // drop went it took over half the water drawn with it (the user,
  // 2026-09-29). `headRadius` is the drop's size as it left, the head drawn
  // from it; `headLeft` how long ago that was, which the head's speed is
  // read back from.
  double headShare = 0.0;
  double headRadius = 0.0;
  double headLeft = 0.0;
  // Which beads this run is drawing, newest first, as indexes into
  // Plan::beads. Those indexes never change, so they are the one stable name
  // a run has: a run gains beads at the head and loses them at the tail, so
  // neither end is an identity, but the set is. Following a run from one
  // frame to the next means finding the run that shares the most of them, and
  // that is how a body of water is told apart from another that happens to be
  // in the same place.
  std::vector<int> beads;
  // The bead under each point, tail first like `points`, and -1 for the
  // drop at the head of a run that has one.
  std::vector<int> pointBead;
  // Where each point lies on the mesh the plan was made on, once PoseRuns
  // has moved `points` onto a pose; empty until then, when `points` are
  // those places. See Sample::place.
  std::vector<Vec3> places;
};

std::vector<Filament> EvaluateFilaments(const Plan& plan, double t);

// The runs and the loose beads at t from one pass over the plan, which is
// what a frame needs: asked apart, each built the runs, the one to know
// which beads they took.
struct Readout {
  std::vector<Filament> runs;
  std::vector<Sample> beads;
};
Readout EvaluateReadout(const Plan& plan, double t);

// Water on a moving mesh.
//
// A plan made with a MeshMotion records places on the mesh it was made on,
// and these move what a readout says onto the mesh as it stands at the
// moment asked, `posed`, which is PosedMesh of the host's points then. A
// place on a triangle keeps where it lies across the triangle and its height
// off the face; so water lying on the surface moves with it and is
// continuous across edges, because two triangles share the corners they meet
// at.

// One place on `tri` of `planned`, moved onto `posed`. Exactly `p` where the
// triangle stands where it was planned.
Vec3 PosedPlace(const Mesh& planned, const Mesh& posed, int tri, const Vec3& p);

// How fast the skin moves at `p` on `tri` of `posed`, from the speed of each
// of its points, as the host hands them.
Vec3 PosedVelocity(const Mesh& posed, const std::vector<Vec3>& velocity,
                   int tri, const Vec3& p);

// Every sample moved onto `posed`, its speed turned with its triangle and,
// given `velocity` (per point of `posed`, per display second), the skin's own
// speed there added. A falling drop is in world space already and is left
// alone, and so is anything on no triangle.
void PoseSamples(const Plan& plan, const Mesh& planned, const Mesh& posed,
                 const std::vector<Vec3>* velocity,
                 std::vector<Sample>* samples);

// Every point of every run moved onto `posed`.
void PoseRuns(const Mesh& planned, const Mesh& posed,
              std::vector<Filament>* runs);

}  // namespace drippy
