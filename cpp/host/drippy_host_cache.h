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

// What one Drippy object keeps of its water: the baked plan, the last
// preview plan, and at most one plan being made on a thread of its own.
//
// A plan is kept together with the mesh it was made on and is only ever
// drawn on that mesh: drawn on another (the object edited, or built finer
// for a render) its triangle numbers point anywhere (review of 2026-09-25, C1).
//
// Everything a plan thread touches lives in a State both sides hold, so a
// thread that outlives its object writes into memory that still exists, and
// the object's end cancels and waits for it anyway.
#pragma once

#include "drippy_host_hooks.h"
#include "drippy_host_input.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <utility>
#include <vector>

namespace drippy::host {

// A plan and the mesh it was made on.
struct Kept {
  std::shared_ptr<const Plan> plan;
  std::shared_ptr<const Input> mesh;
  // The plan version (kPlanVersion) of the Drippy that made it, so a bake that
  // no longer fits says when an update of Drippy is why; 0 where unknown, a
  // bake read from a format or disk level from before it was kept.
  std::uint32_t planVersion = kPlanVersion;
  Kept() = default;
  Kept(std::shared_ptr<const Plan> p, std::shared_ptr<const Input> m, std::uint32_t version = kPlanVersion)
      : plan(std::move(p)), mesh(std::move(m)), planVersion(version) {}
  explicit operator bool() const { return plan != nullptr && mesh != nullptr; }
};

// The controls a bake reads at every frame of its range, by id, so a keyed
// one comes and goes over the shot as its keys say. Growth alone for now:
// keyed controls still drop a bake (the user's call). Each host reads these
// ids at every frame of a bake as it reads the control (Sampler::Controls),
// and the layer takes them from there, so another one is added here, in
// ReadBakeMotion and in each host's reading of its value (the audit of
// 2026-11-24, F75).
const std::vector<std::string>& KeyedControls();

// What a moving object's motion read at Bake holds.
struct MotionRead {
  // Every point of the object at every sample, frame `start` first, `subs`
  // samples a frame, the last frame once.
  std::vector<std::vector<Vec3>> samples;
  std::vector<std::array<int, 3>> tris;
  // Each of KeyedControls at every frame of the range, in its order.
  std::vector<std::vector<double>> keyed;
  bool moves = false;     // some sample differs from the first
  bool opMoves = false;   // the host's own object is animated
};

// What a host reads of its scene at every sample of a bake's range, in
// order, kept as a bake takes it: the object's pose, one pose while every
// pose equals the first (a still object's every pose was held until the end
// found it still, the audit of 2026-10-07, H11), and KeyedControls at every
// whole frame. The one collector of every host: Cinema 4D on the bake's
// thread, Blender and Houdini on their main thread before the bake
// (MotionReadBefore). The host steps its scene and says what it found.
class Sampler {
 public:
  Sampler(int start, int end, int subs);
  int Start() const { return start_; }
  int Subs() const { return subs_; }
  // How many samples the range has: `subs` a frame, the last frame once.
  std::size_t Count() const { return count_; }
  // Sample `k`'s moment in frames, `start + k / subs`, and whether it is a
  // whole frame, where the keyed controls are read.
  double FrameAt(std::size_t k) const;
  bool WholeFrame(std::size_t k) const { return k % (std::size_t)subs_ == 0; }
  // The next sample's pose: every point, and a number the host makes of its
  // polygons, the same for the same polygons (`tris` the triangles of the
  // first, handed with it). False when its points or its polygons differ
  // from the first's: the host says so in its own words.
  bool Pose(std::vector<Vec3> points, std::uint64_t polygons,
            const std::vector<std::array<int, 3>>* tris = nullptr);
  // KeyedControls at the sample last posed, by id; kept only at a whole
  // frame. A host may hand them at every sample.
  void Controls(const std::vector<ControlValue>& values);
  // The host's own object moved since the first sample (F53).
  void ObjectMoves() { read_.opMoves = true; }
  // How many samples were posed so far, and whether all of them were.
  std::size_t Posed() const { return posed_; }
  bool Whole() const { return posed_ == count_; }
  // Some pose so far differs from the first.
  bool Moves() const { return read_.moves; }
  // What was read, handed over: no samples where the object stood still.
  MotionRead Take();

 private:
  int start_, subs_;
  std::size_t count_ = 0, posed_ = 0, same_ = 0;
  std::uint64_t polygons_ = 0;
  MotionRead read_;
};

// What a bake needs to read a moving object and the keyed controls: the
// host's reader, the samples a frame, the Surface Offset, and the settings
// at given values of keyed controls.
struct BakeMotion {
  // Steps the host's scene through `start` to `end`, on the bake's thread.
  // False, with the reason in `why` ("stopped" when `stop` said so), when the
  // object's polygons change. `onFrame` is told each frame read.
  std::function<bool(int start, int end, int subs, int fps, MotionRead* out, std::string* why,
                     const std::function<bool()>& stop, const std::function<void(int)>& onFrame)>
      read;
  int subs = 1;
  double surfaceOffsetMetres = 0.0;   // on every sample
  // The settings with the controls of `at` at those values, the rest as
  // the bake's (AtControls): what a keyed control runs at over the shot.
  std::function<Settings(const std::vector<ControlValue>& at)> atControls;
};

// A BakeMotion::read for a host that reads its object at every sample on its
// own main thread before the bake starts, since it cannot step its scene from
// the bake's thread (Blender, Houdini): what its Sampler read is handed over
// rather than read. False at the bake when it did not read every sample of
// the bake's range.
std::function<bool(int start, int end, int subs, int fps, MotionRead* out, std::string* why,
                   const std::function<bool()>& stop, const std::function<void(int)>& onFrame)>
MotionReadBefore(std::shared_ptr<Sampler> read);

// The same from the samples themselves: `samples` empty means the object
// stands still, and only the rain control at every frame (`rain`) is handed
// on. `start` is the frame the samples begin at and `points` how many each
// must hold.
std::function<bool(int start, int end, int subs, int fps, MotionRead* out, std::string* why,
                   const std::function<bool()>& stop, const std::function<void(int)>& onFrame)>
MotionReadBefore(std::shared_ptr<std::vector<std::vector<Vec3>>> samples, std::vector<std::array<int, 3>> tris,
                 std::vector<double> rain, int start, std::size_t points, bool opMoves = false);

// The same water: the settings apart from the end, on the mesh, motion and
// rain `kept` holds, from the flow sources the scene has now (`now`'s), and
// with the rain curve `now` reads where it reads one. `sourcesPart` is
// SourcesKeyPart of `now`'s sources when worked out before, else 0.
bool SameWater(const Plan& plan, const Input& kept, Settings s, const Input& now, std::uint64_t sourcesPart = 0);

class PlanCache {
 public:
  explicit PlanCache(Hooks hooks);
  ~PlanCache();   // cancels and joins a plan under way
  // The same, for an owner going away: its bake's work is not done for it
  // any more (writeBake), and the thread is joined before the owner's
  // other members go.
  void Shutdown();
  PlanCache(const PlanCache&) = delete;
  PlanCache& operator=(const PlanCache&) = delete;

  const Hooks& HostHooks() const { return hooks_; }

  // The kept plan made on this mesh with these settings that reaches at
  // least `wanted`, the bake before the preview. `s.frameEnd` is ignored:
  // a plan made to a later end answers every earlier frame.
  Kept Fitting(const Input& in, const Settings& s, int wanted) const;

  // The bake of this water, made on this mesh with these settings, that
  // reaches `wanted`: never a preview, whose one still pose every frame of a
  // moving object would be drawn on. What Bake Textures and Export Alembic
  // take, in every host (the audit of 2026-11-24, F74).
  Kept BakeOf(const Input& in, const Settings& s, int wanted) const;

  // The bake, if it was made with these settings (on whatever mesh) and
  // reaches `frame`. For a render, which may build the object finer than
  // the viewport the bake was made in (review of 2026-09-25, C2).
  Kept BakeFor(const Input& in, const Settings& s, int frame) const;

  // Plans `s` (its frameEnd is the end) on the calling thread and keeps it
  // as the preview.
  Kept PlanNow(std::shared_ptr<const Input> in, const Settings& s);

  // Plans `s` on a thread of its own, and says whether it started one.
  // A plan already under way for the same water (the same mesh and the
  // same settings apart from the end) goes on rather than restarting: every
  // viewport pass asks again while it runs, and during playback every frame
  // asks for a later end, which restarted it for ever (review, I2). A bake
  // under way is never stopped for a preview of the same water (I1).
  // `done` runs on the plan's thread once a finished plan has been kept; a
  // host hands it on to its main thread itself.
  bool PlanLater(std::shared_ptr<const Input> in, const Settings& s, bool bake,
                 std::function<void()> done, BakeMotion moving = BakeMotion());

  // The preview, carried onto another pose of the same object: the same
  // triangles and the same water's settings. Drawn on the pose of the
  // moment, so scrubbing a moving object does not plan at every frame.
  Kept Carried(const Input& in, const Settings& s, int wanted) const;

  // Stops a plan under way and waits for it.
  void Cancel();
  // Forgets the bake and the preview (and stops a plan under way).
  void Clear();
  // Forgets the bake unless it was made on this mesh with these settings
  // (apart from the end) and reaches `s.frameEnd`, the range's end, and never
  // while it is still being made. A bake
  // forgotten is kept aside, and taken back by a later call whose mesh and
  // settings fit it again: a control moved and moved back (undo) keeps it
  // (the audit of 2026-10-07, H1). The log says why: the range, the object
  // turned, a bake of an earlier Drippy (Kept::planVersion), or a change.
  void DropBakedUnlessFor(const Input& in, const Settings& s);
  // The bake to save, asked by a host right before it saves: a bake a change
  // set aside is taken back first where `in` and `s` fit it again, so a save
  // straight after an undo keeps it; nothing is dropped by asking (the audit
  // of 2026-10-07, H1, and of 2026-11-24, F110). One set aside only because
  // the Frame Range reaches past its end is saved too, and stays aside: saved
  // without it, the scene lost a bake the range set back would take again
  // (the final review of 2026-11-25).
  Kept BakeToSave(const Input& in, const Settings& s);
  // Whether `kept` was made on this object: the same mesh for a still one,
  // the same triangles for a moving one.
  bool FitsChild(const Kept& kept, const Input& in) const;

  Kept Baked() const;
  Kept Preview() const;
  // The end of the preview when it was made on this object with this water
  // (apart from the end), -1 when not.
  int PreviewEndFor(const Input& in, const Settings& s) const;
  // The plan to show while nothing fits: the preview, else the bake.
  Kept Shown() const;
  // Takes over what another object keeps, stopping a plan of its own.
  void Adopt(Kept baked, Kept preview, std::size_t bakedBytes);

  // The wet map of a still plan, built once and kept while its settings and
  // the sources' own widths
  // fit (drippy_wet.h). Null for a moving bake.
  std::shared_ptr<const WetMap> WetFor(const Kept& kept, const Settings& s,
                                       const std::vector<SourceStreak>* streaks = nullptr);

  // 0 to 1 while a plan is being made, -1 when none is.
  double Progress() const;
  bool Baking() const;
  // What the bake takes in a scene file, measured when it was kept.
  std::size_t BakedBytes() const;

  struct State {
    mutable std::mutex mutex;
    Kept baked, preview;
    std::size_t bakedBytes = 0;
    // The bake a change dropped, kept aside until the settings fit it again
    // (DropBakedUnlessFor). Cleared by Clear, Adopt and a new bake.
    Kept parked;
    std::size_t parkedBytes = 0;
    // SourcesKeyPart of the last sources asked about, kept with them, so a
    // frame hashes no strength per triangle (the audit of 2026-11-24, F109).
    std::shared_ptr<const SourceList> keyedSources;
    std::uint64_t sourcesPart = 0;
    std::atomic<double> progress{-1.0};
    std::atomic<bool> baking{false};
    // The Bake window's own bake, which no preview's start or end may
    // clear: one finishing mid-bake set `baking` false, the status said
    // planning and the old bake could be dropped under it (the audit of
    // 2026-09-29).
    std::atomic<bool> windowBaking{false};
    std::atomic<bool> alive{true};
    // What planning did, one line each, newest last: the Cache tab's log.
    mutable std::mutex logMutex;
    std::deque<std::string> log;
    // The wet map of the plan it was built for.
    // Not an address: a new plan can be made where a freed one was.
    std::weak_ptr<const Plan> wetOf;
    std::shared_ptr<const WetMap> wet;
    // With Cache in a file on, what writes a finished bake to its file,
    // on the bake's own thread as it ends, so the Bake window shows it
    // (the user, 2026-10-02). Set on the main thread before a bake, under
    // `mutex`; empty otherwise.
    std::function<void(const Kept&)> writeBake;
  };

  // Adds a line to the log.
  void Log(const std::string& line) const;
  // The last `lines` lines of the log, one a line.
  std::string LogText(std::size_t lines) const;
  std::shared_ptr<State> SharedState() const { return state_; }

 private:
  struct Job;
  void CancelLocked();

  Hooks hooks_;
  std::shared_ptr<State> state_;
  // Start and stop come from a host's evaluation threads and from its main
  // thread (Bake, Clear) at once (review, I3).
  mutable std::mutex threadMutex_;
  std::unique_ptr<Job> job_;
};

// Adds a line to the log of `state`, the oldest dropped past a few thousand.
void AppendLog(PlanCache::State& state, const std::string& line);

// Plans `s` on `in` on the calling thread, writing what it does to the log
// of `state`, and keeps the result there, as the bake or as the preview.
// `stop` is asked once a step; `share` is told the share done. Returns the
// plan and its mesh, or nothing when stopped. Guarded: nothing it throws
// leaves it.
Kept RunPlan(const Hooks& hooks, const std::shared_ptr<PlanCache::State>& state, std::shared_ptr<const Input> in,
             const Settings& s, bool bake, const std::function<bool()>& stop,
             const std::function<void(double)>& share, const BakeMotion* moving);

// `DRIPPY_DUMP` names a folder a bake writes exactly what it hands the
// engine to, so the harness and the viewer plan the host's scene to the bit.
void DumpForHarness(const Input& in, const Settings& s, int subs);

// No exception from the engine reaches the host. The engine allocates
// freely (plans, frames of tens of millions of triangles, joined water,
// texture images), and an exception leaving a host's pass, thread or job
// can end the whole application with the scene unsaved; caught here it
// ends the work with a line in the log, and the old bake stays (the audit
// of 2026-10-04).
//
// `work()`, or `failed` with a line in the log of `state` (if any) when it
// throws. `what` names the work in that line.
template <class R, class F>
R Guarded(PlanCache::State* state, const char* what, R failed, F&& work) {
  bool memory = false;
  char why[256] = {};   // copied: the exception is gone after its catch
  try {
    return work();
  } catch (const std::bad_alloc&) {
    memory = true;
  } catch (const std::exception& e) {
    std::snprintf(why, sizeof(why), "%s", e.what());
  } catch (...) {
    // A host's job system's parts hand any exception on.
    std::snprintf(why, sizeof(why), "%s", "an unknown error");
  }
  // The line allocates too: with no memory left it goes unsaid.
  try {
    if (state != nullptr)
      AppendLog(*state, memory ? std::string("Not enough memory for ") + what + ": it was stopped."
                               : std::string(what) + " failed: " + why + ".");
  } catch (...) {
  }
  return failed;
}

}  // namespace drippy::host
