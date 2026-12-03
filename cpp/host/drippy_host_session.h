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

// One per Drippy object: what a frame draws. Which plan answers it (the
// bake, the preview, a preview carried onto a moving object's pose, or a
// new plan), how far ahead a preview is planned, the moment between two
// frames a renderer's motion blur asks for, the pose a moving bake is drawn
// on and how fast its skin goes, the wet map, Freeze, and what is told once
// about the object. A host asks for a frame and hands out the answer as its
// own geometry.
#pragma once

#include "drippy_host_cache.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace drippy::host {

// A preview reaches at least this many frames past the frame shown, and a
// new one is planned this many further, so playing on does not ask for a
// new plan at every frame (review of 2026-09-25, I2).
constexpr int kPreviewAhead = 20;
constexpr int kPlanAhead = 40;

struct FrameRange {
  int start = 0;
  int end = 0;
};

// A frame outside the range shows the nearest frame inside it.
inline int ClampFrame(int frame, const FrameRange& r) {
  return frame < r.start ? r.start : (frame > r.end ? r.end : frame);
}

// The water held by Freeze (the user, 2026-10-01): the frame drawn at the
// frame it froze at, each piece riding the object's triangle under it, kept
// in memory and in the scene so it survives a restart without its plan.
struct Held {
  int frame = 0;
  FrozenFrame frozen;
  // The triangles it froze on (Input::topo), which the object must still
  // have for it to ride the object.
  std::uint64_t topo = 0;
  // Frozen on a moving bake's pose, which holds the object's own position.
  bool onSamples = false;
  // The wet map on the object's points at that frame, and the flow
  // sources' names for their selections, as they were.
  std::vector<float> wet;
  std::vector<std::string> sourceNames;
};

struct FrameAsk {
  std::shared_ptr<const Input> in;
  Settings settings;           // everything but frameEnd, which the session sets
  FrameRange range;            // the frames the water is planned for
  double now = 0.0;            // the host's time in seconds
  int currentFrame = 0;        // the frame shown, before clamping
  bool freezing = false;       // Freeze is on
  int frozenFrame = 0;         // the frame it was pressed at, before clamping
  bool interactive = false;    // the viewport: never waits for a plan
  bool rendering = false;      // a render: waits for a plan whatever Auto Update says
  // A render that may build the object finer than the viewport the bake was
  // made in (a Subdivision Surface's render level): the bake is kept and
  // drawn on its own mesh whatever the object now is. Not for a cook that
  // merely has no window, which must see an edited object (Houdini's hython;
  // the audit of 2026-11-24, F43).
  bool bakeOnAnySurface = false;
  bool autoUpdate = true;
  // What the host hands out this frame.
  bool asInstances = false;    // mist and splash droplets as instances
  bool kind = false, age = false, body = false, velocity = false, wet = false;
  // Water left out, a bit per WaterKind (FrameRequest::hidden), from the
  // Output switches (HiddenKinds).
  std::uint32_t hidden = 0;
  // Also what the water is built from, curves and points (Frame::skeleton).
  bool skeleton = false;
  // The host hands Big Surface's copies out as instances (Frame::tiles)
  // when the settings ask; without, they come as triangles of the surface.
  bool tileInstances = false;
  // What a plan finished on its thread asks of the host: draw again. On the
  // plan's thread; the host hands it on to its main thread.
  std::function<void()> redraw;
};

// What `ask` asks for, hashed: every field but `redraw`, which draws
// nothing; the object by its shape, triangles, the rain control's curve and
// its sources' own streak heights (the sources themselves are the host's to
// key, which reads them). Two asks of one key draw one frame from the same
// plans, so a host keeps a frame it drew by it (Houdini's outputs). A field
// added to FrameAsk stops the build until it is hashed here (the audit of
// 2026-11-24, F142).
std::uint64_t AskKey(const FrameAsk& ask);

struct FrameAnswer {
  bool drawn = false;     // false: hand out the object alone
  Frame frame;
  Settings settings;      // what it was drawn with
  // False where a pose holds the object's own position (a moving bake): the
  // water is then not moved by Input::offset.
  bool ownPosition = true;
  // How fast the skin under the water goes, per point, while asked and
  // moving; null otherwise.
  std::shared_ptr<const std::vector<Vec3>> skinVelocity;
  // The wet map at the object's points; null unless asked (or held).
  std::shared_ptr<const std::vector<float>> wet;
  // The flow sources' names, where this frame's water came from any.
  bool sourced = false;
  std::vector<std::string> sourceNames;
  // Set when this frame is the held one.
  std::shared_ptr<const Held> held;
  // With Show zones on and a plan made with Big Surface on this object: per
  // triangle of the object the zone it is in, or -1 (ZoneOfTriangles).
  std::shared_ptr<const std::vector<int>> zones;
  bool planned = false;            // a plan was made, or started on its thread
  bool plannedForRender = false;   // a render planned for want of a cache
};

// The outline of each of Big Surface's zones (FrameAnswer::zones) on `mesh`:
// per zone, in order, the edges of its triangles that no other of its
// triangles shares, each a pair of the mesh's points, in the order of the
// triangles. What a host draws Show zones with: filled, the zones covered the
// water under them (the user, 2026-10-06).
std::vector<std::vector<std::array<int, 2>>> ZoneOutlines(const Mesh& mesh, const std::vector<int>& zoneOf);

// The outlines as ribbons, for a host whose viewport colours faces and not
// lines: per border edge a quad (four points, in order) straddling it in the
// zone's plane, lifted off the surface along the zone's normal, both by the
// object's size (2 mm and 2 cm on a 10 m object respectively, at least 2 mm
// and 5 mm). `zone` gets each quad's zone.
std::vector<Vec3> ZoneRibbons(const Mesh& mesh, const std::vector<int>& zoneOf, std::vector<int>* zone);

class Session {
 public:
  explicit Session(Hooks hooks);
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  FrameAnswer Frame(const FrameAsk& ask);

  PlanCache& Cache() { return cache_; }
  const PlanCache& Cache() const { return cache_; }
  // The object as the last frame read it.
  std::shared_ptr<const Input> LastInput() const;
  // What Big Surface copies of the water shown, as every host says it: how
  // many flat stretches in how many columns, or why nothing.
  std::string TileNote() const;
  // How the cache stands, as every host words it (the audit of 2026-11-24,
  // F116): "baking 40%", "planning 40%" (with `planning`; without, a preview
  // under way is not said, for a line a host keeps in its scene), "cached,
  // 23 MB" (MiB, what the bake takes in the scene) or "uncached".
  std::string StatusLine(bool planning = true) const;
  // The held frame when it is the one frozen at `frame`, else null.
  std::shared_ptr<const Held> HeldAt(int frame) const;
  void SetHeld(std::shared_ptr<const Held> held);
  // Freeze pressed anew: the next frame at its frame holds the water again.
  void ForgetHeld();
  // A copy of the object (a duplicate, an undo step, a render's document)
  // shares the plans and the held frame rather than copying them.
  void CopyFrom(const Session& other);

 private:
  FrameAnswer DrawHeld(const Held& held, const Input& in, const Settings& s, int now);
  void ReportChild(const Input& in, bool moves);

  PlanCache cache_;
  mutable std::mutex inputMutex_;
  std::shared_ptr<const Input> input_;
  mutable std::mutex heldMutex_;
  std::shared_ptr<const Held> held_;
  // Whether the object's shape changed from one moment to the next, and what
  // was told of it once.
  std::atomic<bool> childMoves_{false};
  bool toldMoves_ = false;
  bool toldCarried_ = false;
  bool toldTilesMove_ = false;
  double shapeTime_ = -1e30;
  std::uint64_t lastShape_ = 0;
  int meshDropped_ = 0;
  int meshFlat_ = 0;
  int meshUnjoined_ = 0;
};

}  // namespace drippy::host
