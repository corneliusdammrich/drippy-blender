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

#include "drippy_host_session.h"

#include "drippy_fields.h"

#include <map>

#include <cmath>
#include <cstdio>
#include <utility>

namespace drippy::host {

namespace {

std::string Line(const char* fmt, int n) {
  char buf[200];
  std::snprintf(buf, sizeof(buf), fmt, n);
  return buf;
}

}  // namespace

std::uint64_t AskKey(const FrameAsk& ask) {
  static_assert(FieldCount<FrameAsk>() == 21, "a FrameAsk field was added or removed: hash it in AskKey");
  std::uint64_t h = kFnvBasis;
  auto add = [&h](const auto& v) { h = Fnv(h, &v, sizeof(v)); };
  if (ask.in != nullptr) {
    const Input& in = *ask.in;
    add(in.shape);
    add(in.topo);
    add(in.rainNow.size());
    h = Fnv(h, in.rainNow.data(), in.rainNow.size() * sizeof(double));
    add(in.sourceStreaks.size());
    h = Fnv(h, in.sourceStreaks.data(), in.sourceStreaks.size() * sizeof(SourceStreak));
  }
  for (const SettingSpec& e : SettingsTable()) add(e.get(ask.settings));
  add(ask.range.start);
  add(ask.range.end);
  add(ask.now);
  add(ask.currentFrame);
  add(ask.freezing);
  add(ask.frozenFrame);
  add(ask.interactive);
  add(ask.rendering);
  add(ask.bakeOnAnySurface);
  add(ask.autoUpdate);
  add(ask.asInstances);
  add(ask.kind);
  add(ask.age);
  add(ask.body);
  add(ask.velocity);
  add(ask.wet);
  add(ask.hidden);
  add(ask.skeleton);
  add(ask.tileInstances);
  return h;
}

Session::Session(Hooks hooks) : cache_(std::move(hooks)) {}

std::shared_ptr<const Input> Session::LastInput() const {
  std::lock_guard<std::mutex> lock(inputMutex_);
  return input_;
}

std::shared_ptr<const Held> Session::HeldAt(int frame) const {
  std::lock_guard<std::mutex> lock(heldMutex_);
  return held_ != nullptr && held_->frame == frame ? held_ : nullptr;
}

void Session::SetHeld(std::shared_ptr<const Held> held) {
  std::lock_guard<std::mutex> lock(heldMutex_);
  held_ = std::move(held);
}

void Session::ForgetHeld() { SetHeld(nullptr); }

void Session::CopyFrom(const Session& other) {
  cache_.Adopt(other.cache_.Baked(), other.cache_.Preview(), other.cache_.BakedBytes());
  {
    std::lock_guard<std::mutex> lock(other.heldMutex_);
    std::lock_guard<std::mutex> mine(heldMutex_);
    held_ = other.held_;
  }
  std::lock_guard<std::mutex> lock(other.inputMutex_);
  std::lock_guard<std::mutex> mine(inputMutex_);
  input_ = other.input_;
}

// What is wrong with the object, told once in the log when it changes, and
// that it moves: the mesh is never repaired.
void Session::ReportChild(const Input& in, bool moves) {
  const MeshReport& r = in.mesh.report;
  if (moves && !toldMoves_) cache_.Log("The child moves: the preview follows it, Bake plans the water on its motion.");
  toldMoves_ = moves;
  if (r.droppedFaces != meshDropped_ && r.droppedFaces > 0)
    cache_.Log(Line("The child has %d faces with a corner that is missing or not a number, left out.", r.droppedFaces));
  if (r.flatFaces != meshFlat_ && r.flatFaces > 0) cache_.Log(Line("The child has %d faces of no area.", r.flatFaces));
  if (r.nonManifoldEdges != meshUnjoined_ && r.nonManifoldEdges > 0)
    cache_.Log(Line("The child has %d edges shared by three or more faces, left unjoined there.", r.nonManifoldEdges));
  meshDropped_ = r.droppedFaces;
  meshFlat_ = r.flatFaces;
  meshUnjoined_ = r.nonManifoldEdges;
}

FrameAnswer Session::Frame(const FrameAsk& ask) {
  const std::shared_ptr<const Input>& in = ask.in;
  FrameAnswer answer;
  const ForParts& threads = cache_.HostHooks().threads;
  // An object whose shape changes from one moment to the next moves: the
  // log says so once, a preview is carried with it, and Bake reads its
  // motion. What the engine found wrong with the object is told once too.
  if (ask.now != shapeTime_ && shapeTime_ >= -1e20) childMoves_ = in->shape != lastShape_;
  ReportChild(*in, childMoves_);
  shapeTime_ = ask.now;
  lastShape_ = in->shape;

  const FrameRange& range = ask.range;
  const int current = ClampFrame(ask.currentFrame, range);
  auto at = [&](int end) {
    Settings s = ask.settings;
    s.frameEnd = end;
    return s;
  };
  // Frozen: the water held at its frame rides the object as it stands, and
  // nothing is planned (the user, 2026-10-01). Until it is held, the water
  // of that frame is planned and drawn as ever, and held below.
  const bool freezing = ask.freezing;
  const int frozenAt = ClampFrame(ask.frozenFrame, range);
  if (freezing) {
    if (std::shared_ptr<const Held> held = HeldAt(ask.frozenFrame)) {
      {
        std::lock_guard<std::mutex> lock(inputMutex_);
        input_ = in;
      }
      FrameAnswer h = DrawHeld(*held, *in, at(current), current);
      h.held = held;
      return h;
    }
  }
  const int frame = freezing ? frozenAt : current;
  // A plan used for the frame reaches at least 20 frames past it, and as
  // far as the drawing looks ahead (a thread thins before it parts, over
  // up to twice its life, DrawLooksAhead), never past the range: this is
  // what keeps the frame the bake's (decided with the user, 2026-09-25;
  // TestAPreviewAheadDrawsTheBake). At Breaks up after 2 s that is 4 s,
  // and 20 frames drew 8 to 11 per cent of the points otherwise.
  // A new one is made 20 further, so playing on does not need a new
  // plan at every frame (review of 2026-09-25, I2).
  // Worked out here from the settings asked with, not handed in: a host that
  // forgot it planned 20 frames ahead and drew other water than the bake (the
  // audit of 2026-11-24, F112).
  const double looks = DrawLooksAhead(ask.settings) * ask.settings.fps + 1.0;
  const int span = range.end - range.start + 1;
  const int ahead = looks > (double)kPreviewAhead ? (looks < (double)span ? (int)looks : span) : kPreviewAhead;
  const int wanted = frame + ahead < range.end ? frame + ahead : range.end;
  int planTo = frame + ahead + (kPlanAhead - kPreviewAhead) < range.end
                   ? frame + ahead + (kPlanAhead - kPreviewAhead)
                   : range.end;
  const Settings s = at(wanted);
  // The same water planned before and fallen short: twice as far from the
  // range's start, so playing a shot plans a few times rather than every 20
  // frames from its start, which grew with the square of its length (the
  // audit of 2026-10-07, H6). A plan to a later end draws every earlier frame
  // the same, its splashes too since their budget is per tenth of a second.
  const int had = cache_.PreviewEndFor(*in, s);
  if (had >= 0 && had < wanted) {
    const int doubled = range.start + 2 * (had - range.start);
    if (doubled > planTo) planTo = doubled < range.end ? doubled : range.end;
  }
  Settings further = s;
  further.frameEnd = planTo;

  // A bake that no longer fits the object or the water's settings is
  // dropped: what the object shows and what the file keeps must be the
  // same water. Not in a render, which may build the object finer than
  // the viewport the bake was made in (review of 2026-09-25, C2).
  // Asked with the range's end: a bake that stops short of it is set aside.
  if (!ask.bakeOnAnySurface) cache_.DropBakedUnlessFor(*in, at(range.end));

  Kept kept = cache_.Fitting(*in, s, wanted);
  if (!kept && ask.bakeOnAnySurface) kept = cache_.BakeFor(*in, s, frame);
  // An object moving before any bake: the preview made on the pose it had
  // is carried onto the pose of this frame rather than planned again at
  // every frame. It does not know the motion; the bake does.
  bool carried = false;
  // Drawn from an older plan while the fitting one is made: what is
  // shown, but not the water of these settings and this object, so Freeze
  // waits for the fitting plan rather than holding it (the audit of
  // 2026-10-04).
  bool stale = false;
  if (!kept && childMoves_) {
    kept = cache_.Carried(*in, s, wanted);
    carried = (bool)kept;
    if (carried && !toldCarried_) {
      toldCarried_ = true;
      cache_.Log("The preview carries the water with the moving child; Bake plans it on the motion.");
    }
  }
  if (!kept) {
    if (ask.rendering || (!ask.interactive && ask.autoUpdate)) {
      // A render, a script or an export asks for the frame and waits for
      // it. Right, but slow for a render: the host says so once.
      answer.plannedForRender = ask.rendering;
      kept = cache_.PlanNow(in, further);
      answer.planned = true;
    } else if (ask.interactive && ask.autoUpdate) {
      // The viewport never waits: the plan runs on a thread of its own and
      // the previous water stays until the new one is there. Not while a
      // bake runs on that thread: a preview of another pose would stop it,
      // and Blender lets the artist scrub while it bakes (the review of
      // 2026-10-05). Cinema 4D's window bake runs on its own thread and is
      // not this.
      if (!cache_.SharedState()->baking && cache_.PlanLater(in, further, false, ask.redraw)) answer.planned = true;
      kept = cache_.Shown();
      stale = (bool)kept;
    }
  }
  {
    std::lock_guard<std::mutex> lock(inputMutex_);
    input_ = in;
  }
  if (!kept) return answer;

  // Drawn on the mesh the plan was made on, never on another: its
  // triangle numbers mean nothing there (review of 2026-09-25, C1). A
  // plan kept from other settings, shown while a new one is made, is
  // drawn at its own end at most.
  const int planEnd = kept.plan->settings.frameEnd;
  const int shown = frame < planEnd ? frame : planEnd;
  drippy::Frame drawn;   // the type: Frame is also this class's own call
  FrameRequest request;
  request.t = (double)shown / s.fps;
  // Between two frames, as a renderer's subframe motion blur asks, the
  // water of that moment: rounded to the frame, it stood still while the
  // object moved under it (the audit of 2026-09-29).
  // How far past the frame, kept as it is: worked out again from the time,
  // (29 / 25) * 25 - 29 is a few ulps below zero, and the first frame of a
  // moving bake was drawn on its last pose (the audit of 2026-11-24, F06). No
  // moment past the range's last frame, which no plan reaches (F108).
  const double exact = ask.now * s.fps;
  double pastFrame = 0.0;
  if (!freezing && shown == frame && shown < range.end && exact > (double)shown && exact < (double)shown + 1.0) {
    request.t = exact / s.fps;
    pastFrame = exact - (double)shown;
  }
  // Mist and splash droplets as instances when asked, else triangles. The
  // kind of water per triangle, the age per point, the drop each triangle
  // belongs to, each only when asked or when the frame is being frozen,
  // whose held frame keeps them for a switch turned on later: all off as
  // Drippy ships, they were worked out on every frame for nothing (the
  // audit of 2026-10-04). How fast each point moves when asked.
  request.mistAsInstances = ask.asInstances;
  request.hidden = ask.hidden;
  request.skeleton = ask.skeleton;
  const bool holding = freezing && shown == frozenAt;
  request.channels.kind = ask.kind || holding;
  request.channels.age = ask.age || holding;
  request.channels.body = ask.body || holding;
  request.channels.velocity = ask.velocity;
  // Where water came out of a flow source, for its map and selections,
  // and how tall and wide a source's own streaks are drawn.
  request.channels.source = in->sources != nullptr;
  if (in->sources != nullptr) request.sourceStreaks = &in->sourceStreaks;
  // A moving bake is drawn on the pose it was planned on at this frame, a
  // carried preview on the pose of the moment; both are the planned mesh
  // moved, which the engine is told (Posing).
  const Input& on = *kept.mesh;
  Mesh posed;
  auto skinVelocity = std::make_shared<std::vector<Vec3>>();
  const Mesh* drawOn = &on.mesh;
  bool ownPosition = true;
  if (on.motion != nullptr && on.samples != nullptr && !on.samples->empty()) {
    const SampleAt sample = PoseAt(on, shown, pastFrame);
    const std::size_t k = sample.k;
    posed = PosedAt(on, sample);
    drawOn = &posed;
    request.posing.planned = &on.mesh;
    ownPosition = false;   // the motion holds the object's own position
    // How fast the skin moves at this sample, from the next one (the one
    // before at the range's end), per display second: the water lying on
    // it moves with it.
    if (ask.velocity && on.samples->size() > 1) {
      const std::size_t a = k + 1 < on.samples->size() ? k : k - 1;
      const std::vector<Vec3>& p0 = (*on.samples)[a];
      const std::vector<Vec3>& p1 = (*on.samples)[a + 1];
      const double perSecond = s.fps * (double)on.motionSubs;
      skinVelocity->resize(p0.size());
      for (std::size_t i = 0; i < p0.size() && i < p1.size(); ++i) (*skinVelocity)[i] = (p1[i] - p0[i]) * perSecond;
      request.posing.velocity = skinVelocity.get();
    }
  } else if (carried) {
    posed = PosedMesh(on.mesh, in->mesh.points);
    drawOn = &posed;
    request.posing.planned = &on.mesh;
  }
  // Big Surface's copies as instances only for a host that hands them out.
  Settings drawWith = s;
  if (!ask.tileInstances) drawWith.tileInstances = 0.0;
  DrawFrame(&drawn, *drawOn, *kept.plan, drawWith, request, threads);
  // Big Surface copies nothing on a moving object: said once.
  if (s.tiles > 0.0 && (on.motion != nullptr || carried) && !toldTilesMove_) {
    toldTilesMove_ = true;
    cache_.Log(carried ? "Big Surface copies nothing on a moving object: its flat stretches stay dry until Bake plans it whole."
                       : "Big Surface copies nothing on a moving object: it is planned whole, Amount per square metre.");
  }
  // Where water has been, on the object drawn beside it (a still plan).
  // Not on an object built finer than the plan's (a render of a viewport
  // bake): its points are other points (review of 2026-09-25, I5).
  // Only when the map is asked, or the frame is being frozen: the held
  // frame keeps its wet map, so switching it on later finds one.
  auto wetValues = std::make_shared<std::vector<float>>();
  const bool wetWanted = ask.wet || (freezing && shown == frozenAt);
  std::shared_ptr<const WetMap> wet = wetWanted && kept.mesh->topo == in->topo ? cache_.WetFor(kept, s, in->sources != nullptr ? &in->sourceStreaks : nullptr) : nullptr;
  if (wet) {
    // In parts on the host's threads: every point is its own question, and
    // on one thread the skull's map took a second a frame (the audit of
    // 2026-10-07, H9).
    const Mesh& wetOn = kept.mesh->mesh;
    wetValues->resize(wetOn.points.size());
    InParts(threads, wetValues->size(), 4096, [&](std::size_t a, std::size_t b) {
      WetnessAtPoints(*wet, wetOn, request.t, s, a, b, wetValues->data());
    });
  }
  // The frame to freeze at, drawn on its own pose: a moving bake's sample
  // at that frame, the still object, or a carried preview's object while it
  // stands at that frame, and then held.
  if (freezing && !stale && shown == frozenAt && (!carried || current == frozenAt)) {
    auto held = std::make_shared<Held>();
    held->frame = ask.frozenFrame;
    held->topo = on.topo;
    held->onSamples = on.samples != nullptr;
    FreezeFrame(&held->frozen, drawn, *drawOn, threads);
    held->wet = std::move(*wetValues);
    if (in->sources != nullptr) held->sourceNames = in->sourceNames;
    SetHeld(held);
    FrameAnswer h = DrawHeld(*held, *in, s, current);
    h.held = held;
    h.planned = answer.planned;
    h.plannedForRender = answer.plannedForRender;
    return h;
  }
  answer.drawn = true;
  answer.frame = std::move(drawn);
  answer.settings = s;
  answer.ownPosition = ownPosition;
  if (request.posing.velocity != nullptr) answer.skinVelocity = skinVelocity;
  if (wet) answer.wet = wetValues;
  answer.sourced = in->sources != nullptr;
  if (answer.sourced) answer.sourceNames = in->sourceNames;
  if (s.showZones > 0.0 && kept.plan->tiles && kept.mesh->topo == in->topo) {
    answer.zones = std::make_shared<const std::vector<int>>(ZoneOfTriangles(*kept.plan));
  }
  return answer;
}

std::string Session::TileNote() const {
  const Kept shown = cache_.Shown();
  if (!shown) return "Not planned yet";
  const Plan& plan = *shown.plan;
  if (plan.tiles != nullptr && childMoves_ && shown.mesh->motion == nullptr) {
    return "Nothing is copied while the child moves: Bake plans it";
  }
  std::size_t zones = 0, columns = 0;
  if (TileCounts(plan, &zones, &columns)) {
    if (zones == 0) return "No stretch is flat and big enough to copy";
    return std::to_string(zones) + " flat stretches copied in " + std::to_string(columns) + " columns";
  }
  if (!(plan.settings.tiles > 0.0)) return "Not planned in Big Surface yet";
  if (plan.moving || shown.mesh->motion != nullptr) return "Nothing is copied: the child moves";
  return "Nothing is copied: no stretch is flat and big enough";
}

std::string Session::StatusLine(bool planning) const {
  const double share = cache_.Progress();
  const bool baking = cache_.Baking();
  if (share >= 0.0 && (baking || planning)) return Line(baking ? "baking %d%%" : "planning %d%%", (int)(share * 100.0));
  if (!cache_.Baked()) return "uncached";
  const double mb = (double)cache_.BakedBytes() / (1024.0 * 1024.0);
  return Line("cached, %d MB", (int)(mb + 0.5));
}

// The held frame on the object as it stands at frame `now`: on the object
// itself while it has the triangles it froze on, else on a moving bake's
// pose of that frame (a render building the object finer), else as it
// froze. It stands still: no motion blur (the user, 2026-10-01).
FrameAnswer Session::DrawHeld(const Held& held, const Input& in, const Settings& s, int now) {
  const ForParts& threads = cache_.HostHooks().threads;
  FrameAnswer answer;
  answer.drawn = true;
  answer.settings = s;
  const Kept baked = cache_.Baked();
  if (in.topo == held.topo) {
    DrawFrozen(&answer.frame, held.frozen, in.mesh, nullptr, threads, true);   // topo checked
  } else if (baked && baked.mesh->samples != nullptr && !baked.mesh->samples->empty() &&
             baked.mesh->topo == held.topo) {
    const Input& on = *baked.mesh;
    const Mesh posed = PosedAt(on, PoseAt(on, now));
    DrawFrozen(&answer.frame, held.frozen, posed, nullptr, threads, true);   // topo checked
    answer.ownPosition = false;   // the motion holds the object's own position
  } else {
    answer.frame = held.frozen.frame;
    if (held.onSamples) answer.ownPosition = false;
  }
  answer.sourced = !held.sourceNames.empty();
  if (answer.sourced) answer.sourceNames = held.sourceNames;
  if (in.topo == held.topo) answer.wet = std::make_shared<const std::vector<float>>(held.wet);
  return answer;
}

std::vector<std::vector<std::array<int, 2>>> ZoneOutlines(const Mesh& mesh, const std::vector<int>& zoneOf) {
  int zones = 0;
  for (int z : zoneOf) zones = std::max(zones, z + 1);
  std::vector<std::map<std::pair<int, int>, int>> uses(static_cast<std::size_t>(zones));
  const std::size_t tris = std::min(mesh.tris.size(), zoneOf.size());
  for (std::size_t t = 0; t < tris; ++t) {
    if (zoneOf[t] < 0) continue;
    const std::array<int, 3>& f = mesh.tris[t];
    for (int k = 0; k < 3; ++k) {
      const int a = f[static_cast<std::size_t>(k)], b = f[static_cast<std::size_t>((k + 1) % 3)];
      ++uses[static_cast<std::size_t>(zoneOf[t])][{std::min(a, b), std::max(a, b)}];
    }
  }
  std::vector<std::vector<std::array<int, 2>>> out(static_cast<std::size_t>(zones));
  for (std::size_t t = 0; t < tris; ++t) {
    if (zoneOf[t] < 0) continue;
    const std::array<int, 3>& f = mesh.tris[t];
    for (int k = 0; k < 3; ++k) {
      const int a = f[static_cast<std::size_t>(k)], b = f[static_cast<std::size_t>((k + 1) % 3)];
      if (uses[static_cast<std::size_t>(zoneOf[t])][{std::min(a, b), std::max(a, b)}] == 1) {
        out[static_cast<std::size_t>(zoneOf[t])].push_back({{a, b}});
      }
    }
  }
  return out;
}

std::vector<Vec3> ZoneRibbons(const Mesh& mesh, const std::vector<int>& zoneOf, std::vector<int>* zone) {
  std::vector<Vec3> out;
  zone->clear();
  const std::vector<std::vector<std::array<int, 2>>> lines = ZoneOutlines(mesh, zoneOf);
  if (lines.empty() || mesh.points.empty()) return out;
  Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
  for (const Vec3& q : mesh.points) {
    lo = Vec3{std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z)};
    hi = Vec3{std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z)};
  }
  const double size = Length(hi - lo);
  const double lift = std::max(0.002, 0.0002 * size);
  const double half = 0.5 * std::max(0.005, 0.0013 * size);
  for (std::size_t z = 0; z < lines.size(); ++z) {
    Vec3 n;
    for (std::size_t t = 0; t < zoneOf.size() && t < mesh.tris.size(); ++t) {
      if (zoneOf[t] == static_cast<int>(z)) n = n + mesh.normals[t] * mesh.areas[t];
    }
    if (!(Length(n) > 0.0)) continue;
    n = Normalized(n);
    for (const std::array<int, 2>& e : lines[z]) {
      const Vec3 a = mesh.points[static_cast<std::size_t>(e[0])] + n * lift;
      const Vec3 b = mesh.points[static_cast<std::size_t>(e[1])] + n * lift;
      const Vec3 along = b - a;
      if (!(Length(along) > 0.0)) continue;
      const Vec3 side = Normalized(Cross(n, along)) * half;
      out.push_back(a - side);
      out.push_back(b - side);
      out.push_back(b + side);
      out.push_back(a + side);
      zone->push_back(static_cast<int>(z));
    }
  }
  return out;
}

}  // namespace drippy::host
