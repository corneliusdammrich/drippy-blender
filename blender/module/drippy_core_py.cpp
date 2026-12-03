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

// drippy_core_py: Drippy's engine and host layer for Blender
// (docs/hosts/blender.md, docs/superpowers/specs/2026-10-04-blender-addon-design.md).
//
// The Blender host in C++: a Session per Drippy object, the std pool lent to
// the engine, a std thread for the plan, and a frame handed to Python as
// numpy arrays. Python only moves data between Blender and here; every
// decision is the host layer's. Every call that plans or draws lets go of
// the GIL.
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include "drippy.h"
#include "drippy_host.h"
#include "drippy_host_polygons.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#ifndef DRIPPY_MODULE_VERSION
#define DRIPPY_MODULE_VERSION "0.0.0-dev"
#endif

namespace nb = nanobind;
using namespace drippy;

namespace {

// A vector handed to numpy without a copy: the array owns it.
template <class T>
nb::ndarray<nb::numpy, T> Own(std::vector<T>&& v, std::initializer_list<std::size_t> shape) {
  auto* kept = new std::vector<T>(std::move(v));
  nb::capsule owner(kept, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
  return nb::ndarray<nb::numpy, T>(kept->data(), shape, owner);
}

template <class T>
nb::object OwnOrNone(std::vector<T>&& v, std::initializer_list<std::size_t> shape, bool asked) {
  if (!asked) return nb::none();
  return nb::cast(Own(std::move(v), shape));
}

// The bytes of a bytes or a bytearray as they lie, read without a copy: a
// bake kept in parts comes as one bytearray (frame.get_bytes), since a bytes
// joined from them held every part and its copy beside the whole.
class Bytes {
 public:
  explicit Bytes(nb::handle h) {
    ok_ = PyObject_GetBuffer(h.ptr(), &view_, PyBUF_SIMPLE) == 0;
    if (!ok_) {
      PyErr_Clear();
      throw nb::type_error("bytes or a bytearray expected");
    }
  }
  ~Bytes() {
    if (ok_) PyBuffer_Release(&view_);
  }
  Bytes(const Bytes&) = delete;
  Bytes& operator=(const Bytes&) = delete;
  const unsigned char* data() const { return static_cast<const unsigned char*>(view_.buf); }
  std::size_t size() const { return (std::size_t)view_.len; }

 private:
  Py_buffer view_{};
  bool ok_ = false;
};

// A dict the add-on hands in, read by its keys: a key the call does not
// know, or one it reads and was not handed, raises, so a key misspelt on
// either side is said rather than read as a value no panel set (the audit of
// 2026-11-24, F154: the texture bake's size fell back to 4096 and its format
// to EXR, where the panel opens at 1024 and TIFF).
class Keys {
 public:
  Keys(const nb::dict& d, const char* what, const std::vector<const char*>& known) : d_(d), what_(what) {
    for (auto item : d_) {
      const std::string key = nb::cast<std::string>(nb::str(item.first));
      bool found = false;
      for (const char* k : known) found = found || key == k;
      if (!found) throw nb::key_error((what_ + ": no key " + key).c_str());
    }
  }
  nb::object operator[](const char* key) const {
    if (!d_.contains(key)) throw nb::key_error((what_ + ": " + key + " is missing").c_str());
    return d_[key];
  }
  double Num(const char* key) const { return nb::cast<double>((*this)[key]); }
  int Int(const char* key) const { return (int)Num(key); }
  bool Flag(const char* key) const { return nb::cast<bool>((*this)[key]); }
  std::string Text(const char* key) const { return nb::cast<std::string>((*this)[key]); }

 private:
  const nb::dict& d_;
  std::string what_;
};

// Every key of a frame's ask (frame.ask_for): a frame reads all of them, a
// bake only the panel's values and the scene's.
const std::initializer_list<const char*> kAskKeys = {
    "growth", "values",       "seed",       "fps",         "frame_start",  "frame_end", "current_frame",
    "now",    "interactive",  "rendering",  "auto_update", "as_instances", "hidden",    "kind",
    "age",    "drop_id",      "velocity",   "source",      "wet",          "freezing",  "frozen_frame"};

const char* KindName(host::ExposedKind k) {
  switch (k) {
    case host::ExposedKind::Value: return "value";
    case host::ExposedKind::Whole: return "whole";
    case host::ExposedKind::Check: return "check";
    case host::ExposedKind::Choice: return "choice";
    case host::ExposedKind::Scene: return "scene";
  }
  return "value";
}

// A section's name as the panels know it (host::Section).
const char* SectionName(host::Section s) {
  switch (s) {
    case host::Section::Global: return "global";
    case host::Section::Meshing: return "meshing";
    case host::Section::BigSurface: return "bigsurface";
    case host::Section::FluidTop: return "fluidtop";
    case host::Section::Fluid: return "fluid";
    case host::Section::Condensation: return "condensation";
    case host::Section::Splashes: return "splashes";
    case host::Section::SplashStreaks: return "splashstreaks";
    case host::Section::Cache: return "cache";
    case host::Section::WetSettings: return "wetsettings";
  }
  return "";
}

// The controls every host shows, in Cinema 4D's order, each with how it
// looks and where it stands (its section and the Mode it shows in): what the
// panels are built from.
nb::list Controls() {
  nb::list out;
  for (const host::Exposed& e : host::ExposedControls()) {
    nb::dict c;
    c["id"] = e.id;
    c["kind"] = KindName(e.kind);
    c["section"] = SectionName(e.section);
    c["shown"] = e.shown == host::ShownIn::Standard ? "standard" : e.shown == host::ShownIn::BigSurface ? "bigsurface" : "both";
    c["opens"] = host::OpensAt(e);
    c["percent"] = e.percent;
    // Seed and Subframes, scene values, look as the host layer's rows say,
    // as in Cinema 4D (odrippy.res).
    const ControlLook& look = *host::LookOf(e.id);
    c["label"] = look.label;
    c["tip"] = look.tip;
    c["min"] = look.min;
    c["max"] = look.max;
    c["step"] = look.step;
    nb::list labels;
    for (const std::string& l : look.labels) labels.append(l);
    c["labels"] = labels;
    out.append(c);
  }
  return out;
}

// The panel's values and the scene's of an ask, read once, so a plan's
// thread can make settings from them without Python (host::Values,
// host::SettingsOf). A control the values leave out opens at what ships, the
// panel's own default, as a dump of a scene leaves out what it does not
// have; one the panel does not have raises.
host::Values ValuesOf(const nb::dict& ask) {
  const Keys k(ask, "ask", kAskKeys);
  const nb::dict given = nb::cast<nb::dict>(k["values"]);
  std::vector<std::string> ids;
  for (const host::Exposed& e : host::ExposedControls())
    if (e.kind != host::ExposedKind::Scene) ids.push_back(e.id);
  for (auto item : given) {
    const std::string id = nb::cast<std::string>(nb::str(item.first));
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) throw nb::key_error(("values: no control " + id).c_str());
  }
  const double seed = k.Num("seed");
  host::Values v = host::ValuesFrom([&](const host::Exposed& e) -> double {
    if (e.kind == host::ExposedKind::Scene) return std::string(e.id) == "seed" ? seed : host::OpensAt(e);
    return given.contains(e.id) ? nb::cast<double>(given[e.id]) : host::OpensAt(e);
  });
  v.fps = k.Num("fps");
  v.frameStart = k.Int("frame_start");
  v.frameEnd = k.Int("frame_end");
  if (v.frameEnd < v.frameStart) v.frameEnd = v.frameStart;
  return v;
}

// A flow source's controls as the panel hands them in: every row of the host
// layer's SourceLooks under its id, as shown (a percentage in per cent).
std::vector<const char*> SourceKeys() {
  std::vector<const char*> keys{"name", "weights"};
  for (const host::SourceLook& l : host::SourceLooks()) keys.push_back(l.id);
  return keys;
}

// The object's UVs and names for Bake Textures, as the addon reads them
// (TexInput): `uv` (M, 6), `object` (M,), and per object `names`, `phong`,
// `has_uv` and `uv_note`.
std::shared_ptr<const host::TexInput> TexInputOf(const nb::dict& dict) {
  const Keys d(dict, "tex", {"uv", "object", "names", "phong", "has_uv", "uv_note"});
  auto tex = std::make_shared<host::TexInput>();
  auto uv = nb::cast<nb::ndarray<const float, nb::shape<-1, 6>, nb::c_contig, nb::device::cpu>>(d["uv"]);
  auto object = nb::cast<nb::ndarray<const std::int32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu>>(d["object"]);
  tex->uv.resize(uv.shape(0));
  std::memcpy(tex->uv.data(), uv.data(), tex->uv.size() * sizeof(std::array<float, 6>));
  tex->object.assign(object.data(), object.data() + object.shape(0));
  for (nb::handle h : nb::cast<nb::list>(d["names"])) tex->names.push_back(nb::cast<std::string>(h));
  for (nb::handle h : nb::cast<nb::list>(d["phong"])) tex->phongDegrees.push_back(nb::cast<double>(h));
  for (nb::handle h : nb::cast<nb::list>(d["has_uv"])) tex->hasUv.push_back(nb::cast<bool>(h) ? 1 : 0);
  for (nb::handle h : nb::cast<nb::list>(d["uv_note"])) tex->uvNote.push_back(nb::cast<std::string>(h));
  return tex;
}

// A file path from the layer's UTF-8, and back.
std::filesystem::path PathOf(const std::string& utf8) { return std::filesystem::u8path(utf8); }

std::string Utf8Of(const std::filesystem::path& p) { return p.u8string(); }

// Bake Textures on a thread of its own: how far it is, its outcome once it
// ended, and the addon's image writer, which its writers call with the GIL
// taken.
struct TexRun {
  std::unique_ptr<host::Background> thread;
  std::atomic<double> share{-1.0};
  std::atomic<bool> stop{false};
  std::atomic<bool> running{false};
  std::mutex mutex;
  host::TexBakeOutcome outcome;
  bool ended = false;
  nb::object writer;   // let go of on the main thread only
};

struct PySession {
  host::Session session{host::StdHooks()};
  std::shared_ptr<TexRun> tex = std::make_shared<TexRun>();
  std::shared_ptr<const host::Input> in;
  std::vector<std::array<int, 3>> tris;   // as handed in, for a moving bake
  std::shared_ptr<std::atomic<bool>> landed = std::make_shared<std::atomic<bool>>(false);
  // A surface's samples for Bake, read on Blender's main thread and
  // collected as every host's are (host::Sampler): one pose while every pose
  // equals the first, so a still surface's every pose is never held (the
  // audit of 2026-10-07, H11), and handed to Bake as they are, never copied
  // (L2).
  std::shared_ptr<host::Sampler> motionRead;

  void BeginMotion(int start, int end, int subs) { motionRead = std::make_shared<host::Sampler>(start, end, subs); }

  // The next sample: the surface's points (N, 3) and triangles (M, 3) there,
  // and the keyed controls (host::KeyedControls) by id. False when its
  // points or its triangles differ from the first sample's.
  bool MotionPose(nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> points,
                  nb::ndarray<const std::int32_t, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> triangles,
                  const nb::dict& controls) {
    if (motionRead == nullptr) throw nb::value_error("begin_motion first");
    std::vector<ControlValue> keyed;
    for (const std::string& id : host::KeyedControls()) {
      if (!controls.contains(id.c_str())) throw nb::key_error(("motion: " + id + " is missing").c_str());
      keyed.push_back({id, nb::cast<double>(controls[id.c_str()])});
    }
    std::vector<Vec3> pts(points.shape(0));
    std::memcpy(pts.data(), points.data(), pts.size() * sizeof(Vec3));
    std::vector<std::array<int, 3>> t(triangles.shape(0));
    std::memcpy(t.data(), triangles.data(), t.size() * sizeof(std::array<int, 3>));
    const std::uint64_t polygons = host::Fnv(host::kFnvBasis, t.data(), t.size() * sizeof(t[0]));
    if (!motionRead->Pose(std::move(pts), polygons, motionRead->Posed() == 0 ? &t : nullptr)) return false;
    motionRead->Controls(keyed);
    return true;
  }

  nb::dict SetObject(nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> points,
                     nb::ndarray<const std::int32_t, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> triangles,
                     std::array<double, 3> gravity, std::array<double, 3> offset, std::array<double, 3> scale,
                     double surfaceOffset, nb::list sources) {
    auto next = std::make_shared<host::Input>();
    std::vector<Vec3> pts(points.shape(0));
    std::memcpy(pts.data(), points.data(), pts.size() * sizeof(Vec3));
    std::vector<std::array<int, 3>> t(triangles.shape(0));
    std::memcpy(t.data(), triangles.data(), t.size() * sizeof(std::array<int, 3>));
    {
      nb::gil_scoped_release free;
      // Surface Offset: the water lies on the object moved out along its
      // normals, as in Cinema 4D; the object itself is not moved.
      if (surfaceOffset != 0.0) pts = OffsetPoints(pts, t, surfaceOffset);
      // A surface whose points alone moved (a deforming one) is posed on the
      // last one handed in rather than built again (host::MeshFor, the audit
      // of 2026-10-07, H7).
      next->mesh = host::MeshFor(in != nullptr ? &in->mesh : nullptr, in != nullptr ? &tris : nullptr, std::move(pts), t);
      next->gravity = {gravity[0], gravity[1], gravity[2]};
      next->offset = {offset[0], offset[1], offset[2]};
      next->scale = {scale[0], scale[1], scale[2]};
      next->surfaceOffset = surfaceOffset;
      host::Fingerprint(next.get());
    }
    // The flow sources switched on: each its controls, its name and its
    // strength per triangle handed in (`weights`); only one that gives water
    // somewhere, as in Cinema 4D (host::AddSource).
    const std::vector<const char*> keys = SourceKeys();
    for (nb::handle h : sources) {
      const nb::dict dict = nb::cast<nb::dict>(h);
      const Keys d(dict, "source", keys);
      auto strength = nb::cast<nb::ndarray<const float, nb::ndim<1>, nb::c_contig, nb::device::cpu>>(d["weights"]);
      // One strength per triangle, or the sources were read wrong: cut to fit,
      // two sources naming one attribute gave the later objects the first's
      // strengths without a word (the audit of 2026-11-24, F58).
      if (strength.shape(0) != t.size())
        throw nb::value_error("a source's strength does not have one value per triangle");
      std::vector<float> per(strength.data(), strength.data() + strength.shape(0));
      // Each as held, a percentage as a share (host::SourceLooks).
      const host::SourceControls c = host::SourceControlsOf(
          [&](const host::SourceLook& l) { return d.Num(l.id) / (l.percent ? 100.0 : 1.0); });
      host::AddSource(next.get(), d.Text("name"), c, std::move(per));
    }
    tris = std::move(t);
    in = next;
    nb::dict report;
    report["triangles"] = in->mesh.tris.size();
    report["dropped"] = in->mesh.report.droppedFaces;
    report["flat"] = in->mesh.report.flatFaces;
    report["unjoined"] = in->mesh.report.nonManifoldEdges;
    return report;
  }

  host::FrameAsk AskOf(const nb::dict& ask) const {
    const Keys k(ask, "ask", kAskKeys);
    host::FrameAsk a;
    a.in = in;
    const host::Values v = ValuesOf(ask);
    a.settings = host::SettingsOf(v, in->gravity);
    a.range = {v.frameStart, v.frameEnd};
    a.currentFrame = k.Int("current_frame");
    a.now = k.Num("now");
    a.freezing = k.Flag("freezing");
    a.frozenFrame = k.Int("frozen_frame");
    a.interactive = k.Flag("interactive");
    a.rendering = k.Flag("rendering");
    // A render evaluates the Surface at its modifiers' render levels, finer than
    // the viewport the bake was made in: the bake is drawn on its own mesh.
    a.bakeOnAnySurface = a.rendering;
    a.autoUpdate = k.Flag("auto_update");
    a.asInstances = k.Flag("as_instances");
    a.hidden = (std::uint32_t)k.Num("hidden");
    a.kind = k.Flag("kind");
    a.age = k.Flag("age");
    a.body = k.Flag("drop_id");
    a.velocity = k.Flag("velocity");
    a.wet = k.Flag("wet");
    std::shared_ptr<std::atomic<bool>> flag = landed;
    a.redraw = [flag]() { *flag = true; };
    return a;
  }

  nb::object Frame(const nb::dict& ask) {
    if (in == nullptr) return nb::none();
    // The Growth control's F-curve over the range, with the surface: a copy
    // of it only when the curve changed (host::Input::rainNow, F40).
    const Keys k(ask, "ask", kAskKeys);
    std::vector<double> growth;
    for (nb::handle h : nb::cast<nb::list>(k["growth"])) growth.push_back(nb::cast<double>(h));
    if (growth != in->rainNow) {
      auto keyed = std::make_shared<host::Input>(*in);
      keyed->rainNow = std::move(growth);
      in = keyed;
    }
    const host::FrameAsk a = AskOf(ask);
    host::FrameAnswer answer;
    host::WaterArrays w;
    host::WaterChannels want;
    want.kind = a.kind;
    want.age = a.age;
    want.dropId = a.body;
    want.velocity = a.velocity;
    want.source = k.Flag("source");
    {
      nb::gil_scoped_release free;
      answer = host::Guarded(session.Cache().SharedState().get(), "drawing the water", host::FrameAnswer(),
                             [&]() { return session.Frame(a); });
      if (answer.drawn) w = host::BuildWaterArrays(answer.frame, answer.settings, !a.asInstances, want);
    }
    nb::dict out;
    out["drawn"] = answer.drawn;
    out["planned"] = answer.planned;
    out["planned_for_render"] = answer.plannedForRender;
    out["own_position"] = answer.ownPosition;
    out["held"] = answer.held != nullptr;
    const std::size_t np = w.points.size() / 3, nt = w.tris.size() / 3;
    out["points"] = Own(std::move(w.points), {np, 3});
    out["tris"] = Own(std::move(w.tris), {nt, 3});
    out["kind"] = OwnOrNone(std::move(w.kind), {nt}, want.kind && answer.drawn);
    out["age"] = OwnOrNone(std::move(w.age), {np}, want.age && answer.drawn);
    out["drop_id"] = OwnOrNone(std::move(w.dropId), {np}, want.dropId && answer.drawn);
    out["velocity"] = OwnOrNone(std::move(w.velocity), {np, 3}, want.velocity && answer.drawn);
    const bool sourced = !w.source.empty();
    out["source"] = OwnOrNone(std::move(w.source), {np}, sourced);
    out["source_of"] = OwnOrNone(std::move(w.sourceOf), {nt}, sourced);
    const std::size_t nm = w.mist.size() / 12, ns = w.splash.size() / 12;
    out["mist"] = Own(std::move(w.mist), {nm, 4, 3});
    out["splash"] = Own(std::move(w.splash), {ns, 4, 3});
    std::vector<float> wet = answer.wet != nullptr ? *answer.wet : std::vector<float>();
    const std::size_t nw = wet.size();
    out["wet"] = OwnOrNone(std::move(wet), {nw}, answer.wet != nullptr);
    nb::list names;
    for (const std::string& n : answer.sourceNames) names.append(n);
    out["source_names"] = names;
    // The two shapes the droplets are copies of, with Droplets as instances:
    // the mist lens and the splash droplet, each in its own unit frame.
    auto shape = [](const Surface& s) {
      std::vector<double> p;
      std::vector<int> t;
      for (const Vec3& q : s.points) p.insert(p.end(), {q.x, q.y, q.z});
      for (const auto& tri : s.tris) t.insert(t.end(), {tri[0], tri[1], tri[2]});
      const std::size_t np = s.points.size(), nt = s.tris.size();
      return nb::make_tuple(Own(std::move(p), {np, 3}), Own(std::move(t), {nt, 3}));
    };
    if (a.asInstances && answer.drawn) {
      out["mist_shape"] = shape(MistLens(answer.settings));
      out["splash_shape"] = shape(SplashDroplet(answer.settings));
    }
    out["tile_note"] = session.TileNote();
    return out;
  }

  // Bake: the whole range on a thread of its own. With `motion`, the
  // surface and the keyed controls read at every sample on Blender's main
  // thread (begin_motion, motion_pose) are handed over, moving or still.
  bool Bake(const nb::dict& ask, bool motion) {
    if (in == nullptr) return false;
    const host::Values values = ValuesOf(ask);
    const Settings s = host::SettingsOf(values, in->gravity);
    host::BakeMotion moving;
    moving.subs = 1;
    moving.surfaceOffsetMetres = in->surfaceOffset;
    if (motion) {
      if (motionRead == nullptr) throw nb::value_error("bake with motion: begin_motion and motion_pose first");
      moving.subs = motionRead->Subs();
      moving.read = host::MotionReadBefore(std::move(motionRead));
      motionRead.reset();
      // A keyed control: the settings at its largest value (host::AtControls).
      const Vec3 gravity = in->gravity;
      moving.atControls = [values, gravity](const std::vector<ControlValue>& at) {
        return host::AtControls(values, gravity, at);
      };
    }
    std::shared_ptr<std::atomic<bool>> flag = landed;
    return session.Cache().PlanLater(in, s, true, [flag]() { *flag = true; }, std::move(moving));
  }

  // Whether a plan landed since last asked: the addon redraws then.
  bool TakeLanded() { return landed->exchange(false); }

  // Bake Textures from the bake of this water: `job` as the panel sets it,
  // `tex` the object's UVs, `writer(path, format, depth, data)` writes one
  // image (data (size, size, channels) float32, row 0 at the bottom, valid
  // only during the call) and returns None, or why it could not. "started";
  // "no bake" when there is no bake of this water to bake from; "busy". With
  // `wait`, returns when it has ended.
  std::string BakeTextures(const nb::dict& ask, const nb::dict& job, const nb::dict& texDict, nb::object writer,
                           bool wait) {
    if (in == nullptr) return "no object";
    if (tex->running) return "busy";
    const host::Values values = ValuesOf(ask);
    const Settings s = host::SettingsOf(values, in->gravity);
    // The bake of this water, as Cinema 4D takes it: never a preview, whose
    // one still pose every frame of a moving object would be baked on.
    host::Kept kept = session.Cache().BakeOf(*in, s, s.frameEnd);
    if (!kept) return "no bake";
    auto withTex = std::make_shared<host::Input>(*in);
    withTex->tex = TexInputOf(texDict);
    const Keys k(job, "job",
                 {"wet", "height", "normal", "mask", "size", "max_height", "directx", "antialias", "border", "format",
                  "depth", "compression", "folder", "subfolders", "name", "first", "last"});
    host::TexBakeJob j;
    j.maps.wet = k.Flag("wet");
    j.maps.height = k.Flag("height");
    j.maps.normal = k.Flag("normal");
    j.maps.mask = k.Flag("mask");
    j.options.size = k.Int("size");
    j.options.maxHeight = k.Num("max_height");
    j.options.directX = k.Flag("directx");
    j.options.antialias = k.Flag("antialias");
    j.options.border = k.Int("border");
    j.format = k.Int("format");
    j.depth = k.Int("depth");   // moved to what the format holds by the layer
    j.compression = k.Int("compression");
    j.folder = k.Text("folder");
    j.subfolders = k.Flag("subfolders");
    j.name = k.Text("name");
    if (j.name.empty()) j.name = "$object";
    j.first = k.Int("first");
    j.last = k.Int("last");

    std::shared_ptr<TexRun> run = tex;
    if (run->thread != nullptr) {
      nb::gil_scoped_release free;
      run->thread->Wait();   // the last one has ended (running is false); its thread joined
    }
    run->writer = writer;
    run->share = 0.0;
    run->stop = false;
    run->ended = false;
    run->running = true;
    PyObject* write = writer.ptr();   // kept alive by run->writer until the next bake
    host::TexFiles files;
    files.join = [](const std::string& dir, const std::string& name) { return Utf8Of(PathOf(dir) / PathOf(name)); };
    files.makeDir = [](const std::string& dir) {
      std::error_code e;
      std::filesystem::create_directories(PathOf(dir), e);
      return std::filesystem::is_directory(PathOf(dir), e);
    };
    files.write = [write](const std::string& file, int format, int depth, const std::string& compression,
                          int channels, const float* data, int size, std::string* why) {
      nb::gil_scoped_acquire gil;
      try {
        const std::size_t shape[3] = {(std::size_t)size, (std::size_t)size, (std::size_t)channels};
        nb::ndarray<nb::numpy, const float> image(data, 3, shape, nb::handle());
        nb::object said = nb::borrow<nb::object>(write)(file, format, depth, image, compression);
        if (said.is_none()) return true;
        *why = nb::cast<std::string>(nb::str(said));
      } catch (const std::exception& e) {
        *why = std::string("Could not write ") + file + ": " + e.what();
      }
      return false;
    };
    files.sizeOf = [](const std::string& file) {
      std::error_code e;
      const auto n = std::filesystem::file_size(PathOf(file), e);
      return e ? 0LL : (long long)n;
    };
    const host::Hooks& hooks = session.Cache().HostHooks();
    std::shared_ptr<host::PlanCache::State> state = session.Cache().SharedState();
    auto work = [run, hooks, files, state, kept, withTex, s, j](const std::function<bool()>& stopped) {
      const host::TexBakeOutcome done = host::BakeTextures(
          hooks, files, state, kept, withTex, s, nullptr, j, [&]() { return run->stop.load() || stopped(); },
          [&](double x) { run->share = x; });
      {
        std::lock_guard<std::mutex> lock(run->mutex);
        run->outcome = done;
        run->ended = true;
      }
      run->share = -1.0;
      run->running = false;
    };
    run->thread = hooks.background();
    if (run->thread == nullptr || !run->thread->Start(work)) {
      run->running = false;
      return "no thread";
    }
    if (wait) {
      nb::gil_scoped_release free;
      run->thread->Wait();
    }
    return "started";
  }

  // How the last texture bake ended, told once; None while it runs.
  nb::object TexOutcome() {
    std::lock_guard<std::mutex> lock(tex->mutex);
    if (!tex->ended) return nb::none();
    nb::dict d;
    d["started"] = tex->outcome.started;
    d["cancelled"] = tex->outcome.cancelled;
    d["failed"] = tex->outcome.failed;
    d["frames"] = tex->outcome.frames;
    d["of"] = tex->outcome.of;
    d["files"] = tex->outcome.files;
    d["why"] = tex->outcome.why;
    tex->ended = false;
    // The bake is over: its writer is let go of here, with the GIL held.
    tex->writer = nb::object();
    return d;
  }

  // Stops a texture bake and waits for it, with the GIL free for the
  // writers that take it.
  void StopTextures() {
    tex->stop = true;
    if (tex->thread != nullptr) {
      nb::gil_scoped_release free;
      tex->thread->StopAndWait();
    }
    tex->writer = nb::object();
  }

  ~PySession() {
    // Called with the GIL held: the writers that take it are waited for
    // with it let go of, then the writer is let go of here.
    if (tex->thread != nullptr) StopTextures();
  }
};

}  // namespace

NB_MODULE(drippy_core_py, m) {
  m.doc() = "Drippy's engine and host layer for Blender.";
  m.attr("__version__") = DRIPPY_MODULE_VERSION;
  m.attr("water_version") = kWaterVersion;
  m.def("controls", &Controls, "The controls every host shows, in Cinema 4D's order, with how each looks.");
  m.def("off_in_big_surface", []() {
    nb::list out;
    for (const std::string& n : host::OffInBigSurfaceIds()) out.append(n);
    return out;
  }, "What Big Surface greys out, as every host does (host::OffInBigSurface).");
  m.def("presets", []() {
    nb::list out;
    for (const host::Preset& p : host::Presets()) {
      nb::dict values;
      for (const ControlValue& v : p.values) values[v.id.c_str()] = v.value;
      out.append(nb::make_tuple(p.id, p.label, values));
    }
    return out;
  }, "The presets every host offers, each a look's controls by id (host::Presets).");
  m.def("output_switches", []() {
    nb::list out;
    for (const host::OutputSwitch& o : host::kOutputSwitches) out.append(nb::make_tuple(o.id, o.label, o.kinds));
    return out;
  }, "The Output switches every host shows, each with the kinds of water it hands out (host::kOutputSwitches).");
  m.def("grey_rules", []() {
    nb::list out;
    for (const host::GreyRule& r : host::GreyRules()) out.append(nb::make_tuple(r.id, r.by, r.is));
    return out;
  }, "Which control is greyed out while which other holds which value, as every host does (host::GreyRules).");
  m.def("source_strength_most", []() { return host::kSourceStrengthMost; },
        "The most a flow source's Strength goes to, as a share of its Flow (host::kSourceStrengthMost).");
  m.def("sections", []() {
    nb::list out;
    for (int k = 0; k < host::kSectionCount; ++k)
      out.append(nb::make_tuple(SectionName((host::Section)k), host::SectionLabel((host::Section)k)));
    return out;
  }, "Every section a control stands in, in order, each its name and its label (host::Section).");
  m.def("keyed_controls", []() {
    nb::list out;
    for (const std::string& id : host::KeyedControls()) out.append(id);
    return out;
  }, "The controls a bake reads at every frame, by id (host::KeyedControls).");
  m.def("source_controls", []() {
    nb::list out;
    for (const host::SourceLook& l : host::SourceLooks()) {
      nb::dict c;
      const char* kinds[] = {"value", "whole", "check", "choice", "frame"};
      c["id"] = l.id;
      c["prop"] = l.prop != nullptr ? l.prop : l.id;
      c["label"] = l.label;
      c["kind"] = kinds[(int)l.kind];
      c["min"] = l.min;
      c["max"] = l.max;
      c["percent"] = l.percent;
      c["tip"] = l.tip;
      c["opens"] = host::SourceShownOpens(l);
      c["overrides"] = l.overrides;
      nb::object with = nb::none();
      for (const host::SourceLook& s : host::SourceLooks())
        if (l.onlyWith != nullptr && std::string(s.id) == l.onlyWith) with = nb::str(s.prop != nullptr ? s.prop : s.id);
      c["only_with"] = with;
      nb::list labels;
      for (const std::string& n : l.labels) labels.append(n);
      c["labels"] = labels;
      out.append(c);
    }
    return out;
  }, "A flow source's controls, in the order every host shows them, with how each looks (host::SourceLooks): "
     "`prop` the property it is kept in, `only_with` the tick box it is greyed out without.");
  m.def("exr_compressions", []() {
    nb::list out;
    for (const host::ExrCompression& c : host::kExrCompressions) out.append(nb::make_tuple(c.id, c.label));
    return out;
  }, "The compressions an EXR is written with, in the menu's order (host::kExrCompressions).");
  m.def("exr_compression_default", []() { return host::kExrCompressionDefault; });
  m.def("tex_formats", []() {
    nb::list out;
    for (const host::TexFormat& f : host::kTexFormats) {
      nb::list depths;
      for (int i = 0; i < f.depthCount; ++i) depths.append(f.depths[i]);
      out.append(nb::make_tuple(f.ext, depths));
    }
    return out;
  }, "The Format menu every host shows, in its order: each its extension and the bits a channel it holds "
     "(host::kTexFormats).");
  m.def("nearest_tex_depth", &host::NearestTexDepth, nb::arg("format"), nb::arg("bits"),
        "The depth a format holds nearest `bits`, what a bake is written at (host::NearestTexDepth).");
  m.def("tex_on_disk", &host::TexOnDisk, nb::arg("frames"), nb::arg("size"), nb::arg("channels"), nb::arg("bits"),
        nb::arg("several"), "The line beside Bake Textures, as every host words it (host::TexOnDisk).");
  m.def("polygon_triangles",
        [](nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> points,
           nb::ndarray<const std::int32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> counts) {
          const double* p = points.data();
          const std::size_t rows = points.shape(0);
          std::vector<std::int32_t> out;
          std::vector<Vec3> corners;
          std::size_t at = 0;
          for (std::size_t k = 0; k < counts.shape(0); ++k) {
            const std::int32_t n = counts.data()[k];
            if (n < 3 || at + (std::size_t)n > rows) throw nb::value_error("polygon_triangles: counts do not fit the points");
            corners.clear();
            for (std::size_t i = at; i < at + (std::size_t)n; ++i) corners.push_back({p[3 * i], p[3 * i + 1], p[3 * i + 2]});
            for (const std::array<int, 3>& t : host::PolygonTriangles(corners)) out.insert(out.end(), {t[0], t[1], t[2]});
            at += (std::size_t)n;
          }
          if (at != rows) throw nb::value_error("polygon_triangles: counts do not fit the points");
          const std::size_t nt = out.size() / 3;
          return Own(std::move(out), {nt, 3});
        },
        nb::arg("points"), nb::arg("counts"),
        "Each polygon's triangles (host::PolygonTriangles) by its corners, `counts` corners a polygon one after "
        "another in `points`: (sum of counts less two each, 3) corner indices within each polygon, a fan from the "
        "first corner for a convex one, its ears for a concave one.");
  m.def("kind_names", []() {
    nb::list out;
    for (const char* n : host::kKindNames) out.append(n);
    return out;
  });

  nb::class_<PySession>(m, "Session")
      .def(nb::init<>())
      .def("set_object", &PySession::SetObject, nb::arg("points"), nb::arg("tris"), nb::arg("gravity"),
           nb::arg("offset"), nb::arg("scale"), nb::arg("surface_offset") = 0.0, nb::arg("sources") = nb::list())
      .def("frame", &PySession::Frame, nb::arg("ask"))
      .def("bake", &PySession::Bake, nb::arg("ask"), nb::arg("motion") = false)
      .def("take_landed", &PySession::TakeLanded)
      .def("begin_motion", &PySession::BeginMotion, nb::arg("start"), nb::arg("end"), nb::arg("subs"))
      .def("motion_pose", &PySession::MotionPose, nb::arg("points"), nb::arg("tris"), nb::arg("controls"))
      .def("motion_moves", [](PySession& p) { return p.motionRead != nullptr && p.motionRead->Moves(); })
      .def("drop_motion", [](PySession& p) { p.motionRead.reset(); })
      .def("bake_textures", &PySession::BakeTextures, nb::arg("ask"), nb::arg("job"), nb::arg("tex"), nb::arg("writer"),
           nb::arg("wait") = false)
      .def("texture_progress", [](PySession& p) { return p.tex->running ? p.tex->share.load() : -1.0; })
      .def("texture_baking", [](PySession& p) { return p.tex->running.load(); })
      .def("texture_outcome", &PySession::TexOutcome)
      .def("cancel_textures", &PySession::StopTextures)
      .def("progress", [](PySession& p) { return p.session.Cache().Progress(); })
      .def("baking", [](PySession& p) { return p.session.Cache().Baking(); })
      .def("has_bake", [](PySession& p) { return (bool)p.session.Cache().Baked(); })
      // The kept moving bake's first sample (else that of the bake a change
      // set aside), every point of the surface as Bake read it, (N, 3); None
      // without a moving bake. The pose a concave polygon's ears are worked
      // out from in every session (frame.fan_corners).
      .def("bake_first_sample", [](PySession& p) -> nb::object {
        const host::Kept baked = p.session.Cache().Baked();
        std::shared_ptr<const std::vector<std::vector<Vec3>>> samples = baked ? baked.mesh->samples : nullptr;
        if (samples == nullptr) {
          const std::shared_ptr<host::PlanCache::State> st = p.session.Cache().SharedState();
          std::lock_guard<std::mutex> lock(st->mutex);
          if (st->parked) samples = st->parked.mesh->samples;
        }
        if (samples == nullptr || samples->empty()) return nb::none();
        const std::vector<Vec3>& first = samples->front();
        std::vector<double> out(first.size() * 3);
        std::memcpy(out.data(), first.data(), out.size() * sizeof(double));
        return nb::cast(Own(std::move(out), {first.size(), 3}));
      })
      .def("baked_bytes", [](PySession& p) { return p.session.Cache().BakedBytes(); })
      .def("status_line", [](PySession& p, bool planning) { return p.session.StatusLine(planning); },
           nb::arg("planning") = true, "How the cache stands, as every host words it (host::Session::StatusLine).")
      .def("cancel", [](PySession& p) {
        nb::gil_scoped_release free;
        p.session.Cache().Cancel();
      })
      .def("clear", [](PySession& p) {
        nb::gil_scoped_release free;
        p.session.Cache().Clear();
      })
      .def("forget_held", [](PySession& p) { p.session.ForgetHeld(); })
      // The bake as bytes for the .blend, or None; and read back, False when
      // the bytes are not a bake (cut short, changed, of another format).
      // With the ask, a bake a change set aside is taken back first where the
      // controls fit it again, so a save straight after an undo keeps it
      // (the audit of 2026-10-07, H1).
      .def("save_bake", [](PySession& p, nb::object ask) -> nb::object {
        const host::Kept baked =
            !ask.is_none() && p.in != nullptr
                ? p.session.Cache().BakeToSave(*p.in, host::SettingsOf(ValuesOf(nb::cast<nb::dict>(ask)), p.in->gravity))
                : p.session.Cache().Baked();
        if (!baked) return nb::none();
        std::vector<unsigned char> bytes;
        {
          nb::gil_scoped_release free;
          bytes = host::Guarded(p.session.Cache().SharedState().get(), "saving the bake",
                                std::vector<unsigned char>(), [&]() { return host::SaveBake(baked); });
        }
        if (bytes.empty()) return nb::none();
        return nb::bytes(reinterpret_cast<const char*>(bytes.data()), bytes.size());
      }, nb::arg("ask") = nb::none())
      // The frame Freeze holds at `frame`, as bytes for the .blend, or None;
      // and held again from them.
      .def("save_held", [](PySession& p, int frame) -> nb::object {
        const std::shared_ptr<const host::Held> held = p.session.HeldAt(frame);
        if (held == nullptr) return nb::none();
        std::vector<unsigned char> bytes;
        {
          nb::gil_scoped_release free;
          bytes = host::Guarded(p.session.Cache().SharedState().get(), "saving the frozen water",
                                std::vector<unsigned char>(), [&]() { return host::SaveHeld(*held); });
        }
        if (bytes.empty()) return nb::none();
        return nb::bytes(reinterpret_cast<const char*>(bytes.data()), bytes.size());
      }, nb::arg("frame"))
      .def("load_held", [](PySession& p, nb::handle given) {
        const Bytes data(given);
        auto held = std::make_shared<host::Held>();
        const bool read = host::LoadHeld(data.data(), data.size(), held.get());
        if (read)
          p.session.SetHeld(held);
        else
          p.session.Cache().Log("The frozen water in this file could not be read (made by another version of Drippy, or damaged): press Static Deform again.");
        return read;
      }, nb::arg("data"))
      .def("load_bake", [](PySession& p, nb::handle given) {
        const Bytes data(given);
        const unsigned char* at = data.data();
        const std::size_t size = data.size();
        host::Kept kept;
        bool read = false;
        {
          nb::gil_scoped_release free;
          read = host::Guarded(p.session.Cache().SharedState().get(), "reading the bake", false,
                               [&]() { return host::LoadBake(at, size, &kept); });
          if (read) p.session.Cache().Adopt(kept, host::Kept(), size);
        }
        if (!read)
          p.session.Cache().Log("A bake in this file could not be read (made by another version of Drippy, or damaged): bake again.");
        return read;
      }, nb::arg("data"))
      .def("log", [](PySession& p, std::size_t lines) { return p.session.Cache().LogText(lines); },
           nb::arg("lines") = 200);
}
