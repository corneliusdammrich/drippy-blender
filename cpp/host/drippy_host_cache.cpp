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

#include "drippy_host_cache.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <utility>

namespace drippy::host {

namespace {

// The rain control's values at every frame as a bake takes them: the share of
// the largest value at each, and that value; false where they do not change,
// which is no curve, the control's value at each frame standing for it.
bool RainCurve(const std::vector<double>& values, std::vector<double>* share, double* most, double* least) {
  *most = 0.0;
  *least = 1e300;
  for (double v : values) {
    *most = v > *most ? v : *most;
    *least = v < *least ? v : *least;
  }
  if (values.empty() || !(*most > *least) || !(*most > 0.0)) return false;
  share->clear();
  for (double v : values) share->push_back(v / *most);
  return true;
}

}  // namespace

// The same water: the settings apart from the end, on the mesh, motion and
// rain `kept` holds, from the flow sources the scene has now (`now`'s; a kept
// plan's own mesh knows only what it was made from). Where the rain came and
// went, the rain itself ran at the control's largest value, which is not the
// value of the moment; the curve the host reads now is the bake's or not.
// What was planned in this session kept the curve it was planned under
// (Input::rainNow): a preview, planned at the value of the moment, holds no
// curve of its own, and asked for one it missed at every pass, so a keyed
// Growth planned the preview again for ever (the final review of 2026-11-25).
// A bake read back keeps no curve: its shares are compared (F40).
bool SameWater(const Plan& plan, const Input& kept, Settings s, const Input& now, std::uint64_t sourcesPart) {
  s.frameEnd = plan.settings.frameEnd;
  if (!kept.rainNow.empty()) {
    if (kept.rainNow != now.rainNow) return false;
  } else if (!now.rainNow.empty()) {
    std::vector<double> share;
    double most = 0.0, least = 0.0;
    const bool curve = RainCurve(now.rainNow, &share, &most, &least);
    if (curve != (kept.rain != nullptr)) return false;
    if (curve && (share != kept.rain->share || most != kept.rainControl)) return false;
  }
  if (kept.rain != nullptr) s.rain = plan.settings.rain;
  return !NeedsReplan(plan, kept.mesh, s, kept.motion.get(), kept.rain.get(), now.sources.get(), kept.meshKey,
                      sourcesPart);
}

namespace {

// SourcesKeyPart of `now`'s sources, worked out once for each list of them
// (F109). The caller holds the state's lock.
std::uint64_t SourcesPartOf(PlanCache::State& st, const Input& now) {
  if (now.sources == nullptr || now.sources->sources.empty()) return 0;
  if (st.keyedSources != now.sources) {
    st.keyedSources = now.sources;
    st.sourcesPart = SourcesKeyPart(*now.sources);
  }
  return st.sourcesPart;
}

// Is `kept` still this object? A still one is the same mesh; a moving one is
// the same triangles, since every pose of it is a different mesh.
bool SameChild(const Kept& kept, const Input& in) {
  return kept.mesh->motion != nullptr ? kept.mesh->guardTopo == GuardTopo(in) : kept.mesh->shape == in.shape;
}

// Does `kept` answer this mesh and these settings up to `wanted`?
bool Answers(const Kept& kept, const Input& in, const Settings& s, int wanted, std::uint64_t sourcesPart) {
  return kept && !kept.plan->cancelled && kept.plan->settings.frameEnd >= wanted && SameChild(kept, in) &&
         SameWater(*kept.plan, *kept.mesh, s, in, sourcesPart);
}

std::string Format(const char* fmt, double a = 0.0, double b = 0.0, double c = 0.0, double d = 0.0) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), fmt, a, b, c, d);
  return buf;
}

}  // namespace

const std::vector<std::string>& KeyedControls() {
  static const std::vector<std::string> ids{"rain"};
  return ids;
}

Sampler::Sampler(int start, int end, int subs) : start_(start), subs_(subs < 1 ? 1 : subs) {
  count_ = end >= start ? (std::size_t)(end - start) * (std::size_t)subs_ + 1 : 1;
  read_.keyed.resize(KeyedControls().size());
}

double Sampler::FrameAt(std::size_t k) const { return (double)start_ + (double)k / (double)subs_; }

bool Sampler::Pose(std::vector<Vec3> points, std::uint64_t polygons, const std::vector<std::array<int, 3>>* tris) {
  std::vector<std::vector<Vec3>>& samples = read_.samples;
  if (posed_ == 0) {
    polygons_ = polygons;
    if (tris != nullptr) read_.tris = *tris;
    samples.push_back(std::move(points));
    same_ = 1;
    ++posed_;
    return true;
  }
  if (polygons != polygons_ || points.size() != samples.front().size()) return false;
  // One pose while every pose equals the first; at the first that differs,
  // the poses before it are the first.
  if (!read_.moves && std::memcmp(points.data(), samples.front().data(), points.size() * sizeof(Vec3)) == 0) {
    ++same_;
  } else {
    if (!read_.moves) {
      read_.moves = true;
      samples.reserve(count_);
      for (std::size_t j = 1; j < same_; ++j) samples.push_back(samples.front());
    }
    samples.push_back(std::move(points));
  }
  ++posed_;
  return true;
}

void Sampler::Controls(const std::vector<ControlValue>& values) {
  if (posed_ == 0 || !WholeFrame(posed_ - 1)) return;
  const std::vector<std::string>& ids = KeyedControls();
  for (std::size_t k = 0; k < ids.size(); ++k) {
    double v = 0.0;
    for (const ControlValue& c : values)
      if (c.id == ids[k]) v = c.value;
    read_.keyed[k].push_back(v);
  }
}

MotionRead Sampler::Take() {
  MotionRead out = std::move(read_);
  // A still object hands no samples at all.
  if (!out.moves) out.samples.clear();
  read_ = MotionRead();
  read_.keyed.resize(KeyedControls().size());
  posed_ = same_ = 0;
  return out;
}

std::function<bool(int, int, int, int, MotionRead*, std::string*, const std::function<bool()>&,
                   const std::function<void(int)>&)>
MotionReadBefore(std::shared_ptr<Sampler> read) {
  return [read](int from, int end, int subs, int, MotionRead* out, std::string* why, const std::function<bool()>& stop,
                const std::function<void(int)>& onFrame) {
    const std::size_t want = (std::size_t)(end - from) * (std::size_t)(subs < 1 ? 1 : subs) + 1;
    if (from != read->Start() || want != read->Count() || !read->Whole()) {
      *why = "The motion read does not cover the range: bake again.";
      return false;
    }
    // Read once, so handed over rather than copied.
    *out = read->Take();
    for (int f = from; f <= end; ++f) {
      if (stop && stop()) {
        *why = "stopped";
        return false;
      }
      onFrame(f);
    }
    return true;
  };
}

std::function<bool(int, int, int, int, MotionRead*, std::string*, const std::function<bool()>&,
                   const std::function<void(int)>&)>
MotionReadBefore(std::shared_ptr<std::vector<std::vector<Vec3>>> samples, std::vector<std::array<int, 3>> tris,
                 std::vector<double> rain, int start, std::size_t points, bool opMoves) {
  return [samples, tris = std::move(tris), rain = std::move(rain), start, points, opMoves](
             int from, int end, int subs, int, MotionRead* out, std::string* why, const std::function<bool()>& stop,
             const std::function<void(int)>& onFrame) {
    const std::size_t want = (std::size_t)(end - from) * (std::size_t)subs + 1;
    if (from != start || (!samples->empty() && samples->size() != want)) {
      *why = "The motion read does not cover the range: bake again.";
      return false;
    }
    for (const std::vector<Vec3>& pose : *samples) {
      if (pose.size() != points) {
        *why = "The object's points change over the range, so its motion cannot be read: Bake needs the same mesh at every frame.";
        return false;
      }
    }
    out->opMoves = opMoves;
    out->moves = false;
    for (std::size_t k = 1; k < samples->size() && !out->moves; ++k)
      out->moves = std::memcmp((*samples)[k].data(), samples->front().data(), points * sizeof(Vec3)) != 0;
    out->samples = std::move(*samples);
    out->tris = tris;
    out->keyed.assign(KeyedControls().size(), std::vector<double>());
    out->keyed[0] = rain;
    for (int f = from; f <= end; ++f) {
      if (stop && stop()) {
        *why = "stopped";
        return false;
      }
      onFrame(f);
    }
    return true;
  };
}

void AppendLog(PlanCache::State& state, const std::string& line) {
  // Enough for the longest shot's bake to stay readable, no more.
  constexpr std::size_t kMostLines = 2000;
  std::lock_guard<std::mutex> lock(state.logMutex);
  state.log.push_back(line);
  while (state.log.size() > kMostLines) state.log.pop_front();
}

// `scene.obj` (the first pose, metres), `scene.pc2` (every sample as doubles,
// PC2 version 1000, which the harness reads), `scene.args` (every setting by
// its flag), `scene.sources` and `scene.rain` (the rain's share per frame, if
// keyed).
void DumpForHarness(const Input& in, const Settings& s, int subs) {
  const char* dir = std::getenv("DRIPPY_DUMP");
  if (dir == nullptr || *dir == 0) return;
  const std::string base = std::string(dir) + "/scene";
  if (FILE* f = std::fopen((base + ".obj").c_str(), "w")) {
    for (const Vec3& p : in.mesh.points) std::fprintf(f, "v %.17g %.17g %.17g\n", p.x, p.y, p.z);
    // With the texture bake's UVs, three a triangle, each triangle's own
    // through the face it came from, so the harness bakes what this does.
    const std::vector<int>& host = in.mesh.hostFace;
    const bool uvs = in.tex != nullptr && host.size() == in.mesh.tris.size() &&
                     in.tex->uv.size() == in.mesh.tris.size() + (std::size_t)in.mesh.report.droppedFaces;
    if (uvs)
      for (int h : host) {
        const std::array<float, 6>& c = in.tex->uv[(std::size_t)h];
        for (int k = 0; k < 3; ++k)
          std::fprintf(f, "vt %.9g %.9g\n", c[(std::size_t)(2 * k)], c[(std::size_t)(2 * k + 1)]);
      }
    for (std::size_t i = 0; i < in.mesh.tris.size(); ++i) {
      const std::array<int, 3>& t = in.mesh.tris[i];
      if (uvs)
        std::fprintf(f, "f %d/%d %d/%d %d/%d\n", t[0] + 1, (int)(3 * i + 1), t[1] + 1, (int)(3 * i + 2), t[2] + 1,
                     (int)(3 * i + 3));
      else
        std::fprintf(f, "f %d %d %d\n", t[0] + 1, t[1] + 1, t[2] + 1);
    }
    std::fclose(f);
  }
  std::remove((base + ".pc2").c_str());
  if (in.samples != nullptr && !in.samples->empty()) {
    if (FILE* f = std::fopen((base + ".pc2").c_str(), "wb")) {
      const std::int32_t version = 1000, count = (std::int32_t)in.samples->front().size(),
                         samples = (std::int32_t)in.samples->size();
      const float start = (float)in.motionStart, rate = 1.0f / (float)(subs < 1 ? 1 : subs);
      std::fwrite("POINTCACHE2", 1, 12, f);
      std::fwrite(&version, 4, 1, f);
      std::fwrite(&count, 4, 1, f);
      std::fwrite(&start, 4, 1, f);
      std::fwrite(&rate, 4, 1, f);
      std::fwrite(&samples, 4, 1, f);
      for (const std::vector<Vec3>& pose : *in.samples)
        for (const Vec3& p : pose) std::fwrite(&p, sizeof(double), 3, f);
      std::fclose(f);
    }
  }
  if (FILE* f = std::fopen((base + ".args").c_str(), "w")) {
    for (const SettingSpec& e : SettingsTable()) std::fprintf(f, "--%s %.17g\n", e.name, e.get(s));
    std::fprintf(f, "--objscale 1\n--subframes %d\n", (int)(subs < 1 ? 1 : subs));
    std::fclose(f);
  }
  // The flow sources, as the harness reads them (--sources), one block a
  // source (docs/superpowers/specs/2026-09-30-flow-sources-design.md).
  std::remove((base + ".sources").c_str());
  if (in.sources != nullptr) {
    if (FILE* f = std::fopen((base + ".sources").c_str(), "w")) {
      for (std::size_t k = 0; k < in.sources->sources.size(); ++k) {
        const Source& src = in.sources->sources[k];
        // Its own Streak height and width too, drawing only, which the
        // harness hands every frame as the plugin does (the audit of
        // 2026-10-04).
        const SourceStreak own = k < in.sourceStreaks.size() ? in.sourceStreaks[k] : SourceStreak();
        std::fprintf(f,
                     "source mode=%s flow=%.17g follows=%.17g start=%d end=%d seed=%llu"
                     " spread=%.17g dropsize=%.17g runspeed=%.17g streaklength=%.17g stays=%.17g height=%.17g"
                     " width=%.17g cling=%.17g\nstrength",
                     src.mode == SourceMode::Stream ? "stream" : "drip", src.flow, src.followsTrack, src.startFrame,
                     src.endFrame, (unsigned long long)src.seed, src.spread, src.dropSize, src.runSpeed,
                     src.streakLength, src.streaksStay, own.height, own.width, src.cling);
        for (float v : src.strength) std::fprintf(f, " %.9g", v);
        std::fprintf(f, "\n");
      }
      std::fclose(f);
    }
  }
  std::remove((base + ".rain").c_str());
  if (in.rain != nullptr) {
    if (FILE* f = std::fopen((base + ".rain").c_str(), "w")) {
      for (double v : in.rain->share) std::fprintf(f, "%.17g\n", v);
      std::fclose(f);
    }
  }
}

namespace {

// The object's motion and the rain control over the range of `*s`, read for
// a bake: `*in` becomes the object planned on its motion where it moves and
// with the rain's curve where the control is keyed, `*s` the settings at the
// control's largest value then. False, said in the log, when it could not be
// read or was stopped.
bool ReadBakeMotion(PlanCache::State& state, const BakeMotion& moving, const std::function<bool()>& stop,
                    std::shared_ptr<const Input>* in, Settings* s) {
  const int frameStart = s->frameStart, frameEnd = s->frameEnd;
  const double fps = s->fps > 0.0 ? s->fps : 30.0;
  MotionRead read;
  std::string why;
  const int subs = moving.subs < 1 ? 1 : moving.subs;
  const bool ok = moving.read(frameStart, frameEnd, subs, (int)fps, &read, &why, stop, [&](int f) {
    if ((f - frameStart) % 10 == 0 || f == frameEnd)
      AppendLog(state, Format("Motion: frame %.0f of %.0f read.", (double)f, (double)frameEnd));
  });
  if (!ok) {
    AppendLog(state, why == "stopped" ? std::string("Bake cancelled while reading the motion.") : why);
    return false;
  }
  auto planned = std::make_shared<Input>(**in);
  if (read.moves) {
    if (moving.surfaceOffsetMetres != 0.0)
      for (std::vector<Vec3>& sample : read.samples)
        sample = OffsetPoints(sample, read.tris, moving.surfaceOffsetMetres);
    planned->mesh = BuildMesh(read.samples.front(), read.tris);
    planned->offset = Vec3();
    planned->guardTopo = GuardTopo(**in);
    auto samples = std::make_shared<const std::vector<std::vector<Vec3>>>(std::move(read.samples));
    planned->samples = samples;
    planned->motion = MotionOf(samples, frameStart, subs);
    planned->motionStart = frameStart;
    planned->motionSubs = subs;
    Fingerprint(planned.get());
    AppendLog(state, Format("The child moves: planned on its motion, read %.0f times a frame. After editing it, bake again.",
                            (double)subs));
  } else {
    AppendLog(state, "The child does not move over the range.");
  }
  // Also where the surface itself stands still in its own space: an
  // animated Houdini geometry object turns gravity at every frame (F53).
  if (read.opMoves)
    AppendLog(state, "The Drippy object itself moves: its water feels that wrongly. Animate the child instead.");
  // Each keyed control that changes over the shot runs at its largest
  // value; the rain, the one the engine takes a curve of (RainOverTime),
  // comes and goes as its keys say.
  std::vector<ControlValue> at;
  const std::vector<std::string>& keyed = KeyedControls();
  for (std::size_t k = 0; k < keyed.size() && k < read.keyed.size() && moving.atControls; ++k) {
    double most = 0.0;
    double least = 1e300;
    std::vector<double> shares;
    if (!RainCurve(read.keyed[k], &shares, &most, &least)) continue;
    if (keyed[k] == "rain") {
      auto rain = std::make_shared<RainOverTime>();
      rain->share = std::move(shares);
      planned->rain = rain;
      planned->rainControl = most;
      AppendLog(state, Format("The rain changes over the shot: the Growth slider from %.1f down to %.1f.", most, least));
    }
    at.push_back({keyed[k], most});
  }
  if (!at.empty()) {
    *s = moving.atControls(at);
    s->frameEnd = frameEnd;
  }
  *in = planned;
  return true;
}

Kept RunPlanUnguarded(const Hooks& hooks, const std::shared_ptr<PlanCache::State>& state,
                      std::shared_ptr<const Input> in, const Settings& given, bool bake,
                      const std::function<bool()>& stop, const std::function<void(double)>& share,
                      const BakeMotion* moving) {
  const auto began = std::chrono::steady_clock::now();
  Settings s = given;
  const double fps = s.fps > 0.0 ? s.fps : 30.0;
  if (bake) {
    AppendLog(*state, Format("Bake: frames %.0f to %.0f at %.0f fps, %.0f triangles.", (double)s.frameStart,
                             (double)s.frameEnd, fps, (double)in->mesh.tris.size()));
    if (s.warmup > 0.0)
      AppendLog(*state, Format("Warmup: raining for %.0f s before frame %.0f.", s.warmup, (double)s.frameStart));
  }
  // A bake reads the object's motion and the rain control over the range
  // first, from the host's scene stepped on this thread.
  if (bake && moving != nullptr && moving->read && !ReadBakeMotion(*state, *moving, stop, &in, &s)) return Kept();
  // Every frame the water reaches, and the splashes in tenths, as they go.
  // A preview is only summed up at its end: it runs at every edit.
  int lastFrame = s.frameStart - 1;
  int lastTenth = -1;
  PlanProgress progress;
  progress.report = [&](double done) {
    if (share) share(done);
    return !(stop && stop());
  };
  // Which of Big Surface's plans is running, in the status bar, and in the
  // log of a bake (the user, 2026-10-06: what was planned could not be seen).
  progress.piece = [&](int piece, int pieces) {
    const std::string text = piece < pieces - 1
                                 ? Format("Big Surface: strip %.0f of %.0f.", (double)(piece + 1), (double)(pieces - 1))
                                 : std::string("Big Surface: the rest of the object.");
    if (hooks.say) hooks.say(text);
    if (bake) AppendLog(*state, text);
  };
  if (bake) {
    progress.at = [&](PlanStage stage, double value) {
      if (stage == PlanStage::Water) {
        const int frame = (int)std::floor(value * fps + 1e-6);
        for (int f = lastFrame + 1; f <= frame && f <= s.frameEnd; ++f) {
          if (f >= s.frameStart)
            AppendLog(*state, Format("Water: frame %.0f of %.0f.", (double)f, (double)s.frameEnd));
        }
        if (frame > lastFrame) lastFrame = frame;
      } else {
        const int tenth = (int)std::floor(value * 10.0 + 1e-6);
        if (tenth > lastTenth) {
          lastTenth = tenth;
          AppendLog(*state, Format("Splashes: %.0f%%.", 10.0 * tenth));
        }
      }
    };
  }
  if (bake) DumpForHarness(*in, s, moving != nullptr && moving->subs > 1 ? moving->subs : 1);
  // A still child's preview that is already this bake's water, over the
  // same range: taken as the bake, not planned again (the user, 2026-10-06:
  // Big Surface planned its 70 s twice, to show it and to bake it).
  std::shared_ptr<const Plan> taken;
  if (bake && in->motion == nullptr && in->rain == nullptr) {
    std::lock_guard<std::mutex> lock(state->mutex);
    if (Answers(state->preview, *in, s, s.frameEnd, SourcesPartOf(*state, *in)) && state->preview.plan->settings.frameEnd == s.frameEnd)
      taken = state->preview.plan;
  }
  if (taken) AppendLog(*state, "The preview is this water already: taken as the bake.");
  // The plan before, handed to BuildPlan, which keeps each stage whose key
  // still matches: a splash control moved plans the splashes alone. No host
  // handed one before the audit of 2026-10-07 (M11), and a splash change
  // planned the water again too.
  std::shared_ptr<const Plan> before;
  if (!taken) {
    std::lock_guard<std::mutex> lock(state->mutex);
    const Kept& was = state->preview ? state->preview : state->baked;
    if (was && was.mesh->topo == in->topo) before = was.plan;
  }
  Plan p = taken ? Plan()
                 : BuildPlan(in->mesh, s, &progress, in->motion.get(), in->rain.get(), before.get(),
                             hooks.planThreads ? hooks.planThreads : hooks.threads, in->sources.get());
  const bool keptWater = before != nullptr && !p.cancelled && p.waterKey != 0 && p.waterKey == before->waterKey;
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  if (p.cancelled || (stop && stop())) {
    AppendLog(*state, bake ? Format("Bake cancelled at frame %.0f.",
                                    (double)(lastFrame < s.frameStart ? s.frameStart : lastFrame))
                           : std::string("Preview cancelled."));
    return Kept();
  }
  if (p.badFrame >= 0) {
    AppendLog(*state, std::string(bake ? "Bake" : "Preview") +
                          Format(" stopped: the child's motion cannot be read at frame %.0f.", (double)p.badFrame));
    return Kept();
  }
  Kept kept{taken ? taken : std::make_shared<const Plan>(std::move(p)), std::move(in)};
  // What the bake will take in the scene file, for the status: the plan
  // and a moving object's every sample, which the status left out, 1 MB
  // shown for a scene of 2.5 GB (the audit of 2026-09-29).
  // Measured before it is kept, so the status never reads "cached, 0 MB"
  // between the two, and kept with its size at once; the status says what it
  // said before until then. Out of memory while measuring, only the size goes
  // unsaid: a bake that had finished planning was lost to the memory its
  // measuring took (the audit of 2026-11-24, F106).
  std::size_t bytes = 0;
  if (bake) {
    try {
      bytes = SavePlan(*kept.plan).size() + MotionBytes(*kept.mesh);
    } catch (const std::bad_alloc&) {
      bytes = 0;
    }
  }
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    if (bake) {
      state->baked = kept;
      state->bakedBytes = bytes;
      state->parked = Kept();
      state->parkedBytes = 0;
    } else {
      state->preview = kept;
    }
  }
  if (bake) {
    AppendLog(*state, Format("Bake done in %.2f s, cache %.0f MB.", seconds, (double)bytes / (1024.0 * 1024.0)));
    std::function<void(const Kept&)> write;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      write = state->writeBake;
    }
    // Not for an object going away: its cache is being taken down.
    if (write && state->alive) write(kept);
  } else
    AppendLog(*state, Format(keptWater ? "Preview to frame %.0f in %.2f s, the water kept." : "Preview to frame %.0f in %.2f s.",
                             (double)s.frameEnd, seconds));
  return kept;
}

}  // namespace

Kept RunPlan(const Hooks& hooks, const std::shared_ptr<PlanCache::State>& state, std::shared_ptr<const Input> in,
             const Settings& given, bool bake, const std::function<bool()>& stop,
             const std::function<void(double)>& share, const BakeMotion* moving) {
  return Guarded(state.get(), bake ? "the bake" : "the preview", Kept(),
                 [&]() { return RunPlanUnguarded(hooks, state, std::move(in), given, bake, stop, share, moving); });
}

// One plan on a thread of the host's. It keeps what it made in the shared
// state itself, so a script waiting on the host's main thread sees it
// without that thread ever running; the host is told only through `done`.
struct PlanCache::Job {
  std::shared_ptr<const Input> in;
  Settings s;
  std::uint64_t waterKey = 0;   // the key of `s` on `in`, for "the same water"
  bool bake = false;
  std::unique_ptr<Background> thread;
};

PlanCache::PlanCache(Hooks hooks) : hooks_(std::move(hooks)), state_(std::make_shared<State>()) {}

PlanCache::~PlanCache() { Shutdown(); }

void PlanCache::Shutdown() {
  state_->alive = false;
  Cancel();
}

void PlanCache::CancelLocked() {
  if (job_ != nullptr) {
    job_->thread->StopAndWait();   // `stop` turns true, and BuildPlan stops
    job_.reset();
  }
  if (!state_->windowBaking) state_->progress = -1.0;
  state_->baking = false;
}

void PlanCache::Cancel() {
  std::lock_guard<std::mutex> lock(threadMutex_);
  CancelLocked();
}

void PlanCache::Clear() {
  Cancel();
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->baked = Kept();
  state_->preview = Kept();
  state_->bakedBytes = 0;
  state_->parked = Kept();
  state_->parkedBytes = 0;
}

bool PlanCache::FitsChild(const Kept& kept, const Input& in) const { return kept && SameChild(kept, in); }

namespace {

// Whether `kept` is the bake for `in` and `s` over the whole range, which
// ends at `s.frameEnd`: a bake ending before it was kept while the viewport
// planned past it, the status saying cached (the audit of 2026-11-24, F41).
bool BakeFits(PlanCache::State& st, const Kept& kept, const Input& in, const Settings& s) {
  return kept && kept.plan->settings.frameEnd >= s.frameEnd && SameChild(kept, in) &&
         SameWater(*kept.plan, *kept.mesh, s, in, SourcesPartOf(st, in));
}

// A bake set aside that fits again (a control moved back) taken back. The
// caller holds the state's lock.
bool TakeBackParked(PlanCache::State& st, const Input& in, const Settings& s) {
  if (st.baked || !BakeFits(st, st.parked, in, s)) return false;
  st.baked = st.parked;
  st.baked.planVersion = kPlanVersion;   // it fits: made by this one (DropBakedUnlessFor)
  st.bakedBytes = st.parkedBytes;
  st.parked = Kept();
  st.parkedBytes = 0;
  AppendLog(st, "The settings fit the bake again: it was taken back.");
  return true;
}

}  // namespace

void PlanCache::DropBakedUnlessFor(const Input& in, const Settings& s) {
  if (state_->baking || state_->windowBaking) return;
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (TakeBackParked(*state_, in, s)) return;
  Kept& b = state_->baked;
  // The plan version is in a plan's key, so a bake that fits was made by
  // this one, also where it was read without its version.
  if (b && b.planVersion != kPlanVersion && BakeFits(*state_, b, in, s)) b.planVersion = kPlanVersion;
  if (b && !BakeFits(*state_, b, in, s)) {
    // Gravity alone differing is the Drippy object turned: the water
    // feels gravity against the object, so its bake no longer holds. A still
    // child is the same by its points and triangles, its identity holding
    // the gravity it was read with (F107).
    Settings unturned = s;
    unturned.gravity = b.plan->settings.gravity;
    const bool sameForm = b.mesh->motion != nullptr ? SameChild(b, in) : b.mesh->form == in.form;
    const bool shorter = b.plan->settings.frameEnd < s.frameEnd;
    const bool turned =
        !shorter && sameForm && SameWater(*b.plan, *b.mesh, unturned, in, SourcesPartOf(*state_, in));
    // Made by a Drippy whose water has changed since (its plan version is in
    // the key), or by one from before the version was kept: the artist
    // changed nothing, and the log said the child or the settings had (the
    // final review of 2026-11-25).
    const bool earlier = b.planVersion != kPlanVersion;
    state_->parked = state_->baked;
    state_->parkedBytes = state_->bakedBytes;
    state_->baked = Kept();
    state_->bakedBytes = 0;
    AppendLog(*state_, earlier   ? std::string("This bake was made by an earlier version of Drippy, whose water has "
                                               "changed since: bake again.")
                       : shorter ? std::string("The Frame Range reaches past the bake: it was set aside. Bake again, or "
                                               "set the range back.")
                       : turned  ? std::string("The Drippy object turned, so gravity meets the child differently: the "
                                               "bake was dropped. Turn the child instead, or bake again.")
                                 : std::string("The child or the settings changed: the bake was dropped."));
  }
}

Kept PlanCache::BakeToSave(const Input& in, const Settings& s) {
  if (!state_->baking && !state_->windowBaking) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    TakeBackParked(*state_, in, s);
    // Set aside only because the range reaches past its end: saved as it is,
    // and left aside, so the scene keeps it for the range set back (F41).
    const Kept& p = state_->parked;
    if (!state_->baked && p && SameChild(p, in) && SameWater(*p.plan, *p.mesh, s, in, SourcesPartOf(*state_, in)))
      return p;
  }
  return Baked();
}

Kept PlanCache::Fitting(const Input& in, const Settings& s, int wanted) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const std::uint64_t part = SourcesPartOf(*state_, in);
  if (Answers(state_->baked, in, s, wanted, part)) return state_->baked;
  if (Answers(state_->preview, in, s, wanted, part)) return state_->preview;
  return Kept();
}

Kept PlanCache::BakeOf(const Input& in, const Settings& s, int wanted) const {
  const Kept kept = Fitting(in, s, wanted);
  return kept && kept.plan == Baked().plan ? kept : Kept();
}

Kept PlanCache::Carried(const Input& in, const Settings& s, int wanted) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const Kept& p = state_->preview;
  if (p && !p.plan->cancelled && p.plan->settings.frameEnd >= wanted && p.mesh->motion == nullptr &&
      p.mesh->topo == in.topo && SameWater(*p.plan, *p.mesh, s, in, SourcesPartOf(*state_, in)))
    return p;
  return Kept();
}

Kept PlanCache::BakeFor(const Input& in, const Settings& s, int frame) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const Kept& b = state_->baked;
  if (b && !b.plan->cancelled && b.plan->settings.frameEnd >= frame &&
      SameWater(*b.plan, *b.mesh, s, in, SourcesPartOf(*state_, in)))
    return b;
  return Kept();
}

Kept PlanCache::PlanNow(std::shared_ptr<const Input> in, const Settings& s) {
  return RunPlan(hooks_, state_, std::move(in), s, false, nullptr, nullptr, nullptr);
}

void PlanCache::Log(const std::string& line) const { AppendLog(*state_, line); }

std::string PlanCache::LogText(std::size_t lines) const {
  std::lock_guard<std::mutex> lock(state_->logMutex);
  std::string text;
  const std::size_t from = state_->log.size() > lines ? state_->log.size() - lines : 0;
  for (std::size_t i = from; i < state_->log.size(); ++i) {
    if (!text.empty()) text += "\n";
    text += state_->log[i];
  }
  return text;
}

bool PlanCache::PlanLater(std::shared_ptr<const Input> in, const Settings& s, bool bake, std::function<void()> done,
                          BakeMotion moving) {
  std::lock_guard<std::mutex> lock(threadMutex_);
  if (job_ != nullptr && job_->thread->Running()) {
    // Asked for the same water as the plan under way: a bake covers any
    // preview, and a preview goes on to land even if the frame has moved
    // past its end; the next pass asks for a later one then.
    Settings atItsEnd = s;
    atItsEnd.frameEnd = job_->s.frameEnd;
    const bool same = in->shape == job_->in->shape &&
                      PlanKey(in->mesh, atItsEnd, nullptr, nullptr, in->sources.get(), in->meshKey) == job_->waterKey;
    // A preview for an object that moves: the same triangles on another
    // pose, which the preview is carried onto once it lands (Carried).
    // Asked as the same mesh, every frame of playback cancelled it and
    // started it again, and no water showed until playback stopped (the
    // audit of 2026-09-29).
    const bool samePosed = !bake && !job_->bake && in->topo == job_->in->topo &&
                           PlanKey(job_->in->mesh, atItsEnd, nullptr, nullptr, in->sources.get(), job_->in->meshKey) ==
                               job_->waterKey;
    if ((same || samePosed) && (job_->bake || !bake)) return false;
  }
  CancelLocked();
  job_ = std::make_unique<Job>();
  job_->waterKey = PlanKey(in->mesh, s, nullptr, nullptr, in->sources.get(), in->meshKey);
  job_->in = in;
  job_->s = s;
  job_->bake = bake;
  job_->thread = hooks_.background ? hooks_.background() : nullptr;
  if (!state_->windowBaking) state_->progress = 0.0;
  state_->baking = bake;
  // What the work touches, by value or shared: it may outlive this call and,
  // through the state, the cache.
  std::shared_ptr<State> state = state_;
  const Hooks hooks = hooks_;
  auto work = [state, hooks, in = std::move(in), s, bake, done = std::move(done),
               moving = std::move(moving)](const std::function<bool()>& stop) {
    const Kept kept = RunPlan(hooks, state, in, s, bake, stop,
                              [&](double share) {
                                if (!state->windowBaking) state->progress = share;
                                if (hooks.bar) hooks.bar(share);
                              },
                              &moving);
    if (hooks.bar) hooks.bar(-1.0);
    if (hooks.say) hooks.say(std::string());
    if (!state->windowBaking) state->progress = -1.0;
    state->baking = false;
    if (kept && done) done();
  };
  if (job_->thread == nullptr || !job_->thread->Start(std::move(work))) {
    job_.reset();
    state_->progress = -1.0;
    state_->baking = false;
    return false;
  }
  return true;
}

Kept PlanCache::Baked() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->baked;
}

Kept PlanCache::Preview() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->preview;
}

int PlanCache::PreviewEndFor(const Input& in, const Settings& s) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const Kept& p = state_->preview;
  if (!p || p.plan->cancelled || !SameChild(p, in) || !SameWater(*p.plan, *p.mesh, s, in, SourcesPartOf(*state_, in)))
    return -1;
  return p.plan->settings.frameEnd;
}

Kept PlanCache::Shown() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->preview ? state_->preview : state_->baked;
}

void PlanCache::Adopt(Kept baked, Kept preview, std::size_t bakedBytes) {
  // A preview of this object's own still running would land on top of what
  // is adopted here; a bake under way is newer than anything read back and
  // goes on, and lands on top of it (the audit of 2026-10-07, C1: a read of
  // the old bake file during a second Bake cancelled that bake).
  if (!state_->baking && !state_->windowBaking) Cancel();
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->baked = std::move(baked);
  state_->preview = std::move(preview);
  state_->bakedBytes = bakedBytes;
  state_->parked = Kept();
  state_->parkedBytes = 0;
}

std::shared_ptr<const WetMap> PlanCache::WetFor(const Kept& kept, const Settings& s,
                                                const std::vector<SourceStreak>* streaks) {
  if (!kept || kept.mesh->motion != nullptr) return nullptr;
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (state_->wetOf.lock() == kept.plan && state_->wet != nullptr && WetMapFits(*state_->wet, s, streaks))
    return state_->wet;
  state_->wet = std::make_shared<const WetMap>(BuildWetMap(*kept.plan, kept.mesh->mesh, s, streaks));
  state_->wetOf = kept.plan;
  return state_->wet;
}

double PlanCache::Progress() const { return state_->progress.load(); }

bool PlanCache::Baking() const { return state_->baking.load() || state_->windowBaking.load(); }

std::size_t PlanCache::BakedBytes() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->bakedBytes;
}

}  // namespace drippy::host
