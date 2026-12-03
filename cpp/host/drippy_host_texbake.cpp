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

#include "drippy_host_texbake.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <deque>
#include <memory>
#include <set>
#include <utility>
#include <vector>

namespace drippy::host {

const ExrCompression kExrCompressions[kExrCompressionCount] = {
    {"none", "None"},           {"zip", "ZIP (lossless)"},   {"zips", "ZIPS (lossless)"},
    {"piz", "PIZ (lossless)"},  {"rle", "RLE (lossless)"},   {"pxr24", "PXR24 (lossy)"},
    {"b44", "B44 (lossy)"},     {"b44a", "B44A (lossy)"},    {"dwaa", "DWAA (lossy)"},
    {"dwab", "DWAB (lossy)"},
};

const TexFormat kTexFormats[kTexFormatCount] = {
    {"exr", {32, 0, 0}, 1},
    {"tif", {8, 16, 32}, 3},
    {"png", {8, 16, 0}, 2},
    {"jpg", {8, 0, 0}, 1},
};

bool TexDepthHeld(int format, int bits) {
  if (format < 0 || format >= kTexFormatCount) return false;
  const TexFormat& f = kTexFormats[format];
  for (int i = 0; i < f.depthCount; ++i)
    if (f.depths[i] == bits) return true;
  return false;
}

int NearestTexDepth(int format, int bits) {
  const TexFormat& f = kTexFormats[format >= 0 && format < kTexFormatCount ? format : 0];
  int best = f.depths[0];
  for (int i = 1; i < f.depthCount; ++i) {
    const int d = f.depths[i];
    const int gap = d > bits ? d - bits : bits - d, bestGap = best > bits ? best - bits : bits - best;
    if (gap < bestGap) best = d;   // fewest first, so a tie keeps the smaller
  }
  return best;
}

std::string TexOnDisk(long long frames, long long size, int channels, int bits, bool several) {
  if (channels <= 0) return "Tick a map to bake.";
  const double bytes = (double)(frames > 0 ? frames : 0) * (double)size * (double)size * channels * bits / 8.0;
  const char* each = several ? " for each object" : "";
  char text[64];
  if (bytes >= 1e9)
    std::snprintf(text, sizeof(text), "About %.1f GB on disk%s", bytes / 1e9, each);
  else
    std::snprintf(text, sizeof(text), "About %.0f MB on disk%s", bytes / 1e6, each);
  return text;
}

namespace {

// One object of the object that has UVs: where its texels lie, and the stem
// of its files.
struct TexObject {
  int index = 0;
  TexLayout layout;
  std::string stem;
};

// One file of a frame, with its image.
struct TexFile {
  std::string name;
  std::string dir;    // the folder it goes into
  std::string file;   // the whole path
  int channels = 1;
  std::vector<float> data;
};

// Writes one object's files of a frame on a thread of its own, all of them
// at once on the host's threads, while the bake works the next object out.
// Writing was most of a frame in Cinema 4D, one file after another on one
// core: at 8192 an EXR took 3.8 s of a 5.6 s frame and a PNG 3.1 s of 4.9
// (the speed round of 2026-10-03). One object at a time, not the whole
// frame: a Null of several objects held every object's images of a frame at
// once, about 19 GB at 8192 with four objects (the audit of 2026-10-04).
struct TexWriter {
  std::vector<TexFile> files;
  int format = 0;
  int depth = 32;
  std::string compression;
  int size = 0;
  int frame = 0;
  bool lastOfFrame = false;   // the frame's last object
  double bytes = 0.0;         // its images, and the bitmaps made of them
  // Per file: 1 written, 0 not, with why said in `why` where the saver
  // said it, 2 not for want of memory.
  std::vector<char> ok;
  std::vector<std::string> why;
  std::unique_ptr<Background> thread;

  // Each file on a thread of its own, never on the host's frame threads:
  // the writer held them for its whole write, so the next frame waited for
  // it and nothing overlapped (the audit of 2026-10-07, M12).
  void Run(const Hooks& hooks, const TexFiles& out) {
    ok.assign(files.size(), 0);
    why.assign(files.size(), std::string());
    auto one = [this, &out](std::size_t i) {
      TexFile& f = files[i];
      // Nothing may leave a thread of the host's.
      try {
        std::string reason;
        ok[i] = out.write(f.file, format, depth, compression, f.channels, f.data.data(), size, &reason) ? 1 : 0;
        why[i] = reason;
      } catch (...) {
        ok[i] = 2;
      }
      std::vector<float>().swap(f.data);   // its memory back at once
    };
    std::vector<std::unique_ptr<Background>> each;
    for (std::size_t i = 0; i < files.size(); ++i) {
      std::unique_ptr<Background> bg = hooks.background ? hooks.background() : nullptr;
      if (bg != nullptr && bg->Start([&one, i](const std::function<bool()>&) { one(i); }))
        each.push_back(std::move(bg));
      else
        one(i);
    }
    for (std::unique_ptr<Background>& bg : each) bg->Wait();
  }
};

}  // namespace

TexBakeOutcome RunTexBake(const Hooks& hooks, const TexFiles& out, const std::shared_ptr<PlanCache::State>& state,
                          const Kept& kept, const Input* current, std::shared_ptr<const TexInput> tex,
                          std::shared_ptr<const WetMap> wet,
                          const Settings& s, const TexBakeJob& asked, const std::function<bool()>& stop,
                          const std::function<void(double)>& share) {
  auto say = [&](const std::string& line) { AppendLog(*state, line); };
  // A format of the menu, at a depth it holds, whatever the host handed in:
  // each host moved the depth itself, Cinema 4D only when Format changed, so
  // a script setting 32 bit on a PNG wrote one at 32 bit there (the audit of
  // 2026-11-24, F77).
  TexBakeJob job = asked;
  if (job.format < 0 || job.format >= kTexFormatCount) job.format = 0;
  job.depth = NearestTexDepth(job.format, job.depth);
  const char* ext = kTexFormats[job.format].ext;
  TexBakeOutcome done;
  const auto began = std::chrono::steady_clock::now();
  if (!job.maps.wet && !job.maps.height && !job.maps.normal && !job.maps.mask) {
    say("Bake Textures: no map is ticked.");
    return done;
  }
  if (!kept) {
    say("Bake Textures: there is no water to bake.");
    return done;
  }
  const Mesh& planned = kept.mesh->mesh;
  if (tex == nullptr || tex->uv.size() != planned.tris.size() + (std::size_t)planned.report.droppedFaces) {
    say("Bake Textures: the child has changed since its water was planned. Bake again.");
    return done;
  }

  // Each object with the UVs asked for, its layout and its files' stem;
  // the others are said and skipped.
  std::vector<TexObject> objects;
  // Stems taken, lower case: Windows does not tell Cube from cube, and the
  // second object's files overwrote the first's (the audit of 2026-10-04).
  std::set<std::string> stems;
  auto lower = [](std::string text) {
    for (char& c : text) c = (char)std::tolower((unsigned char)c);
    return text;
  };
  for (std::size_t k = 0; k < tex->names.size(); ++k) {
    const std::string& name = tex->names[k];
    if (!tex->hasUv[k]) {
      const std::string& note = k < tex->uvNote.size() ? tex->uvNote[k] : std::string();
      say(note.empty() ? "Bake Textures: " + name + " has no UVW tag of that name: skipped."
                       : "Bake Textures: " + name + "'s " + note + ", so it does not fit: skipped.");
      continue;
    }
    TexObject o;
    o.index = (int)k;
    o.layout = BuildTexLayout(planned, tex->uv, tex->object, (int)k, job.options.size, job.options.antialias);
    // Searched on past each name put in: an object whose name holds
    // "$object" was replaced for ever, and Cinema 4D had to be killed.
    std::string stem = job.name;
    for (std::size_t at = stem.find("$object"); at != std::string::npos; at = stem.find("$object", at + name.size()))
      stem.replace(at, 7, name);
    std::string unique = stem;
    for (int n = 2; stems.count(lower(unique)) > 0; ++n) unique = stem + "_" + std::to_string(n);
    if (unique != stem) say("Bake Textures: two objects' files would be named " + stem + "; " + name + "'s are " + unique + ".");
    stems.insert(lower(unique));
    o.stem = unique;
    const double overlap = TexOverlap(o.layout);
    if (overlap > 0.01) {
      char line[256];
      std::snprintf(line, sizeof(line), "Bake Textures: the UVs of %s overlap %.0f per cent; those texels show one of the faces.",
                    name.c_str(), overlap * 100.0);
      say(line);
    }
    objects.push_back(std::move(o));
  }
  if (objects.empty()) {
    say("Bake Textures: no object of the child has the UVW tag asked for.");
    return done;
  }
  // Where a map's files go: Folder, or with Subfolders a folder of the
  // map's own under it, made here with Folder.
  auto folderOf = [&](const char* map) { return job.subfolders ? out.join(job.folder, map) : job.folder; };
  bool made = out.makeDir(job.folder);
  if (made && job.subfolders) {
    const std::pair<bool, const char*> maps[] = {
        {job.maps.wet, "wet"}, {job.maps.height, "height"}, {job.maps.normal, "normal"}, {job.maps.mask, "mask"}};
    for (const auto& m : maps)
      if (m.first && !out.makeDir(folderOf(m.second))) made = false;
  }
  if (!made) {
    say("Bake Textures: could not make the folder " + job.folder + ".");
    return done;
  }

  // Only frames the plan reaches.
  const int first = job.first > kept.plan->settings.frameStart ? job.first : kept.plan->settings.frameStart;
  const int last = job.last < kept.plan->settings.frameEnd ? job.last : kept.plan->settings.frameEnd;
  if (first != job.first || last != job.last) {
    char line[200];
    std::snprintf(line, sizeof(line), "Bake Textures: frames %d to %d asked, the cache reaches %d to %d; those are baked.",
                  (int)job.first, (int)job.last, (int)kept.plan->settings.frameStart, (int)kept.plan->settings.frameEnd);
    say(line);
  }
  if (last < first) {
    say("Bake Textures: no frame of the range is in the cache.");
    return done;
  }
  done.started = true;
  done.of = last - first + 1;
  {
    char line[200];
    std::snprintf(line, sizeof(line), "Bake Textures: frames %d to %d, %d x %d, %zu object(s).", (int)first, (int)last,
                  (int)job.options.size, (int)job.options.size, objects.size());
    say(line);
  }

  const Input& on = *kept.mesh;
  long long written = 0, bytes = 0;
  const double frames = (double)(last - first + 1);
  // Objects being written while the next are worked out, oldest first. A
  // file cannot be written by more than one core, so several are written at
  // once, as many as kWriteBudget allows. Counted in bytes: each writer's
  // images and the bitmaps it makes of them, twice its images, so the peak
  // is about one object's images being worked out plus the budget, however
  // many objects the object holds (the audit of 2026-10-04: counted in
  // frames, a Null of four objects at 8192 peaked near 19 GB).
  constexpr double kWriteBudget = 4e9;
  std::deque<std::unique_ptr<TexWriter>> writing;
  double pending = 0.0;
  // Whether every file of the frame being collected was written.
  bool frameAll = true;
  // The oldest writer, waited for and said; false once a file of it could
  // not be written.
  auto collectOne = [&]() {
    std::unique_ptr<TexWriter> w = std::move(writing.front());
    writing.pop_front();
    // Waited for, never told to stop: a host's saver may give up on a thread
    // asked to stop, and a file would be called unwritten (the review of
    // 2026-10-04).
    if (w->thread != nullptr) w->thread->Wait();
    pending -= w->bytes;
    bool all = true;
    for (std::size_t i = 0; i < w->files.size(); ++i) {
      if (w->ok[i] != 1) {
        // Named here: a name Windows refuses (a colon in it) leaves the
        // path without it. The folder is the file's own, which with
        // Subfolders is the map's under Folder.
        std::string line = "Bake Textures: Could not write " + w->files[i].name + " into " + w->files[i].dir;
        if (w->ok[i] == 2)
          line += ": not enough memory";
        else if (!w->why[i].empty())
          line += ": " + w->why[i];
        line += ".";
        say(line);
        if (done.why.empty()) done.why = line;
        all = false;
        continue;
      }
      ++written;
      bytes += out.sizeOf(w->files[i].file);
    }
    frameAll = frameAll && all;
    // A frame that could not be written ends on why, the line the status
    // and the message show.
    if (w->lastOfFrame) {
      if (frameAll) {
        char line[160];
        std::snprintf(line, sizeof(line), "Bake Textures: frame %d written, %lld files so far.", (int)w->frame, written);
        say(line);
      }
      frameAll = true;
    }
    return all;
  };
  // Every writer still at work, all of them waited for.
  auto collect = [&]() {
    bool all = true;
    while (!writing.empty()) all = collectOne() && all;
    return all;
  };
  auto cancelled = [&]() {
    const bool all = collect();
    say("Bake Textures cancelled; the files written stay.");
    done.cancelled = all;
    done.failed = !all;
    done.files = written;
    return done;
  };
  // Whatever throws in here (out of memory) waits for the writers first:
  // a writer is never left running into memory going away under it.
  const bool still = !(on.motion != nullptr && on.samples != nullptr && !on.samples->empty());
  // Wet reads the wet map alone: with no other map no frame is drawn (the
  // skull at 4096, 11.3 s a frame to 1.3).
  const bool framed = job.maps.height || job.maps.normal || job.maps.mask;
  // Height, Normal and Mask are read off the water as drawn without Fuse:
  // Mask on the skull at 4096 went from 10.9 s a frame to 1.7, and a joined body
  // differs from its parts only where they cross, by about a grid step
  // (the user, 2026-11-29).
  Settings unjoined = s;
  unjoined.joinWater = 0.0;
  std::shared_ptr<const TriangleTree> stillTree;
  std::vector<TexFrames> stillFrames(objects.size());
  std::vector<char> stillFramed(objects.size(), 0);
  try {
    for (int f = first; f <= last; ++f) {
      const auto frameBegan = std::chrono::steady_clock::now();
      // The frame drawn as a render draws it: on a moving bake's pose of
      // the frame, the planned mesh when it stands still; without crowns,
      // mist as triangles, the kind of water per triangle for what is in
      // the air.
      FrameRequest request;
      request.t = (double)f / s.fps;
      request.channels.kind = true;
      request.mistAsInstances = false;
      request.crowns = false;
      // A source's own Streak height and width are drawing only, and a bake read back
      // from a scene carries no sources: taken from the object as it is now,
      // as the viewport draws it (the audit of 2026-10-07, H3).
      const Input& heights = current != nullptr && current->sources != nullptr ? *current : on;
      if (heights.sources != nullptr) request.sourceStreaks = &heights.sourceStreaks;
      Mesh posed;
      const Mesh* pose = &planned;
      if (!still) {
        posed = PosedAt(on, PoseAt(on, f));
        pose = &posed;
        request.posing.planned = &planned;
      }
      TexWater water;
      if (framed) {
        Frame drawn;
        DrawFrame(&drawn, *pose, *kept.plan, unjoined, request, hooks.threads);
        // A still object's tree and each object's tangent frames are the same
        // on every frame, built once on the first; they were built again for
        // each, half a frame of the skull at 2048 (the audit of 2026-10-07, L5).
        if (still && stillTree == nullptr && !planned.tris.empty())
          stillTree = std::make_shared<const TriangleTree>(BuildTriangleTree(planned, hooks.threads));
        water = BuildTexWater(LyingWater(drawn, *pose, unjoined), pose, hooks.threads, still ? stillTree : nullptr);
      }
      for (std::size_t o = 0; o < objects.size(); ++o) {
        if (stop()) return cancelled();
        const TexObject& obj = objects[o];
        TexFrames frames3;
        if (framed && !still) frames3 = BuildTexFrames(*pose, obj.layout, tex->object, tex->phongDegrees);
        if (framed && still && !stillFramed[o]) {
          stillFrames[o] = BuildTexFrames(*pose, obj.layout, tex->object, tex->phongDegrees);
          stillFramed[o] = 1;
        }
        TexFrameIn in;
        in.planned = &planned;
        in.pose = pose;
        in.wet = wet.get();
        in.water = &water;
        in.frames = still ? &stillFrames[o] : &frames3;
        in.t = request.t;
        TexImages im;
        // Asked before each band of rows, so Cancel is not held for a
        // whole frame of an 8192 texture.
        if (!BakeTexFrame(obj.layout, in, s, job.options, job.maps, &im, hooks.threads, stop)) return cancelled();
        auto next = std::make_unique<TexWriter>();
        next->format = job.format;
        next->depth = job.depth;
        next->compression =
            kExrCompressions[job.compression >= 0 && job.compression < kExrCompressionCount ? job.compression
                                                                                             : kExrCompressionDefault]
                .id;
        next->size = job.options.size;
        next->frame = f;
        next->lastOfFrame = o + 1 == objects.size();
        char number[32];
        std::snprintf(number, sizeof(number), "%04d", (int)f);
        auto add = [&](const char* map, std::vector<float>& data, int channels) {
          TexFile file;
          file.name = obj.stem + "_" + map + "." + number + "." + ext;
          file.dir = folderOf(map);
          file.file = out.join(file.dir, file.name);
          file.channels = channels;
          next->bytes += 2.0 * 4.0 * (double)data.size();
          file.data.swap(data);
          next->files.push_back(std::move(file));
        };
        if (job.maps.wet) add("wet", im.wet, 1);
        if (job.maps.height) add("height", im.height, 1);
        if (job.maps.normal) add("normal", im.normal, 3);
        if (job.maps.mask) add("mask", im.mask, 1);
        // Room for these files among those being written.
        bool all = true;
        while (all && !writing.empty() && pending + next->bytes > kWriteBudget) all = collectOne();
        if (!all) {
          collect();
          done.failed = true;
          done.files = written;
          return done;
        }
        pending += next->bytes;
        TexWriter* started = next.get();
        started->thread = hooks.background ? hooks.background() : nullptr;
        writing.push_back(std::move(next));
        if (started->thread == nullptr ||
            !started->thread->Start([started, &hooks, &out](const std::function<bool()>&) { started->Run(hooks, out); }))
          started->Run(hooks, out);   // no thread to be had: written here instead
        share(((double)(f - first) + (double)(o + 1) / (double)objects.size()) / frames);
      }
      ++done.frames;
      const double working =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - frameBegan).count();
      char line[160];
      std::snprintf(line, sizeof(line), "Bake Textures: frame %d worked out, %.0f ms.", (int)f, working);
      say(line);
    }
  } catch (...) {
    collect();
    throw;
  }
  if (!collect()) {
    done.failed = true;
    done.files = written;
    return done;
  }
  char line[200];
  std::snprintf(line, sizeof(line), "Bake Textures: %lld files, %.1f MB, in %.1f s.", written, (double)bytes / 1e6,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
  say(line);
  done.files = written;
  return done;
}

TexBakeOutcome BakeTextures(const Hooks& hooks, const TexFiles& files, const std::shared_ptr<PlanCache::State>& state,
                            Kept kept, std::shared_ptr<const Input> in, const Settings& s, BakeMotion* moving,
                            const TexBakeJob& job, const std::function<bool()>& stop,
                            const std::function<void(double)>& share) {
  // Guarded: out of memory ends the bake with a line in the log rather
  // than the host; the outcome is then a refusal, which says the log's last
  // line.
  return Guarded(state.get(), "Bake Textures", TexBakeOutcome(), [&]() {
    double from = 0.0, part = 1.0;
    if (!kept) {
      AppendLog(*state, "Bake Textures: no bake of this water yet, so it is baked first.");
      kept = RunPlan(hooks, state, in, s, true, stop, [&](double x) { share(0.5 * x); }, moving);
      if (!kept) {
        // Stopped while the water baked is the artist's Cancel, not a
        // refusal, which put up an error message for it.
        TexBakeOutcome stopped;
        stopped.cancelled = stop();
        return stopped;
      }
      from = part = 0.5;
    }
    std::shared_ptr<const WetMap> wet;
    // As wide as the frames draw the water, a source's own width included.
    if (job.maps.wet) {
      wet = std::make_shared<const WetMap>(BuildWetMap(*kept.plan, kept.mesh->mesh, s,
                                                       in->sources != nullptr ? &in->sourceStreaks : nullptr));
    }
    return RunTexBake(hooks, files, state, kept, in.get(), in->tex, wet, s, job, stop,
                      [&](double x) { share(from + part * x); });
  });
}

}  // namespace drippy::host
