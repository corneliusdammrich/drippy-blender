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

// Bake Textures: the Wet, Height, Normal and Mask maps of the water through
// the object's UVs, one file a map a frame
// (docs/superpowers/specs/2026-10-03-texture-bake-design.md). The engine
// fills the images (drippy_texbake.h); this reads the bake, draws each frame
// as a render would, and hands the images to the host's files.
#pragma once

#include "drippy_host_cache.h"

#include <functional>
#include <memory>
#include <string>

namespace drippy::host {

// The compressions an EXR can be written with, OpenEXR's own names, which
// every host's saver takes (Cinema 4D's mediasession OpenEXR export,
// Houdini's IMG_File, OpenImageIO in Blender), in the order of the menu:
// the lossless ones first (Alex, 2026-10-06, F14).
struct ExrCompression {
  const char* id;     // OpenEXR's name
  const char* label;  // as the menu shows it
};
constexpr int kExrCompressionCount = 10;
extern const ExrCompression kExrCompressions[kExrCompressionCount];
// ZIP, lossless, what every host wrote before there was a choice.
constexpr int kExrCompressionDefault = 1;

// The Format menu every host shows, in its order: EXR, TIFF, PNG, JPG. Its
// place is the number a host hands in as TexBakeJob::format and gets back in
// TexFiles::write. Each with its files' extension and the bits a channel it
// holds, fewest first: EXR 32 only, since Cinema 4D's EXR saver writes float
// whatever it is asked (probed on 2026-10-03). One table for every host (the
// audit of 2026-11-24, F77).
struct TexFormat {
  const char* ext;    // without the dot
  int depths[3];
  int depthCount;
};
constexpr int kTexFormatCount = 4;
extern const TexFormat kTexFormats[kTexFormatCount];

// Whether format `format` holds `bits` a channel; a format outside the menu
// holds nothing.
bool TexDepthHeld(int format, int bits);
// The depth format `format` holds nearest `bits`, the smaller of two as near;
// a format outside the menu is taken as EXR. What every bake is written at
// (BakeTextures), and what a host's Depth moves to when Format changes.
int NearestTexDepth(int format, int bits);

// The line beside Bake Textures, as every host words it: the most the bake
// can take on disk, frames x size x size x channels x bits, the images
// uncompressed, said for each object when there are several; with no map
// ticked, that one is to be (every map is off as a new object opens since
// 2026-10-06).
std::string TexOnDisk(long long frames, long long size, int channels, int bits, bool several);

// What one texture bake is asked to do.
struct TexBakeJob {
  TexMaps maps;
  TexBakeOptions options;   // Max Height in metres
  int format = 0;           // into kTexFormats, handed back to `TexFiles::write`
  int depth = 32;           // bits a channel, moved to the nearest the format holds
  int compression = kExrCompressionDefault;  // into kExrCompressions, for EXR only
  std::string folder;       // in full, UTF-8
  bool subfolders = false;  // each map into folder/<map>/
  std::string name;         // with $object still in it
  int first = 0, last = 0;  // frames
};

// What a texture bake did: whether it started at all, the frames baked of
// those asked inside the cache, the files written, and whether it was
// cancelled or a file could not be written (the log's last line says which).
struct TexBakeOutcome {
  bool started = false;
  bool cancelled = false;
  bool failed = false;
  int frames = 0;
  int of = 0;
  long long files = 0;
  // The first file that could not be written, said as the log says it: the
  // frames written after it would otherwise be the log's last line.
  std::string why;
};

// The host's files: paths are UTF-8, as the host joins them.
struct TexFiles {
  std::function<std::string(const std::string& dir, const std::string& name)> join;
  // The folder there, or made with its parents; false when it cannot be.
  std::function<bool(const std::string& dir)> makeDir;
  // One map's image, `size` by `size` texels of `channels` floats each, row 0
  // at the bottom, as it is: no gamma. False, with `why` where the host's
  // saver says it, when it could not be written. Called on several threads
  // at once, one file each.
  // `compression` is OpenEXR's name for it (kExrCompressions), asked of an
  // EXR only.
  std::function<bool(const std::string& file, int format, int depth, const std::string& compression, int channels,
                     const float* data, int size, std::string* why)>
      write;
  // How big a file is on disk, 0 when it cannot be opened.
  std::function<long long(const std::string& file)> sizeOf;
};

// Bakes `job` from `kept`, the plan and the mesh it was made on, through the
// UVs of `tex` (read with the same object), frame by frame, writing the
// files and what it does into the log of `state`. `wet` is the wet map, null
// unless Wet is asked. `stop` is asked between objects and bands of rows;
// `share` is told the share done.
// `current` is the object as the host has it now, whose flow sources' own
// Streak heights are drawn (a bake read back from a scene carries none); null
// takes them from `kept`.
TexBakeOutcome RunTexBake(const Hooks& hooks, const TexFiles& files, const std::shared_ptr<PlanCache::State>& state,
                          const Kept& kept, const Input* current, std::shared_ptr<const TexInput> tex,
                          std::shared_ptr<const WetMap> wet,
                          const Settings& s, const TexBakeJob& job, const std::function<bool()>& stop,
                          const std::function<void(double)>& share);

// The whole of Bake Textures on the calling thread: the water planned first
// when there is no bake for it (`kept` empty), as Bake plans it, then the
// textures. Half the bar each when it plans, all of it when it does not.
// Guarded: nothing it throws leaves it.
TexBakeOutcome BakeTextures(const Hooks& hooks, const TexFiles& files, const std::shared_ptr<PlanCache::State>& state,
                            Kept kept, std::shared_ptr<const Input> in, const Settings& s, BakeMotion* moving,
                            const TexBakeJob& job, const std::function<bool()>& stop,
                            const std::function<void(double)>& share);

}  // namespace drippy::host
