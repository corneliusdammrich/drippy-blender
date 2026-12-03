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

// What the layer asks of its host: a thread to plan on, the host's own
// threads lent to the engine, and a status bar. The layer starts no thread
// itself; a host lends its own (Cinema 4D a C4DThread and its job system).
// StdBackground is std::thread, for the tests and a host without threads of
// its own.
#pragma once

#include "drippy.h"

#include <string>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>

namespace drippy::host {

// A thread of the host's that runs one piece of work and can be told to stop.
class Background {
 public:
  virtual ~Background() = default;
  // Runs `work` on the thread; false when no thread could be had. `work` is
  // handed a function that says whether it is asked to stop.
  virtual bool Start(std::function<void(const std::function<bool()>& stop)> work) = 0;
  // Waits for the work to end by itself.
  virtual void Wait() = 0;
  // Asks the work to stop and waits for it.
  virtual void StopAndWait() = 0;
  virtual bool Running() const = 0;
};

class StdBackground final : public Background {
 public:
  ~StdBackground() override;
  bool Start(std::function<void(const std::function<bool()>& stop)> work) override;
  void Wait() override;
  void StopAndWait() override;
  bool Running() const override;

 private:
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> done_{true};
};

struct Hooks {
  // A new thread of the host's, for one plan or one texture writer.
  std::function<std::unique_ptr<Background>()> background;
  // The host's threads lent to the engine; empty runs on the calling thread.
  ForParts threads;
  // Threads for planning alone, where the host has a second set: a frame
  // drawn while a plan runs then never waits for the plan's parts (Blender).
  // Empty plans on `threads`, as Cinema 4D does.
  ForParts planThreads;
  // The share done, for the host's status bar; below 0 clears it. May be empty.
  std::function<void(double share)> bar;
  // What is being planned, in a few words, for the host's status bar beside
  // the bar; empty clears it. May be empty.
  std::function<void(const std::string& text)> say;
};

// A pool of std::threads, one fewer than the machine has cores, started once
// and kept, lent to the engine as a host without a job system of its own
// does (Blender); the harness's pool, with what a part throws handed back to
// the caller once every part is done. One caller at a time; a part that asks
// for parts of its own does them itself.
const ForParts& StdThreads();

// A second such pool, for planning, so a frame drawn on StdThreads never
// waits for a plan's parts.
const ForParts& StdPlanThreads();

// std::thread for the plan, the std pools for the engine, no bar.
Hooks StdHooks();

}  // namespace drippy::host
