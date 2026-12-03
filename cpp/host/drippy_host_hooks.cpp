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

#include "drippy_host_hooks.h"

#include <algorithm>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <utility>
#include <vector>

namespace drippy::host {

StdBackground::~StdBackground() { StopAndWait(); }

bool StdBackground::Start(std::function<void(const std::function<bool()>& stop)> work) {
  StopAndWait();
  stop_ = false;
  done_ = false;
  // Nothing the work throws may leave the thread, or the process ends; the
  // work guards itself (RunPlan, the writers) and this is the last net.
  try {
    thread_ = std::thread([this, work = std::move(work)]() {
      try {
        work([this]() { return stop_.load(); });
      } catch (...) {
      }
      done_ = true;
    });
  } catch (...) {
    done_ = true;   // no thread to be had
    return false;
  }
  return true;
}

void StdBackground::Wait() {
  if (thread_.joinable()) thread_.join();
}

void StdBackground::StopAndWait() {
  stop_ = true;
  Wait();
}

bool StdBackground::Running() const { return thread_.joinable() && !done_.load(); }

namespace {

bool& InsidePool() {
  static thread_local bool inside = false;
  return inside;
}

class Workers {
 public:
  explicit Workers(unsigned n) {
    for (unsigned i = 0; i < n; ++i) threads_.emplace_back([this] { Loop(); });
  }
  ~Workers() {
    {
      std::lock_guard<std::mutex> hold(m_);
      quit_ = true;
    }
    wake_.notify_all();
    for (std::thread& th : threads_) th.join();
  }
  // `work` on every thread and on the caller's, back when all are done.
  void Run(const std::function<void()>& work) {
    std::lock_guard<std::mutex> one(caller_);
    {
      std::lock_guard<std::mutex> hold(m_);
      job_ = &work;
      busy_ = threads_.size();
      ++round_;
    }
    wake_.notify_all();
    work();
    std::unique_lock<std::mutex> hold(m_);
    done_.wait(hold, [this] { return busy_ == 0; });
    job_ = nullptr;
  }

 private:
  void Loop() {
    std::uint64_t seen = 0;
    for (;;) {
      const std::function<void()>* job;
      {
        std::unique_lock<std::mutex> hold(m_);
        wake_.wait(hold, [&] { return quit_ || round_ != seen; });
        if (quit_) return;
        seen = round_;
        job = job_;
      }
      InsidePool() = true;
      (*job)();
      InsidePool() = false;
      std::lock_guard<std::mutex> hold(m_);
      if (--busy_ == 0) done_.notify_one();
    }
  }
  std::vector<std::thread> threads_;
  std::mutex m_, caller_;
  std::condition_variable wake_, done_;
  const std::function<void()>* job_ = nullptr;
  std::size_t busy_ = 0;
  std::uint64_t round_ = 0;
  bool quit_ = false;
};

// Never taken down: in a module a host loads (Blender's .pyd), a static's
// destructor runs while Windows unloads the module, under the loader lock,
// where joining a thread can hang the host on exit. The process ends the
// threads with it.
Workers& Pool(int which) {
  static Workers* frames = new Workers(std::max(1u, std::thread::hardware_concurrency()) - 1);
  static Workers* plans = new Workers(std::max(1u, std::thread::hardware_concurrency()) - 1);
  return which == 0 ? *frames : *plans;
}

void InPool(int which, std::size_t n, std::size_t part, const std::function<void(std::size_t, std::size_t)>& body) {
  if (part == 0) part = 1;
  std::atomic<std::size_t> next{0};
  std::exception_ptr failed;
  std::mutex failedMutex;
  const std::function<void()> work = [&]() {
    for (;;) {
      const std::size_t from = next.fetch_add(part);
      if (from >= n) return;
      try {
        body(from, std::min(n, from + part));
      } catch (...) {
        std::lock_guard<std::mutex> lock(failedMutex);
        if (!failed) failed = std::current_exception();
      }
    }
  };
  // A part that asks for parts of its own does them itself, on whichever
  // thread it runs, rather than waiting on threads that are waiting on it.
  if (InsidePool()) {
    work();
  } else {
    InsidePool() = true;
    Pool(which).Run(work);
    InsidePool() = false;
  }
  if (failed) std::rethrow_exception(failed);
}

}  // namespace

const ForParts& StdThreads() {
  static const ForParts lent = [](std::size_t n, std::size_t part,
                                  const std::function<void(std::size_t, std::size_t)>& body) {
    InPool(0, n, part, body);
  };
  return lent;
}

const ForParts& StdPlanThreads() {
  static const ForParts lent = [](std::size_t n, std::size_t part,
                                  const std::function<void(std::size_t, std::size_t)>& body) {
    InPool(1, n, part, body);
  };
  return lent;
}

Hooks StdHooks() {
  Hooks h;
  h.background = []() { return std::unique_ptr<Background>(new StdBackground()); };
  h.threads = StdThreads();
  h.planThreads = StdPlanThreads();
  return h;
}

}  // namespace drippy::host
