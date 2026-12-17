// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: bgwitt
// =============================================================================
//
// A thread that runs one task at a time.
//
// =============================================================================

#ifndef CH_PLANET_BACKGROUND_THREAD_H
#define CH_PLANET_BACKGROUND_THREAD_H

#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>

namespace chrono {
namespace planet {

/// A thread that stays, for tasks given to it one after the other. Its destructor waits for the one running.
class BackgroundThread {
  public:
    BackgroundThread();
    ~BackgroundThread();
    BackgroundThread(const BackgroundThread&) = delete;
    BackgroundThread& operator=(const BackgroundThread&) = delete;

    /// Run a task. There must be none running.
    void Start(std::function<void()> task);

    /// True while a task runs.
    bool IsBusy() const;

    /// Wait for the task started last, and throw what it threw.
    void Finish();

  private:
    void Run();

    mutable std::mutex m_mutex;
    std::condition_variable m_changed;
    std::function<void()> m_task;  ///< started and not finished, if any
    std::exception_ptr m_error;    ///< what the last task threw, if anything
    bool m_stop = false;
    std::thread m_thread;  ///< last, so that it starts with the rest in place
};

}  // namespace planet
}  // namespace chrono

#endif
