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
// A thread for tasks given to it one after the other.
//
// =============================================================================

#ifndef CH_PLANET_BACKGROUND_THREAD_H
#define CH_PLANET_BACKGROUND_THREAD_H

#include <condition_variable>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <type_traits>

namespace chrono {
namespace planet {

/// A thread that stays, so that OpenMP keeps its threads from one task to the next. Its destructor waits for the tasks
/// given to it.
class BackgroundThread {
  public:
    BackgroundThread() : m_thread([this] { Run(); }) {}
    ~BackgroundThread() {
        Start([this] { m_stop = true; });
        m_thread.join();
    }

    /// Run a task after those before it. The future has what it returns, or throws what it throws.
    template <class Task>
    std::future<std::invoke_result_t<Task>> Start(Task task) {
        auto packaged = std::make_shared<std::packaged_task<std::invoke_result_t<Task>()>>(std::move(task));
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_tasks.push([packaged] { (*packaged)(); });
        }
        m_added.notify_one();
        return packaged->get_future();
    }

  private:
    void Run() {
        while (!m_stop) {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_added.wait(lock, [this] { return !m_tasks.empty(); });
            const auto task = std::move(m_tasks.front());
            m_tasks.pop();
            lock.unlock();
            task();
        }
    }

    std::mutex m_mutex;
    std::condition_variable m_added;
    std::queue<std::function<void()>> m_tasks;
    bool m_stop = false;   ///< the thread's own
    std::thread m_thread;  ///< last, so that it starts with the rest in place
};

}  // namespace planet
}  // namespace chrono

#endif
