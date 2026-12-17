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

#include "chrono_planet/visualization/BackgroundThread.h"

#include <stdexcept>
#include <utility>

namespace chrono {
namespace planet {

BackgroundThread::BackgroundThread() : m_thread([this] { Run(); }) {}

BackgroundThread::~BackgroundThread() {
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_stop = true;
    }
    m_changed.notify_all();
    m_thread.join();
}

void BackgroundThread::Start(std::function<void()> task) {
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_task)
            throw std::logic_error("BackgroundThread: started a task while another runs");
        m_task = std::move(task);
    }
    m_changed.notify_all();
}

bool BackgroundThread::IsBusy() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return static_cast<bool>(m_task);
}

void BackgroundThread::Finish() {
    std::unique_lock<std::mutex> lock(m_mutex);
    m_changed.wait(lock, [this] { return !m_task; });
    if (m_error)
        std::rethrow_exception(std::exchange(m_error, nullptr));
}

void BackgroundThread::Run() {
    std::unique_lock<std::mutex> lock(m_mutex);
    while (true) {
        m_changed.wait(lock, [this] { return m_task || m_stop; });
        if (!m_task)
            return;
        lock.unlock();
        std::exception_ptr error;
        try {
            m_task();
        } catch (...) {
            error = std::current_exception();
        }
        lock.lock();
        m_error = error;
        m_task = nullptr;
        m_changed.notify_all();
    }
}

}  // namespace planet
}  // namespace chrono
