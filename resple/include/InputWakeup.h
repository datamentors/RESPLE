// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>

// Snapshot before draining the input queues, wait after processing them. A
// notification racing with drain/processing/wait cannot be lost. Queue locks
// are independent and must never be held while waiting here.
class InputWakeup {
public:
    void start() {
        std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = false;
        ++generation_;
    }

    uint64_t snapshot() {
        std::lock_guard<std::mutex> lock(mutex_);
        return generation_;
    }

    void notify() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++generation_;
        }
        condition_.notify_one();
    }

    void wait(uint64_t observed) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [&] {return stopped_ || generation_ != observed;});
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        condition_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable condition_;
    uint64_t generation_ = 0;
    bool stopped_ = true;
};
