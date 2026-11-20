// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#include "InputWakeup.h"
#include <chrono>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    InputWakeup wake;
    wake.start();
    auto generation = wake.snapshot();
    auto blocked = std::async(std::launch::async, [&] {wake.wait(generation);});
    require(blocked.wait_for(20ms) == std::future_status::timeout,
            "empty input must block, not busy-spin");
    wake.notify();
    require(blocked.wait_for(500ms) == std::future_status::ready, "input did not wake worker");
    blocked.get();

    for (int i = 0; i < 1000; ++i) {
        generation = wake.snapshot();
        // Input arriving before the worker actually sleeps must be remembered.
        wake.notify();
        auto raced = std::async(std::launch::async, [&] {wake.wait(generation);});
        require(raced.wait_for(500ms) == std::future_status::ready, "lost wakeup");
        raced.get();
    }
    generation = wake.snapshot();
    auto stopped = std::async(std::launch::async, [&] {wake.wait(generation);});
    wake.stop();
    require(stopped.wait_for(500ms) == std::future_status::ready,
            "shutdown must wake an idle worker");
    stopped.get();
    wake.start();
    generation = wake.snapshot();
    auto restarted = std::async(std::launch::async, [&] {wake.wait(generation);});
    require(restarted.wait_for(20ms) == std::future_status::timeout,
            "stale shutdown must not cause spinning after restart");
    wake.stop();
    require(restarted.wait_for(500ms) == std::future_status::ready, "restart shutdown failed");
    restarted.get();
    std::cout << "PASS: blocking, notify-before-wait races, stop, restart\n";
}
