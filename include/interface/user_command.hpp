#pragma once
#include <atomic>
#include <thread>
#include <chrono>
#include <functional>
#include <termios.h>
#include <unistd.h>
#include <iostream>
#include <memory>
#include "utils/loop.hpp"

namespace aligator_mpc
{

    enum class ControlMode
    {
        PASSIVE,
        STAND_UP,
        STAND_DOWN,
        MPC_STANCE,
        MPC_TROT,
        EXIT
    };

    class UserCommand
    {
    public:
        ~UserCommand();

        void start();
        void stop();

        double vx() const { return vx_.load(std::memory_order_relaxed); }
        double vy() const { return vy_.load(std::memory_order_relaxed); }
        double wz() const { return wz_.load(std::memory_order_relaxed); }
        ControlMode mode() const { return control_mode_.load(std::memory_order_relaxed); }

    private:
        void pollOnce();
        void processKey(char c);
        void enableRawMode();
        void disableRawMode();

        std::atomic<double> vx_{0.0};
        std::atomic<double> vy_{0.0};
        std::atomic<double> wz_{0.0};
        std::atomic<ControlMode> control_mode_{ControlMode::PASSIVE};
        std::atomic<bool> running_{false};

        termios orig_termios_{};
        bool raw_enabled_{false};

        std::unique_ptr<LoopFunc> loop_;

        char last_key_{0};
    };

} // namespace aligator_mpc
