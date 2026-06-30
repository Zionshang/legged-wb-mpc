#pragma once

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

class Timer
{
public:
    explicit Timer(const std::string &name, bool verbose = false, bool auto_report = true)
        : name_(name), verbose_(verbose), auto_report_(auto_report) {}

    inline void start()
    {
        start_time_ = Clock::now();
    }

    inline void stop()
    {
        const int64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start_time_).count();
        ++count_;
        total_ns_ += ns;
        if (ns > max_ns_)
        {
            max_ns_ = ns;
        }
        if (ns < min_ns_)
        {
            min_ns_ = ns;
        }

        if (verbose_)
        {
            std::cout << std::fixed << std::setprecision(3)
                      << "[" << name_ << "] elapsed: " << nsToMs(ns) << " ms\n";
        }
    }

    inline void reset()
    {
        count_ = 0;
        total_ns_ = 0;
        max_ns_ = 0;
        min_ns_ = std::numeric_limits<int64_t>::max();
    }

    inline uint64_t count() const
    {
        return count_;
    }

    inline double avgMs() const
    {
        return count_ > 0 ? nsToMs(total_ns_) / static_cast<double>(count_) : 0.0;
    }

    inline double maxMs() const
    {
        return count_ > 0 ? nsToMs(max_ns_) : 0.0;
    }

    inline double minMs() const
    {
        return count_ > 0 ? nsToMs(min_ns_) : 0.0;
    }

    inline void printSummary(std::ostream &os = std::cout) const
    {
        os << std::fixed << std::setprecision(3)
           << "[" << name_ << "] "
           << "avg=" << avgMs() << " ms, "
           << "max=" << maxMs() << " ms, "
           << "min=" << minMs() << " ms, "
           << "count=" << count_ << "\n";
    }

    ~Timer()
    {
        if (auto_report_)
        {
            printSummary();
        }
    }

private:
    using Clock = std::chrono::steady_clock;

    static inline double nsToMs(int64_t ns)
    {
        return static_cast<double>(ns) * 1e-6;
    }

    std::string name_;
    Clock::time_point start_time_{};
    uint64_t count_ = 0;
    int64_t total_ns_ = 0;
    int64_t max_ns_ = 0;
    int64_t min_ns_ = std::numeric_limits<int64_t>::max();
    bool verbose_ = false;
    bool auto_report_ = true;
};
