#ifndef DALIO_SCOPE_TIMER_HPP
#define DALIO_SCOPE_TIMER_HPP

#include <glog/logging.h>

#include <chrono>
#include <string>
#include <utility>

using namespace std;

/// Stopwatch started on construction. If stop() is never called, the elapsed time is
/// reported on destruction at VLOG level 1.
class TimeConsuming {
   public:
    explicit TimeConsuming(std::string name) : name_(std::move(name)), start_(Clock::now()) {}

    ~TimeConsuming() {
        if (!stopped_) VLOG(1) << "[TIMER] " << name_ << ": " << Elapsed() * 1e3 << " ms";
    }

    /// Returns the time elapsed since construction [s].
    double stop() {
        stopped_ = true;
        return Elapsed();
    }

   private:
    using Clock = std::chrono::steady_clock;

    double Elapsed() const { return std::chrono::duration<double>(Clock::now() - start_).count(); }

    std::string name_;
    Clock::time_point start_;
    bool stopped_ = false;
};

#endif  // DALIO_SCOPE_TIMER_HPP
