#ifndef DALIO_LOG_UTILS_HPP
#define DALIO_LOG_UTILS_HPP

#include <array>
#include <cstddef>

#include "common_lib.h"

using namespace common;

namespace dalio {

/// Processing stages whose run time is recorded by LogOneState.
enum class LogTime {
    SCAN_MATCH = 0,
    DOWNSAMPLE,
    UNDISTORT,
    MAP_INCREMENT,
    POINT_SELECT,
    TOTAL_IN_SERIAL,
    VISPOINTCLOUD,
    TOTAL_STAGE,
    END_CODE  // number of stages, not a stage
};

/// Latest and running-average run time [ms] of each processing stage.
class LogOneState {
   public:
    LogOneState() { reset(); }

    void reset() {
        curr_time_.fill(0.0);
        sum_time_.fill(0.0);
        count_time_.fill(0);
    }

    /// Records the run time t_ms of stage id for the current scan.
    void setTime(LogTime id, double t_ms) {
        const size_t idx = static_cast<size_t>(id);
        curr_time_[idx] = t_ms;
        sum_time_[idx] += t_ms;
        count_time_[idx] += 1;
    }

    /// Run time of stage id for the latest scan.
    double getTime(LogTime id) const { return curr_time_[static_cast<size_t>(id)]; }

    /// Average run time of stage id since construction or the last reset().
    double getAveTime(LogTime id) const {
        const size_t idx = static_cast<size_t>(id);
        return count_time_[idx] ? sum_time_[idx] / static_cast<double>(count_time_[idx]) : 0.0;
    }

   private:
    static constexpr size_t kNumStages = static_cast<size_t>(LogTime::END_CODE);

    std::array<double, kNumStages> curr_time_;
    std::array<double, kNumStages> sum_time_;
    std::array<size_t, kNumStages> count_time_;
};

}  // namespace dalio

#endif  // DALIO_LOG_UTILS_HPP
