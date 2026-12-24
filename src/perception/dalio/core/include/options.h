#ifndef DALIO_OPTIONS_H
#define DALIO_OPTIONS_H

namespace options {

/// Number of nearest map points used to fit a local plane.
constexpr int NUM_MATCH_POINTS = 5;
/// Minimum number of nearest map points required for a plane fit.
constexpr int MIN_NUM_MATCH_POINTS = 3;
/// Dimension of the ESKF error state: rotation, position, velocity, gyro bias, accel bias, gravity.
constexpr int DIM_STATE = 18;

}  // namespace options

#endif  // DALIO_OPTIONS_H
