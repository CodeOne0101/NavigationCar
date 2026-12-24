#ifndef DALIO_RET_CODE_HPP
#define DALIO_RET_CODE_HPP

namespace dalio {

/// Return codes of LaserMappingCore::RunMappingOnce().
enum RetCode {
    RET_SUCCESS = 1,
    RET_SYNC_FAIL = -1,              // no complete LiDAR scan + IMU package available yet
    RET_NO_UNDISTORTED_POINTS = -2,  // empty scan after motion compensation
    RET_FIRST_SCAN = -3,             // first scan, used to initialize the map
    RET_NO_DOWNSAMPLED_POINTS = -4,  // too few points after downsampling
    RET_NO_VALID_IMU = -5,           // no IMU measurement for this scan
    RET_NO_EFFECTIVE_POINTS = -6,    // no point selected for the state update
    RET_IMU_INITIALIZING = -7        // IMU initialization in progress (also returned by the scan that completes it)
};

inline const char *RetCodeString(int ret) {
    switch (ret) {
        case RET_SUCCESS:
            return "RET_SUCCESS";
        case RET_SYNC_FAIL:
            return "RET_SYNC_FAIL";
        case RET_NO_UNDISTORTED_POINTS:
            return "RET_NO_UNDISTORTED_POINTS";
        case RET_FIRST_SCAN:
            return "RET_FIRST_SCAN";
        case RET_NO_DOWNSAMPLED_POINTS:
            return "RET_NO_DOWNSAMPLED_POINTS";
        case RET_NO_VALID_IMU:
            return "RET_NO_VALID_IMU";
        case RET_NO_EFFECTIVE_POINTS:
            return "RET_NO_EFFECTIVE_POINTS";
        case RET_IMU_INITIALIZING:
            return "RET_IMU_INITIALIZING";
        default:
            return "UNKNOWN_RET_CODE";
    }
}

}  // namespace dalio

#endif  // DALIO_RET_CODE_HPP
