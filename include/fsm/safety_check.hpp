#pragma once
#include "types.hpp"
#include "utils/rotation.hpp"

class SafetyCheck
{
public:
    bool checkSafety(Eigen::Vector4d imu_quat)
    {
        Eigen::Vector3d euler = quatToZyx(Eigen::Quaterniond(imu_quat.data())); // order: yaw, pitch, roll
        double roll = euler(2);
        double pitch = euler(1);
        if (std::abs(roll) > max_roll_ || std::abs(pitch) > max_pitch_)
        {
            return false;
        }
        return true;
    }

private:
    const double max_roll_ = M_PI / 4;  // 45 degrees
    const double max_pitch_ = M_PI / 4; // 45 degrees
};
