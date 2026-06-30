#pragma once
#include <algorithm>
#include <Eigen/Geometry>

// Convert quaternion to ZYX Euler angles [yaw, pitch, roll]
template <typename Scalar>
inline Eigen::Matrix<Scalar, 3, 1> quatToZyx(const Eigen::Quaternion<Scalar> &q)
{
    Eigen::Matrix<Scalar, 3, 1> zyx;

    Scalar as = std::clamp(-2. * (q.x() * q.z() - q.w() * q.y()),
                           Scalar(-0.99999),
                           Scalar(0.99999));
    zyx(0) = std::atan2(2 * (q.x() * q.y() + q.w() * q.z()),
                        q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
    zyx(1) = std::asin(as);
    zyx(2) = std::atan2(2 * (q.y() * q.z() + q.w() * q.x()),
                        q.w() * q.w() - q.x() * q.x() - q.y() * q.y() + q.z() * q.z());
    return zyx;
}
