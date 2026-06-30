#pragma once
#include <Eigen/Dense>
#include <vector>

namespace aligator_mpc
{
    using VectorXd = Eigen::VectorXd;
    using MatrixXd = Eigen::MatrixXd;
    using Vector3d = Eigen::Vector3d;
    using Matrix3d = Eigen::Matrix3d;
    using Vector4d = Eigen::Vector4d;
    using Matrix4d = Eigen::Matrix4d;
    using Quaterniond = Eigen::Quaterniond;

    template <typename T>
    using FootVector = std::vector<T>; // improve code readability
} // namespace aligator_mpc