#pragma once
#include <Eigen/Dense>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace estimator
{
    using Eigen::Matrix3d;
    using Eigen::MatrixXd;
    using Eigen::Vector3d;
    using Eigen::Vector4d;
    using Eigen::VectorXd;

    class KalmanFilterEstimate
    {
    public:
        KalmanFilterEstimate(const pinocchio::Model &model,
                             const std::vector<std::string> &foot_names,
                             double dt);

        void update(const Vector4d &imu_quat,
                    const Vector3d &imu_angular_vel,
                    const Vector3d &imu_linear_acc,
                    const VectorXd &joint_pos,
                    const VectorXd &joint_vel,
                    const std::vector<bool> &contact_state);
        void display() const;

        // body position in world frame
        const Vector3d &getBodyPosition() const { return pos_body_; }
        // body velocity in world frame
        const Vector3d &getBodyVelocity() const { return vel_body_; }
        // body velocity in local frame
        const Vector3d &getBodyVelocityLocal() const { return vel_body_local_; }
        // body angular velocity in local frame
        const Vector3d &getBodyAngVelocityLocal() const { return angvel_body_local_; }
        // foot position in world frame
        const std::vector<Vector3d> getFootPositions() const { return pos_foot_; }
        // foot velocity in world frame
        const std::vector<Vector3d> getFootVelocities() const { return vel_foot_; }
        // measured state vector: [pos, quat, joint_pos, vel_local, angvel_local, joint_vel]
        const VectorXd &getMeasuredState() const { return x_measure_; }

    protected:
        VectorXd feet_heights_;

        // Config
        double foot_radius_ = 0.02;
        double imu_process_noise_position_ = 0.02;
        double imu_process_noise_velocity_ = 0.02;
        double footProcessNoisePosition_ = 0.002;
        double footSensorNoisePosition_ = 0.005;
        double footSensorNoiseVelocity_ = 0.1;
        double footHeightSensorNoise_ = 0.01;

    private:
        pinocchio::Model model_;
        pinocchio::Data data_;
        std::vector<pinocchio::FrameIndex> foot_frame_ids_;
        std::vector<Vector3d> pos_foot_rel_body_; // position of foot relative to body, expressed in world frame
        std::vector<Vector3d> vel_foot_rel_body_; // velocity of footrelative to body, expressed in world frame

        size_t numContacts_, dimContacts_, numState_, numObserve_;
        MatrixXd a_, b_, c_, q_, p_, r_;
        VectorXd xHat_, ps_, vs_;
        double dt_;
        VectorXd x_measure_;

        Vector3d pos_body_;
        Vector3d vel_body_;          // velocity of the body expressed in world frame
        Vector3d vel_body_local_;    // velocity of the body expressed in local frame
        Vector3d angvel_body_local_; // angular velocity of the body expressed in local frame

        std::vector<Vector3d> pos_foot_; // position of foot in world frame
        std::vector<Vector3d> vel_foot_; // velocity of foot in world frame
    };
} // namespace estimator
