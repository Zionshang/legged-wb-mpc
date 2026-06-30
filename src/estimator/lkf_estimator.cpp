#include "estimator/lkf_estimator.hpp"
#include <iostream>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>

namespace estimator
{
    KalmanFilterEstimate::KalmanFilterEstimate(const pinocchio::Model &model,
                                               const std::vector<std::string> &foot_names,
                                               double dt)
        : model_(model),
          data_(model),
          numContacts_(foot_names.size()),
          dimContacts_(3 * numContacts_),
          numState_(6 + dimContacts_),
          numObserve_(2 * dimContacts_ + numContacts_),
          dt_(dt)
    {
        for (size_t i = 0; i < foot_names.size(); i++)
        {
            foot_frame_ids_.push_back(model_.getFrameId(foot_names[i]));
        }
        pos_foot_rel_body_.resize(numContacts_);
        vel_foot_rel_body_.resize(numContacts_);
        feet_heights_.setZero(numContacts_);
        pos_foot_.resize(numContacts_);
        vel_foot_.resize(numContacts_);
        x_measure_.setZero(model_.nq + model_.nv);
        
        xHat_.setZero(numState_);
        ps_.setZero(dimContacts_);
        vs_.setZero(dimContacts_);
        a_.setIdentity(numState_, numState_);
        b_.setZero(numState_, 3);

        MatrixXd c1(3, 6), c2(3, 6);
        c1 << Matrix3d::Identity(), Matrix3d::Zero();
        c2 << Matrix3d::Zero(), Matrix3d::Identity();
        c_.setZero(numObserve_, numState_);
        for (ssize_t i = 0; i < numContacts_; ++i)
        {
            c_.block(3 * i, 0, 3, 6) = c1;
            c_.block(3 * (numContacts_ + i), 0, 3, 6) = c2;
            c_(2 * dimContacts_ + i, 6 + 3 * i + 2) = 1.0;
        }
        c_.block(0, 6, dimContacts_, dimContacts_) = -MatrixXd::Identity(dimContacts_, dimContacts_);

        q_.setIdentity(numState_, numState_);
        p_ = 100. * q_;
        r_.setIdentity(numObserve_, numObserve_);
    }

    void KalmanFilterEstimate::update(const Vector4d &imu_quat,
                                      const Vector3d &imu_angular_vel,
                                      const Vector3d &imu_linear_acc,
                                      const VectorXd &joint_pos,
                                      const VectorXd &joint_vel,
                                      const std::vector<bool> &contact_state)
    {
        a_.block(0, 3, 3, 3) = dt_ * Matrix3d::Identity();
        b_.block(0, 0, 3, 3) = 0.5 * dt_ * dt_ * Matrix3d::Identity();
        b_.block(3, 0, 3, 3) = dt_ * Matrix3d::Identity();
        q_.block(0, 0, 3, 3) = (dt_ / 20.f) * Matrix3d::Identity();
        q_.block(3, 3, 3, 3) = (dt_ * 9.81f / 20.f) * Matrix3d::Identity();
        q_.block(6, 6, dimContacts_, dimContacts_) = dt_ * MatrixXd::Identity(dimContacts_, dimContacts_);

        size_t actuatedDofNum = 12;

        VectorXd qPino(model_.nq);
        VectorXd vPino(model_.nv);
        qPino.setZero();

        qPino.segment<4>(3) = imu_quat; // Only set orientation, let position in origin.
        qPino.tail(actuatedDofNum) = joint_pos;

        vPino.setZero();
        vPino.segment<3>(3) = imu_angular_vel; // Only set angular velocity, let linear velocity be zero
        vPino.tail(actuatedDofNum) = joint_vel;

        pinocchio::forwardKinematics(model_, data_, qPino, vPino);
        pinocchio::updateFramePlacements(model_, data_);

        for (size_t i = 0; i < numContacts_; i++)
        {
            pos_foot_rel_body_[i] = data_.oMf[foot_frame_ids_[i]].translation();
            vel_foot_rel_body_[i] = pinocchio::getFrameVelocity(model_, data_, foot_frame_ids_[i], pinocchio::LOCAL_WORLD_ALIGNED).linear();
        }

        MatrixXd q = MatrixXd::Identity(numState_, numState_);
        q.block(0, 0, 3, 3) = q_.block(0, 0, 3, 3) * imu_process_noise_position_;
        q(2, 2) = 10000; // position Z
        q.block(3, 3, 3, 3) = q_.block(3, 3, 3, 3) * imu_process_noise_velocity_;
        q.block(6, 6, dimContacts_, dimContacts_) =
            q_.block(6, 6, dimContacts_, dimContacts_) * footProcessNoisePosition_;

        MatrixXd r = MatrixXd::Identity(numObserve_, numObserve_);
        r.block(0, 0, dimContacts_, dimContacts_) =
            r_.block(0, 0, dimContacts_, dimContacts_) * footSensorNoisePosition_;
        r.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) =
            r_.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) * footSensorNoiseVelocity_;
        r.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) =
            r_.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) * footHeightSensorNoise_;

        for (int i = 0; i < numContacts_; i++)
        {
            int i1 = 3 * i;

            int qIndex = 6 + i1;
            int rIndex1 = i1;
            int rIndex2 = dimContacts_ + i1;
            int rIndex3 = 2 * dimContacts_ + i;
            bool isContact = contact_state[i];

            double high_suspect_number(100);
            q.block(qIndex, qIndex, 3, 3) = (isContact ? 1. : high_suspect_number) * q.block(qIndex, qIndex, 3, 3);
            r.block(rIndex1, rIndex1, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex1, rIndex1, 3, 3);
            r.block(rIndex2, rIndex2, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex2, rIndex2, 3, 3);
            r(rIndex3, rIndex3) = (isContact ? 1. : high_suspect_number) * r(rIndex3, rIndex3);

            ps_.segment(3 * i, 3) = -pos_foot_rel_body_[i];
            ps_.segment(3 * i, 3)[2] += foot_radius_;
            vs_.segment(3 * i, 3) = -vel_foot_rel_body_[i];
        }

        Vector3d g(0, 0, -9.81);
        Eigen::Quaterniond quat = Eigen::Quaterniond(imu_quat.data());
        Matrix3d R = quat.toRotationMatrix();
        Vector3d accel = R * imu_linear_acc + g;

        VectorXd y(numObserve_);
        y << ps_, vs_, feet_heights_;
        xHat_ = a_ * xHat_ + b_ * accel;
        MatrixXd at = a_.transpose();
        MatrixXd pm = a_ * p_ * at + q;
        MatrixXd cT = c_.transpose();
        MatrixXd yModel = c_ * xHat_;
        MatrixXd ey = y - yModel;
        MatrixXd s = c_ * pm * cT + r;

        VectorXd sEy = s.lu().solve(ey);
        xHat_ += pm * cT * sEy;

        MatrixXd sC = s.lu().solve(c_);
        p_ = (MatrixXd::Identity(numState_, numState_) - pm * cT * sC) * pm;

        MatrixXd pt = p_.transpose();
        p_ = (p_ + pt) / 2.0;

        pos_body_ = xHat_.segment<3>(0);
        vel_body_ = xHat_.segment<3>(3); // expressed in world frame
        vel_body_local_ = R.transpose() * vel_body_;
        angvel_body_local_ = imu_angular_vel; // expressed in local frame

        for (size_t i = 0; i < numContacts_; i++)
        {
            pos_foot_[i] = pos_body_ + pos_foot_rel_body_[i];
            vel_foot_[i] = vel_body_ + vel_foot_rel_body_[i];
        }

        x_measure_ << pos_body_, imu_quat, joint_pos, vel_body_local_, angvel_body_local_, joint_vel;
    }

    void KalmanFilterEstimate::display() const
    {
        std::cout << "------------------- Kalman Filter Estimate -------------------" << std::endl;
        std::cout << "Position Body: " << pos_body_.transpose() << std::endl;
        std::cout << "Velocity Body: " << vel_body_.transpose() << std::endl;
    }

} // namespace estimator
