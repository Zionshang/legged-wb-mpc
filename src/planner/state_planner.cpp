#include "planner/state_planner.hpp"
#include "iostream"
#include "utils/rotation.hpp"
#include <math.h>

namespace aligator_mpc
{
    namespace
    {
        constexpr double kLinearCmdDeadband = 0.01;
        constexpr double kAngularCmdDeadband = 0.01;

        Vector3d applyDeadband(const Vector3d &v, double deadband)
        {
            Vector3d out = v;
            for (int i = 0; i < out.size(); ++i)
            {
                if (std::abs(out(i)) < deadband)
                {
                    out(i) = 0.0;
                }
            }
            return out;
        }
    } // namespace

    StatePlanner::StatePlanner(const pinocchio::Model &model,
                               int horizon,
                               double timestep,
                               VectorXd default_state)
        : model_(model),
          horizon_(horizon),
          dt_(timestep),
          default_state_(default_state)
    {
        nq_ = model.nq;
        nv_ = model.nv;

        x_ref_.assign(horizon, default_state);
        vel_linear_ref_.setZero();
        vel_angular_ref_.setZero();
    }

    void StatePlanner::update(const VectorXd &x_measure,
                              const Vector3d &vel_linear_cmd,
                              const Vector3d &vel_angular_cmd)
    {
        VectorXd pos_ref = VectorXd::Zero(nq_);
        VectorXd vel_ref = VectorXd::Zero(nv_);
        Quaterniond quat(x_measure.segment(3, 4).data());
        Vector3d euler = quatToZyx(quat); // order: yaw, pitch, roll
        Quaterniond quat_only_yaw = Quaterniond(Eigen::AngleAxisd(euler(0), Vector3d::UnitZ()));

        // Use measured x/y as anchor to avoid repeatedly pulling reference to origin.
        x_ref_[0] = default_state_;
        x_ref_[0].head(2) = x_measure.head(2);
        x_ref_[0].segment(3, 4) = quat_only_yaw.coeffs();

        // Suppress tiny command noise that causes slow planar drift.
        vel_linear_ref_ = applyDeadband(vel_linear_cmd, kLinearCmdDeadband);
        vel_angular_ref_ = applyDeadband(vel_angular_cmd, kAngularCmdDeadband);

        // 设置参考速度
        vel_ref.head(6) << vel_linear_ref_, vel_angular_ref_;

        for (int i = 1; i < horizon_; i++)
        {
            pinocchio::integrate(model_, x_ref_[i - 1].head(nq_), vel_ref * dt_, pos_ref);
            x_ref_[i].head(nq_) = pos_ref;
            x_ref_[i].tail(nv_) = vel_ref;
            x_ref_[i](2) = default_state_(2);                                // 保持高度不变
            x_ref_[i].segment(7, 12) = default_state_.segment(7, 12);        // 保持关节位置不变
            x_ref_[i].segment(nq_ + 6, 12) = default_state_.segment(19, 12); // 保持关节速度不变
        }
    }
} // namespace aligator_mpc
