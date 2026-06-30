// Replace corrupted content with a simplified planner.
#include "planner/foot_planner.hpp"

#include <algorithm>

namespace aligator_mpc
{
    FootPlanner::FootPlanner(int num_steps, double max_swing_height)
        : num_steps_(num_steps),
          swing_height_(std::max(0.0, max_swing_height))
    {
        foot_offset_z_ = 0.025;
        // 这里假设机器人本体坐标系下足端初始偏置，需根据实际机械参数调整
        nom_foot_pos_ = {
            Vector3d(0.17, 0.14, 0.0),   // FL
            Vector3d(0.17, -0.14, 0.0),  // FR
            Vector3d(-0.214, 0.14, 0.0), // HL
            Vector3d(-0.214, -0.14, 0.0) // HR
        };

        latest_stance_position_ = nom_foot_pos_;
        foot_positions_.resize(num_steps_, nom_foot_pos_);
        foot_velocities_.resize(num_steps_, FootVector<Vector3d>(num_feet_, Vector3d::Zero()));
    }

    void FootPlanner::update(const std::vector<std::vector<bool>> &horizon_contact_states,
                             const std::vector<std::vector<double>> &horizon_swing_phases,
                             const std::vector<Vector3d> &current_foot_positions,
                             double swing_period)
    {
        assert(horizon_contact_states.size() == num_steps_);
        assert(horizon_swing_phases.size() == num_steps_);

        const std::vector<bool> &current_contact = horizon_contact_states.front();
        for (size_t leg = 0; leg < num_feet_; ++leg)
        {
            if (current_contact[leg])
            {
                latest_stance_position_[leg] = current_foot_positions[leg];
                latest_stance_position_[leg].z() = foot_offset_z_;
            }
        }

        for (size_t step = 0; step < num_steps_; ++step)
        {
            for (size_t leg = 0; leg < num_feet_; ++leg)
            {
                Vector3d pos = latest_stance_position_[leg];
                const bool in_contact = horizon_contact_states[step][leg];
                if (!in_contact)
                {
                    double swing_phase = horizon_swing_phases[step][leg];
                    pos.z() = foot_offset_z_ + computeSwingHeight(swing_phase, swing_period);
                    foot_velocities_[step][leg] = Vector3d(0.0, 0.0, computeSwingHeightVelocity(swing_phase, swing_period));
                }
                else
                {
                    pos.z() = foot_offset_z_;
                    foot_velocities_[step][leg].setZero();
                }
                foot_positions_[step][leg] = pos;
            }
        }
    }

    double FootPlanner::computeSwingHeight(double swing_phase, double swing_period) const
    {
        if (swing_period <= 0.0)
        {
            return 0.0;
        }

        double phase = std::clamp(swing_phase, 0.0, 1.0);
        double t = phase * swing_period;
        double mid_time = 0.5 * swing_period;

        CubicSpline spline_up({0.0, 0.0, swing_vel_liftoff_}, {mid_time, swing_height_, 0.0});
        CubicSpline spline_down({mid_time, swing_height_, 0.0}, {swing_period, 0.0, swing_vel_touchdown_});

        if (t <= mid_time)
        {
            return spline_up.position(t);
        }

        return spline_down.position(t);
    }

    double FootPlanner::computeSwingHeightVelocity(double swing_phase, double swing_period) const
    {
        if (swing_period <= 0.0)
        {
            return 0.0;
        }

        double phase = std::clamp(swing_phase, 0.0, 1.0);
        double t = phase * swing_period;
        double mid_time = 0.5 * swing_period;

        CubicSpline spline_up({0.0, 0.0, swing_vel_liftoff_}, {mid_time, swing_height_, 0.0});
        CubicSpline spline_down({mid_time, swing_height_, 0.0}, {swing_period, 0.0, swing_vel_touchdown_});

        if (t <= mid_time)
        {
            return spline_up.velocity(t);
        }

        return spline_down.velocity(t);
    }
} // namespace aligator_mpc
