#include <Eigen/Dense>
#include <vector>
#include "types.hpp"
#include "utils/cubic_spline.hpp"
#include <cassert>

namespace aligator_mpc
{
    class FootPlanner
    {
    public:
        FootPlanner(int num_steps, double max_swing_height);

        void update(const std::vector<std::vector<bool>> &horizon_contact_states,
                    const std::vector<std::vector<double>> &horizon_swing_phases,
                    const std::vector<Vector3d> &current_foot_positions,
                    double swing_period);

        const std::vector<FootVector<Vector3d>> &getFootPosInHorizon() const
        {
            return foot_positions_;
        }

        const std::vector<FootVector<Vector3d>> &getFootVelInHorizon() const
        {
            return foot_velocities_;
        }

    private:
        double computeSwingHeight(double swing_phase, double swing_period) const;
        double computeSwingHeightVelocity(double swing_phase, double swing_period) const;

        double foot_offset_z_;
        int num_feet_ = 4;
        int num_steps_;

        std::vector<FootVector<Vector3d>> foot_positions_; // 整个时域内的期望足端位置
        std::vector<FootVector<Vector3d>> foot_velocities_; // 整个时域内的期望足端速度

        // When the robot moves at high speed or with a high step frequency, the swing phase time becomes very short。
        // If the standard swing height is still used, it may lead to instability in control.
        double swing_height_;
        double swing_vel_liftoff_ = 0.1;
        double swing_vel_touchdown_ = -0.2;

        FootVector<Vector3d> latest_stance_position_;
        FootVector<Vector3d> nom_foot_pos_;
    };
} // namespace aligator_mpc
