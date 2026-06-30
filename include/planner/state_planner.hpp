#pragma once
#include "types.hpp"
#include <pinocchio/multibody/model.hpp>

namespace aligator_mpc
{
    /**
     * @class StatePlanner
     * @brief Velocity-only reference planner over horizon.
     */
    class StatePlanner
    {
    public:
        /**
         * @param [in] model The Pinocchio model of the system.
         * @param [in] horizon The planning horizon (number of steps).
         * @param [in] timestep The time step duration for each step in the horizon.
         * @param [in] default_state The default state vector to initialize the planner.
         */
        StatePlanner(const pinocchio::Model &model,
                     int horizon,
                     double timestep,
                     VectorXd default_state);

        /**
         * @brief Updates the planner with the current measured state and desired velocity commands.
         *        This planner does not propagate position; it only updates velocity references.
         * @param [in] x_measure The current measured state vector.
         * @param [in] vel_linear_cmd The desired linear velocity command (expressed in the LOCAL frame).
         * @param [in] vel_angular_cmd The desired angular velocity command (expressed in the LOCAL frame).
         */
        void update(const VectorXd &x_measure,
                    const Vector3d &vel_linear_cmd,
                    const Vector3d &vel_angular_cmd);

        // Get reference state over horizon
        const std::vector<VectorXd> &x_ref() const
        {
            return x_ref_;
        }

    private:
        pinocchio::Model model_;
        int horizon_;
        double dt_;

        int nq_;
        int nv_;

        std::vector<VectorXd> x_ref_;
        Vector3d vel_linear_ref_;  // expressed in LOCAL frame
        Vector3d vel_angular_ref_; // expressed in LOCAL frame
        VectorXd default_state_;
    };
} // namespace aligator_mpc
