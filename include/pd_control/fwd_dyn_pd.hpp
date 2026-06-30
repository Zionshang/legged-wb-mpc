#pragma once

#include "pd_control/pd_control_base.hpp"
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>

namespace aligator_mpc
{
    class FwdDynamicsPDControl : public PDControlBase
    {
    public:
        FwdDynamicsPDControl(const pinocchio::Model &model, double timestep,
                             const std::vector<pinocchio::FrameIndex> &contact_ids)
            : PDControlBase(model, timestep)
        {
            tau_rnea_.setZero(model_.nv);
            x_interp_.setZero(model_.nq + model_.nv);
            u_interp_.setZero(3 * contact_ids.size() + na_);
        }

        void update(const std::vector<Eigen::VectorXd> &x_sol,
                    const std::vector<Eigen::VectorXd> &u_sol,
                    const double &mpc_delay_time,
                    Eigen::VectorXd &q_cmd,
                    Eigen::VectorXd &dq_cmd,
                    Eigen::VectorXd &tau_cmd) override
        {
            interpolator_->interpolateState(mpc_delay_time, timestep_, x_sol, x_interp_);
            interpolator_->interpolateLinear(mpc_delay_time, timestep_, u_sol, u_interp_);
            q_cmd = x_interp_.segment(7, na_);
            dq_cmd = x_interp_.segment(model_.nq + 6, na_);
            tau_cmd = u_interp_.tail(na_);
        }

    private:
        Eigen::VectorXd tau_rnea_;
    };
} // namespace aligator_mpc