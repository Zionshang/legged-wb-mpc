#pragma once

#include "pd_control/pd_control_base.hpp"
namespace aligator_mpc
{
    class InvDynamicsPDControl : public PDControlBase
    {
    public:
        InvDynamicsPDControl(const pinocchio::Model &model, double timestep,
                             const std::vector<pinocchio::FrameIndex> &contact_ids)
            : PDControlBase(model, timestep), contact_ids_(contact_ids)
        {
            x_interp_.setZero(model_.nq + model_.nv);
            u_interp_.setZero(model_.nv + 3 * contact_ids_.size() + na_);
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

            const auto &q_ref = x_interp_.head(model_.nq);
            const auto &v_ref = x_interp_.tail(model_.nv);
            const auto &tau_j_ref = u_interp_.tail(na_);

            q_cmd = q_ref.tail(na_);
            dq_cmd = v_ref.tail(na_);
            tau_cmd = tau_j_ref;
        }

    private:
        std::vector<pinocchio::FrameIndex> contact_ids_;
    };
} // namespace aligator_mpc
