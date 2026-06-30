#pragma once

#include "pd_control/pd_control_base.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>

namespace aligator_mpc
{
    class CondensedInvDynamicsPDControl : public PDControlBase
    {
    public:
        CondensedInvDynamicsPDControl(const pinocchio::Model &model, double timestep,
                                      const std::vector<pinocchio::FrameIndex> &contact_ids)
            : PDControlBase(model, timestep), contact_ids_(contact_ids)
        {
            nforce_ = 3 * static_cast<int>(contact_ids_.size());
            tau_rnea_.setZero(model_.nv);
            x_interp_.setZero(model_.nq + model_.nv);
            u_interp_.setZero(nforce_ + model_.nv);
            J_contact_.assign(contact_ids_.size(), Eigen::MatrixXd::Zero(6, model_.nv));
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
            const auto &f_ref = u_interp_.head(nforce_);
            const auto &a_ref = u_interp_.segment(nforce_, model_.nv);

            pinocchio::forwardKinematics(model_, data_, q_ref);
            pinocchio::updateFramePlacements(model_, data_);

            tau_rnea_ = pinocchio::rnea(model_, data_, q_ref, v_ref, a_ref);
            for (size_t i = 0; i < contact_ids_.size(); ++i)
            {
                pinocchio::computeFrameJacobian(model_, data_, q_ref, contact_ids_[i],
                                                pinocchio::LOCAL_WORLD_ALIGNED, J_contact_[i]);
                tau_rnea_.noalias() -= J_contact_[i].topRows<3>().transpose() * f_ref.segment<3>(3 * static_cast<int>(i));
            }

            q_cmd = q_ref.tail(na_);
            dq_cmd = v_ref.tail(na_);
            tau_cmd = tau_rnea_.tail(na_);
        }

    private:
        int nforce_ = 0;
        Eigen::VectorXd tau_rnea_;
        std::vector<pinocchio::FrameIndex> contact_ids_;
        std::vector<Eigen::MatrixXd> J_contact_;
    };
} // namespace aligator_mpc

