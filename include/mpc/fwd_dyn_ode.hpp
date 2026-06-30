#pragma once

#include "types.hpp"
#include <aligator/modelling/spaces/multibody.hpp>
#include <aligator/modelling/dynamics/ode-abstract.hpp>

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace aligator_mpc
{

    // x[q, v], u[f_contact, tau_j]
    struct FwdDynamicsODE : aligator::dynamics::ODEAbstractTpl<double>
    {
        using Base = aligator::dynamics::ODEAbstractTpl<double>;
        using BaseData = aligator::dynamics::ContinuousDynamicsDataTpl<double>;
        using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;

        FwdDynamicsODE(const MultibodyPhaseSpace &space,
                       const MatrixXd &actuation,
                       const std::vector<bool> &contact_states,
                       const std::vector<pinocchio::FrameIndex> &contact_ids);

        void forward(const ConstVectorRef &x, const ConstVectorRef &u,
                     BaseData &data) const;

        void dForward(const ConstVectorRef &x, const ConstVectorRef &u,
                      BaseData &data) const;

        std::shared_ptr<BaseData> createData() const;

        pinocchio::Model model_;
        std::vector<bool> contact_states_;
        std::vector<pinocchio::FrameIndex> contact_ids_;
        MatrixXd actuation_;

        struct Data : BaseData
        {
            Data(const FwdDynamicsODE &func);

            pinocchio::Data pin_data_;
            VectorXd tau_; // effective generalized force, dim: nv
            std::vector<MatrixXd> J_contact_;
            std::vector<pinocchio::Data::Tensor3x> H_joint_;
            std::vector<pinocchio::Data::Tensor3x> H_contact_;
        };
    };

} // namespace aligator_mpc
