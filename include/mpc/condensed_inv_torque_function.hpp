#pragma once

#include <aligator/core/function-abstract.hpp>
#include <aligator/modelling/spaces/multibody.hpp>

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

// x[q,v], u[f_contact, a]
// residual = implicit leg torque tau_j, dim = nv - 6
struct CondensedInvTorqueFunction : aligator::StageFunctionTpl<double>
{
    using Base = aligator::StageFunctionTpl<double>;
    using BaseData = aligator::StageFunctionDataTpl<double>;
    using Manifold = aligator::MultibodyPhaseSpace<double>;
    using MatrixXd = Eigen::MatrixXd;
    using Model = pinocchio::Model;
    using VectorXd = Eigen::VectorXd;

    CondensedInvTorqueFunction(const Manifold &space,
                               const std::vector<bool> &contact_states,
                               const std::vector<pinocchio::FrameIndex> &contact_ids);

    void evaluate(const ConstVectorRef &x, const ConstVectorRef &u,
                  BaseData &data) const;

    void computeJacobians(const ConstVectorRef &x, const ConstVectorRef &u,
                          BaseData &data) const;

    std::shared_ptr<BaseData> createData() const;

    Model model_;
    std::vector<bool> contact_states_;
    std::vector<pinocchio::FrameIndex> contact_ids_;

    struct Data : BaseData
    {
        Data(const CondensedInvTorqueFunction &func);

        pinocchio::Data pin_data_;
        VectorXd tau_rnea_;
        std::vector<MatrixXd> J_contact_;

        std::vector<pinocchio::Data::Tensor3x> H_joint_;
        std::vector<pinocchio::Data::Tensor3x> H_contact_;

        MatrixXd dtau_dq_;
        MatrixXd dtau_dv_;
        MatrixXd dtau_da_;
    };
};
