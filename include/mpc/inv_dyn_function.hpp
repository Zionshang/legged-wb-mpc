#pragma once

#include <aligator/core/function-abstract.hpp>
#include <aligator/modelling/spaces/multibody.hpp>

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

// x[q,v], u[f_contact, a, tau_j]
struct InvDynamicsFunction : aligator::StageFunctionTpl<double>
{
    using Base = aligator::StageFunctionTpl<double>;
    using BaseData = aligator::StageFunctionDataTpl<double>;
    using Manifold = aligator::MultibodyPhaseSpace<double>;
    using Model = pinocchio::Model;
    using MatrixXd = Eigen::MatrixXd;
    using VectorXd = Eigen::VectorXd;

    InvDynamicsFunction(const Manifold &space,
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
        Data(const InvDynamicsFunction &func);

        pinocchio::Data pin_data_;
        VectorXd tau_rnea_;
        std::vector<MatrixXd> J_contact_;

        // 关节的运动学海森矩阵，表达在LOCAL系下
        std::vector<pinocchio::Data::Tensor3x> H_joint_;
        // 接触点的运动学海森矩阵，表达在LOCAL_WORLD_ALIGNED系下
        std::vector<pinocchio::Data::Tensor3x> H_contact_;

        MatrixXd dtau_dq_;
        MatrixXd dtau_dv_;
        MatrixXd dtau_da_;
    };
};
