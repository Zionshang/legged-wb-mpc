#include "mpc/inv_dyn_function.hpp"
#include "utils/kinematics_hessian.hpp"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

InvDynamicsFunction::InvDynamicsFunction(
    const Manifold &space,
    const std::vector<bool> &contact_states,
    const std::vector<pinocchio::FrameIndex> &contact_ids)
    : Base(space.ndx(), contact_ids.size() * 3 + space.getModel().nv + (space.getModel().nv - 6), space.getModel().nv),
      model_(space.getModel()),
      contact_states_(contact_states),
      contact_ids_(contact_ids) {}

void InvDynamicsFunction::evaluate(const ConstVectorRef &x, const ConstVectorRef &u,
                                   BaseData &data) const
{
    Data &d = static_cast<Data &>(data);

    const int nq = model_.nq;
    const int nv = model_.nv;
    const int na = nv - 6;
    const int nforce = 3 * contact_ids_.size();
    const auto &q = x.head(nq);
    const auto &v = x.segment(nq, nv);
    const auto &f = u.head(nforce);
    const auto &a = u.segment(nforce, nv);
    const auto &tau_j = u.tail(na);

    d.tau_rnea_ = pinocchio::rnea(model_, d.pin_data_, q, v, a);
    pinocchio::computeJointJacobians(model_, d.pin_data_, q);
    pinocchio::updateFramePlacements(model_, d.pin_data_);

    for (size_t i = 0; i < contact_ids_.size(); i++)
    {
        if (contact_states_[i])
        {
            pinocchio::getFrameJacobian(model_, d.pin_data_, contact_ids_[i],
                                        pinocchio::LOCAL_WORLD_ALIGNED, d.J_contact_[i]);
            d.tau_rnea_.noalias() -= d.J_contact_[i].topRows<3>().transpose() * f.segment<3>(3 * i);
        }
    }
    data.value_ = d.tau_rnea_;
    data.value_.tail(na).noalias() -= tau_j;
}

void InvDynamicsFunction::computeJacobians(const ConstVectorRef &x, const ConstVectorRef &u,
                                           BaseData &data) const
{
    Data &d = static_cast<Data &>(data);
    const int nq = model_.nq;
    const int nv = model_.nv;
    const int na = nv - 6;
    const int nforce = 3 * contact_ids_.size();
    const auto &q = x.head(nq);
    const auto &v = x.segment(nq, nv);
    const auto &f = u.head(3 * contact_ids_.size());
    const auto &a = u.segment(nforce, nv);

    // 没有外力时的导数
    pinocchio::computeRNEADerivatives(model_, d.pin_data_, q, v, a,
                                      d.dtau_dq_, d.dtau_dv_, d.dtau_da_);

    d.dtau_da_.triangularView<Eigen::StrictlyLower>() = d.dtau_da_.transpose().triangularView<Eigen::StrictlyLower>();
    d.Jx_.leftCols(nv) = d.dtau_dq_;
    d.Jx_.rightCols(nv) = d.dtau_dv_;
    d.Ju_.middleCols(nforce, nv) = d.dtau_da_;
    d.Ju_.bottomRightCorner(na, na) = -MatrixXd::Identity(na, na);

    pinocchio::computeJointKinematicHessians(model_, d.pin_data_);
    for (size_t i = 0; i < contact_ids_.size(); i++)
    {
        if (contact_states_[i])
        {
            const auto &joint_id = model_.frames[contact_ids_[i]].parentJoint;

            // 计算关节海森矩阵
            pinocchio::getJointKinematicHessian(model_, d.pin_data_, joint_id,
                                                pinocchio::LOCAL, d.H_joint_[i]);

            // 将关节海森矩阵转换到接触点
            aligator_mpc::computeFrameKinematicsHessian(
                model_, model_.frames[contact_ids_[i]].placement,
                d.pin_data_.oMf[contact_ids_[i]].rotation(), d.H_joint_[i], d.J_contact_[i], d.H_contact_[i]);

            // 计算 (dJ/dq)^T * f，并添加到Jx上
            const Eigen::DenseIndex outer_offset = 6 * model_.nv;
            for (Eigen::DenseIndex k = 0; k < nv; ++k)
            {
                Eigen::Map<const pinocchio::Data::Matrix6x> H_contact_k(d.H_contact_[i].data() + k * outer_offset, 6, nv);
                d.Jx_.col(k).noalias() -= H_contact_k.topRows<3>().transpose() * f.segment<3>(3 * i);
            }

            // 计算 J^T * f, 添加到Ju上
            d.Ju_.middleCols(3 * i, 3) = -d.J_contact_[i].topRows<3>().transpose();
        }
    }
}

auto InvDynamicsFunction::createData() const -> std::shared_ptr<BaseData>
{
    return std::make_shared<Data>(*this);
}

InvDynamicsFunction::Data::Data(const InvDynamicsFunction &func)
    : BaseData(func),
      pin_data_(func.model_),
      tau_rnea_(func.model_.nv),
      dtau_dq_(func.model_.nv, func.model_.nv),
      dtau_dv_(func.model_.nv, func.model_.nv),
      dtau_da_(func.model_.nv, func.model_.nv)
{
    int nv = func.model_.nv;
    int nc = func.contact_ids_.size();

    tau_rnea_.setZero();
    dtau_dq_.setZero();
    dtau_dv_.setZero();
    dtau_da_.setZero();

    J_contact_.assign(nc, MatrixXd::Zero(6, nv));
    H_joint_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
    H_contact_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
    for (size_t i = 0; i < nc; i++)
    {
        H_joint_[i].setZero();
        H_contact_[i].setZero();
    }
}
