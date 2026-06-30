#include "mpc/condensed_inv_torque_function.hpp"
#include "utils/kinematics_hessian.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>

CondensedInvTorqueFunction::CondensedInvTorqueFunction(
    const Manifold &space,
    const std::vector<bool> &contact_states,
    const std::vector<pinocchio::FrameIndex> &contact_ids)
    : Base(space.ndx(), static_cast<int>(contact_ids.size()) * 3 + space.getModel().nv, space.getModel().nv - 6),
      model_(space.getModel()),
      contact_states_(contact_states),
      contact_ids_(contact_ids) {}

void CondensedInvTorqueFunction::evaluate(const ConstVectorRef &x, const ConstVectorRef &u,
                                          BaseData &data) const
{
    Data &d = static_cast<Data &>(data);

    const int nq = model_.nq;
    const int nv = model_.nv;
    const int na = nv - 6;
    const int nforce = 3 * static_cast<int>(contact_ids_.size());
    const auto &q = x.head(nq);
    const auto &v = x.segment(nq, nv);
    const auto &f = u.head(nforce);
    const auto &a = u.segment(nforce, nv);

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

    data.value_ = d.tau_rnea_.tail(na);
}

void CondensedInvTorqueFunction::computeJacobians(const ConstVectorRef &x, const ConstVectorRef &u,
                                                  BaseData &data) const
{
    Data &d = static_cast<Data &>(data);
    const int nq = model_.nq;
    const int nv = model_.nv;
    const int na = nv - 6;
    const int nforce = 3 * static_cast<int>(contact_ids_.size());
    const auto &q = x.head(nq);
    const auto &v = x.segment(nq, nv);
    const auto &f = u.head(nforce);
    const auto &a = u.segment(nforce, nv);

    d.Jx_.setZero();
    d.Ju_.setZero();

    pinocchio::computeRNEADerivatives(model_, d.pin_data_, q, v, a,
                                      d.dtau_dq_, d.dtau_dv_, d.dtau_da_);
    d.dtau_da_.triangularView<Eigen::StrictlyLower>() =
        d.dtau_da_.transpose().triangularView<Eigen::StrictlyLower>();

    d.Jx_.leftCols(nv) = d.dtau_dq_.bottomRows(na);
    d.Jx_.rightCols(nv) = d.dtau_dv_.bottomRows(na);
    d.Ju_.middleCols(nforce, nv) = d.dtau_da_.bottomRows(na);

    pinocchio::computeJointKinematicHessians(model_, d.pin_data_);
    for (size_t i = 0; i < contact_ids_.size(); i++)
    {
        if (contact_states_[i])
        {
            const auto &joint_id = model_.frames[contact_ids_[i]].parentJoint;

            pinocchio::getJointKinematicHessian(model_, d.pin_data_, joint_id,
                                                pinocchio::LOCAL, d.H_joint_[i]);

            aligator_mpc::computeFrameKinematicsHessian(
                model_, model_.frames[contact_ids_[i]].placement,
                d.pin_data_.oMf[contact_ids_[i]].rotation(), d.H_joint_[i], d.J_contact_[i], d.H_contact_[i]);

            const Eigen::DenseIndex outer_offset = 6 * model_.nv;
            for (Eigen::DenseIndex k = 0; k < nv; ++k)
            {
                Eigen::Map<const pinocchio::Data::Matrix6x> H_contact_k(d.H_contact_[i].data() + k * outer_offset, 6, nv);
                d.Jx_.col(k).noalias() -= H_contact_k.topRows<3>().transpose().bottomRows(na) * f.segment<3>(3 * i);
            }

            d.Ju_.middleCols(3 * static_cast<int>(i), 3) = -d.J_contact_[i].topRows<3>().transpose().bottomRows(na);
        }
    }
}

auto CondensedInvTorqueFunction::createData() const -> std::shared_ptr<BaseData>
{
    return std::make_shared<Data>(*this);
}

CondensedInvTorqueFunction::Data::Data(const CondensedInvTorqueFunction &func)
    : BaseData(func),
      pin_data_(func.model_),
      tau_rnea_(func.model_.nv),
      dtau_dq_(func.model_.nv, func.model_.nv),
      dtau_dv_(func.model_.nv, func.model_.nv),
      dtau_da_(func.model_.nv, func.model_.nv)
{
    const int nv = func.model_.nv;
    const int nc = static_cast<int>(func.contact_ids_.size());

    tau_rnea_.setZero();
    dtau_dq_.setZero();
    dtau_dv_.setZero();
    dtau_da_.setZero();

    J_contact_.assign(nc, MatrixXd::Zero(6, nv));
    H_joint_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
    H_contact_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
    for (int i = 0; i < nc; i++)
    {
        H_joint_[i].setZero();
        H_contact_[i].setZero();
    }
}
