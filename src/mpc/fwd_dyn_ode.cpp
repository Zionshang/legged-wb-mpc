#include "mpc/fwd_dyn_ode.hpp"
#include "utils/kinematics_hessian.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/aba-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

namespace aligator_mpc
{
    FwdDynamicsODE::FwdDynamicsODE(const MultibodyPhaseSpace &space,
                                   const MatrixXd &actuation,
                                   const std::vector<bool> &contact_states,
                                   const std::vector<pinocchio::FrameIndex> &contact_ids)
        : Base(space, 3*contact_ids.size() + actuation.cols()),
          model_(space.getModel()),
          contact_states_(contact_states),
          contact_ids_(contact_ids),
          actuation_(actuation) {}

    void FwdDynamicsODE::forward(const ConstVectorRef &x, const ConstVectorRef &u,
                                 BaseData &data) const
    {
        Data &d = static_cast<Data &>(data);

        const int nq = model_.nq;
        const int nv = model_.nv;
        const auto &q = x.head(nq);
        const auto &v = x.segment(nq, nv);
        const auto &f = u.head(3 * contact_ids_.size());
        d.tau_.noalias() = actuation_ * u.tail(nv - 6);

        pinocchio::computeJointJacobians(model_, d.pin_data_, q);
        pinocchio::updateFramePlacements(model_, d.pin_data_);

        // tau_eff = S * tau_j + sum(J_i(q)^T * f_i), with f_i in LOCAL_WORLD_ALIGNED.
        for (size_t i = 0; i < contact_ids_.size(); i++)
        {
            if (contact_states_[i])
            {
                pinocchio::getFrameJacobian(model_, d.pin_data_, contact_ids_[i],
                                            pinocchio::LOCAL_WORLD_ALIGNED, d.J_contact_[i]);
                d.tau_.noalias() += d.J_contact_[i].topRows(3).transpose() * f.segment<3>(3 * i);
            }
        }

        d.xdot_.head(nv) = v;
        d.xdot_.tail(nv) = pinocchio::aba(model_, d.pin_data_, q, v, d.tau_);
    }

    void FwdDynamicsODE::dForward(const ConstVectorRef &x, const ConstVectorRef &u,
                                  BaseData &data) const
    {
        Data &d = static_cast<Data &>(data);
        const int nq = model_.nq;
        const int nv = model_.nv;
        const auto &f = u.head(3 * contact_ids_.size());
        const auto &q = x.head(nq);
        const auto &v = x.segment(nq, nv);

        d.Jx_.topRightCorner(nv, nv).setIdentity();

        auto dddq_dx = d.Jx_.bottomRows(nv);
        pinocchio::computeABADerivatives(model_, d.pin_data_, q, v, d.tau_,
                                         pinocchio::make_ref(dddq_dx.leftCols(nv)),
                                         pinocchio::make_ref(dddq_dx.rightCols(nv)),
                                         pinocchio::make_ref(d.pin_data_.Minv));

        // d(vdot)/d(tau_j) = Minv * B
        d.Ju_.bottomRightCorner(nv, actuation_.cols()).noalias() = d.pin_data_.Minv * actuation_;

        // Contact contributions:
        pinocchio::computeJointKinematicHessians(model_, d.pin_data_);
        for (size_t i = 0; i < contact_ids_.size(); i++)
        {
            if (contact_states_[i])
            {
                // d(vdot)/d(f_i) = Minv * J_i^T (f_i in LOCAL_WORLD_ALIGNED)
                d.Ju_.bottomRows(nv).middleCols(3 * i, 3).noalias() =
                    d.pin_data_.Minv * d.J_contact_[i].topRows(3).transpose();

                const auto joint_id = model_.frames[contact_ids_[i]].parentJoint;
                pinocchio::getJointKinematicHessian(model_, d.pin_data_, joint_id,
                                                    pinocchio::LOCAL, d.H_joint_[i]);

                computeFrameKinematicsHessian(
                    model_,
                    model_.frames[contact_ids_[i]].placement,
                    d.pin_data_.oMf[contact_ids_[i]].rotation(),
                    d.H_joint_[i],
                    d.J_contact_[i],
                    d.H_contact_[i]);
                
                // d(vdot)/dq includes chain-rule term Minv * (dJ^T/dq * f)
                const Eigen::DenseIndex outer_offset = 6 * nv;
                for (Eigen::DenseIndex k = 0; k < nv; ++k)
                {
                    Eigen::Map<const pinocchio::Data::Matrix6x> H_contact_k(d.H_contact_[i].data() + k * outer_offset, 6, nv);
                    d.Jx_.bottomRows(nv).col(k).noalias() +=
                        d.pin_data_.Minv * H_contact_k.topRows<3>().transpose() * f.segment<3>(3 * i);
                }
            }
        }
    }

    auto FwdDynamicsODE::createData() const -> std::shared_ptr<BaseData>
    {
        return std::make_shared<Data>(*this);
    }

    FwdDynamicsODE::Data::Data(const FwdDynamicsODE &func)
        : BaseData(func.ndx(), func.nu()),
          pin_data_(func.model_),
          tau_(func.model_.nv)
    {
        const int nv = func.model_.nv;
        const int nc = static_cast<int>(func.contact_ids_.size());
        tau_.setZero();
        J_contact_.assign(nc, MatrixXd::Zero(6, nv));
        H_joint_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
        H_contact_.assign(nc, pinocchio::Data::Tensor3x(6, nv, nv));
        for (int i = 0; i < nc; ++i)
        {
            H_joint_[i].setZero();
            H_contact_[i].setZero();
        }
    }
} // namespace aligator_mpc
