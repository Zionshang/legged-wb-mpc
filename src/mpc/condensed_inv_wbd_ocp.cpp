#include "mpc/condensed_inv_wbd_ocp.hpp"
#include "mpc/condensed_inv_dyn_function.hpp"
#include "mpc/condensed_inv_torque_function.hpp"
#include "mpc/condensed_inv_wbd_ode.hpp"

#include <aligator/modelling/centroidal/centroidal-friction-cone.hpp>
#include <aligator/modelling/constraints.hpp>
#include <aligator/modelling/dynamics/integrator-semi-euler.hpp>
#include <aligator/modelling/multibody/frame-collision.hpp>
#include <aligator/modelling/multibody/frame-translation.hpp>
#include <aligator/modelling/multibody/frame-velocity.hpp>
#include <limits>

namespace aligator_mpc
{
  using BoxConstraint = aligator::BoxConstraintTpl<double>;
  using CentroidalFrictionConeResidual = aligator::CentroidalFrictionConeResidualTpl<double>;
  using EqualityConstraint = aligator::EqualityConstraintTpl<double>;
  using FrameTranslationResidual = aligator::FrameTranslationResidualTpl<double>;
  using FrameVelocityResidual = aligator::FrameVelocityResidualTpl<double>;
  using IntegratorSemiImplEuler = aligator::dynamics::IntegratorSemiImplEulerTpl<double>;
  using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;
  using NegativeOrthant = aligator::NegativeOrthantTpl<double>;
  using FrameCollisionResidual = aligator::FrameCollisionResidualTpl<double>;

  CondensedInvWbdOCP::CondensedInvWbdOCP(const OcpSetting &setting, const RobotModelHandler &model_handler)
      : OCPBase(setting, model_handler)
  {
    VectorXd w_x_diag(nv_ + nv_);
    VectorXd w_u_diag(nu());
    w_x_diag << setting_.w_basepos, setting_.w_legpos, setting_.w_legpos, setting_.w_legpos, setting_.w_legpos,
        setting_.w_basevel, setting_.w_legvel, setting_.w_legvel, setting_.w_legvel, setting_.w_legvel;
    w_u_diag << setting_.w_force, setting_.w_force, setting_.w_force, setting_.w_force,
        setting_.w_baseacc, setting_.w_baseacc,
        setting_.w_legacc, setting_.w_legacc, setting_.w_legacc, setting_.w_legacc;
    w_x_ = w_x_diag.asDiagonal();
    w_u_ = w_u_diag.asDiagonal();

    createStageModelForAllContactStates();
  }

  const int CondensedInvWbdOCP::nu() const
  {
    const int nv = model_handler_.model().nv;
    return 3 * model_handler_.num_feet() + nv;
  }

  StageModel CondensedInvWbdOCP::createStage(const std::vector<bool> &contact_state)
  {
    const Model &model = model_handler_.model();
    MultibodyPhaseSpace space(model);
    const int nforce = 3 * static_cast<int>(model_handler_.num_feet());

    CondensedInvWbdODE ode(space, nforce);
    IntegratorSemiImplEuler dis_ode(ode, setting_.timestep);

    CostStack rcost(space, nu());
    VectorXd x_ref = model_handler_.default_state();
    VectorXd u_ref = computeReferenceControl(contact_state);
    rcost.addCost("state_cost", QuadraticStateCost(space, nu(), x_ref, w_x_));
    rcost.addCost("control_cost", QuadraticControlCost(space, u_ref, w_u_));

    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      if (!contact_state[i])
      {
        FrameTranslationResidual frame_trans_residual(space.ndx(), nu(), model, model_handler_.default_foot_pos(i),
                                                      model_handler_.foot_id(i));
        const Eigen::MatrixXd w_foot = setting_.w_foot.asDiagonal();
        rcost.addCost(model_handler_.foot_name(i) + "_pose_cost",
                      QuadraticResidualCost(space, frame_trans_residual, w_foot));
      }
    }

    StageModel stm(rcost, dis_ode);

    CondensedInvDynamicsFunction inv_dyn_func(space, contact_state, model_handler_.foot_ids());
    stm.addConstraint(inv_dyn_func, EqualityConstraint());

    if (setting_.kinematics_limits)
    {
      StateErrorResidual ser(space, nu(), space.neutral());
      std::vector<int> joint_id;
      for (int i = 6; i < nv_; i++)
      {
        joint_id.push_back(i);
      }
      FunctionSliceXpr ser_slice(ser, joint_id);
      stm.addConstraint(ser_slice, BoxConstraint(model_handler_.model().lowerPositionLimit.tail(12),
                                                 model_handler_.model().upperPositionLimit.tail(12)));
    }
    if (setting_.torque_limits)
    {
      const int na = nv_ - 6;
      CondensedInvTorqueFunction inv_tau_func(space, contact_state, model_handler_.foot_ids());
      const VectorXd tau_lim = model_handler_.model().effortLimit.tail(na);
      stm.addConstraint(inv_tau_func, BoxConstraint(-tau_lim, tau_lim));
    }
    if (setting_.collision_avoidance)
    {
      const auto &geom_model = model_handler_.collision_geometry_model();
      for (const auto &pair : setting_.collision_pairs)
      {
        const int pair_id = model_handler_.collision_pair_id(pair.first, pair.second);
        if (pair_id < 0)
        {
          continue;
        }
        FrameCollisionResidual collision_res(space.ndx(), nu(), model_handler_.model(), geom_model,
                                             static_cast<pinocchio::PairIndex>(pair_id));
        VectorXd lb(1), ub(1);
        lb[0] = setting_.collision_min_distance;
        ub[0] = std::numeric_limits<double>::infinity();
        stm.addConstraint(collision_res, BoxConstraint(lb, ub));
      }
    }

    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      if (contact_state[i])
      {
        CentroidalFrictionConeResidual friction_residual(space.ndx(), nu(), static_cast<int>(i), setting_.mu, 1e-4);
        stm.addConstraint(friction_residual, NegativeOrthant());

        FrameVelocityResidual fvr(space.ndx(), nu(), model_handler_.model(),
                                  pinocchio::Motion::Zero(), model_handler_.foot_id(i), pinocchio::LOCAL);
        std::vector<int> vel_id = {0, 1, 2};
        FunctionSliceXpr fvr_slice(fvr, vel_id);
        stm.addConstraint(fvr_slice, EqualityConstraint());
      }
    }

    return stm;
  }

  VectorXd CondensedInvWbdOCP::computeReferenceControl(const std::vector<bool> &contact_state)
  {
    const int num_contacts = std::count(contact_state.begin(), contact_state.end(), true);
    if (num_contacts == 0)
    {
      return VectorXd::Zero(nu());
    }

    const Vector3d f_ref = -model_handler_.mass() * setting_.gravity / num_contacts;
    VectorXd u_ref = VectorXd::Zero(nu());
    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      if (contact_state[i])
      {
        u_ref.segment(setting_.force_size * static_cast<int>(i), setting_.force_size) = f_ref;
      }
    }
    return u_ref;
  }

} // namespace aligator_mpc
