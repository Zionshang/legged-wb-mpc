#include "mpc/constrained_fwd_wbd_ocp.hpp"
#include <iostream>
#include <aligator/modelling/constraints.hpp>
#include <aligator/modelling/dynamics/integrator-semi-euler.hpp>
#include <aligator/modelling/multibody/frame-collision.hpp>
#include <aligator/modelling/multibody/frame-translation.hpp>
#include <aligator/modelling/spaces/multibody.hpp>
#include <aligator/modelling/dynamics/multibody-constraint-fwd.hpp>
#include <aligator/modelling/multibody/contact-force.hpp>
#include <aligator/modelling/multibody/multibody-friction-cone.hpp>
#include <limits>

namespace aligator_mpc
{
  using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;
  using FrameTranslationResidual = aligator::FrameTranslationResidualTpl<double>;
  using IntegratorSemiImplEuler = aligator::dynamics::IntegratorSemiImplEulerTpl<double>;
  using BoxConstraint = aligator::BoxConstraintTpl<double>;
  using NegativeOrthant = aligator::NegativeOrthantTpl<double>;
  using MultibodyConstraintFwdDynamics = aligator::dynamics::MultibodyConstraintFwdDynamicsTpl<double>;
  using ContactForceResidual = aligator::ContactForceResidualTpl<double>;
  using MultibodyFrictionConeResidual = aligator::MultibodyFrictionConeResidualTpl<double>;
  using FrameCollisionResidual = aligator::FrameCollisionResidualTpl<double>;

  ConstrainedFwdWbdOCP::ConstrainedFwdWbdOCP(const OcpSetting &setting, const RobotModelHandler &model_handler)
      : OCPBase(setting, model_handler)
  {

    prox_setting_ = pinocchio::ProximalSettings(1e-9, 1e-10, 10);

    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      auto frame_id = model_handler_.foot_id(i);
      auto joint_id = model_handler_.model().frames[frame_id].parentJoint;
      pinocchio::SE3 pl1 = model_handler_.model().frames[frame_id].placement;
      pinocchio::SE3 pl2 = pinocchio::SE3::Identity();
      {
        pinocchio::RigidConstraintModel constraint_model = pinocchio::RigidConstraintModel(
            pinocchio::ContactType::CONTACT_3D, model_handler_.model(), joint_id, pl1, 0, pl2,
            pinocchio::LOCAL_WORLD_ALIGNED);
        constraint_model.baumgarte_corrector_parameters().Kp = setting_.contact_baumgarte_kp[0];
        constraint_model.baumgarte_corrector_parameters().Kd = setting_.contact_baumgarte_kd[0];
        constraint_model.name = model_handler_.foot_name(i);
        constraint_models_.push_back(constraint_model);
      }
    }

    VectorXd w_x_diag(nv_ + nv_);
    VectorXd w_u_diag(nu());
    w_x_diag << setting_.w_basepos, setting_.w_legpos, setting_.w_legpos, setting_.w_legpos, setting_.w_legpos,
        setting_.w_basevel, setting_.w_legvel, setting_.w_legvel, setting_.w_legvel, setting_.w_legvel;
    w_u_diag << setting_.w_legtau, setting_.w_legtau, setting_.w_legtau, setting_.w_legtau;
    w_x_ = w_x_diag.asDiagonal();
    w_u_ = w_u_diag.asDiagonal();

    createStageModelForAllContactStates();
  }

  const int ConstrainedFwdWbdOCP::nu() const
  {
    return model_handler_.model().nv - 6;
  }

  StageModel ConstrainedFwdWbdOCP::createStage(const std::vector<bool> &contact_state)
  {
    size_t num_contacts = std::count(contact_state.begin(), contact_state.end(), true);
    const Model &model = model_handler_.model();
    MultibodyPhaseSpace space(model);
    const MatrixXd &actuation_matrix = model_handler_.actuation_matrix();

    /////////////////////////// ode ///////////////////////////
    pinocchio::RigidConstraintModelVector cms;
    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      if (contact_state[i])
      {
        cms.push_back(constraint_models_[i]);
      }
    }
    MultibodyConstraintFwdDynamics dyn(space, actuation_matrix, cms, prox_setting_);
    IntegratorSemiImplEuler dis_dyn = IntegratorSemiImplEuler(dyn, setting_.timestep);

    /////////////////////////// cost ///////////////////////////
    CostStack rcost(space, nu());

    VectorXd x_ref = model_handler_.default_state();
    VectorXd u_ref = computeReferenceControl(contact_state);
    rcost.addCost("state_cost", QuadraticStateCost(space, nu(), x_ref, w_x_));
    rcost.addCost("control_cost", QuadraticControlCost(space, u_ref, w_u_));
    for (size_t i = 0; i < model_handler_.num_feet(); i++)
    {
      const std::string &name = model_handler_.foot_name(i);
      if (!contact_state[i])
      {
        FrameTranslationResidual frame_trans_residual(space.ndx(), nu(), model, model_handler_.default_foot_pos(i),
                                                      model_handler_.foot_id(i));
        Eigen::MatrixXd w_foot = setting_.w_foot.asDiagonal();
        rcost.addCost(name + "_pose_cost",
                      QuadraticResidualCost(space, frame_trans_residual, w_foot));
      }
      else
      {
        Vector3d contact_force_ref = -model_handler_.mass() * setting_.gravity / num_contacts;

        ContactForceResidual frame_force(space.ndx(), model, actuation_matrix, cms, prox_setting_, contact_force_ref, name);
        MatrixXd w_force = setting_.w_force.asDiagonal();
        rcost.addCost(name + "_force_cost", QuadraticResidualCost(space, frame_force, w_force));
      }
    }

    StageModel stm(rcost, dis_dyn);

    ////////////////////////// constraints //////////////////////////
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
      ControlErrorResidual cer(space.ndx(), nu());
      std::vector<int> tau_id(na);
      for (int i = 0; i < na; ++i)
      {
        tau_id[i] = i;
      }
      FunctionSliceXpr tau_slice(cer, tau_id);
      const VectorXd tau_lim = model_handler_.model().effortLimit.tail(na);
      stm.addConstraint(tau_slice, BoxConstraint(-tau_lim, tau_lim));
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
        // 摩擦力约束
        MultibodyFrictionConeResidual friction_residual(
            space.ndx(), model, actuation_matrix, cms, prox_setting_, model_handler_.foot_name(i), setting_.mu);
        stm.addConstraint(friction_residual, NegativeOrthant());
      }
    }

    return stm;
  }

  VectorXd ConstrainedFwdWbdOCP::computeReferenceControl(const std::vector<bool> &contact_state)
  {
    VectorXd u_ref = VectorXd::Zero(nu());
    return u_ref;
  }

} // namespace aligator_mpc
