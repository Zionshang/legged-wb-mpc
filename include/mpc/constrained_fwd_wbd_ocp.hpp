#pragma once

#include "mpc/ocp_base.hpp"
#include <pinocchio/algorithm/constrained-dynamics.hpp>

namespace aligator_mpc
{
  // Constrained forward whole-body dynamics optimal control problem
  class ConstrainedFwdWbdOCP : public OCPBase
  {
  public:
    ConstrainedFwdWbdOCP(const OcpSetting &setting, const RobotModelHandler &model_handler);

    const int nu() const override;
    StageModel createStage(const std::vector<bool> &contact_state) override;
    VectorXd computeReferenceControl(const std::vector<bool> &contact_state) override;

  private:
    // Proximal settings in pinocchio constraint dynamics
    pinocchio::ProximalSettings prox_setting_;

    // Complete list of contact models to compute dynamics
    pinocchio::RigidConstraintModelVector constraint_models_;
  };

} // namespace aligator_mpc
