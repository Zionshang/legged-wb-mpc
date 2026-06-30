#pragma once

#include "mpc/ocp_base.hpp"

namespace aligator_mpc
{
  // Inverse whole-body dynamics optimal control problem
  class InvWbdOCP : public OCPBase
  {
  public:
    InvWbdOCP(const OcpSetting &setting, const RobotModelHandler &model_handler);

    const int nu() const override;
    StageModel createStage(const std::vector<bool> &contact_state) override;
    VectorXd computeReferenceControl(const std::vector<bool> &contact_state) override;
  };

} // namespace aligator_mpc
