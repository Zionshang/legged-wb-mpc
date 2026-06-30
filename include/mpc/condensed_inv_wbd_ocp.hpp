#pragma once

#include "mpc/ocp_base.hpp"

namespace aligator_mpc
{
  // Condensed inverse whole-body dynamics OCP (tau_j eliminated)
  class CondensedInvWbdOCP : public OCPBase
  {
  public:
    CondensedInvWbdOCP(const OcpSetting &setting, const RobotModelHandler &model_handler);

    const int nu() const override;
    StageModel createStage(const std::vector<bool> &contact_state) override;
    VectorXd computeReferenceControl(const std::vector<bool> &contact_state) override;
  };

} // namespace aligator_mpc

