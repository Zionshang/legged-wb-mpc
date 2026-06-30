#pragma once
#include <pinocchio/algorithm/joint-configuration.hpp>
#include "types.hpp"

namespace aligator_mpc
{
  class LinearInterpolator
  {
  public:
    explicit LinearInterpolator(const pinocchio::Model &model);

    void interpolateConfiguration(const double delay, const double timestep,
                                  const std::vector<VectorXd> &qs, VectorXd &q_interp);

    void interpolateState(const double delay, const double timestep,
                          const std::vector<VectorXd> &xs, VectorXd &x_interp);

    void interpolateLinear(const double delay, const double timestep,
                           const std::vector<VectorXd> &vs, VectorXd &v_interp);

    VectorXd interpolateConfiguration(const double delay, const double timestep,
                                      const std::vector<VectorXd> &q);

    VectorXd interpolateState(const double delay, const double timestep,
                              const std::vector<VectorXd> &x);

    VectorXd interpolateLinear(const double delay, const double timestep,
                               const std::vector<VectorXd> &v);

  private:
    pinocchio::Model model_;
  };

}