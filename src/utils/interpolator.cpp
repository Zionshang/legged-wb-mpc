#include "utils/interpolator.hpp"

namespace aligator_mpc
{

  LinearInterpolator::LinearInterpolator(const pinocchio::Model &model)
  {
    model_ = model;
  }

  void LinearInterpolator::interpolateConfiguration(const double delay, const double timestep,
                                              const std::vector<VectorXd> &qs, VectorXd &q_interp)
  {
    assert(("Configuration is not of the right size", qs[0].size() == model_.nq));

    // Compute the time knot corresponding to the current delay
    size_t step_nb = static_cast<size_t>(delay / timestep);
    double step_progress = (delay - (double)step_nb * timestep) / timestep;

    // Interpolate configuration trajectory
    if (step_nb >= qs.size() - 1)
      q_interp = qs.back();
    else
    {
      q_interp = pinocchio::interpolate(model_, qs[step_nb], qs[step_nb + 1], step_progress);
    }
  }

  void LinearInterpolator::interpolateState(const double delay, const double timestep,
                                      const std::vector<VectorXd> &xs, VectorXd &x_interp)
  {
    assert(("State is not of the right size", xs[0].size() == model_.nq + model_.nv));

    // Compute the time knot corresponding to the current delay
    size_t step_nb = static_cast<size_t>(delay / timestep);
    double step_progress = (delay - (double)step_nb * timestep) / timestep;

    // Interpolate state trajectory
    if (step_nb >= xs.size() - 1)
      x_interp = xs.back();
    else
    {
      x_interp.head(model_.nq) =
          pinocchio::interpolate(model_, xs[step_nb].head(model_.nq), xs[step_nb + 1].head(model_.nq), step_progress);
      x_interp.tail(model_.nv) =
          xs[step_nb + 1].tail(model_.nv) * step_progress + xs[step_nb].tail(model_.nv) * (1. - step_progress);
    }
  }

  void LinearInterpolator::interpolateLinear(const double delay, const double timestep,
                                       const std::vector<VectorXd> &vs, VectorXd &v_interp)
  {
    // Compute the time knot corresponding to the current delay
    size_t step_nb = static_cast<size_t>(delay / timestep);
    double step_progress = (delay - (double)step_nb * timestep) / timestep;

    // Interpolate configuration trajectory
    if (step_nb >= vs.size() - 1)
      v_interp = vs.back();
    else
    {
      v_interp = vs[step_nb + 1] * step_progress + vs[step_nb] * (1. - step_progress);
    }
  }

  VectorXd LinearInterpolator::interpolateConfiguration(const double delay, const double timestep,
                                                        const std::vector<VectorXd> &q)
  {
    VectorXd q_interp(model_.nq);
    interpolateConfiguration(delay, timestep, q, q_interp);
    return q_interp;
  }

  VectorXd LinearInterpolator::interpolateState(const double delay, const double timestep,
                                                const std::vector<VectorXd> &x)
  {
    VectorXd x_interp(model_.nq + model_.nv);
    interpolateState(delay, timestep, x, x_interp);
    return x_interp;
  }

  VectorXd LinearInterpolator::interpolateLinear(const double delay, const double timestep,
                                                 const std::vector<VectorXd> &v)
  {
    VectorXd v_interp = v[0];
    interpolateLinear(delay, timestep, v, v_interp);
    return v_interp;
  }

} // namespace aligator_mpc
