// Finite-difference check of the Jacobians of the inverse-dynamics constraints written by the authors (ID, CID).
// Usage: check_jacobians <parm.yaml>. Prints the largest error of each Jacobian at random states, two feet in contact.
#include "mpc/condensed_inv_dyn_function.hpp"
#include "mpc/condensed_inv_torque_function.hpp"
#include "mpc/inv_dyn_function.hpp"
#include "robot_handler.hpp"
#include "utils/yaml_loader.hpp"

#include <algorithm>
#include <iostream>

using Eigen::MatrixXd;
using Eigen::VectorXd;

template <typename Function, typename Space>
void check(const std::string &name, const Function &f, const Space &space, const VectorXd &x_ref)
{
    double worst_x = 0, worst_u = 0, scale = 0;
    for (int trial = 0; trial < 5; ++trial)
    {
        const VectorXd x = space.integrate(x_ref, 0.2 * VectorXd::Random(space.ndx()));
        const VectorXd u = 30.0 * VectorXd::Random(f.nu);
        auto data = f.createData();
        f.evaluate(x, u, *data);
        f.computeJacobians(x, u, *data);
        const MatrixXd jx = data->Jx(), ju = data->Ju();
        MatrixXd fx = jx, fu = ju;
        const double eps = 1e-6;
        auto value = [&](const VectorXd &xx, const VectorXd &uu) {
            auto d = f.createData();
            f.evaluate(xx, uu, *d);
            return VectorXd(d->value_);
        };
        for (int i = 0; i < space.ndx(); ++i)
        {
            const VectorXd dx = eps * VectorXd::Unit(space.ndx(), i);
            fx.col(i) = (value(space.integrate(x, dx), u) - value(space.integrate(x, -dx), u)) / (2 * eps);
        }
        for (int i = 0; i < f.nu; ++i)
        {
            const VectorXd du = eps * VectorXd::Unit(f.nu, i);
            fu.col(i) = (value(x, u + du) - value(x, u - du)) / (2 * eps);
        }
        worst_x = std::max(worst_x, (jx - fx).cwiseAbs().maxCoeff());
        worst_u = std::max(worst_u, (ju - fu).cwiseAbs().maxCoeff());
        scale = std::max(scale, fx.cwiseAbs().maxCoeff());
    }
    std::cout << "[jacobian] " << name << ": largest error dx " << worst_x << " (largest entry " << scale << "), du "
              << worst_u << (worst_x < 1e-3 * scale && worst_u < 1e-3 ? "  ok" : "  WRONG") << std::endl;
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    const YamlLoader y(argv[1]);
    const aligator_mpc::RobotModelHandler h("robot/go2/go2.urdf", y.default_configuration, y.foot_link_names, {});
    const aligator::MultibodyPhaseSpace<double> space(h.model());
    const std::vector<bool> contact = {true, false, false, true};
    check("ID  dynamics", InvDynamicsFunction(space, contact, h.foot_ids()), space, h.default_state());
    check("CID torque  ", CondensedInvTorqueFunction(space, contact, h.foot_ids()), space, h.default_state());
    check("CID dynamics", CondensedInvDynamicsFunction(space, contact, h.foot_ids()), space, h.default_state());
    return 0;
}
