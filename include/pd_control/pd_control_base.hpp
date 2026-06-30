#pragma once

#include "utils/interpolator.hpp"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace aligator_mpc
{
    class PDControlBase
    {
    public:
        PDControlBase(const pinocchio::Model &model, double timestep)
            : model_(model), data_(model), timestep_(timestep)
        {
            interpolator_ = std::make_unique<LinearInterpolator>(model_);
            na_ = model_.nv - 6;
        }
        virtual ~PDControlBase() = default;

        virtual void update(const std::vector<Eigen::VectorXd> &x_sol,
                            const std::vector<Eigen::VectorXd> &u_sol,
                            const double &mpc_delay_time,
                            Eigen::VectorXd &q_cmd,
                            Eigen::VectorXd &dq_cmd,
                            Eigen::VectorXd &tau_cmd) = 0;

    protected:
        pinocchio::Model model_;
        pinocchio::Data data_;
        std::unique_ptr<LinearInterpolator> interpolator_;
        double timestep_;
        Eigen::VectorXd x_interp_;
        Eigen::VectorXd u_interp_;
        int na_ = 0; // 驱动关节数
    };
} // namespace aligator_mpc
