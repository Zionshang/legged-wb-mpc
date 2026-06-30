#pragma once

#include <Eigen/Dense>

class PassiveController
{
public:
    explicit PassiveController(double damping_gain = 3.0)
        : damping_gain_(damping_gain) {}

    void update(const Eigen::VectorXd &q,
                const Eigen::VectorXd &dq,
                Eigen::VectorXd &q_ref,
                Eigen::VectorXd &dq_ref,
                Eigen::VectorXd &tau_ref,
                Eigen::VectorXd &kp,
                Eigen::VectorXd &kd) const
    {
        q_ref = q;
        dq_ref.setZero();
        tau_ref.setZero();
        kp.setZero();
        kd.setConstant(damping_gain_);
    }

private:
    double damping_gain_;
};
