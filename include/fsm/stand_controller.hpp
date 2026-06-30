#pragma once
#include <Eigen/Dense>
#include <iostream>

class StandController
{
public:
    StandController(double stand_up_duration = 1.5,
                    double stand_down_duration = 1.5)
        : stand_up_duration_(stand_up_duration),
          stand_down_duration_(stand_down_duration) {};

    void updateToStandUp(double current_time,
                         Eigen::VectorXd &q_ref,
                         Eigen::VectorXd &dq_ref,
                         Eigen::VectorXd &tau_ref,
                         Eigen::VectorXd &kp,
                         Eigen::VectorXd &kd);

    void updateToStandDown(double current_time,
                           Eigen::VectorXd &q_ref,
                           Eigen::VectorXd &dq_ref,
                           Eigen::VectorXd &tau_ref,
                           Eigen::VectorXd &kp,
                           Eigen::VectorXd &kd);

private:
    double stand_up_joint_pos_[12] = {-0.00571868, 0.608813, -1.21763, 
                                      0.00571868, 0.608813, -1.21763,
                                      -0.00571868, 0.608813, -1.21763, 
                                      0.00571868, 0.608813, -1.21763};
    double stand_down_joint_pos_[12] = {0.0473455, 1.22187, -2.44375,
                                        -0.0473455, 1.22187, -2.44375,
                                        0.0473455, 1.22187, -2.44375,
                                        -0.0473455, 1.22187, -2.44375};
    double stand_up_duration_ = 1.5;
    double stand_down_duration_ = 1.5;
    double start_time_ = 0.0;
    bool begin_stand_up_ = false, begin_stand_down_ = false;
};

void StandController::updateToStandUp(double current_time,
                                      Eigen::VectorXd &q_ref,
                                      Eigen::VectorXd &dq_ref,
                                      Eigen::VectorXd &tau_ref,
                                      Eigen::VectorXd &kp,
                                      Eigen::VectorXd &kd)

{
    if (begin_stand_up_ == false)
    {
        begin_stand_up_ = true;
        begin_stand_down_ = false;
        start_time_ = current_time;
        std::cout << "Begin to stand up." << std::endl;
    }

    double phase = tanh((current_time - start_time_) / stand_up_duration_);
    for (int i = 0; i < 12; i++)
    {
        q_ref(i) = phase * stand_up_joint_pos_[i] + (1 - phase) * stand_down_joint_pos_[i];
        dq_ref(i) = 0.0;
        tau_ref(i) = 0.0;
        kp(i) = phase * 60.0 + (1 - phase) * 30.0;
        kd(i) = 3.5;
    }
}

void StandController::updateToStandDown(double current_time,
                                        Eigen::VectorXd &q_ref,
                                        Eigen::VectorXd &dq_ref,
                                        Eigen::VectorXd &tau_ref,
                                        Eigen::VectorXd &kp,
                                        Eigen::VectorXd &kd)
{
    if (begin_stand_down_ == false)
    {
        begin_stand_down_ = true;
        begin_stand_up_ = false;
        start_time_ = current_time;
        std::cout << "Begin to stand down." << std::endl;
    }

    double phase = tanh((current_time - start_time_) / stand_down_duration_);
    for (int i = 0; i < 12; i++)
    {
        q_ref(i) = phase * stand_down_joint_pos_[i] + (1 - phase) * stand_up_joint_pos_[i];
        dq_ref(i) = 0.0;
        tau_ref(i) = 0.0;
        kp(i) = 60.0;
        kd(i) = 3.5;
    }
}