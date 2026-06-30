#pragma once
#include <iostream>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <mutex>
#include <vector>
#include <Eigen/Dense>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <unitree/common/thread/thread.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"

constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);

class UnitreeInterface
{
public:
    /**
     * @param dt_ Time step in seconds (单位为秒).
     */
    UnitreeInterface(double dt, std::vector<int> motor_mapping, std::vector<int> foot_mapping);
    void Init(bool is_sim = true);

    void receiveState(Eigen::Vector4d &imu_quat,
                      Eigen::Vector3d &imu_acc,
                      Eigen::Vector3d &imu_angvel,
                      Eigen::VectorXd &q,
                      Eigen::VectorXd &dq,
                      Eigen::Vector4d &foot_contact_force,
                      Eigen::VectorXd &tau_est);

    void setJointCommands(const Eigen::VectorXd &q_ref,
                          const Eigen::VectorXd &dq_ref,
                          const Eigen::VectorXd &kp,
                          const Eigen::VectorXd &kd,
                          const Eigen::VectorXd &tau_ref);

private:
    void InitLowCmd();
    void LowStateMessageHandler(const void *messages);
    void LowCmdWrite();
    uint32_t crc32_core(uint32_t *ptr, uint32_t len);
    int queryMotionStatus();
    std::string queryServiceName(std::string form, std::string name);

    double dt_;                                    // in second
    unitree_go::msg::dds_::LowCmd_ low_cmd_{};     // default init
    unitree_go::msg::dds_::LowState_ low_state_{}; // default init
    std::mutex cmd_mutex_;
    std::mutex state_mutex_;

    unitree::robot::b2::MotionSwitcherClient msc;

    /*publisher*/
    unitree::robot::ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;
    /*subscriber*/
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;

    /*LowCmd write thread*/
    unitree::common::ThreadPtr lowCmdWriteThreadPtr;

    // j = motor_mapping_[i] means the motor i in controller corresponds to the motor j in hardware
    std::vector<int> motor_mapping_;
    // j = foot_mapping_[i] means the foot i in controller order corresponds to the foot j in low_state_.foot_force()
    std::vector<int> foot_mapping_;
};
