#include "interface/unitree_interface.hpp"
#include <stdexcept>

UnitreeInterface::UnitreeInterface(double dt, std::vector<int> motor_mapping, std::vector<int> foot_mapping)
    : dt_(dt), motor_mapping_(std::move(motor_mapping)), foot_mapping_(std::move(foot_mapping))
{
    if (motor_mapping_.size() != 12)
    {
        throw std::invalid_argument("motor_mapping must contain 12 elements");
    }
    if (foot_mapping_.size() != 4)
    {
        throw std::invalid_argument("foot_mapping must contain 4 elements");
    }
}

void UnitreeInterface::Init(bool is_sim)
{
    InitLowCmd();
    /*create publisher*/
    lowcmd_publisher.reset(new unitree::robot::ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    lowcmd_publisher->InitChannel();

    /*create subscriber*/
    lowstate_subscriber.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&UnitreeInterface::LowStateMessageHandler, this, std::placeholders::_1), 1);

    /*init MotionSwitcherClient*/
    msc.SetTimeout(10.0f);
    msc.Init();
    if (!is_sim)
    {
        /*Shut down motion control-related service*/
        while (queryMotionStatus())
        {
            std::cout << "Try to deactivate the motion control-related service." << std::endl;
            int32_t ret = msc.ReleaseMode();
            if (ret == 0)
            {
                std::cout << "ReleaseMode succeeded." << std::endl;
            }
            else
            {
                std::cout << "ReleaseMode failed. Error code: " << ret << std::endl;
            }
            sleep(5);
        }
    }

    /*loop publishing thread*/
    lowCmdWriteThreadPtr = unitree::common::CreateRecurrentThreadEx("writebasiccmd", UT_CPU_ID_NONE,
                                                                    int(dt_ * 1000000), &UnitreeInterface::LowCmdWrite, this);

    std::cout << "UnitreeInterface initialized!" << std::endl;
}

void UnitreeInterface::InitLowCmd()
{
    low_cmd_.head()[0] = 0xFE;
    low_cmd_.head()[1] = 0xEF;
    low_cmd_.level_flag() = 0xFF;
    low_cmd_.gpio() = 0;

    for (int i = 0; i < 20; i++)
    {
        low_cmd_.motor_cmd()[i].mode() = (0x01); // motor switch to servo (PMSM) mode
        low_cmd_.motor_cmd()[i].q() = (PosStopF);
        low_cmd_.motor_cmd()[i].kp() = (0);
        low_cmd_.motor_cmd()[i].dq() = (VelStopF);
        low_cmd_.motor_cmd()[i].kd() = (0);
        low_cmd_.motor_cmd()[i].tau() = (0);
    }
}

void UnitreeInterface::LowStateMessageHandler(const void *message)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    low_state_ = *(unitree_go::msg::dds_::LowState_ *)message;
}

void UnitreeInterface::LowCmdWrite()
{
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    low_cmd_.crc() = crc32_core((uint32_t *)&low_cmd_, (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    lowcmd_publisher->Write(low_cmd_);
}

uint32_t UnitreeInterface::crc32_core(uint32_t *ptr, uint32_t len)
{
    unsigned int xbit = 0;
    unsigned int data = 0;
    unsigned int CRC32 = 0xFFFFFFFF;
    const unsigned int dwPolynomial = 0x04c11db7;

    for (unsigned int i = 0; i < len; i++)
    {
        xbit = 1 << 31;
        data = ptr[i];
        for (unsigned int bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
            {
                CRC32 <<= 1;
            }

            if (data & xbit)
                CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }

    return CRC32;
}

void UnitreeInterface::receiveState(Eigen::Vector4d &imu_quat,
                                    Eigen::Vector3d &imu_acc,
                                    Eigen::Vector3d &imu_angvel,
                                    Eigen::VectorXd &q_j,
                                    Eigen::VectorXd &dq_j,
                                    Eigen::Vector4d &foot_contact_force,
                                    Eigen::VectorXd &tau_est)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    imu_quat << low_state_.imu_state().quaternion()[1], // x
        low_state_.imu_state().quaternion()[2],         // y
        low_state_.imu_state().quaternion()[3],         // z
        low_state_.imu_state().quaternion()[0];         // w
    imu_acc << low_state_.imu_state().accelerometer()[0],
        low_state_.imu_state().accelerometer()[1],
        low_state_.imu_state().accelerometer()[2];
    imu_angvel << low_state_.imu_state().gyroscope()[0],
        low_state_.imu_state().gyroscope()[1],
        low_state_.imu_state().gyroscope()[2];

    for (int i = 0; i < 12; i++)
    {
        q_j[i] = low_state_.motor_state()[motor_mapping_[i]].q();
        dq_j[i] = low_state_.motor_state()[motor_mapping_[i]].dq();
        tau_est[i] = low_state_.motor_state()[motor_mapping_[i]].tau_est();
    }

    for (size_t i = 0; i < 4; i++)
    {
        const int hw_idx = foot_mapping_[i];
        foot_contact_force[static_cast<Eigen::Index>(i)] = low_state_.foot_force()[hw_idx];
    }
}

void UnitreeInterface::setJointCommands(const Eigen::VectorXd &q_j_ref,
                                        const Eigen::VectorXd &dq_j_ref,
                                        const Eigen::VectorXd &kp_j,
                                        const Eigen::VectorXd &kd_j,
                                        const Eigen::VectorXd &tau_j_ref)
{
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    // 按照映射关系写入关节指令
    for (int i = 0; i < 12; i++)
    {
        int hw_idx = motor_mapping_[i]; // hardware index
        low_cmd_.motor_cmd()[hw_idx].q() = q_j_ref(i);
        low_cmd_.motor_cmd()[hw_idx].dq() = dq_j_ref(i);
        low_cmd_.motor_cmd()[hw_idx].kp() = kp_j(i);
        low_cmd_.motor_cmd()[hw_idx].kd() = kd_j(i);
        low_cmd_.motor_cmd()[hw_idx].tau() = tau_j_ref(i);
    }
}

int UnitreeInterface::queryMotionStatus()
{
    std::string robotForm, motionName;
    int motionStatus;
    int32_t ret = msc.CheckMode(robotForm, motionName);
    if (ret == 0)
    {
        std::cout << "CheckMode succeeded." << std::endl;
    }
    else
    {
        std::cout << "CheckMode failed. Error code: " << ret << std::endl;
    }
    if (motionName.empty())
    {
        std::cout << "The motion control-related service is deactivated." << std::endl;
        motionStatus = 0;
    }
    else
    {
        std::string serviceName = queryServiceName(robotForm, motionName);
        std::cout << "Service: " << serviceName << " is activate" << std::endl;
        motionStatus = 1;
    }
    return motionStatus;
}

std::string UnitreeInterface::queryServiceName(std::string form, std::string name)
{
    if (form == "0")
    {
        if (name == "normal")
            return "sport_mode";
        if (name == "ai")
            return "ai_sport";
        if (name == "advanced")
            return "advanced_sport";
    }
    else
    {
        if (name == "ai-w")
            return "wheeled_sport(go2W)";
        if (name == "normal-w")
            return "wheeled_sport(b2W)";
    }
    return "";
}
