#include "mpc/mpc.hpp"
#include "mpc/fwd_wbd_ocp.hpp"
#include "mpc/inv_wbd_ocp.hpp"
#include "mpc/condensed_inv_wbd_ocp.hpp"
#include "mpc/constrained_fwd_wbd_ocp.hpp"
#include "interface/unitree_interface.hpp"
#include "utils/yaml_loader.hpp"
#include "utils/project_path.hpp"
#include "utils/timer.hpp"
#include "planner/foot_planner.hpp"
#include "planner/state_planner.hpp"
#include "estimator/lkf_estimator.hpp"
#include <chrono>
#include <thread>
#include <unitree/robot/channel/channel_factory.hpp>
#include "fsm/safety_check.hpp"
#include "pd_control/fwd_dyn_pd.hpp"
#include "pd_control/constrained_fwd_dyn_pd.hpp"
#include "pd_control/inv_dyn_pd.hpp"
#include "pd_control/condensed_inv_dyn_pd.hpp"
#include "pd_control/pd_control_base.hpp"
#include "utils/logger.hpp"
#include "interface/user_command.hpp"
#include "fsm/passive_controller.hpp"
#include "fsm/stand_controller.hpp"
#include "utils/loop.hpp"
#include <atomic>
#include <memory>
#include <stdexcept>
#include <algorithm>

using namespace aligator_mpc;
using Eigen::Vector3d;
using Eigen::VectorXd;

int main(int argc, char const *argv[])
{
    if (argc < 2)
    {
        unitree::robot::ChannelFactory::Instance()->Init(1, "lo");
    }
    else
    {
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    }

    double dt = 0.001;
    const bool is_sim = (argc < 2);
    constexpr double kFootContactForceThreshold = 20.0;
    // Controller foot order: [FL, FR, RL, RR]
    // Unitree low_state_.foot_force() order in mujoco: [FR, FL, RR, RL]
    // So mapping is [FL<-1, FR<-0, RL<-3, RR<-2].
    std::vector<int> motor_mapping = {3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8};
    std::vector<int> foot_mapping = {1, 0, 3, 2};
    UnitreeInterface unitree_interface(dt, motor_mapping, foot_mapping);
    unitree_interface.Init(is_sim);

    std::string urdf_path = std::string(PROJECT_DIR) + "/robot/go2/go2.urdf";
    std::string yaml_path = std::string(PROJECT_DIR) + "/config/parm.yaml";

    YamlLoader yaml(yaml_path);
    yaml.printParams();

    RobotModelHandler model_handler(urdf_path, yaml.default_configuration, yaml.foot_link_names, yaml.collision_pairs);
    const int nq = model_handler.model().nq;
    const int nv = model_handler.model().nv;
    Logger logger;

    // MPC 设置
    OcpSetting ocp_setting;
    ocp_setting.timestep = yaml.timestep;
    ocp_setting.w_basepos = yaml.w_basepos;
    ocp_setting.w_basevel = yaml.w_basevel;
    ocp_setting.w_baseacc = yaml.w_baseacc;
    ocp_setting.w_legpos = yaml.w_legpos;
    ocp_setting.w_legvel = yaml.w_legvel;
    ocp_setting.w_legacc = yaml.w_legacc;
    ocp_setting.w_legtau = yaml.w_legtau;
    ocp_setting.w_foot = yaml.w_foot;
    ocp_setting.w_force = yaml.w_force;
    ocp_setting.contact_baumgarte_kp = yaml.contact_baumgarte_kp;
    ocp_setting.contact_baumgarte_kd = yaml.contact_baumgarte_kd;

    ocp_setting.gravity = Vector3d(0, 0, -9.81);
    ocp_setting.mu = yaml.friction;
    ocp_setting.force_size = 3;
    ocp_setting.kinematics_limits = yaml.kinematics_limits;
    ocp_setting.torque_limits = yaml.torque_limits;
    ocp_setting.collision_avoidance = yaml.collision_avoidance;
    ocp_setting.collision_min_distance = yaml.collision_min_distance;
    ocp_setting.collision_pairs = yaml.collision_pairs;

    const std::string variant = yaml.ocp_variant;
    std::shared_ptr<OCPBase> problem;
    std::unique_ptr<PDControlBase> pd_control;
    if (variant == "FWD")
    {
        problem = std::make_shared<FwdWbdOCP>(ocp_setting, model_handler);
        pd_control = std::make_unique<FwdDynamicsPDControl>(model_handler.model(), ocp_setting.timestep, model_handler.foot_ids());
    }
    else if (variant == "ID")
    {
        problem = std::make_shared<InvWbdOCP>(ocp_setting, model_handler);
        pd_control = std::make_unique<InvDynamicsPDControl>(model_handler.model(), ocp_setting.timestep, model_handler.foot_ids());
    }
    else if (variant == "CID")
    {
        problem = std::make_shared<CondensedInvWbdOCP>(ocp_setting, model_handler);
        pd_control = std::make_unique<CondensedInvDynamicsPDControl>(model_handler.model(), ocp_setting.timestep, model_handler.foot_ids());
    }
    else if (variant == "CFWD")
    {
        problem = std::make_shared<ConstrainedFwdWbdOCP>(ocp_setting, model_handler);
        pd_control = std::make_unique<ConstrainedFwdDynamicsPDControl>(model_handler.model(), ocp_setting.timestep);
    }
    else
    {
        throw std::runtime_error("Unsupported ocp_variant in parm.yaml: " + yaml.ocp_variant +
                                 " (supported: FWD / ID / CID / CFWD)");
    }
    std::cout << "Selected MPC variant from YAML: " << yaml.ocp_variant << std::endl;
    problem->createProblem(model_handler.default_state(), yaml.num_steps);

    MPCSetting mpc_setting;
    mpc_setting.tol = yaml.tol;
    mpc_setting.mu_init = yaml.mu_init;
    mpc_setting.max_iters = yaml.max_iter;
    mpc_setting.num_threads = yaml.num_threads;
    mpc_setting.num_steps = yaml.num_steps;
    mpc_setting.gait_type = yaml.gait_type;
    mpc_setting.gait_period = yaml.gait_period;
    mpc_setting.time_verbose = yaml.time_verbose;

    Timer mpc_timer("mpc", false, false);
    MPC mpc(mpc_setting, problem);
    std::vector<VectorXd> x_sol;
    std::vector<VectorXd> u_sol;
    std::vector<std::vector<bool>> horizon_contact_states;
    std::vector<std::vector<double>> horizon_swing_phases;
    mpc.getOutput(x_sol, u_sol, horizon_contact_states, horizon_swing_phases);

    // 状态估计变量
    std::vector<bool> contact_states(4, false);
    Eigen::VectorXd x_measure(nq + nv);
    estimator::KalmanFilterEstimate state_estimator(model_handler.model(), model_handler.foot_names(), dt);
    SafetyCheck safety_check;
    PassiveController passive_controller(3.0);
    StandController stand_controller;

    Eigen::Vector4d imu_quat = Eigen::Vector4d::Zero();
    Eigen::Vector3d imu_angvel = Eigen::Vector3d::Zero();
    Eigen::Vector3d imu_acc = Eigen::Vector3d::Zero();
    Eigen::VectorXd joint_pos(12), joint_vel(12), joint_torq_est(12);
    joint_pos.setZero();
    joint_vel.setZero();
    joint_torq_est.setZero();
    Eigen::Vector4d foot_contact_force = Eigen::Vector4d::Zero();

    // 底层控制器变量
    Eigen::VectorXd joint_torq_cmd(12), joint_pos_cmd(12), joint_vel_cmd(12), kp(12), kd(12);
    const Eigen::VectorXd mpc_kp = yaml.joint_kp.replicate(4, 1);
    const Eigen::VectorXd mpc_kd = yaml.joint_kd.replicate(4, 1);
    joint_pos_cmd.setZero();
    joint_vel_cmd.setZero();
    joint_torq_cmd.setZero();
    kp.setZero();
    kd.setZero();
    // 规划器变量
    StatePlanner state_planner(model_handler.model(), mpc_setting.num_steps, ocp_setting.timestep, model_handler.default_state());
    FootPlanner foot_planner(mpc_setting.num_steps, yaml.foot_max_swing_height);
    Vector3d v_cmd = Vector3d::Zero();
    Vector3d w_cmd = Vector3d::Zero();
    UserCommand user_command;
    user_command.start();

    std::atomic<bool> mpc_enabled{false};
    bool in_mpc_mode_last_cycle = false;
    double mpc_mode_start_time = 0.0;
    LoopFunc mpc_loop("mpc", yaml.mpc_loop_period, [&]()
                      {
        if (!mpc_enabled.load(std::memory_order_relaxed))
        {
            return;
        }
        mpc_timer.start();
        mpc.iterate();
        mpc_timer.stop(); });
    mpc_loop.start();

    auto start_time = std::chrono::steady_clock::now();
    while (true)
    {
        bool exit_requested = false;
        auto loop_start = std::chrono::steady_clock::now();
        double current_time = std::chrono::duration<double>(loop_start - start_time).count();

        mpc.getOutput(x_sol, u_sol, horizon_contact_states, horizon_swing_phases);

        // ------------------------ state estimation ------------------------ //
        unitree_interface.receiveState(imu_quat, imu_acc, imu_angvel, joint_pos, joint_vel, foot_contact_force, joint_torq_est);
        if (is_sim)
        {
            if (!horizon_contact_states.empty())
            {
                contact_states = horizon_contact_states.front();
            }
        }
        else
        {
            for (size_t i = 0; i < contact_states.size(); ++i)
            {
                contact_states[i] = foot_contact_force(static_cast<Eigen::Index>(i)) > kFootContactForceThreshold;
            }
        }
        state_estimator.update(imu_quat, imu_angvel, imu_acc, joint_pos, joint_vel, contact_states);
        x_measure = state_estimator.getMeasuredState();

        // ------------------------ user mode ------------------------ //
        ControlMode mode = user_command.mode();
        if (!safety_check.checkSafety(imu_quat))
        {
            mode = ControlMode::PASSIVE;
        }
        if (mode == ControlMode::EXIT)
        {
            exit_requested = true;
            mode = ControlMode::PASSIVE;
        }

        // ------------------------ planner & control ------------------------ //
        if (mode == ControlMode::MPC_TROT || mode == ControlMode::MPC_STANCE)
        {
            if (!in_mpc_mode_last_cycle)
            {
                mpc_mode_start_time = current_time;
            }
            in_mpc_mode_last_cycle = true;
            const double schedule_time = current_time - mpc_mode_start_time;
            mpc.setScheduleTime(schedule_time > 0.0 ? schedule_time : 0.0);
            v_cmd.x() = user_command.vx();
            v_cmd.y() = user_command.vy();
            w_cmd.z() = user_command.wz();
            state_planner.update(x_measure, v_cmd, w_cmd);
            foot_planner.update(horizon_contact_states,
                                horizon_swing_phases,
                                state_estimator.getFootPositions(),
                                mpc.swingPeriod());

            mpc.updateInput(x_measure,
                            state_planner.x_ref(),
                            foot_planner.getFootPosInHorizon());
            mpc_enabled.store(true, std::memory_order_relaxed);

            double delay = mpc.delaySinceLastSolve();
            pd_control->update(x_sol, u_sol, delay, joint_pos_cmd, joint_vel_cmd, joint_torq_cmd);
            kp = mpc_kp;
            kd = mpc_kd;
        }
        else if (mode == ControlMode::STAND_UP)
        {
            in_mpc_mode_last_cycle = false;
            mpc_enabled.store(false, std::memory_order_relaxed);
            stand_controller.updateToStandUp(current_time, joint_pos_cmd, joint_vel_cmd, joint_torq_cmd, kp, kd);
        }
        else if (mode == ControlMode::STAND_DOWN)
        {
            in_mpc_mode_last_cycle = false;
            mpc_enabled.store(false, std::memory_order_relaxed);
            stand_controller.updateToStandDown(current_time, joint_pos_cmd, joint_vel_cmd, joint_torq_cmd, kp, kd);
        }
        else
        {
            in_mpc_mode_last_cycle = false;
            mpc_enabled.store(false, std::memory_order_relaxed);
            passive_controller.update(joint_pos, joint_vel, joint_pos_cmd, joint_vel_cmd, joint_torq_cmd, kp, kd);
        }

        // ------------------------ send command ------------------------ //
        unitree_interface.setJointCommands(joint_pos_cmd, joint_vel_cmd, kp, kd, joint_torq_cmd);
        logger.loadData(current_time,
                        state_estimator.getBodyPosition(),
                        state_estimator.getBodyVelocityLocal(),
                        imu_quat, state_estimator.getBodyAngVelocityLocal(),
                        joint_pos, joint_pos_cmd,
                        joint_torq_est, joint_torq_cmd,
                        v_cmd);
        if (exit_requested)
        {
            break;
        }

        auto loop_end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration<double>(loop_end - loop_start);
        double sleep_sec = dt - elapsed.count();
        if (sleep_sec > 0.0)
        {
            std::this_thread::sleep_for(std::chrono::duration<double>(sleep_sec));
        }
    }
    mpc_enabled.store(false, std::memory_order_relaxed);
    mpc_loop.shutdown();
    user_command.stop();
    logger.saveData();
    return 0;
}
