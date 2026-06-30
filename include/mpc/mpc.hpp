#pragma once

#include <aligator/core/stage-data.hpp>
#include <aligator/modelling/dynamics/integrator-explicit.hpp>
// #include <aligator/solvers/proxddp/solver-proxddp.hpp>
#include "solver-proxddp.hpp"
#include <chrono>
#include <mutex>
#include <atomic>
#include <string>

#include "ocp_base.hpp"
#include "robot_handler.hpp"
#include "gait/gait_sequence.hpp"
#include "utils/timer.hpp"

namespace aligator_mpc
{
  using SolverProxDDP = aligator::SolverProxDDPTpl<double>;

  struct MPCSetting
  {
    double tol = 1e-4;
    double mu_init = 1e-8;
    size_t max_iters = 1;
    size_t num_threads = 2;
    size_t num_steps = 100;
    std::string gait_type = "trot";
    double gait_period = 0.8;
    bool time_verbose = false;
  };

  class MPC
  {
  public:
    MPC(const MPCSetting &setting, std::shared_ptr<OCPBase> problem);
    ~MPC();

    void iterate();
    void setScheduleTime(double schedule_time);
    void displayCost(int max_steps = -1);

    // 线程安全接口，主线程调用, 一次性写入全部 MPC 输入
    void updateInput(const Eigen::VectorXd &x0,
                     const std::vector<Eigen::VectorXd> &x_ref,
                     const std::vector<std::vector<Eigen::Vector3d>> &foot_pos_ref);

    // 线程安全接口，主线程调用, 复制最新输出
    void getOutput(std::vector<Eigen::VectorXd> &x_sol,
                   std::vector<Eigen::VectorXd> &u_sol,
                   std::vector<std::vector<bool>> &horizon_contact_states,
                   std::vector<std::vector<double>> &horizon_swing_phases) const;

    // 线程安全接口，主线程调用, 返回自上次 MPC 求解结束以来的实时延迟 (秒)
    double delaySinceLastSolve() const;
    double swingPeriod() const;

#ifdef ALIGATOR_MPC_ENABLE_TEST_HOOKS
    int testComputeRecedeSteps(double schedule_time, double &first_recede_time)
    {
      return computeRecedeSteps(schedule_time, first_recede_time);
    }

    void testRecedeHorizons(int recede_steps, double first_recede_time)
    {
      recedeHorizons(recede_steps, first_recede_time);
    }

    double testRecedeTimeAccum() const
    {
      return recede_time_accum_;
    }
#endif

  private:
    int computeRecedeSteps(double schedule_time, double &first_recede_time);
    void recedeHorizons(int recede_steps, double first_recede_time);
    void updateOcpReference(); 
    void createSolver();
    void initIO(const RobotModelHandler &robot, int horizon_steps);

    // IO
    void readInput();
    void writeOutput();
    
    int nq_;
    int nv_;

    MPCSetting setting_;
    std::shared_ptr<OCPBase> ocp_;
    std::unique_ptr<SolverProxDDP> solver_;

    std::vector<VectorXd> x_guess_;
    std::vector<VectorXd> u_guess_;

    std::vector<std::vector<bool>> horizon_contact_states_;
    std::vector<std::vector<double>> horizon_swing_phases_;

    double last_schedule_time_ = 0.0;
    double recede_time_accum_ = 0.0;
    bool recede_timer_initialized_ = false;

    Timer recede_timer_;
    Timer iterate_timer_;

    // 保护输入/输出互斥量
    mutable std::mutex input_mtx_;
    mutable std::mutex output_mtx_;

    // input of mpc (由主线程写, mpc线程读)
    VectorXd input_x0_;
    std::vector<VectorXd> input_x_ref_;
    std::vector<std::vector<Vector3d>> input_foot_pos_ref_;
    // output of mpc (由mpc线程写, 主线程读)
    std::vector<VectorXd> output_x_sol_;
    std::vector<VectorXd> output_u_sol_;
    std::vector<std::vector<bool>> output_horizon_contact_states_;
    std::vector<std::vector<double>> output_horizon_swing_phases_;
    std::atomic<uint64_t> last_solve_end_ns_;

    // 输入缓存
    VectorXd x0_;
    std::vector<VectorXd> x_ref_;
    std::vector<std::vector<Vector3d>> foot_pos_ref_;
    std::vector<bool> next_contact_state_;
    std::vector<double> next_swing_phase_;

    gait::GaitSequence schedule_;
    std::atomic<double> schedule_time_{0.0};
  };

} // namespace aligator_mpc
