#include "mpc/mpc.hpp"
#include <aligator/modelling/multibody/frame-translation.hpp>
#include <iostream>
#include <algorithm>
#include <cmath>

namespace aligator_mpc
{
  using namespace aligator;
  using FrameTranslationResidual = FrameTranslationResidualTpl<double>;
  using ExplicitIntegratorData = dynamics::ExplicitIntegratorDataTpl<double>;
  using CostStackData = aligator::CostStackDataTpl<double>;

  constexpr size_t maxiters = 100;

  MPC::MPC(const MPCSetting &setting, std::shared_ptr<OCPBase> problem)
      : setting_(setting), ocp_(problem), schedule_(setting.gait_type, setting.gait_period),
        recede_timer_("mpc.recedeHorizons", false, false),
        iterate_timer_("mpc.iterate", false, false)
  {
    nq_ = ocp_->getModelHandler().model().nq;
    nv_ = ocp_->getModelHandler().model().nv;
    horizon_contact_states_.assign(setting_.num_steps, std::vector<bool>(ocp_->getModelHandler().num_feet(), true));
    horizon_swing_phases_.assign(setting_.num_steps, std::vector<double>(ocp_->getModelHandler().num_feet(), 0.0));

    initIO(ocp_->getModelHandler(), setting_.num_steps);
    readInput();
    std::vector<bool> default_contact_state(ocp_->getModelHandler().num_feet(), true);
    Eigen::VectorXd u0 = ocp_->computeReferenceControl(default_contact_state);
    x_guess_.assign(setting_.num_steps + 1, x0_);
    u_guess_.assign(setting_.num_steps, u0);
    createSolver();
    solver_->setup(ocp_->problem());
    solver_->run(ocp_->problem(), x_guess_, u_guess_);
    solver_->verbose_ = aligator::VerboseLevel::QUIET;
    solver_->max_iters = setting_.max_iters;
    writeOutput();
    x_guess_ = solver_->results_.xs;
    u_guess_ = solver_->results_.us;
  }

  MPC::~MPC()
  {
    if (!setting_.time_verbose)
    {
      return;
    }
    recede_timer_.printSummary();
    iterate_timer_.printSummary();
  }

  void MPC::iterate()
  {
    if (setting_.time_verbose)
    {
      iterate_timer_.start();
    }
    // read the input of mpc from data center
    readInput();

    // recede stage model and warm start
    const double schedule_time = schedule_time_.load();
    double first_recede_time = 0.0;
    const int recede_steps = computeRecedeSteps(schedule_time, first_recede_time);
    if (setting_.time_verbose)
    {
      recede_timer_.start();
    }
    recedeHorizons(recede_steps, first_recede_time);
    if (setting_.time_verbose)
    {
      recede_timer_.stop();
    }
    x_guess_[0] = x0_;

    // update reference trajectory in ocp
    updateOcpReference();

    // solve the ocp
    ocp_->setInitialState(x0_);
    solver_->run(ocp_->problem(), x_guess_, u_guess_);

    // write the output of mpc to data center
    writeOutput();
    x_guess_ = solver_->results_.xs;
    u_guess_ = solver_->results_.us;

    if (setting_.time_verbose)
    {
      iterate_timer_.stop();
    }
  }

  void MPC::setScheduleTime(double schedule_time)
  {
    schedule_time_.store(schedule_time);
  }

  int MPC::computeRecedeSteps(double schedule_time, double &first_recede_time)
  {
    const double knot_dt = ocp_->timestep();

    if (!recede_timer_initialized_)
    {
      last_schedule_time_ = schedule_time;
      recede_timer_initialized_ = true;
      return 0;
    }

    const double elapsed = schedule_time - last_schedule_time_;
    last_schedule_time_ = schedule_time;
    if (elapsed < 0.0)
    {
      // schedule time reset (e.g. mode switch): restart recede timer
      recede_time_accum_ = 0.0;
      return 0;
    }

    recede_time_accum_ += elapsed;
    constexpr double kRecedeEpsScale = 1e-9;
    const double eps = kRecedeEpsScale * knot_dt;
    const int recede_steps = static_cast<int>(std::floor((recede_time_accum_ + eps) / knot_dt));
    if (recede_steps <= 0)
    {
      return 0;
    }

    first_recede_time = schedule_time - recede_time_accum_ + knot_dt;
    return std::min(recede_steps, static_cast<int>(setting_.num_steps));
  }

  void MPC::recedeHorizons(int recede_steps, double first_recede_time)
  {
    const double knot_dt = ocp_->timestep();
    if (recede_steps <= 0)
    {
      return;
    }

    for (int i = 0; i < recede_steps; ++i)
    {
      const double recede_time = first_recede_time + i * knot_dt;
      // recede stage model
      schedule_.update(recede_time);
      const StageModel &stage_model = ocp_->stage_model(schedule_.contact_state());
      ocp_->problem().replaceStageCircular(stage_model);
      solver_->cycleProblem(ocp_->problem(), stage_model.createData());

      // recede horizon contact state and swing phase (will be used in foot planner)
      horizon_contact_states_.erase(horizon_contact_states_.begin());
      horizon_contact_states_.push_back(schedule_.contact_state());
      horizon_swing_phases_.erase(horizon_swing_phases_.begin());
      horizon_swing_phases_.push_back(schedule_.swing_phase());

      // recede warm start
      x_guess_.erase(x_guess_.begin());
      x_guess_.push_back(x_guess_.back());
      u_guess_.erase(u_guess_.begin());
      u_guess_.push_back(u_guess_.back());
    }
    recede_time_accum_ -= recede_steps * knot_dt;
    constexpr double kRecedeZeroSnapScale = 1e-9;
    if (std::abs(recede_time_accum_) <= kRecedeZeroSnapScale * knot_dt)
    {
      recede_time_accum_ = 0.0;
    }
  }

  void MPC::readInput()
  {
    // 使用线程安全接口复制输入
    std::lock_guard<std::mutex> lk(input_mtx_);
    x0_ = input_x0_;
    x_ref_ = input_x_ref_;
    foot_pos_ref_ = input_foot_pos_ref_;
  }

  void MPC::writeOutput()
  {
    std::lock_guard<std::mutex> lk(output_mtx_);
    output_x_sol_ = solver_->results_.xs;
    output_u_sol_ = solver_->results_.us;
    output_horizon_contact_states_ = horizon_contact_states_;
    output_horizon_swing_phases_ = horizon_swing_phases_;
    last_solve_end_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count());
  }

  void MPC::updateOcpReference()
  {
    for (int t = 0; t < (int)setting_.num_steps; ++t)
    {
      ocp_->setReferenceState(t, x_ref_[t]);
      const auto &contact_state = horizon_contact_states_[t];
      for (size_t leg = 0; leg < ocp_->getModelHandler().num_feet(); ++leg)
      {
        if (!contact_state[leg])
        {
          ocp_->setReferenceFootPose(t, ocp_->getModelHandler().foot_name(leg), foot_pos_ref_[t][leg]);
        }
      }
    }
    ocp_->setTerminalReferenceState(x_ref_[setting_.num_steps - 1]);
  }

  void MPC::createSolver()
  {
    int max_iters = 100;
    aligator::VerboseLevel verbose_level = aligator::VerboseLevel::VERBOSE;
    solver_ = std::make_unique<SolverProxDDP>(setting_.tol, setting_.mu_init,
                                              max_iters, verbose_level);
    solver_->rollout_type_ = aligator::RolloutType::LINEAR;
    solver_->force_initial_condition_ = true;
    solver_->linear_solver_choice = aligator::LQSolverChoice::PARALLEL;
    solver_->setNumThreads(setting_.num_threads);
  }

  void MPC::displayCost(int max_steps)
  {
    std::cout << "========================= Cost Values ========================" << std::endl;
    int steps_to_display = (max_steps < 0) ? ocp_->problem().numSteps() : std::min(max_steps, (int)ocp_->problem().numSteps());
    for (int i = 0; i < steps_to_display; i++)
    {
      const auto &cd = *solver_->workspace_.problem_data.stage_data[i]->cost_data;
      const auto &d = static_cast<const CostStackData &>(cd);
      std::cout << "Step " << i << ": ";
      for (const auto &kv : d.sub_cost_data)
      {
        std::cout << std::get<std::string>(kv.first) << ": " << kv.second->value_ << " | ";
      }
      std::cout << std::endl;
    }
  }

  void MPC::initIO(const RobotModelHandler &robot, int horizon_steps)
  {
    // ------------------ input of mpc ------------------
    input_x0_ = robot.default_state();
    input_x_ref_.clear();
    input_foot_pos_ref_.clear();
    for (size_t i = 0; i < (size_t)horizon_steps; i++)
    {
      input_x_ref_.push_back(robot.default_state());
      input_foot_pos_ref_.push_back(robot.default_foot_pos());
    }

    // output of mpc
    output_x_sol_.resize(horizon_steps + 1);
    output_u_sol_.resize(horizon_steps);
    output_horizon_contact_states_.assign(horizon_steps, std::vector<bool>(robot.num_feet(), true));
    output_horizon_swing_phases_.assign(horizon_steps, std::vector<double>(robot.num_feet(), 0.0));
    last_solve_end_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count());
  }

  void MPC::updateInput(const Eigen::VectorXd &x0,
                        const std::vector<Eigen::VectorXd> &x_ref,
                        const std::vector<std::vector<Eigen::Vector3d>> &foot_pos_ref)
  {
    std::lock_guard<std::mutex> lk(input_mtx_);
    input_x0_ = x0;
    input_x_ref_ = x_ref;
    input_foot_pos_ref_ = foot_pos_ref;
  }

  void MPC::getOutput(std::vector<Eigen::VectorXd> &x_sol,
                      std::vector<Eigen::VectorXd> &u_sol,
                      std::vector<std::vector<bool>> &horizon_contact_states,
                      std::vector<std::vector<double>> &horizon_swing_phases) const
  {
    std::lock_guard<std::mutex> lk(output_mtx_);
    x_sol = output_x_sol_;
    u_sol = output_u_sol_;
    horizon_contact_states = output_horizon_contact_states_;
    horizon_swing_phases = output_horizon_swing_phases_;
  }

  double MPC::delaySinceLastSolve() const
  {
    uint64_t last_ns = last_solve_end_ns_.load();
    uint64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
    return static_cast<double>(now_ns - last_ns) * 1e-9;
  }

  double MPC::swingPeriod() const
  {
    return schedule_.swing_period();
  }

} // namespace aligator_mpc
