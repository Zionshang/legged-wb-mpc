#pragma once

#include "robot_handler.hpp"
#include <unordered_map>
#include <utility>
#include <aligator/core/stage-data.hpp>
#include <aligator/core/traj-opt-problem.hpp>
#include <aligator/modelling/costs/quad-state-cost.hpp>
#include <aligator/modelling/costs/sum-of-costs.hpp>
#include <aligator/modelling/function-xpr-slice.hpp>

namespace aligator_mpc
{
  using StageModel = aligator::StageModelTpl<double>;
  using TrajOptProblem = aligator::TrajOptProblemTpl<double>;
  using CostStack = aligator::CostStackTpl<double>;
  using ControlErrorResidual = aligator::ControlErrorResidualTpl<double>;
  using QuadraticControlCost = aligator::QuadraticControlCostTpl<double>;
  using QuadraticStateCost = aligator::QuadraticStateCostTpl<double>;
  using QuadraticResidualCost = aligator::QuadraticResidualCostTpl<double>;
  using StateErrorResidual = aligator::StateErrorResidualTpl<double>;
  using FunctionSliceXpr = aligator::FunctionSliceXprTpl<double>;

  struct OcpSetting
  {
    /// timestep in problem shooting nodes
    double timestep;

    // Cost function weights
    VectorXd w_basepos; // Base position cost
    VectorXd w_basevel; // Base velocity cost
    VectorXd w_baseacc; // Base acceleration cost
    VectorXd w_legpos;  // Leg joint position cost
    VectorXd w_legvel;  // Leg joint velocity cost
    VectorXd w_legacc;  // Leg joint acceleration cost
    VectorXd w_legtau;  // Leg joint torque cost

    VectorXd w_foot;  // Foot position cost
    VectorXd w_force; // Contact force cost

    // Physics parameters
    Vector3d gravity = Vector3d(0, 0, -9.81);
    double mu = 0.8;
    int force_size = 3;
    Vector3d contact_baumgarte_kp = Vector3d::Zero();
    Vector3d contact_baumgarte_kd = Vector3d::Zero();

    // Constraints
    bool kinematics_limits = false;
    bool torque_limits = false;
    bool collision_avoidance = false;
    double collision_min_distance = 0.02;
    std::vector<std::pair<std::string, std::string>> collision_pairs;
  };

  class OCPBase
  {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    OCPBase(const OcpSetting &setting, const RobotModelHandler &model_handler);

    virtual const int nu() const = 0;
    virtual StageModel createStage(const std::vector<bool> &contact_state) = 0;
    virtual VectorXd computeReferenceControl(const std::vector<bool> &contact_state) = 0;

    void createProblem(const VectorXd &x0, const size_t num_steps);
    CostStack createTerminalCost();

    void setInitialState(const VectorXd &x0);
    void setReferenceFootPose(const size_t t, const std::string &name, const Vector3d &pos_ref);
    void setReferenceState(const size_t t, const VectorXd &x_ref);
    void setTerminalReferenceState(const VectorXd &x_ref);

    VectorXd getReferenceForce(const size_t i, const std::string &cost_name);
    VectorXd getReferenceControl(const size_t t);
    const Vector3d &getReferenceFootPose(const size_t i, const std::string &cost_name);

    CostStack *getCostStack(size_t t);
    CostStack *getTerminalCostStack();

    TrajOptProblem &problem()
    {
      assert(problem_);
      return *problem_;
    }

    const TrajOptProblem &problem() const
    {
      assert(problem_);
      return *problem_;
    }

    const RobotModelHandler &getModelHandler() const
    {
      return model_handler_;
    }

    const StageModel &stage_model(const std::vector<bool> &contact_state) const;
    VectorXd forwardDynamics(const VectorXd &x,
                             const VectorXd &u,
                             const std::vector<bool> &contact_state) const;

    double timestep() const
    {
      return setting_.timestep;
    }

  protected:
    // Encode contact state (per-leg bool vector) into a bitmask key.
    // Example for 4 legs: [true,false,true,false] -> 0b0101.
    static int contactStateKey(const std::vector<bool> &contact_state);

    void createStageModelForAllContactStates();
    OcpSetting setting_;

    int nq_;
    int nv_;

    Eigen::MatrixXd w_x_; // State cost weight vector
    Eigen::MatrixXd w_u_; // Control cost weight vector

    /// The robot model
    RobotModelHandler model_handler_;

    /// The reference shooting problem storing all shooting nodes
    std::unique_ptr<TrajOptProblem> problem_;

    std::unordered_map<int, StageModel> stage_models_; // key is contact state bitmask
  };

} // namespace aligator_mpc
