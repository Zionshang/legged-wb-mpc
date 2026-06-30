#include "mpc/ocp_base.hpp"
#include <aligator/core/explicit-dynamics.hpp>
#include <aligator/modelling/spaces/multibody.hpp>
#include <aligator/modelling/multibody/frame-translation.hpp>
#include <iostream>
#include <stdexcept>

namespace aligator_mpc
{
  using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;
  using FrameTranslationResidual = aligator::FrameTranslationResidualTpl<double>;

  namespace
  {
    std::vector<bool> contactStateFromMask(int mask, int num_feet)
    {
      std::vector<bool> contact_state(num_feet, false);
      for (int i = 0; i < num_feet; ++i)
      {
        contact_state[i] = (mask & (1 << i)) != 0;
      }
      return contact_state;
    }
  }

  OCPBase::OCPBase(const OcpSetting &setting, const RobotModelHandler &model_handler)
      : setting_(setting), model_handler_(model_handler), problem_(nullptr)
  {
    nq_ = model_handler.model().nq;
    nv_ = model_handler.model().nv;
  }

  // todo: 他和contactStateFromMask放的位置感觉不是很好
  int OCPBase::contactStateKey(const std::vector<bool> &contact_state)
  {
    int key = 0;
    for (size_t i = 0; i < contact_state.size(); ++i)
    {
      if (contact_state[i])
      {
        key |= (1 << static_cast<int>(i));
      }
    }
    return key;
  }

  void OCPBase::createProblem(const VectorXd &x0, const size_t horizon)
  {
    std::vector<xyz::polymorphic<StageModel>> stage_models;
    for (size_t i = 0; i < horizon; i++)
    {
      StageModel stage = createStage({true, true, true, true});
      stage_models.push_back(std::move(stage));
    }

    problem_ = std::make_unique<TrajOptProblem>(x0, std::move(stage_models), createTerminalCost());
  }

  CostStack OCPBase::createTerminalCost()
  {
    auto ter_space = MultibodyPhaseSpace(model_handler_.model());
    auto term_cost = CostStack(ter_space, nu());

    VectorXd x_ref = model_handler_.default_state();
    term_cost.addCost("term_state_cost", QuadraticStateCost(ter_space, nu(), x_ref, w_x_));

    return term_cost;
  }

  void OCPBase::createStageModelForAllContactStates()
  {
    stage_models_.clear();
    int num_feet = model_handler_.num_feet();
    int max_mask = 1 << num_feet;
    for (int mask = 0; mask < max_mask; ++mask)
    {
      std::vector<bool> contact_state = contactStateFromMask(mask, num_feet);
      StageModel sm = createStage(contact_state);
      stage_models_.emplace(mask, std::move(sm));
    }
  }

  const StageModel &OCPBase::stage_model(const std::vector<bool> &contact_state) const
  {
    int key = contactStateKey(contact_state);
    return stage_models_.at(key);
  }

  VectorXd OCPBase::forwardDynamics(const VectorXd &x,
                                    const VectorXd &u,
                                    const std::vector<bool> &contact_state) const
  {
    if (contact_state.size() != model_handler_.num_feet())
    {
      throw std::invalid_argument("contact_state size mismatch in OCPBase::forwardDynamics");
    }
    const StageModel &stage = stage_model(contact_state);
    auto data = stage.createData();
    stage.evaluate(x, u, *data);
    return data->dynamics_data->xnext_;
  }

  void OCPBase::setInitialState(const VectorXd &x0)
  {
    problem_->setInitState(x0);
  }

  void OCPBase::setReferenceFootPose(const size_t t, const std::string &name, const Vector3d &pos_ref)
  {
    CostStack *cs = getCostStack(t);
    QuadraticResidualCost *qrc = cs->getComponent<QuadraticResidualCost>(name + "_pose_cost");
    FrameTranslationResidual *cfr = qrc->getResidual<FrameTranslationResidual>();
    cfr->setReference(pos_ref);
  }

  void OCPBase::setReferenceState(const size_t t, const VectorXd &x_ref)
  {
    CostStack *cs = getCostStack(t);
    QuadraticStateCost *qsc = cs->getComponent<QuadraticStateCost>("state_cost");
    qsc->setTarget(x_ref);
  }

  void OCPBase::setTerminalReferenceState(const VectorXd &x_ref)
  {
    CostStack *cs = getTerminalCostStack();
    QuadraticStateCost *qsc = cs->getComponent<QuadraticStateCost>("term_state_cost");
    qsc->setTarget(x_ref);
  }

  VectorXd OCPBase::getReferenceForce(const size_t i, const std::string &ee_name)
  {
    std::vector<std::string> hname = model_handler_.foot_names();
    std::vector<std::string>::iterator it = std::find(hname.begin(), hname.end(), ee_name);
    long id = it - hname.begin();

    return getReferenceControl(i).segment(id * setting_.force_size, setting_.force_size);
  }

  VectorXd OCPBase::getReferenceControl(const size_t t)
  {
    CostStack *cs = getCostStack(t);
    QuadraticControlCost *qc = cs->getComponent<QuadraticControlCost>("control_cost");
    return qc->getTarget();
  }

  const Vector3d &OCPBase::getReferenceFootPose(const size_t t, const std::string &ee_name)
  {
    CostStack *cs = getCostStack(t);
    QuadraticResidualCost *qrc = cs->getComponent<QuadraticResidualCost>(ee_name + "_pose_cost");
    FrameTranslationResidual *cfr = qrc->getResidual<FrameTranslationResidual>();
    return cfr->getReference();
  }

  CostStack *OCPBase::getCostStack(size_t t)
  {
    CostStack *cs = dynamic_cast<CostStack *>(&*problem_->stages_[t]->cost_);

    return cs;
  }

  CostStack *OCPBase::getTerminalCostStack()
  {
    CostStack *cs = dynamic_cast<CostStack *>(&*problem_->term_cost_);

    return cs;
  }

} // namespace aligator_mpc
