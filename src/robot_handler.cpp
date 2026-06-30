#include "robot_handler.hpp"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <algorithm>
namespace aligator_mpc
{

  RobotModelHandler::RobotModelHandler(const std::string &urdf_path,
                                       const VectorXd &default_configuration,
                                       const std::vector<std::string> &foot_link_names,
                                       const std::vector<std::pair<std::string, std::string>> &collision_pairs)
      : foot_names_(foot_link_names)
  {
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), model_);
    pinocchio::urdf::buildGeom(model_, urdf_path, pinocchio::COLLISION, collision_geom_model_);

    default_state_.resize(model_.nq + model_.nv);
    default_state_ << default_configuration, VectorXd::Zero(model_.nv);

    mass_ = pinocchio::computeTotalMass(model_);

    for (size_t i = 0; i < foot_names_.size(); i++)
    {
      foot_name_to_index_[foot_names_[i]] = i;
      foot_ids_.push_back(model_.getFrameId(foot_names_[i]));
    }

    for (const auto &pair : collision_pairs)
    {
      const auto frame_id1 = foot_id(pair.first);
      const auto frame_id2 = foot_id(pair.second);
      const int pair_id = findOrCreateCollisionPairForFrames(frame_id1, frame_id2);
      if (pair_id >= 0)
      {
        collision_pair_map_[makeCollisionPairKey(frame_id1, frame_id2)] = pair_id;
      }
    }

    int na = model_.nv - 6;
    actuation_matrix_ = Eigen::MatrixXd::Zero(model_.nv, na);
    actuation_matrix_.bottomRows(na).setIdentity();

    // use kinematics to get default foot position
    pinocchio::Data data(model_);
    pinocchio::forwardKinematics(model_, data, default_state_.head(model_.nq));
    pinocchio::updateFramePlacements(model_, data);
    for (size_t i = 0; i < foot_ids_.size(); i++)
    {
      default_foot_pos_.push_back(data.oMf[foot_ids_[i]].translation());
    }
  }

  const FrameIndex &RobotModelHandler::foot_id(std::string name) const
  {
    return foot_ids_.at(foot_name_to_index_.at(name));
  }

  uint64_t RobotModelHandler::makeCollisionPairKey(FrameIndex frame_id1, FrameIndex frame_id2)
  {
    const uint32_t lo = static_cast<uint32_t>(std::min(frame_id1, frame_id2));
    const uint32_t hi = static_cast<uint32_t>(std::max(frame_id1, frame_id2));
    return (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
  }

  int RobotModelHandler::collision_pair_id(const std::string &name1, const std::string &name2) const
  {
    const auto frame_id1 = foot_id(name1);
    const auto frame_id2 = foot_id(name2);
    const auto key = makeCollisionPairKey(frame_id1, frame_id2);
    const auto it = collision_pair_map_.find(key);
    if (it == collision_pair_map_.end())
    {
      return -1;
    }
    return it->second;
  }

  int RobotModelHandler::findGeometryObjectByFrame(FrameIndex frame_id) const
  {
    for (size_t i = 0; i < collision_geom_model_.geometryObjects.size(); ++i)
    {
      if (collision_geom_model_.geometryObjects[i].parentFrame == frame_id)
      {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  int RobotModelHandler::findOrCreateCollisionPairForFrames(FrameIndex frame_id1, FrameIndex frame_id2)
  {
    const int geom_id1 = findGeometryObjectByFrame(frame_id1);
    const int geom_id2 = findGeometryObjectByFrame(frame_id2);
    if (geom_id1 < 0 || geom_id2 < 0)
    {
      return -1;
    }

    for (size_t i = 0; i < collision_geom_model_.collisionPairs.size(); ++i)
    {
      const auto &cp = collision_geom_model_.collisionPairs[i];
      if ((cp.first == geom_id1 && cp.second == geom_id2) ||
          (cp.first == geom_id2 && cp.second == geom_id1))
      {
        return static_cast<int>(i);
      }
    }

    collision_geom_model_.addCollisionPair(pinocchio::CollisionPair(geom_id1, geom_id2));
    return static_cast<int>(collision_geom_model_.collisionPairs.size() - 1);
  }
} // namespace aligator_mpc
