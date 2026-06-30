#pragma once

#include "types.hpp"
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/geometry.hpp>
namespace aligator_mpc
{
  using pinocchio::FrameIndex;
  using pinocchio::Model;

  /**
   * @brief Class managing every robot-related quantities.
   */
  class RobotModelHandler
  {
  public:
    RobotModelHandler(const std::string &urdf_path,
                      const VectorXd &default_configuration,
                      const std::vector<std::string> &foot_link_names,
                      const std::vector<std::pair<std::string, std::string>> &collision_pairs = {});

    const VectorXd default_state() const
    {
      return default_state_;
    }

    const std::vector<Vector3d> &default_foot_pos() const
    {
      return default_foot_pos_;
    }

    const Vector3d &default_foot_pos(size_t i) const
    {
      return default_foot_pos_[i];
    }

    const std::vector<FrameIndex> &foot_ids() const
    {
      return foot_ids_;
    }

    const FrameIndex &foot_id(size_t i) const
    {
      return foot_ids_[i];
    }

    // todo: foot_id 改名为 foot_frame_id
    const FrameIndex &foot_id(std::string name) const;

    const std::string &foot_name(size_t i) const
    {
      return foot_names_.at(i);
    }

    const std::vector<std::string> &foot_names() const
    {
      return foot_names_;
    }

    double mass() const
    {
      return mass_;
    }

    const Model &model() const
    {
      return model_;
    }

    const pinocchio::GeometryModel &collision_geometry_model() const
    {
      return collision_geom_model_;
    }

    const size_t num_feet() const
    {
      return foot_names_.size();
    }

    int collision_pair_id(const std::string &name1, const std::string &name2) const;

    const MatrixXd &actuation_matrix() const
    {
      return actuation_matrix_;
    }

  private:
    static uint64_t makeCollisionPairKey(FrameIndex frame_id1, FrameIndex frame_id2);
    int findGeometryObjectByFrame(FrameIndex frame_id) const;
    int findOrCreateCollisionPairForFrames(FrameIndex frame_id1, FrameIndex frame_id2);

    Model model_;
    pinocchio::GeometryModel collision_geom_model_;
    std::unordered_map<uint64_t, int> collision_pair_map_;
    double mass_;
    VectorXd default_state_;
    std::vector<Vector3d> default_foot_pos_;
    std::vector<std::string> foot_names_;
    std::vector<FrameIndex> foot_ids_;
    std::unordered_map<std::string, size_t> foot_name_to_index_;
    MatrixXd actuation_matrix_;
  };
} // namespace aligator_mpc
