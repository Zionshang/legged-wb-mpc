#pragma once

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace aligator_mpc
{
    /**
     * @brief Converts a joint kinematic Hessian in LOCAL coordinates to a frame/point
     *        kinematic Hessian in LOCAL_WORLD_ALIGNED coordinates.
     *        For each generalized coordinate q_k:
     *        H_frame_lwa_k = X_R * X_j2f_local * H_joint_loc_k + X(w_k^) * J_frame_lwa.
     * @param [in] model The Pinocchio multibody model.
     * @param [in] SE3_frame_rel_joint The fixed transform from parent joint frame to target frame.
     * @param [in] R_frame The target frame rotation in world coordinates.
     * @param [in] H_joint_loc The joint kinematic Hessian expressed in LOCAL coordinates.
     * @param [in] J_frame_lwa The frame Jacobian expressed in LOCAL_WORLD_ALIGNED coordinates.
     * @param [out] H_frame_lwa The converted frame kinematic Hessian in LOCAL_WORLD_ALIGNED coordinates.
     */
    void computeFrameKinematicsHessian(const pinocchio::Model &model,
                                       const pinocchio::SE3 &SE3_frame_rel_joint,
                                       const Eigen::Matrix3d &R_frame,
                                       const pinocchio::Data::Tensor3x &H_joint_loc,
                                       const pinocchio::Data::Matrix6x &J_frame_lwa,
                                       pinocchio::Data::Tensor3x &H_frame_lwa);
} // namespace aligator_mpc
