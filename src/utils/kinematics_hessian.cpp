#include "utils/kinematics_hessian.hpp"

#include <pinocchio/spatial/skew.hpp>

namespace aligator_mpc
{
    void computeFrameKinematicsHessian(const pinocchio::Model &model,
                                       const pinocchio::SE3 &SE3_frame_rel_joint,
                                       const Eigen::Matrix3d &R_frame,
                                       const pinocchio::Data::Tensor3x &H_joint_loc,
                                       const pinocchio::Data::Matrix6x &J_frame_lwa,
                                       pinocchio::Data::Tensor3x &H_frame_lwa)
    {
        const Eigen::DenseIndex nv = model.nv;

        const pinocchio::Motion::ActionMatrixType X_j2f_local = SE3_frame_rel_joint.toActionMatrixInverse();
        const pinocchio::SE3 R(R_frame, Eigen::Vector3d::Zero());
        const pinocchio::Motion::ActionMatrixType X_R = R.toActionMatrix();

        Eigen::Matrix<double, 6, 6> X_w_hat;
        X_w_hat.setZero();

        const Eigen::DenseIndex outer_offset = 6 * nv;
        pinocchio::Data::Matrix6x H_frame_lwa_k(6, nv);
        for (Eigen::DenseIndex k = 0; k < nv; ++k)
        {
            Eigen::Map<const pinocchio::Data::Matrix6x> H_joint_loc_k(H_joint_loc.data() + k * outer_offset, 6, nv);

            const Eigen::Vector3d &w_k = J_frame_lwa.bottomRows<3>().col(k);
            const Eigen::Matrix3d w_hat = pinocchio::skew(w_k);
            X_w_hat.template topLeftCorner<3, 3>() = w_hat;
            X_w_hat.template bottomRightCorner<3, 3>() = w_hat;

            H_frame_lwa_k.noalias() = X_R * X_j2f_local * H_joint_loc_k;
            H_frame_lwa_k.noalias() += X_w_hat * J_frame_lwa;

            Eigen::Map<pinocchio::Data::Matrix6x>(H_frame_lwa.data() + k * outer_offset, 6, nv) = H_frame_lwa_k;
        }
    }
} // namespace aligator_mpc
