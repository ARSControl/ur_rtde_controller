#ifndef UR_DYNAMIC_MODEL_H
#define UR_DYNAMIC_MODEL_H

#include <array>
#include <string>

#include <Eigen/Dense>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace dynamics {

using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

// UR Dynamic Model Loaded from a Parameter File (Format "ur_dh_joint_frames", e.g. Written by ur_dynamics_identification):
//
//   tau = M(q) ddq + C(q, dq) dq + g(q) + tau_f(dq)
//
// Kinematics: standard DH table, link frame i = DH frame {i-1} rotated by q_i (origin and z axis on joint i).
// Links: mass, CoM and inertia about the CoM in the link frame. M includes the rotor (drive) inertia on the diagonal.
// Friction: tau_f = fv dq + fc s(dq) + fo [+ fq dq |dq|] [+ fs tanh(dq / vs)], s = sgn or tanh(dq / eps).
// Not thread safe (shared Pinocchio data): use one instance per thread.
class URDynamicModel {

    public:

        explicit URDynamicModel(const std::string &parameters_file);

        // Payload on the flange (as set on the robot): mass [kg], CoM in the flange frame [m], inertia about the CoM, flange
        // frame axes [Ixx, Iyy, Izz, Ixy, Ixz, Iyz] [kg m^2]. Added to the link 6 inertia in massMatrix and coriolis only:
        // gravity is the arm without payload (the UR controller compensates the payload gravity in torque mode)
        void setPayload(double mass, const Eigen::Vector3d &com, const Vector6 &inertia);

        Matrix6 massMatrix(const Vector6 &q) const;                     // including the rotor inertia and the payload
        Vector6 coriolis(const Vector6 &q, const Vector6 &dq) const;    // C(q, dq) dq, including the payload
        Vector6 gravity(const Vector6 &q) const;                        // g(q), without payload

        // Friction, with at least min_coulomb_smoothing as tanh smoothing of the Coulomb term [rad/s]
        Vector6 friction(const Vector6 &dq, const Vector6 &min_coulomb_smoothing = Vector6::Zero()) const;

        // TCP Jacobian (twist [v; w] of the TCP point, base frame axes) and its time derivative; tcp_offset: TCP position
        // in the flange frame [m]
        void tcpJacobian(const Vector6 &q, const Vector6 &dq, const Eigen::Vector3d &tcp_offset, Matrix6 &J, Matrix6 &J_dot) const;

        const std::string &robotName() const {return robot_name_;}

    private:

        std::string robot_name_;
        pinocchio::Model model_;            // arm without payload
        pinocchio::Model payload_model_;    // arm with the payload on link 6 (same structure: shares data_)
        mutable pinocchio::Data data_;
        pinocchio::FrameIndex flange_frame_ = 0;

        // Friction Model
        Vector6 rotor_inertia_ = Vector6::Zero();
        Vector6 viscous_ = Vector6::Zero(), coulomb_ = Vector6::Zero(), offset_ = Vector6::Zero();
        Vector6 viscous_quadratic_ = Vector6::Zero(), viscous_saturating_ = Vector6::Zero();
        Vector6 coulomb_smoothing_ = Vector6::Zero(), viscous_saturation_ = Vector6::Zero();
        bool quadratic_viscous_ = false;

};

}  // namespace dynamics

#endif /* UR_DYNAMIC_MODEL_H */
