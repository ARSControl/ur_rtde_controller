#include "dynamics/ur_dynamic_model.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/joint/joint-revolute.hpp>
#include <yaml-cpp/yaml.h>

namespace dynamics {

namespace {

template <int N>
Eigen::Matrix<double, N, 1> readVector(const YAML::Node &node, const std::string &name)
{
    if (!node || !node.IsSequence() || static_cast<int>(node.size()) != N)
        throw std::runtime_error("Dynamic Model: \"" + name + "\" Must be a List of " + std::to_string(N) + " Values");
    Eigen::Matrix<double, N, 1> v;
    for (int i = 0; i < N; i++) v(i) = node[i].as<double>();
    return v;
}

// One Value for All Joints or a List of 6
Vector6 readJointValues(const YAML::Node &node, const std::string &name)
{
    if (!node) return Vector6::Zero();
    const Vector6 v = node.IsSequence() ? readVector<6>(node, name) : Vector6::Constant(node.as<double>());
    if ((v.array() < 0.0).any()) throw std::runtime_error("Dynamic Model: \"" + name + "\" Must Be >= 0");
    return v;
}

// Standard DH: Tz(d) * Tx(a) * Rx(alpha)
pinocchio::SE3 dhPlacement(double d, double a, double alpha)
{
    const Eigen::Matrix3d R = Eigen::AngleAxisd(alpha, Eigen::Vector3d::UnitX()).toRotationMatrix();
    return pinocchio::SE3(R, Eigen::Vector3d(a, 0.0, d));
}

Eigen::Matrix3d skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d S;
    S << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return S;
}

}  // namespace

URDynamicModel::URDynamicModel(const std::string &parameters_file)
{
    const YAML::Node root = YAML::LoadFile(parameters_file);
    if (!root["convention"] || root["convention"].as<std::string>() != "ur_dh_joint_frames")
        throw std::runtime_error("\"" + parameters_file + "\": Unsupported Convention (Expected \"ur_dh_joint_frames\")");

    // Model Description: DH Table, Gravity, Friction Model Options
    const YAML::Node model = root["model"];
    if (!model || !model["dh"]) throw std::runtime_error("\"" + parameters_file + "\": Missing model.dh");
    robot_name_ = model["robot_name"] ? model["robot_name"].as<std::string>() : "ur";
    const Vector6 d = readVector<6>(model["dh"]["d"], "dh.d"), a = readVector<6>(model["dh"]["a"], "dh.a"), alpha = readVector<6>(model["dh"]["alpha"], "dh.alpha");
    const Eigen::Vector3d gravity = model["gravity"] ? readVector<3>(model["gravity"], "gravity") : Eigen::Vector3d(0.0, 0.0, -9.81);
    coulomb_smoothing_ = readJointValues(model["coulomb_smoothing"], "coulomb_smoothing");
    viscous_saturation_ = readJointValues(model["viscous_saturation"], "viscous_saturation");
    quadratic_viscous_ = model["quadratic_viscous"] && model["quadratic_viscous"].as<bool>();

    // Kinematic Chain: Joint i Placed at the End of Link i-1 (DH Frame {i-1}), Flange at the DH Frame {6}
    pinocchio::JointIndex parent = 0;
    pinocchio::SE3 placement = pinocchio::SE3::Identity();
    for (int i = 0; i < 6; i++)
    {
        parent = model_.addJoint(parent, pinocchio::JointModelRZ(), placement, "joint_" + std::to_string(i + 1));
        model_.addJointFrame(parent);
        model_.appendBodyToJoint(parent, pinocchio::Inertia::Zero(), pinocchio::SE3::Identity());
        model_.addBodyFrame("link_" + std::to_string(i + 1), parent);
        placement = dhPlacement(d(i), a(i), alpha(i));
    }
    flange_frame_ = model_.addFrame(pinocchio::Frame("flange", parent, placement, pinocchio::OP_FRAME));
    model_.gravity.linear(gravity);

    // Link Inertial Parameters
    const YAML::Node links = root["links"];
    if (!links || !links.IsSequence() || links.size() != 6) throw std::runtime_error("\"" + parameters_file + "\": links Must Contain 6 Links");
    for (int i = 0; i < 6; i++)
    {
        const double mass = links[i]["mass"].as<double>();
        const Eigen::Vector3d com = readVector<3>(links[i]["com"], "com");
        const auto I = readVector<6>(links[i]["inertia_com"], "inertia_com");
        Eigen::Matrix3d inertia;
        inertia << I(0), I(1), I(2),
                   I(1), I(3), I(4),
                   I(2), I(4), I(5);
        model_.inertias[i + 1] = pinocchio::Inertia(mass, com, inertia);
    }
    payload_model_ = model_;
    data_ = pinocchio::Data(model_);

    // Rotor Inertia and Friction
    rotor_inertia_ = readVector<6>(root["rotor_inertia"], "rotor_inertia");
    const YAML::Node friction = root["friction"];
    if (!friction) throw std::runtime_error("\"" + parameters_file + "\": Missing friction");
    viscous_ = readVector<6>(friction["viscous"], "friction.viscous");
    coulomb_ = readVector<6>(friction["coulomb"], "friction.coulomb");
    offset_ = readVector<6>(friction["offset"], "friction.offset");
    if (friction["viscous_quadratic"]) viscous_quadratic_ = readVector<6>(friction["viscous_quadratic"], "friction.viscous_quadratic");
    if (friction["viscous_saturating"]) viscous_saturating_ = readVector<6>(friction["viscous_saturating"], "friction.viscous_saturating");
}

void URDynamicModel::setPayload(double mass, const Eigen::Vector3d &com, const Vector6 &inertia)
{
    if (!std::isfinite(mass) || mass < 0.0 || !com.allFinite() || !inertia.allFinite()) throw std::invalid_argument("Invalid Payload");
    Eigen::Matrix3d I;
    I << inertia(0), inertia(3), inertia(4),
         inertia(3), inertia(1), inertia(5),
         inertia(4), inertia(5), inertia(2);

    // Payload Inertia in the Flange Frame -> Link 6 (Joint 6) Frame
    const pinocchio::SE3 &flange = model_.frames[flange_frame_].placement;
    payload_model_.inertias[6] = model_.inertias[6] + flange.act(pinocchio::Inertia(mass, com, I));
}

Matrix6 URDynamicModel::massMatrix(const Vector6 &q) const
{
    pinocchio::crba(payload_model_, data_, q);
    Matrix6 M = data_.M;
    M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
    M.diagonal() += rotor_inertia_;
    return M;
}

Vector6 URDynamicModel::coriolis(const Vector6 &q, const Vector6 &dq) const
{
    return pinocchio::computeCoriolisMatrix(payload_model_, data_, q, dq) * dq;
}

Vector6 URDynamicModel::gravity(const Vector6 &q) const
{
    return pinocchio::computeGeneralizedGravity(model_, data_, q);
}

Vector6 URDynamicModel::friction(const Vector6 &dq, const Vector6 &min_coulomb_smoothing) const
{
    Vector6 f;
    for (int j = 0; j < 6; j++)
    {
        const double eps = std::max(coulomb_smoothing_(j), min_coulomb_smoothing(j));
        const double sign = eps > 0.0 ? std::tanh(dq(j) / eps) : ((dq(j) > 0.0) ? 1.0 : ((dq(j) < 0.0) ? -1.0 : 0.0));
        f(j) = viscous_(j) * dq(j) + coulomb_(j) * sign + offset_(j);
        if (quadratic_viscous_) f(j) += viscous_quadratic_(j) * dq(j) * std::abs(dq(j));
        if (viscous_saturation_(j) > 0.0) f(j) += viscous_saturating_(j) * std::tanh(dq(j) / viscous_saturation_(j));
    }
    return f;
}

void URDynamicModel::tcpJacobian(const Vector6 &q, const Vector6 &dq, const Eigen::Vector3d &tcp_offset, Matrix6 &J, Matrix6 &J_dot) const
{
    // Flange Jacobian and Its Time Derivative, Base Frame Axes at the Flange Origin ([v; w])
    pinocchio::computeJointJacobiansTimeVariation(model_, data_, q, dq);
    pinocchio::updateFramePlacements(model_, data_);
    Matrix6 Jf = Matrix6::Zero(), Jf_dot = Matrix6::Zero();
    pinocchio::getFrameJacobian(model_, data_, flange_frame_, pinocchio::LOCAL_WORLD_ALIGNED, Jf);
    pinocchio::getFrameJacobianTimeVariation(model_, data_, flange_frame_, pinocchio::LOCAL_WORLD_ALIGNED, Jf_dot);

    // Shift to the TCP Point: v_tcp = v_f + w x r = v_f - [r]x w,  r = R_flange tcp_offset,  dr/dt = w x r
    const Eigen::Vector3d r = data_.oMf[flange_frame_].rotation() * tcp_offset;
    const Eigen::Vector3d w = Jf.bottomRows<3>() * dq;
    J = Jf;
    J.topRows<3>() -= skew(r) * Jf.bottomRows<3>();
    J_dot = Jf_dot;
    J_dot.topRows<3>() -= skew(w.cross(r)) * Jf.bottomRows<3>() + skew(r) * Jf_dot.bottomRows<3>();
}

}  // namespace dynamics
