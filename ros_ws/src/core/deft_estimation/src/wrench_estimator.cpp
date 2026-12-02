#include "deft_estimation/wrench_estimator.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace deft_estimation
{

namespace
{
constexpr double kGravityMps2 = 9.81;
// Keeps the normal equations solvable at a singular pose; far below any torque a motor resolves.
constexpr double kDamping = 1e-9;

// Bounded sizes keep Eigen's storage and products off the heap.
using JacobianMatrix = Eigen::Matrix<double, 6, Eigen::Dynamic, 0, 6, WrenchEstimator::kMaxJoints>;
using JointSquare = Eigen::Matrix<
    double,
    Eigen::Dynamic,
    Eigen::Dynamic,
    0,
    WrenchEstimator::kMaxJoints,
    WrenchEstimator::kMaxJoints>;
}  // namespace

std::optional<WrenchEstimator> WrenchEstimator::fromUrdf(
    const std::string & urdf, const std::string & base_link, const std::string & tip_link)
{
    KDL::Tree tree;
    KDL::Chain chain;
    if (!kdl_parser::treeFromString(urdf, tree) || !tree.getChain(base_link, tip_link, chain)
        || chain.getNrOfJoints() > static_cast<unsigned int>(kMaxJoints))
    {
        return std::nullopt;
    }
    return WrenchEstimator(chain);
}

WrenchEstimator::WrenchEstimator(const KDL::Chain & chain)
    : chain_(std::make_unique<KDL::Chain>(chain))
    , dynamics_(std::make_unique<KDL::ChainDynParam>(*chain_, KDL::Vector(0.0, 0.0, -kGravityMps2)))
    , jacobian_(std::make_unique<KDL::ChainJntToJacSolver>(*chain_))
    , q_(chain_->getNrOfJoints())
    , gravity_(chain_->getNrOfJoints())
    , jac_(chain_->getNrOfJoints())
{}

unsigned int WrenchEstimator::joints() const noexcept
{
    return chain_->getNrOfJoints();
}

void WrenchEstimator::setPose(std::span<const double> q) noexcept
{
    for (unsigned int i = 0; i < q_.rows(); ++i)
    {
        q_(i) = i < q.size() ? q[i] : 0.0;
    }
}

WrenchEstimator::Joints WrenchEstimator::gravityTorque(std::span<const double> q) noexcept
{
    setPose(q);
    dynamics_->JntToGravity(q_, gravity_);
    return gravity_.data;
}

WrenchEstimator::Wrench WrenchEstimator::wrench(
    std::span<const double> q, std::span<const double> tau) noexcept
{
    setPose(q);
    dynamics_->JntToGravity(q_, gravity_);
    jacobian_->JntToJac(q_, jac_);
    const auto n = static_cast<Eigen::Index>(joints());
    Joints external(n);
    for (Eigen::Index i = 0; i < n; ++i)
    {
        const auto at = static_cast<std::size_t>(i);
        external(i) = (at < tau.size() ? tau[at] : 0.0) - gravity_(static_cast<unsigned int>(i));
    }
    const JacobianMatrix jac = jac_.data;
    // tau_ext = J^T F: the least-squares F with six joints or more, the least-norm F with fewer.
    if (n >= 6)
    {
        const Eigen::Matrix<double, 6, 6> normal =
            jac * jac.transpose() + kDamping * Eigen::Matrix<double, 6, 6>::Identity();
        return normal.ldlt().solve(jac * external);
    }
    const JointSquare normal = jac.transpose() * jac + kDamping * JointSquare::Identity(n, n);
    const Joints torque_share = normal.ldlt().solve(external);
    return jac * torque_share;
}

GraspDetector::GraspDetector(double effort_threshold_nm, double min_opening_m, int samples) noexcept
    : effort_threshold_nm_(effort_threshold_nm), min_opening_m_(min_opening_m), samples_(samples)
{}

bool GraspDetector::update(double effort_nm, double opening_m) noexcept
{
    const bool pressing = std::abs(effort_nm) > effort_threshold_nm_ && opening_m > min_opening_m_;
    count_ = pressing ? count_ + 1 : 0;
    return count_ >= samples_;
}

}  // namespace deft_estimation
