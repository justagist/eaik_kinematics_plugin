// Copyright 2026 Saif Sidhik
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#if __has_include(<moveit/kinematics_base/kinematics_base.hpp>)
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#else
#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/utils/robot_model_test_utils.h>
#endif

#include <srdfdom/model.h>

namespace
{
constexpr char kPluginName[] = "eaik_kinematics_plugin/EAIKKinematicsPlugin";
// Far below the tolerance of the plugin (1e-5), so that a loss of accuracy fails the tests.
constexpr double kPoseTolerance = 1e-9;
// At a singular pose, the solution is only as accurate as the square root of the machine precision.
constexpr double kSingularPoseTolerance = 1e-6;
constexpr double kJointTolerance = 1e-6;
constexpr int kNumSamples = 1000;
// Groups of the Fanuc arm with fewer than 6 joints: the arm without its last joint, and its first joint only.
constexpr char kSubGroupsSrdf[] = R"(<?xml version="1.0"?>
<robot name="fanuc">
  <group name="five_joints">
    <chain base_link="base_link" tip_link="link_5"/>
  </group>
  <group name="one_joint">
    <chain base_link="base_link" tip_link="link_1"/>
  </group>
</robot>)";

using moveit_msgs::msg::MoveItErrorCodes;

/// @brief Makes a joint origin without rotation in the x-z plane of the parent link.
geometry_msgs::msg::Pose getOrigin(double x, double z)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

/// @brief Creates a solver from the plugin and initialises it.
/// @param loader Loader that must outlive the solver.
/// @param robot_model Robot model to initialise with.
/// @param group Group name.
/// @param base Base frame.
/// @param tips Tip frames.
/// @return The solver and the result of initialize().
std::pair<kinematics::KinematicsBasePtr, bool> createSolver(pluginlib::ClassLoader<kinematics::KinematicsBase>& loader,
                                                            const moveit::core::RobotModel& robot_model,
                                                            const std::string& group, const std::string& base,
                                                            const std::vector<std::string>& tips)
{
  const auto node = std::make_shared<rclcpp::Node>("eaik_kinematics_plugin_test");
  kinematics::KinematicsBasePtr solver = loader.createSharedInstance(kPluginName);
  const bool initialised = solver->initialize(node, robot_model, group, base, tips, 0.1);
  return { solver, initialised };
}

class EAIKFanucTest : public testing::Test
{
protected:
  void SetUp() override
  {
    robot_model_ = moveit::core::loadTestingRobotModel("fanuc");
    initialiseSolver("manipulator", "tool0");
  }

  /// @brief Creates and initialises the solver for a group of robot_model_ with base frame base_link.
  void initialiseSolver(const std::string& group, const std::string& tip)
  {
    jmg_ = robot_model_->getJointModelGroup(group);
    tip_ = tip;
    bool initialised = false;
    std::tie(solver_, initialised) = createSolver(loader_, *robot_model_, group, "base_link", { tip });
    ASSERT_TRUE(initialised);
  }

  /// @brief Draws joint values uniformly within the joint limits.
  std::vector<double> getRandomConfiguration()
  {
    std::vector<double> q;
    for (const moveit::core::JointModel* joint : jmg_->getActiveJointModels())
    {
      const moveit::core::VariableBounds& bounds = joint->getVariableBounds().front();
      q.push_back(std::uniform_real_distribution<double>(bounds.min_position_, bounds.max_position_)(rng_));
    }
    return q;
  }

  /// @brief Computes the tip pose in the base frame with MoveIt, independently of EAIK.
  Eigen::Isometry3d getTipTransform(const std::vector<double>& q) const
  {
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(jmg_, q);
    state.updateLinkTransforms();
    return state.getGlobalLinkTransform("base_link").inverse() * state.getGlobalLinkTransform(tip_);
  }

  /// @brief Checks that the solution reaches the target and obeys the joint limits.
  void expectReaches(const std::vector<double>& solution, const Eigen::Isometry3d& target,
                     double tolerance = kPoseTolerance) const
  {
    ASSERT_EQ(solution.size(), jmg_->getActiveJointModels().size());
    EXPECT_TRUE(jmg_->satisfiesPositionBounds(solution.data()));
    const Eigen::Isometry3d reached = getTipTransform(solution);
    EXPECT_LT((reached.translation() - target.translation()).norm(), tolerance);
    EXPECT_LT(Eigen::AngleAxisd(reached.linear().transpose() * target.linear()).angle(), tolerance);
  }

  /// @brief Checks whether two configurations are equal joint by joint.
  static bool isSameConfiguration(const std::vector<double>& a, const std::vector<double>& b)
  {
    for (std::size_t i = 0; i < a.size(); ++i)
    {
      if (std::abs(a[i] - b[i]) > kJointTolerance)
      {
        return false;
      }
    }
    return true;
  }

  // A configuration away from singularities, used where solution branches must stay far apart.
  const std::vector<double> regular_q_{ 0.3, 0.2, -0.4, 0.5, 0.8, 1.0 };

  pluginlib::ClassLoader<kinematics::KinematicsBase> loader_{ "moveit_core", "kinematics::KinematicsBase" };
  moveit::core::RobotModelPtr robot_model_;
  const moveit::core::JointModelGroup* jmg_ = nullptr;
  std::string tip_;
  kinematics::KinematicsBasePtr solver_;
  std::mt19937 rng_{ 42 };
};

TEST_F(EAIKFanucTest, SolvesRandomReachablePosesFromRandomSeeds)
{
  for (int i = 0; i < kNumSamples; ++i)
  {
    const Eigen::Isometry3d target = getTipTransform(getRandomConfiguration());
    std::vector<double> solution;
    MoveItErrorCodes error_code;
    ASSERT_TRUE(solver_->getPositionIK(tf2::toMsg(target), getRandomConfiguration(), solution, error_code));
    EXPECT_EQ(error_code.val, MoveItErrorCodes::SUCCESS);
    expectReaches(solution, target);
  }
}

TEST_F(EAIKFanucTest, AllSolutionsContainTheGeneratingConfiguration)
{
  for (int i = 0; i < kNumSamples; ++i)
  {
    const std::vector<double> q = getRandomConfiguration();
    const Eigen::Isometry3d target = getTipTransform(q);
    std::vector<std::vector<double>> solutions;
    kinematics::KinematicsResult result;
    ASSERT_TRUE(
        solver_->getPositionIK({ tf2::toMsg(target) }, q, solutions, result, kinematics::KinematicsQueryOptions()));
    EXPECT_EQ(result.kinematic_error, kinematics::KinematicErrors::OK);
    for (const std::vector<double>& solution : solutions)
    {
      expectReaches(solution, target);
    }
    EXPECT_TRUE(isSameConfiguration(solutions.front(), q)) << "the solution nearest to the seed comes first";
  }
}

TEST_F(EAIKFanucTest, SolvesPosesAtTheWristSingularity)
{
  // With joint_5 at 0, the axes of joint_4 and joint_6 are aligned, so only their sum is fixed.
  for (int i = 0; i < kNumSamples; ++i)
  {
    std::vector<double> q = getRandomConfiguration();
    q[4] = 0.0;
    const Eigen::Isometry3d target = getTipTransform(q);
    std::vector<double> solution;
    MoveItErrorCodes error_code;
    ASSERT_TRUE(solver_->getPositionIK(tf2::toMsg(target), getRandomConfiguration(), solution, error_code));
    expectReaches(solution, target, kSingularPoseTolerance);
  }
}

TEST_F(EAIKFanucTest, SeedIsPreservedAtWristSingularity)
{
  for (const double middle : { 0.0, M_PI, -M_PI })
  {
    auto q = regular_q_;
    q[4] = middle;
    ASSERT_TRUE(jmg_->satisfiesPositionBounds(q.data()));
    for (double turn : { 0.0, -2.0 * M_PI })
    {
      auto seed = q;
      seed[5] += turn;
      ASSERT_TRUE(jmg_->satisfiesPositionBounds(seed.data()));
      const auto target = getTipTransform(seed);
      std::vector<double> solution;
      MoveItErrorCodes error;
      ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0,
                                           std::vector<double>(6, 1e-5), solution, error));
      EXPECT_EQ(error.val, MoveItErrorCodes::SUCCESS);
      expectReaches(solution, target, kSingularPoseTolerance);
      EXPECT_TRUE(isSameConfiguration(solution, seed));
    }
  }
}

TEST_F(EAIKFanucTest, CartesianRotationAlongWristSingularity)
{
  for (const double middle : { 0.0, M_PI, -M_PI })
  {
    auto seed = regular_q_;
    seed[4] = middle;
    auto end_q = seed;
    end_q[5] += 0.2;
    const auto start = getTipTransform(seed);
    const auto end = getTipTransform(end_q);
    // Fanuc tool0 is on axis 6: this is a true fixed-position Cartesian rotation.
    ASSERT_LT((end.translation() - start.translation()).norm(), 1e-9);
    const Eigen::Quaterniond a(start.linear()), b(end.linear());
    for (int step = 1; step <= 50; ++step)
    {
      SCOPED_TRACE(step);
      const double t = step / 50.0;
      Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
      target.translation() = (1.0 - t) * start.translation() + t * end.translation();
      target.linear() = a.slerp(t, b).toRotationMatrix();
      std::vector<double> solution;
      MoveItErrorCodes error;
      ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0,
                                           std::vector<double>(6, 0.02), solution, error));
      expectReaches(solution, target, kSingularPoseTolerance);
      for (std::size_t j = 0; j < seed.size(); ++j)
        EXPECT_LE(jmg_->getActiveJointModels()[j]->distance(&seed[j], &solution[j]), 0.02 + 1e-12);
      EXPECT_NEAR(solution[3] - seed[3], (middle == 0.0 ? 1.0 : -1.0) * 0.002, 1e-5);
      EXPECT_NEAR(solution[5] - seed[5], 0.002, 1e-5);
      seed = solution;
    }
  }
}

TEST_F(EAIKFanucTest, MoveItCartesianInterpolatorCompletesSingularRotation)
{
  robot_model_->setKinematicsAllocators({ { "manipulator", [solver = solver_](const moveit::core::JointModelGroup*) {
                                            return solver;
                                          } } });
  auto q = regular_q_;
  q[4] = 0.0;
  auto end_q = q;
  end_q[5] += 0.2;
  moveit::core::RobotState start(robot_model_);
  start.setToDefaultValues();
  start.setJointGroupPositions(jmg_, q);
  start.updateLinkTransforms();
  const auto target = getTipTransform(end_q);
  const Eigen::Isometry3d world_target = start.getGlobalLinkTransform("base_link") * target;
  std::vector<moveit::core::RobotStatePtr> path;
  moveit::core::JumpThreshold jump;
  jump.revolute = 0.02;
  const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
      &start, jmg_, path, robot_model_->getLinkModel(tip_), world_target, true,
      moveit::core::MaxEEFStep(0.005, 0.004), jump);
  ASSERT_NEAR(fraction, 1.0, 1e-12);
  ASSERT_GT(path.size(), 1u);
  std::vector<double> previous = q;
  for (const auto& state : path)
  {
    std::vector<double> actual;
    state->copyJointGroupPositions(jmg_, actual);
    EXPECT_TRUE(jmg_->satisfiesPositionBounds(actual.data()));
    for (std::size_t j = 0; j < actual.size(); ++j)
      EXPECT_LE(jmg_->getActiveJointModels()[j]->distance(&previous[j], &actual[j]), 0.02 + 1e-12);
    previous = actual;
  }
  expectReaches(previous, target, kSingularPoseTolerance);
}

TEST_F(EAIKFanucTest, CartesianSamplesCrossWristSingularity)
{
  for (double direction : { 1.0, -1.0 })
  {
    auto q = regular_q_;
    q[4] = -0.05 * direction;
    auto seed = q;
    for (int step = 0; step <= 50; ++step)
    {
      SCOPED_TRACE(step);
      q[4] = direction * (step - 25) * 0.002;
      const auto target = getTipTransform(q);
      std::vector<double> solution;
      MoveItErrorCodes error;
      ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0,
                                           std::vector<double>(6, 0.02), solution, error));
      expectReaches(solution, target, kSingularPoseTolerance);
      for (std::size_t j = 0; j < seed.size(); ++j)
      {
        EXPECT_LE(jmg_->getActiveJointModels()[j]->distance(&seed[j], &solution[j]), 0.02 + 1e-12);
        EXPECT_NEAR(solution[j], q[j], 1e-5);
      }
      seed = solution;
    }
  }
}

TEST_F(EAIKFanucTest, SingularFamilyHonoursAsymmetricConsistencyLimits)
{
  auto seed = regular_q_;
  seed[4] = 0.0;
  auto q = seed;
  q[5] += 0.1;
  const auto target = getTipTransform(q);
  std::vector<double> limits(6, 1e-5), solution;
  limits[3] = 0.02;
  limits[5] = 0.09;
  MoveItErrorCodes error;
  ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0, limits, solution, error));
  expectReaches(solution, target, kSingularPoseTolerance);
  EXPECT_NEAR(solution[3], seed[3] + 0.02, 1e-6);
  EXPECT_NEAR(solution[5], seed[5] + 0.08, 1e-6);
  limits[5] = 0.07;
  EXPECT_FALSE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0, limits, solution, error));
  EXPECT_EQ(error.val, MoveItErrorCodes::NO_IK_SOLUTION);
}

TEST_F(EAIKFanucTest, SingularFamilyCanUseJointLimitBoundary)
{
  auto seed = regular_q_;
  seed[4] = 0.0;
  const auto& bounds = jmg_->getActiveJointModels()[3]->getVariableBounds().front();
  seed[3] = bounds.max_position_ - 0.01;
  auto q = seed;
  q[5] += 0.1;
  const auto target = getTipTransform(q);
  std::vector<double> solution;
  MoveItErrorCodes error;
  ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0,
                                       std::vector<double>(6, 0.15), solution, error));
  expectReaches(solution, target, kSingularPoseTolerance);
  EXPECT_NEAR(solution[3], bounds.max_position_, 1e-6);
  EXPECT_NEAR(solution[5], seed[5] + 0.09, 1e-6);
}

TEST_F(EAIKFanucTest, SingularFamilyOffersAlternativesToCallback)
{
  auto seed = regular_q_;
  seed[4] = 0.0;
  const auto target = getTipTransform(seed);
  std::vector<double> solution;
  MoveItErrorCodes error;
  const auto callback = [&](const geometry_msgs::msg::Pose&, const std::vector<double>& q, MoveItErrorCodes& e) {
    e.val = q[3] > seed[3] + 0.04 ? MoveItErrorCodes::SUCCESS : MoveItErrorCodes::GOAL_IN_COLLISION;
  };
  ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), seed, 0.0,
                                       std::vector<double>(6, 0.05), solution, callback, error));
  expectReaches(solution, target, kSingularPoseTolerance);
  EXPECT_GT(solution[3], seed[3] + 0.04);
  EXPECT_LE(std::abs(solution[5] - seed[5]), 0.05 + 1e-12);
}

TEST_F(EAIKFanucTest, NearSingularPoseRetainsItsNonzeroMiddleAngle)
{
  auto q = regular_q_;
  for (double middle : { -1e-5, -1e-6, 1e-6, 1e-5 })
  {
    q[4] = middle;
    const auto target = getTipTransform(q);
    std::vector<double> solution;
    MoveItErrorCodes error;
    ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(target), q, 0.0,
                                         std::vector<double>(6, 0.02), solution, error));
    expectReaches(solution, target, kSingularPoseTolerance);
    EXPECT_NEAR(solution[4], middle, 1e-7);
    EXPECT_GT(std::abs(solution[4]), std::abs(middle) * 0.5);
  }
}

TEST_F(EAIKFanucTest, SearchReturnsTheSolutionNearestToTheSeed)
{
  for (int i = 0; i < kNumSamples; ++i)
  {
    const std::vector<double> q = getRandomConfiguration();
    std::vector<double> solution;
    MoveItErrorCodes error_code;
    ASSERT_TRUE(solver_->searchPositionIK(tf2::toMsg(getTipTransform(q)), q, 0.1, solution, error_code));
    EXPECT_TRUE(isSameConfiguration(solution, q));
  }
}

TEST_F(EAIKFanucTest, ReturnsEveryTwoPiVariantWithinTheJointLimits)
{
  // joint_6 has limits of +/-6.28, so 1.0 - 2 pi is also within them, but 1.0 + 2 pi is not.
  std::vector<double> wrapped = regular_q_;
  wrapped[5] -= 2.0 * M_PI;

  std::vector<std::vector<double>> solutions;
  kinematics::KinematicsResult result;
  ASSERT_TRUE(solver_->getPositionIK({ tf2::toMsg(getTipTransform(regular_q_)) }, regular_q_, solutions, result,
                                     kinematics::KinematicsQueryOptions()));
  const auto contains = [&](const std::vector<double>& q) {
    return std::any_of(solutions.begin(), solutions.end(),
                       [&](const std::vector<double>& solution) { return isSameConfiguration(solution, q); });
  };
  EXPECT_TRUE(contains(regular_q_));
  EXPECT_TRUE(contains(wrapped));
  for (const std::vector<double>& solution : solutions)
  {
    EXPECT_TRUE(jmg_->satisfiesPositionBounds(solution.data()));
  }
}

TEST_F(EAIKFanucTest, CallbackSelectsTheFirstAcceptedSolution)
{
  const geometry_msgs::msg::Pose pose = tf2::toMsg(getTipTransform(regular_q_));
  std::vector<std::vector<double>> solutions;
  kinematics::KinematicsResult result;
  ASSERT_TRUE(solver_->getPositionIK({ pose }, regular_q_, solutions, result, kinematics::KinematicsQueryOptions()));
  ASSERT_GT(solutions.size(), 1u);

  std::size_t calls = 0;
  const auto accept_last = [&](const geometry_msgs::msg::Pose&, const std::vector<double>& candidate,
                               MoveItErrorCodes& error_code) {
    ++calls;
    error_code.val =
        isSameConfiguration(candidate, solutions.back()) ? MoveItErrorCodes::SUCCESS : MoveItErrorCodes::NO_IK_SOLUTION;
  };
  std::vector<double> solution;
  MoveItErrorCodes error_code;
  ASSERT_TRUE(solver_->searchPositionIK(pose, regular_q_, 0.1, solution, accept_last, error_code));
  EXPECT_EQ(error_code.val, MoveItErrorCodes::SUCCESS);
  EXPECT_TRUE(isSameConfiguration(solution, solutions.back()));
  EXPECT_EQ(calls, solutions.size());
}

TEST_F(EAIKFanucTest, FailsWhenTheCallbackRejectsEverySolution)
{
  const auto reject = [](const geometry_msgs::msg::Pose&, const std::vector<double>&, MoveItErrorCodes& error_code) {
    error_code.val = MoveItErrorCodes::GOAL_IN_COLLISION;
  };
  std::vector<double> solution;
  MoveItErrorCodes error_code;
  EXPECT_FALSE(solver_->searchPositionIK(tf2::toMsg(getTipTransform(regular_q_)), regular_q_, 0.1, solution, reject,
                                         error_code));
  EXPECT_EQ(error_code.val, MoveItErrorCodes::NO_IK_SOLUTION);
}

TEST_F(EAIKFanucTest, ObeysConsistencyLimits)
{
  const geometry_msgs::msg::Pose pose = tf2::toMsg(getTipTransform(regular_q_));
  const std::vector<double> limits(6, 0.1);

  std::vector<double> near_seed = regular_q_;
  for (double& value : near_seed)
  {
    value += 0.05;
  }
  std::vector<double> solution;
  MoveItErrorCodes error_code;
  ASSERT_TRUE(solver_->searchPositionIK(pose, near_seed, 0.1, limits, solution, error_code));
  EXPECT_TRUE(isSameConfiguration(solution, regular_q_));

  std::vector<double> far_seed = regular_q_;
  far_seed[0] += 0.5;
  EXPECT_FALSE(solver_->searchPositionIK(pose, far_seed, 0.1, limits, solution, error_code));
  EXPECT_EQ(error_code.val, MoveItErrorCodes::NO_IK_SOLUTION);
}

TEST_F(EAIKFanucTest, FailsOnUnreachablePoseWithoutWaitingForTheTimeout)
{
  Eigen::Isometry3d target = getTipTransform(regular_q_);
  target.translation().x() += 10.0;
  const geometry_msgs::msg::Pose pose = tf2::toMsg(target);

  std::vector<double> solution;
  MoveItErrorCodes error_code;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(solver_->searchPositionIK(pose, regular_q_, 1.0, solution, error_code));
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(100));
  EXPECT_EQ(error_code.val, MoveItErrorCodes::NO_IK_SOLUTION);

  std::vector<std::vector<double>> solutions;
  kinematics::KinematicsResult result;
  EXPECT_FALSE(solver_->getPositionIK({ pose }, regular_q_, solutions, result, kinematics::KinematicsQueryOptions()));
  EXPECT_EQ(result.kinematic_error, kinematics::KinematicErrors::NO_SOLUTION);
  EXPECT_TRUE(solutions.empty());
}

TEST_F(EAIKFanucTest, ForwardKinematicsMatchesRobotState)
{
  for (int i = 0; i < kNumSamples; ++i)
  {
    const std::vector<double> q = getRandomConfiguration();
    std::vector<geometry_msgs::msg::Pose> poses;
    ASSERT_TRUE(solver_->getPositionFK({ "tool0" }, q, poses));
    Eigen::Isometry3d reached;
    tf2::fromMsg(poses.front(), reached);
    const Eigen::Isometry3d expected = getTipTransform(q);
    EXPECT_LT((reached.translation() - expected.translation()).norm(), kPoseTolerance);
    EXPECT_LT(Eigen::AngleAxisd(reached.linear().transpose() * expected.linear()).angle(), kPoseTolerance);
  }
}

class EAIKFanucFiveJointTest : public EAIKFanucTest
{
protected:
  void SetUp() override
  {
    const urdf::ModelInterfaceSharedPtr urdf = moveit::core::loadModelInterface("fanuc");
    const auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf, kSubGroupsSrdf));
    robot_model_ = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    initialiseSolver("five_joints", "link_5");
  }
};

TEST_F(EAIKFanucFiveJointTest, SolvesExactlyReachablePoses)
{
  for (int i = 0; i < kNumSamples; ++i)
  {
    const Eigen::Isometry3d target = getTipTransform(getRandomConfiguration());
    std::vector<double> solution;
    MoveItErrorCodes error_code;
    ASSERT_TRUE(solver_->getPositionIK(tf2::toMsg(target), getRandomConfiguration(), solution, error_code));
    expectReaches(solution, target);
  }
}

TEST_F(EAIKFanucFiveJointTest, FailsWhenOnlyTheOrientationIsOutOfReach)
{
  const std::vector<double> q{ 0.3, 0.2, -0.4, 0.5, 0.8 };
  moveit::core::RobotState state(robot_model_);
  state.setToDefaultValues();
  state.setJointGroupPositions(jmg_, q);
  state.updateLinkTransforms();
  const Eigen::Isometry3d base_inverse = state.getGlobalLinkTransform("base_link").inverse();
  const auto get_axis = [&](const std::string& joint_name) {
    const auto* joint = static_cast<const moveit::core::RevoluteJointModel*>(robot_model_->getJointModel(joint_name));
    return Eigen::Vector3d((base_inverse * state.getGlobalLinkTransform(joint->getChildLinkModel())).linear() *
                           joint->getAxis());
  };

  // link_5 is at the intersection of the axes of joints 4 and 5. With link_5 at a fixed position, these joints
  // can only turn it about their own axes, so a turn about the normal of both axes is out of reach.
  Eigen::Isometry3d target = getTipTransform(q);
  const Eigen::Vector3d normal = get_axis("joint_4").cross(get_axis("joint_5")).normalized();
  target.linear() = Eigen::AngleAxisd(0.1, normal) * target.linear();

  std::vector<double> solution;
  MoveItErrorCodes error_code;
  EXPECT_FALSE(solver_->searchPositionIK(tf2::toMsg(target), q, 0.1, solution, error_code));
  EXPECT_EQ(error_code.val, MoveItErrorCodes::NO_IK_SOLUTION);
}

TEST(EAIKInitialiseTest, RejectsSevenJointGroup)
{
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  const moveit::core::RobotModelPtr panda = moveit::core::loadTestingRobotModel("panda");
  EXPECT_FALSE(createSolver(loader, *panda, "panda_arm", "panda_link0", { "panda_link8" }).second);
}

TEST(EAIKInitialiseTest, RejectsMultipleTipFrames)
{
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  const moveit::core::RobotModelPtr fanuc = moveit::core::loadTestingRobotModel("fanuc");
  EXPECT_FALSE(createSolver(loader, *fanuc, "manipulator", "base_link", { "tool0", "link_5" }).second);
}

TEST(EAIKInitialiseTest, RejectsReversedChainWithoutDecomposition)
{
  // EAIK finds a known decomposition for this arm only after it reverses the chain, but the reversed
  // chain has none. Joints 2 and 3 have the same axis.
  const urdf::Vector3 x_axis(1.0, 0.0, 0.0);
  const urdf::Vector3 y_axis(0.0, 1.0, 0.0);
  const urdf::Vector3 z_axis(0.0, 0.0, 1.0);
  moveit::core::RobotModelBuilder builder("reversed_without_decomposition", "base");
  builder.addChain("base->link_1", "revolute", { getOrigin(0.3, 0.0) }, x_axis);
  builder.addChain("link_1->link_2", "revolute", { getOrigin(0.0, 0.0) }, z_axis);
  builder.addChain("link_2->link_3", "revolute", { getOrigin(0.0, 0.0) }, z_axis);
  builder.addChain("link_3->link_4", "revolute", { getOrigin(0.0, 0.0) }, x_axis);
  builder.addChain("link_4->link_5", "revolute", { getOrigin(0.0, 0.3) }, x_axis);
  builder.addChain("link_5->link_6", "revolute", { getOrigin(0.3, 0.3) }, y_axis);
  builder.addChain("link_6->tip", "fixed", { getOrigin(0.3, 0.0) });
  builder.addGroupChain("base", "tip", "arm");
  ASSERT_TRUE(builder.isValid());

  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  EXPECT_FALSE(createSolver(loader, *builder.build(), "arm", "base", { "tip" }).second);
}

TEST(EAIKInitialiseTest, FailedReinitialisationClearsTheGroup)
{
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  const moveit::core::RobotModelPtr fanuc = moveit::core::loadTestingRobotModel("fanuc");
  const auto [solver, initialised] = createSolver(loader, *fanuc, "manipulator", "base_link", { "tool0" });
  ASSERT_TRUE(initialised);
  ASSERT_FALSE(solver->getJointNames().empty());

  const auto node = std::make_shared<rclcpp::Node>("eaik_kinematics_plugin_test");
  EXPECT_FALSE(solver->initialize(node, *fanuc, "manipulator", "base_link", { "tool0", "link_5" }, 0.1));
  EXPECT_TRUE(solver->getJointNames().empty());
  EXPECT_TRUE(solver->getLinkNames().empty());
  std::vector<double> solution;
  MoveItErrorCodes error_code;
  EXPECT_FALSE(solver->getPositionIK(geometry_msgs::msg::Pose(), std::vector<double>(6, 0.0), solution, error_code));
}

TEST(EAIKInitialiseTest, RejectsArmWithAxesThatAreNotExactlyParallel)
{
  // A spherical-wrist arm with parallel axes 2 and 3. A URDF angle that is rounded to 1.5708 tilts axis 3
  // by 3.7e-6 rad in the plane of the two axes, so they intersect far away. EAIK then selects a kinematic
  // family that does not solve the arm.
  const auto initialise = [](double tilt) {
    moveit::core::RobotModelBuilder builder("spherical_wrist_arm", "base");
    builder.addChain("base->link_1", "revolute", { getOrigin(0.0, 0.0) }, urdf::Vector3(0.0, 0.0, 1.0));
    builder.addChain("link_1->link_2", "revolute", { getOrigin(0.32, 0.78) }, urdf::Vector3(0.0, 1.0, 0.0));
    builder.addChain("link_2->link_3", "revolute", { getOrigin(0.0, 1.075) },
                     urdf::Vector3(0.0, std::cos(tilt), std::sin(tilt)));
    builder.addChain("link_3->link_4", "revolute", { getOrigin(1.1425, 0.2) }, urdf::Vector3(1.0, 0.0, 0.0));
    builder.addChain("link_4->link_5", "revolute", { getOrigin(0.0, 0.0) }, urdf::Vector3(0.0, 1.0, 0.0));
    builder.addChain("link_5->link_6", "revolute", { getOrigin(0.0, 0.0) }, urdf::Vector3(1.0, 0.0, 0.0));
    builder.addChain("link_6->tip", "fixed", { getOrigin(0.2, 0.0) });
    builder.addGroupChain("base", "tip", "arm");
    pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
    return createSolver(loader, *builder.build(), "arm", "base", { "tip" }).second;
  };
  EXPECT_TRUE(initialise(0.0));
  EXPECT_FALSE(initialise(3.7e-6));
}

TEST(EAIKInitialiseTest, RejectsSingleJointWithTipOnItsAxis)
{
  // The origin of link_1 is on the axis of joint_1, so its position does not give the joint angle, and
  // EAIK solves a single joint from the tip position only.
  const urdf::ModelInterfaceSharedPtr urdf = moveit::core::loadModelInterface("fanuc");
  const auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf, kSubGroupsSrdf));
  const moveit::core::RobotModel fanuc(urdf, srdf);
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  EXPECT_FALSE(createSolver(loader, fanuc, "one_joint", "base_link", { "link_1" }).second);
}

TEST(EAIKInitialiseTest, SolvesArmWithParallelAxesInOppositeDirections)
{
  // A UR5-type arm whose joint 3 axis points opposite to the parallel axes of joints 2 and 4, as in the
  // AUBO i-series URDFs. A turn about -y is the opposite turn about +y, so the arm is fully solvable.
  const auto get_origin = [](double x, double y, double z) {
    geometry_msgs::msg::Pose pose = getOrigin(x, z);
    pose.position.y = y;
    return pose;
  };
  const urdf::Vector3 y_axis(0.0, 1.0, 0.0);
  const urdf::Vector3 z_axis(0.0, 0.0, 1.0);
  moveit::core::RobotModelBuilder builder("opposite_axes_arm", "base");
  builder.addChain("base->link_1", "revolute", { get_origin(0.0, 0.0, 0.089159) }, z_axis);
  builder.addChain("link_1->link_2", "revolute", { get_origin(0.0, 0.13585, 0.0) }, y_axis);
  builder.addChain("link_2->link_3", "revolute", { get_origin(0.0, -0.1197, 0.425) }, urdf::Vector3(0.0, -1.0, 0.0));
  builder.addChain("link_3->link_4", "revolute", { get_origin(0.0, 0.0, 0.39225) }, y_axis);
  builder.addChain("link_4->link_5", "revolute", { get_origin(0.0, 0.093, 0.0) }, z_axis);
  builder.addChain("link_5->link_6", "revolute", { get_origin(0.0, 0.0, 0.09465) }, y_axis);
  builder.addChain("link_6->tip", "fixed", { get_origin(0.0, 0.0823, 0.0) });
  builder.addGroupChain("base", "tip", "arm");
  ASSERT_TRUE(builder.isValid());
  const moveit::core::RobotModelPtr model = builder.build();
  const moveit::core::JointModelGroup* jmg = model->getJointModelGroup("arm");

  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  const auto [solver, initialised] = createSolver(loader, *model, "arm", "base", { "tip" });
  ASSERT_TRUE(initialised);

  std::mt19937 rng(42);
  std::uniform_real_distribution<double> angle(-M_PI, M_PI);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  for (int i = 0; i < kNumSamples; ++i)
  {
    std::vector<double> q(6);
    for (double& value : q)
    {
      value = angle(rng);
    }
    state.setJointGroupPositions(jmg, q);
    state.updateLinkTransforms();
    const Eigen::Isometry3d target = state.getGlobalLinkTransform("tip");

    std::vector<double> solution;
    MoveItErrorCodes error_code;
    ASSERT_TRUE(solver->searchPositionIK(tf2::toMsg(target), q, 0.1, solution, error_code));
    for (std::size_t j = 0; j < q.size(); ++j)
    {
      EXPECT_NEAR(solution[j], q[j], 1e-6) << "the seed is the nearest solution";
    }
  }
}

TEST(EAIKInitialiseTest, RejectsFourJointChainWithParallelAxes)
{
  // EAIK overflows the stack on this chain, so the plugin must reject it before it calls EAIK.
  const urdf::Vector3 z_axis(0.0, 0.0, 1.0);
  moveit::core::RobotModelBuilder builder("planar_arm", "base");
  builder.addChain("base->link_1", "revolute", { getOrigin(0.0, 0.0) }, z_axis);
  builder.addChain("link_1->link_2->link_3->link_4", "revolute",
                   { getOrigin(0.3, 0.0), getOrigin(0.3, 0.0), getOrigin(0.3, 0.0) }, z_axis);
  builder.addChain("link_4->tip", "fixed", { getOrigin(0.3, 0.0) });
  builder.addGroupChain("base", "tip", "arm");
  ASSERT_TRUE(builder.isValid());

  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  EXPECT_FALSE(createSolver(loader, *builder.build(), "arm", "base", { "tip" }).second);
}
}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  // MoveIt's logger keeps a static node. Its destructor at exit calls rmw_zenoh after zenoh has shut down,
  // which aborts the process. Skip the static destructors.
  std::fflush(stdout);
  std::quick_exit(result);
}
