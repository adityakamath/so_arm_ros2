// Unit tests of the droop_compensator chainable controller: configure-time validation, pass-through
// when disabled, the gravity / direction / bias terms, the command range, the offset cap and slew,
// and the runtime `enabled` parameter. The controller is driven directly (no controller manager):
// its reference interfaces are set by the test, and the "hardware" command interfaces are plain
// doubles the test reads back.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "rclcpp/rclcpp.hpp"
#include "so_arm_control/droop_compensator.hpp"

namespace
{
// Newer ros2_control loans a shared_ptr<CommandInterface>, Jazzy a CommandInterface&.
template<typename Handle>
hardware_interface::LoanedCommandInterface loan(const Handle & handle)
{
  using Loaned = hardware_interface::LoanedCommandInterface;
  if constexpr (std::is_constructible_v<Loaned, typename Handle::element_type &>) {
    return Loaned(*handle);
  } else {
    return Loaned(handle);
  }
}

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kDt = 0.02;

// Three revolute joints about y, each carrying 0.5 kg 0.1 m ahead of its axis, so gravity loads them.
const char * kUrdf = R"(<robot name="arm">
  <link name="base"/>
  <link name="l1"><inertial><origin xyz="0.1 0 0"/><mass value="0.5"/>
    <inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="l2"><inertial><origin xyz="0.1 0 0"/><mass value="0.5"/>
    <inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="l3"><inertial><origin xyz="0.1 0 0"/><mass value="0.5"/>
    <inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="shoulder_lift_joint" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="5" velocity="2"/></joint>
  <joint name="elbow_flex_joint" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.2 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="5" velocity="2"/></joint>
  <joint name="wrist_flex_joint" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0.2 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="5" velocity="2"/></joint>
</robot>)";

// gripper_joint is commanded through the chain but is not in the URDF and not compensated.
const std::vector<std::string> kJoints = {
  "shoulder_lift_joint", "elbow_flex_joint", "wrist_flex_joint", "gripper_joint"};
const std::vector<std::string> kCompensated = {
  "shoulder_lift_joint", "elbow_flex_joint", "wrist_flex_joint"};

struct Options
{
  std::vector<double> k_eff{20.0, 20.0, 20.0};
  std::vector<double> friction{0.0, 0.0, 0.0};
  std::vector<double> bias{0.0, 0.0, 0.0};
  std::vector<double> command_min{};
  std::vector<double> command_max{};
  double max_offset = 0.1;
  double slew = 1000.0;  // effectively instant unless a test is about the slew
  bool enabled = true;
};

// Gravity torque (N*m) the controller sees at the pose, from pinocchio on the same URDF.
Eigen::VectorXd gravity(const std::vector<double> & q3)
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(kUrdf, model);
  pinocchio::Data data(model);
  Eigen::VectorXd q = pinocchio::neutral(model);
  for (size_t i = 0; i < q3.size(); ++i) {q[model.joints[model.getJointId(kCompensated[i])].idx_q()] = q3[i];}
  return pinocchio::computeGeneralizedGravity(model, data, q);
}
}  // namespace

class DroopCompensatorTest : public ::testing::Test
{
public:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // Initialises and configures; returns the configure() result.
  bool configure(const Options & o = Options(), const std::vector<std::string> & compensated = kCompensated)
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "droop_compensator";
    params.robot_description = kUrdf;
    params.update_rate = 50;
    params.controller_manager_update_rate = 50;
    params.node_options = rclcpp::NodeOptions().parameter_overrides({
      {"joints", kJoints},
      {"interfaces", std::vector<std::string>{"position", "velocity"}},
      {"compensated_joints", compensated},
      {"k_eff", o.k_eff}, {"friction_offset", o.friction}, {"bias", o.bias},
      {"command_min", o.command_min}, {"command_max", o.command_max},
      {"max_offset", o.max_offset}, {"offset_slew_rate", o.slew},
      {"direction_velocity_threshold", 0.02}, {"enabled", o.enabled}});
    if (controller_.init(params) != controller_interface::return_type::OK) {return false;}
    if (controller_.configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {return false;}

    // "Hardware" command interfaces, joint-major / interface-minor, as the controller asks for them.
    hardware_.assign(kJoints.size() * 2, kNaN);
    std::vector<hardware_interface::LoanedCommandInterface> loaned;
    for (size_t j = 0; j < kJoints.size(); ++j) {
      for (size_t i = 0; i < 2; ++i) {
        auto handle = so_arm_control::make_command_handle(
          kJoints[j], i == 0 ? "position" : "velocity", &hardware_[j * 2 + i]);
        handles_.push_back(handle);
        loaned.push_back(loan(handle));
      }
    }
    controller_.assign_interfaces(std::move(loaned), {});
    references_ = controller_.export_reference_interfaces();
    controller_.get_node()->activate();
    return true;
  }

  void set_reference(size_t joint, double position, double velocity = 0.0)
  {
    (void)references_[joint * 2]->set_value(position);
    (void)references_[joint * 2 + 1]->set_value(velocity);
  }

  void set_all(double a, double b, double c, double gripper = 0.0)
  {
    set_reference(0, a); set_reference(1, b); set_reference(2, c); set_reference(3, gripper);
  }

  void update(int times = 1)
  {
    for (int n = 0; n < times; ++n) {
      now_ = now_ + rclcpp::Duration::from_seconds(kDt);
      ASSERT_EQ(
        controller_.trigger_update(now_, rclcpp::Duration::from_seconds(kDt)).result,
        controller_interface::return_type::OK);
    }
    // Where handles own their values (Lyrical), copy what the controller wrote into hardware_.
    for (size_t k = 0; k < handles_.size(); ++k) {so_arm_control::pull_value(handles_[k], hardware_[k]);}
  }

  double position(size_t joint) const {return hardware_[joint * 2];}
  double velocity(size_t joint) const {return hardware_[joint * 2 + 1];}

  so_arm_control::DroopCompensator controller_;
  std::vector<double> hardware_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> references_;
  rclcpp::Time now_{0, 0, RCL_ROS_TIME};
};

TEST_F(DroopCompensatorTest, DisabledPassesEveryCommandThroughUnchanged)
{
  Options o; o.enabled = false;
  ASSERT_TRUE(configure(o));
  (void)references_[0]->set_value(0.5); (void)references_[1]->set_value(0.2);
  set_all(0.5, -0.4, 0.3, 0.7);
  (void)references_[1]->set_value(0.25);  // a velocity
  update(5);
  EXPECT_DOUBLE_EQ(position(0), 0.5);
  EXPECT_DOUBLE_EQ(position(1), -0.4);
  EXPECT_DOUBLE_EQ(position(2), 0.3);
  EXPECT_DOUBLE_EQ(position(3), 0.7);
  EXPECT_DOUBLE_EQ(velocity(0), 0.25);
}

TEST_F(DroopCompensatorTest, EnabledAddsGravityTorqueOverKEffToTheCompensatedJointsOnly)
{
  Options o; o.k_eff = {200.0, 200.0, 200.0};  // stiff enough that the offsets stay under the cap
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1, 0.7);
  update(3);
  const auto g = gravity({0.3, -0.2, 0.1});
  ASSERT_GT(std::abs(g[0]) / 200.0, 1e-3);  // the pose loads the joints, so the test can fail
  EXPECT_NEAR(position(0), 0.3 + g[0] / 200.0, 1e-9);
  EXPECT_NEAR(position(1), -0.2 + g[1] / 200.0, 1e-9);
  EXPECT_NEAR(position(2), 0.1 + g[2] / 200.0, 1e-9);
  EXPECT_DOUBLE_EQ(position(3), 0.7);  // the gripper is not compensated
}

TEST_F(DroopCompensatorTest, VelocityReferencesAreNeverOffset)
{
  ASSERT_TRUE(configure());
  set_all(0.3, -0.2, 0.1);
  (void)references_[1]->set_value(0.4);
  update(3);
  EXPECT_DOUBLE_EQ(velocity(0), 0.4);
}

TEST_F(DroopCompensatorTest, BiasIsSubtractedAndFrictionFollowsTheDirectionOfMotion)
{
  Options o;
  o.k_eff = {1e12, 1e12, 1e12};  // negligible gravity term
  o.friction = {0.01, 0.0, 0.0};
  o.bias = {0.002, 0.0, 0.0};
  ASSERT_TRUE(configure(o));
  double q = 0.0;
  for (int n = 0; n < 5; ++n) {q += 0.02; set_all(q, 0, 0); update();}  // moving up
  EXPECT_NEAR(position(0) - q, 0.01 - 0.002, 1e-8);
  for (int n = 0; n < 5; ++n) {q -= 0.02; set_all(q, 0, 0); update();}  // moving down
  EXPECT_NEAR(position(0) - q, -0.01 - 0.002, 1e-8);
  update(5);  // standing still keeps the last direction
  EXPECT_NEAR(position(0) - q, -0.01 - 0.002, 1e-8);
}

TEST_F(DroopCompensatorTest, OffsetIsCappedAtMaxOffset)
{
  Options o; o.k_eff = {1e-3, 1e-3, 1e-3}; o.max_offset = 0.05;
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  for (size_t j = 0; j < 3; ++j) {EXPECT_LE(std::abs(position(j) - (j == 0 ? 0.3 : j == 1 ? -0.2 : 0.1)), 0.05 + 1e-12);}
}

TEST_F(DroopCompensatorTest, CommandNeverLeavesTheCommandRange)
{
  Options o; o.k_eff = {1e-3, 1e-3, 1e-3}; o.max_offset = 1.0;
  o.command_min = {0.0, -0.3, -0.3}; o.command_max = {0.31, 0.3, 0.3};
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  for (size_t j = 0; j < 3; ++j) {
    EXPECT_GE(position(j), o.command_min[j] - 1e-12);
    EXPECT_LE(position(j), o.command_max[j] + 1e-12);
  }
}

TEST_F(DroopCompensatorTest, ReferenceOutsideTheCommandRangeGetsNoOffset)
{
  Options o; o.command_min = {0.5, 0.5, 0.5}; o.command_max = {1.0, 1.0, 1.0};
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  EXPECT_DOUBLE_EQ(position(0), 0.3);
  EXPECT_DOUBLE_EQ(position(1), -0.2);
  EXPECT_DOUBLE_EQ(position(2), 0.1);
}

TEST_F(DroopCompensatorTest, OffsetFollowsItsTargetNoFasterThanTheSlewRate)
{
  Options o; o.slew = 0.1;  // rad/s -> 0.002 rad per 20 ms update
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update();
  EXPECT_NEAR(std::abs(position(0) - 0.3), 0.002, 1e-9);
  update();
  EXPECT_NEAR(std::abs(position(0) - 0.3), 0.004, 1e-9);
}

TEST_F(DroopCompensatorTest, TogglingEnabledAtRuntimeMovesTheOffsetAwayAndBack)
{
  Options o; o.enabled = false;
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  EXPECT_DOUBLE_EQ(position(0), 0.3);
  ASSERT_TRUE(controller_.get_node()->set_parameter(rclcpp::Parameter("enabled", true)).successful);
  update(3);
  EXPECT_NE(position(0), 0.3);
  ASSERT_TRUE(controller_.get_node()->set_parameter(rclcpp::Parameter("enabled", false)).successful);
  update(3);
  EXPECT_DOUBLE_EQ(position(0), 0.3);
}

TEST_F(DroopCompensatorTest, RetuningKEffAtRuntimeChangesTheGravityTerm)
{
  Options o; o.k_eff = {200.0, 200.0, 200.0};
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  const auto g = gravity({0.3, -0.2, 0.1});
  ASSERT_GT(std::abs(g[0]) / 200.0, 1e-3);
  EXPECT_NEAR(position(0), 0.3 + g[0] / 200.0, 1e-9);

  const auto result = controller_.get_node()->set_parameter(
    rclcpp::Parameter("k_eff", std::vector<double>{100.0, 100.0, 100.0}));
  ASSERT_TRUE(result.successful) << result.reason;
  update(3);
  EXPECT_NEAR(position(0), 0.3 + g[0] / 100.0, 1e-9);
  EXPECT_NEAR(position(1), -0.2 + g[1] / 100.0, 1e-9);
  EXPECT_NEAR(position(2), 0.1 + g[2] / 100.0, 1e-9);
}

TEST_F(DroopCompensatorTest, RetuningFrictionAndBiasAtRuntimeTakesEffectOnTheNextCommand)
{
  Options o; o.k_eff = {1e12, 1e12, 1e12};  // negligible gravity term
  ASSERT_TRUE(configure(o));
  double q = 0.0;
  for (int n = 0; n < 5; ++n) {q += 0.02; set_all(q, 0, 0); update();}  // moving up
  EXPECT_NEAR(position(0) - q, 0.0, 1e-8);

  auto node = controller_.get_node();
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("friction_offset", std::vector<double>{0.01, 0.0, 0.0})).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("bias", std::vector<double>{0.002, 0.0, 0.0})).successful);
  q += 0.02; set_all(q, 0, 0); update();
  EXPECT_NEAR(position(0) - q, 0.01 - 0.002, 1e-8);
}

TEST_F(DroopCompensatorTest, RetuningTheCommandRangeAtRuntimeKeepsCommandsInsideIt)
{
  Options o; o.k_eff = {1e-3, 1e-3, 1e-3}; o.max_offset = 1.0;  // offsets run into the cap
  ASSERT_TRUE(configure(o));
  set_all(0.3, -0.2, 0.1);
  update(3);
  ASSERT_GT(std::abs(position(0) - 0.3), 0.5);  // unrestricted: the URDF limits are +-2

  auto node = controller_.get_node();
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("command_min", std::vector<double>{0.0, -0.3, -0.3})).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("command_max", std::vector<double>{0.31, 0.3, 0.3})).successful);
  update(3);
  const std::vector<double> lo{0.0, -0.3, -0.3}, hi{0.31, 0.3, 0.3};
  for (size_t j = 0; j < 3; ++j) {
    EXPECT_GE(position(j), lo[j] - 1e-12);
    EXPECT_LE(position(j), hi[j] + 1e-12);
  }
}

TEST_F(DroopCompensatorTest, RuntimeRetuneRejectsBadValuesAndChangesNothing)
{
  ASSERT_TRUE(configure());
  set_all(0.3, -0.2, 0.1);
  update(3);
  const double before = position(0);
  auto node = controller_.get_node();
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("k_eff", std::vector<double>{100.0, 100.0})).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("k_eff", std::vector<double>{100.0, 0.0, 100.0})).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("k_eff", std::vector<double>{100.0, -5.0, 100.0})).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("bias", std::vector<double>{kNaN, 0.0, 0.0})).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("friction_offset", std::vector<double>{0.0})).successful);
  update(3);
  EXPECT_DOUBLE_EQ(position(0), before);
  EXPECT_EQ(node->get_parameter("k_eff").as_double_array(), (std::vector<double>{20.0, 20.0, 20.0}));
}

TEST_F(DroopCompensatorTest, LiveReconfigureMarkerIsPublishedAndReadOnly)
{
  ASSERT_TRUE(configure());
  auto node = controller_.get_node();
  EXPECT_TRUE(node->get_parameter("live_reconfigure").as_bool());
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("live_reconfigure", false)).successful);
}

TEST_F(DroopCompensatorTest, AnUnsetReferenceLeavesTheHardwareCommandUntouched)
{
  ASSERT_TRUE(configure());
  update(3);  // references are NaN until a controller in front of this one writes them
  for (size_t i = 0; i < hardware_.size(); ++i) {EXPECT_TRUE(std::isnan(hardware_[i])) << i;}
}

TEST_F(DroopCompensatorTest, AnUpdateAfterTheInterfacesAreReleasedDoesNotIndexThem)
{
  // At shutdown the controller manager releases the interfaces; a late update must not abort.
  ASSERT_TRUE(configure());
  controller_.release_interfaces();
  now_ = now_ + rclcpp::Duration::from_seconds(kDt);
  (void)controller_.trigger_update(now_, rclcpp::Duration::from_seconds(kDt));
  SUCCEED();
}

TEST_F(DroopCompensatorTest, ConfigureRejectsBadParameters)
{
  Options bad_k; bad_k.k_eff = {20.0, 0.0, 20.0};
  EXPECT_FALSE(configure(bad_k));
}

TEST_F(DroopCompensatorTest, ConfigureRejectsAMismatchedParameterCount)
{
  Options bad; bad.friction = {0.0, 0.0};
  EXPECT_FALSE(configure(bad));
}

TEST_F(DroopCompensatorTest, ConfigureRejectsACompensatedJointTheUrdfDoesNotHave)
{
  EXPECT_FALSE(configure(Options(), {"shoulder_lift_joint", "elbow_flex_joint", "gripper_joint"}));
}
