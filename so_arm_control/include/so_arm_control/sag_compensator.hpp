// Chainable ros2_control controller that adds the arm's gravity sag to position commands.
//
// It sits between the motion controllers (arm_trajectory_controller, so_arm_controller,
// forward_position_controller) and the hardware: they write to this controller's reference
// interfaces, and it writes position + feedforward offset to the hardware command interfaces.
// The offset model:
//
//   offset = tau(q) / k_eff + dir * friction_offset - bias
//
// tau(q) is the gravity torque of the URDF (pinocchio) at the commanded pose, dir the sign of the
// last commanded motion. All other interfaces (velocity, uncompensated joints) pass through.
#ifndef SO_ARM_CONTROL__SAG_COMPENSATOR_HPP_
#define SO_ARM_CONTROL__SAG_COMPENSATOR_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/model.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace so_arm_control
{

class SagCompensator : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

protected:
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list() override;
  bool on_set_chained_mode(bool chained_mode) override;
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // One compensated joint: where its reference and pinocchio coordinates are, and its model.
  struct Compensated
  {
    size_t joint_index;  // into joints_
    pinocchio::Index idx_v;
    double k_eff;
    double friction_offset;
    double bias;
    double command_min;
    double command_max;
    double last_reference;
    double direction;
    double offset;
  };

  size_t ref_index(size_t joint, size_t iface) const {return joint * interfaces_.size() + iface;}

  // Backing store of the exported reference interfaces. The base class's own reference_interfaces_
  // must stay empty with the current ros2_control API, so this controller keeps its own.
  std::vector<double> reference_values_;

  std::vector<std::string> joints_;
  std::vector<std::string> interfaces_;
  size_t position_interface_ = 0;
  std::vector<Compensated> compensated_;
  std::vector<pinocchio::Index> joint_idx_q_;  // per joints_ entry, or size_t(-1) if not in the model

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_;

  double max_offset_ = 0.1;
  double offset_slew_rate_ = 0.35;
  double direction_velocity_threshold_ = 0.02;
  std::atomic<bool> enabled_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

}  // namespace so_arm_control

#endif  // SO_ARM_CONTROL__SAG_COMPENSATOR_HPP_
