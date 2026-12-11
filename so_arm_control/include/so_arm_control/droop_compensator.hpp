// Chainable ros2_control controller that adds the arm's gravity droop to position commands.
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
#ifndef SO_ARM_CONTROL__DROOP_COMPENSATOR_HPP_
#define SO_ARM_CONTROL__DROOP_COMPENSATOR_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/model.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace so_arm_control
{

// Jazzy and Kilted build a CommandInterface around a caller-owned double. Lyrical removed that
// constructor: a handle owns its value and is built from an InterfaceDescription. The helpers
// below hide the difference; `value` is only aliased by the pointer constructor, so on Lyrical
// the caller's copy is kept in step with push_value / pull_value.
template<typename Handle = hardware_interface::CommandInterface>
std::shared_ptr<Handle> make_command_handle(
  const std::string & prefix, const std::string & name, double * value)
{
  if constexpr (std::is_constructible_v<Handle, std::string, std::string, double *>) {
    return std::make_shared<Handle>(prefix, name, value);
  } else {
    hardware_interface::InterfaceInfo info{};  // size and enable_limits have no default
    info.name = name;
    return std::make_shared<Handle>(hardware_interface::InterfaceDescription(prefix, info));
  }
}

// handle -> value (no-op where the handle already points at value).
template<typename Handle>
void pull_value(const std::shared_ptr<Handle> & handle, double & value)
{
  if constexpr (!std::is_constructible_v<Handle, std::string, std::string, double *>) {
    if (const auto v = handle->template get_optional<double>()) {value = *v;}
  }
}

// value -> handle (no-op where the handle already points at value).
template<typename Handle>
void push_value(const std::shared_ptr<Handle> & handle, double value)
{
  if constexpr (!std::is_constructible_v<Handle, std::string, std::string, double *>) {
    (void)handle->set_value(value);
  }
}

class DroopCompensator : public controller_interface::ChainableControllerInterface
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
    size_t joint_index = 0;  // into joints_
    pinocchio::Index idx_v = 0;
    // The five tuning values can be changed at runtime (on_parameters_set, parameter service
    // thread) while update_and_write_commands reads them in the real-time loop, hence atomic.
    std::atomic<double> k_eff{1.0};
    std::atomic<double> friction_offset{0.0};
    std::atomic<double> bias{0.0};
    std::atomic<double> command_min{0.0};
    std::atomic<double> command_max{0.0};
    double last_reference = 0.0;
    double direction = 0.0;
    double offset = 0.0;
  };

  // Validates and applies a runtime change of `enabled` and of the per-joint tuning arrays
  // (k_eff, friction_offset, bias, command_min, command_max). Before the first configure the
  // arrays are accepted untouched: on_configure reads them.
  rcl_interfaces::msg::SetParametersResult on_parameters_set(const std::vector<rclcpp::Parameter> & parameters);

  size_t ref_index(size_t joint, size_t iface) const {return joint * interfaces_.size() + iface;}

  // Backing store of the exported reference interfaces. The base class's own reference_interfaces_
  // must stay empty with the current ros2_control API, so this controller keeps its own.
  std::vector<double> reference_values_;
  // The exported handles; on Lyrical they hold the values (see pull_value / push_value).
  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_handles_;

  std::vector<std::string> joints_;
  std::vector<std::string> interfaces_;
  size_t position_interface_ = 0;
  std::vector<Compensated> compensated_;
  // Held while compensated_ is rebuilt (on_configure) and while on_parameters_set writes into it.
  // The real-time update loop never takes it: it only reads the atomics above.
  std::mutex tuning_mutex_;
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

#endif  // SO_ARM_CONTROL__DROOP_COMPENSATOR_HPP_
