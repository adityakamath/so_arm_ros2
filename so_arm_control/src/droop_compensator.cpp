#include "so_arm_control/droop_compensator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>

#include "pinocchio/algorithm/rnea.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace so_arm_control
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}

rcl_interfaces::msg::SetParametersResult DroopCompensator::on_parameters_set(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  std::map<std::string, std::vector<double>> tuned;
  for (const auto & p : parameters) {
    const std::string & name = p.get_name();
    if (name == "enabled" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      enabled_ = p.as_bool();
      RCLCPP_INFO(get_node()->get_logger(), "droop compensator %s", enabled_ ? "enabled" : "disabled");
    } else if (
      (name == "k_eff" || name == "friction_offset" || name == "bias" || name == "command_min" ||
      name == "command_max") && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
    {
      tuned[name] = p.as_double_array();
    }
  }
  if (tuned.empty()) {return result;}

  std::lock_guard<std::mutex> lock(tuning_mutex_);
  if (compensated_.empty()) {return result;}  // not configured yet: on_configure reads the values

  // Validate everything before applying anything, so a rejected request changes nothing.
  const size_t count = compensated_.size();
  for (const auto & [name, values] : tuned) {
    if (values.size() != count) {
      result.successful = false;
      result.reason = name + " needs one value per compensated joint (" + std::to_string(count) + ")";
      return result;
    }
    for (const double v : values) {
      if (!std::isfinite(v) || (name == "k_eff" && v <= 0.0)) {
        result.successful = false;
        result.reason = name + (name == "k_eff" ? " must be finite and positive" : " must be finite");
        return result;
      }
    }
  }
  for (size_t k = 0; k < count; ++k) {
    Compensated & c = compensated_[k];
    if (const auto it = tuned.find("k_eff"); it != tuned.end()) {c.k_eff = it->second[k];}
    if (const auto it = tuned.find("friction_offset"); it != tuned.end()) {c.friction_offset = it->second[k];}
    if (const auto it = tuned.find("bias"); it != tuned.end()) {c.bias = it->second[k];}
    if (const auto it = tuned.find("command_min"); it != tuned.end()) {c.command_min = it->second[k];}
    if (const auto it = tuned.find("command_max"); it != tuned.end()) {c.command_max = it->second[k];}
  }
  RCLCPP_INFO(
    get_node()->get_logger(), "droop compensator retuned at runtime (%zu parameter array(s))", tuned.size());
  return result;
}

CallbackReturn DroopCompensator::on_init()
{
  try {
    auto node = get_node();
    node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
    node->declare_parameter<std::vector<std::string>>(
      "interfaces", std::vector<std::string>{"position", "velocity"});
    node->declare_parameter<std::vector<std::string>>("compensated_joints", std::vector<std::string>{});
    node->declare_parameter<std::vector<double>>("k_eff", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("friction_offset", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("bias", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("command_min", std::vector<double>{});
    node->declare_parameter<std::vector<double>>("command_max", std::vector<double>{});
    node->declare_parameter<double>("max_offset", 0.1);
    node->declare_parameter<double>("offset_slew_rate", 0.35);
    node->declare_parameter<double>("direction_velocity_threshold", 0.02);
    node->declare_parameter<bool>("enabled", false);
    // Read-only marker: this controller accepts runtime changes of k_eff, friction_offset, bias,
    // command_min and command_max (on_parameters_set). Tools that retune it check for the marker
    // first, because on a build without it those parameters can be set but have no effect.
    rcl_interfaces::msg::ParameterDescriptor marker;
    marker.read_only = true;
    marker.description = "true: k_eff, friction_offset, bias, command_min and command_max can be changed at runtime";
    node->declare_parameter<bool>("live_reconfigure", true, marker);
    parameter_callback_ = node->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {return on_parameters_set(parameters);});
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration DroopCompensator::command_interface_configuration() const
{
  InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    for (const auto & iface : interfaces_) {
      config.names.push_back(joint + "/" + iface);
    }
  }
  return config;
}

InterfaceConfiguration DroopCompensator::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE, {}};
}

CallbackReturn DroopCompensator::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  joints_ = node->get_parameter("joints").as_string_array();
  interfaces_ = node->get_parameter("interfaces").as_string_array();
  const auto names = node->get_parameter("compensated_joints").as_string_array();
  const auto k_eff = node->get_parameter("k_eff").as_double_array();
  const auto friction = node->get_parameter("friction_offset").as_double_array();
  const auto bias = node->get_parameter("bias").as_double_array();
  const auto cmin = node->get_parameter("command_min").as_double_array();
  const auto cmax = node->get_parameter("command_max").as_double_array();
  max_offset_ = node->get_parameter("max_offset").as_double();
  offset_slew_rate_ = node->get_parameter("offset_slew_rate").as_double();
  direction_velocity_threshold_ = node->get_parameter("direction_velocity_threshold").as_double();
  enabled_ = node->get_parameter("enabled").as_bool();

  if (joints_.empty() || interfaces_.empty()) {
    RCLCPP_ERROR(node->get_logger(), "'joints' and 'interfaces' must not be empty");
    return CallbackReturn::ERROR;
  }
  const auto position = std::find(interfaces_.begin(), interfaces_.end(), "position");
  if (position == interfaces_.end()) {
    RCLCPP_ERROR(node->get_logger(), "'interfaces' must contain 'position'");
    return CallbackReturn::ERROR;
  }
  position_interface_ = static_cast<size_t>(position - interfaces_.begin());
  if (k_eff.size() != names.size() || friction.size() != names.size() || bias.size() != names.size()) {
    RCLCPP_ERROR(node->get_logger(), "k_eff, friction_offset and bias need one value per compensated joint");
    return CallbackReturn::ERROR;
  }
  if ((!cmin.empty() && cmin.size() != names.size()) || (!cmax.empty() && cmax.size() != names.size())) {
    RCLCPP_ERROR(node->get_logger(), "command_min / command_max need one value per compensated joint (or none)");
    return CallbackReturn::ERROR;
  }

  const std::string urdf = get_robot_description();
  if (urdf.empty()) {
    RCLCPP_ERROR(node->get_logger(), "no robot_description available");
    return CallbackReturn::ERROR;
  }
  try {
    model_ = pinocchio::Model();
    pinocchio::urdf::buildModelFromXML(urdf, model_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "cannot build the gravity model from robot_description: %s", e.what());
    return CallbackReturn::ERROR;
  }
  data_ = std::make_unique<pinocchio::Data>(model_);
  q_ = pinocchio::neutral(model_);

  joint_idx_q_.assign(joints_.size(), std::numeric_limits<pinocchio::Index>::max());
  for (size_t j = 0; j < joints_.size(); ++j) {
    if (model_.existJointName(joints_[j])) {
      joint_idx_q_[j] = model_.joints[model_.getJointId(joints_[j])].idx_q();
    }
  }

  // Built aside and swapped in, so a configure that fails halfway leaves the previous state alone
  // (Compensated holds atomics, so it is neither copied nor moved: construct in place).
  std::vector<Compensated> compensated(names.size());
  for (size_t k = 0; k < names.size(); ++k) {
    const auto at = std::find(joints_.begin(), joints_.end(), names[k]);
    if (at == joints_.end() || !model_.existJointName(names[k])) {
      RCLCPP_ERROR(node->get_logger(), "compensated joint '%s' is not in 'joints' or the URDF", names[k].c_str());
      return CallbackReturn::ERROR;
    }
    if (k_eff[k] <= 0.0) {
      RCLCPP_ERROR(node->get_logger(), "k_eff of '%s' must be positive", names[k].c_str());
      return CallbackReturn::ERROR;
    }
    const auto id = model_.getJointId(names[k]);
    Compensated & c = compensated[k];
    c.joint_index = static_cast<size_t>(at - joints_.begin());
    c.idx_v = model_.joints[id].idx_v();
    c.k_eff = k_eff[k];
    c.friction_offset = friction[k];
    c.bias = bias[k];
    c.command_min = cmin.empty() ? model_.lowerPositionLimit[model_.joints[id].idx_q()] : cmin[k];
    c.command_max = cmax.empty() ? model_.upperPositionLimit[model_.joints[id].idx_q()] : cmax[k];
    c.last_reference = kNaN;
    c.direction = 0.0;
    c.offset = 0.0;
  }
  {
    std::lock_guard<std::mutex> lock(tuning_mutex_);
    compensated_.swap(compensated);
  }

  reference_values_.assign(joints_.size() * interfaces_.size(), kNaN);
  return CallbackReturn::SUCCESS;
}

CallbackReturn DroopCompensator::on_activate(const rclcpp_lifecycle::State &)
{
  std::fill(reference_values_.begin(), reference_values_.end(), kNaN);
  for (const auto & handle : reference_handles_) {push_value(handle, kNaN);}
  for (auto & c : compensated_) {
    c.last_reference = kNaN;
    c.direction = 0.0;
    c.offset = 0.0;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DroopCompensator::on_deactivate(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
DroopCompensator::on_export_reference_interfaces_list()
{
  // On Jazzy/Kilted the exported interfaces point into reference_values_, so it must not be
  // resized afterwards. On Lyrical the handles own the values and update() copies them over.
  reference_values_.resize(joints_.size() * interfaces_.size(), kNaN);
  reference_handles_.clear();
  reference_handles_.reserve(reference_values_.size());
  for (size_t j = 0; j < joints_.size(); ++j) {
    for (size_t i = 0; i < interfaces_.size(); ++i) {
      reference_handles_.push_back(make_command_handle(
        std::string(get_node()->get_name()), joints_[j] + "/" + interfaces_[i],
        &reference_values_[ref_index(j, i)]));
      push_value(reference_handles_.back(), kNaN);
    }
  }
  return reference_handles_;
}

bool DroopCompensator::on_set_chained_mode(bool) {return true;}

return_type DroopCompensator::update_reference_from_subscribers(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return return_type::OK;  // references come from the controllers chained in front of this one
}

return_type DroopCompensator::update_and_write_commands(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  // At shutdown the controller manager releases the command interfaces; an update that still runs
  // then must not index them (that aborts the node on a checked standard library).
  if (command_interfaces_.size() < joints_.size() * interfaces_.size()) {return return_type::OK;}
  const double dt = period.seconds();
  const bool enabled = enabled_;
  for (size_t k = 0; k < reference_handles_.size(); ++k) {
    pull_value(reference_handles_[k], reference_values_[k]);
  }

  bool have_pose = false;
  if (enabled) {
    for (size_t j = 0; j < joints_.size(); ++j) {
      const double ref = reference_values_[ref_index(j, position_interface_)];
      if (joint_idx_q_[j] != std::numeric_limits<pinocchio::Index>::max() && std::isfinite(ref)) {
        q_[joint_idx_q_[j]] = ref;
        have_pose = true;
      }
    }
    if (have_pose) {pinocchio::computeGeneralizedGravity(model_, *data_, q_);}
  }

  for (auto & c : compensated_) {
    const double ref = reference_values_[ref_index(c.joint_index, position_interface_)];
    if (!std::isfinite(ref)) {continue;}

    if (std::isfinite(c.last_reference) && dt > 0.0 &&
      std::abs(ref - c.last_reference) > direction_velocity_threshold_ * dt)
    {
      c.direction = ref > c.last_reference ? 1.0 : -1.0;
    }
    c.last_reference = ref;

    double target = 0.0;
    if (enabled && have_pose) {
      // One read of each tuning value per cycle: they can be retuned at runtime from another thread.
      const double k_eff = c.k_eff;
      const double friction_offset = c.friction_offset;
      const double bias = c.bias;
      const double command_min = c.command_min;
      const double command_max = c.command_max;
      target = data_->g[c.idx_v] / k_eff + c.direction * friction_offset - bias;
      // Stay inside the command range (a reference already outside it gets no offset), then the cap.
      const double lo = std::min(command_min - ref, 0.0);
      const double hi = std::max(command_max - ref, 0.0);
      target = std::clamp(target, std::max(lo, -max_offset_), std::min(hi, max_offset_));
    }
    const double step = offset_slew_rate_ * dt;
    c.offset += std::clamp(target - c.offset, -step, step);
  }

  size_t index = 0;
  for (size_t j = 0; j < joints_.size(); ++j) {
    for (size_t i = 0; i < interfaces_.size(); ++i, ++index) {
      double value = reference_values_[ref_index(j, i)];
      if (!std::isfinite(value)) {continue;}
      if (i == position_interface_) {
        for (const auto & c : compensated_) {
          if (c.joint_index == j) {value += c.offset;}
        }
      }
      if (index >= command_interfaces_.size()) {return return_type::OK;}
      (void)command_interfaces_[index].set_value(value);
    }
  }
  return return_type::OK;
}

}  // namespace so_arm_control

PLUGINLIB_EXPORT_CLASS(so_arm_control::DroopCompensator, controller_interface::ChainableControllerInterface)
