#ifndef ACTUADORINTERFACE_BTS7960_ACTUATOR_HPP_
#define ACTUADORINTERFACE_BTS7960_ACTUATOR_HPP_

#include <memory>
#include <string>
#include <vector>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <hardware_interface/actuator_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/handle.hpp>

namespace actuadorinterface
{

class BTS7960Actuator final
  : public hardware_interface::ActuatorInterface
{
public:
  BTS7960Actuator() = default;

  // Ciclo de vida
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  // Interfaces
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  // Bucle RT
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Parámetros (GPIO5,6,12; 20 kHz)
  int gpio_lpwm_{5};
  int gpio_rpwm_{6};
  int gpio_pwm_{12};
  int pwm_freq_{20000};
  double cmd_vel_{0.0};      // [-1..1]
  double state_vel_{0.0};    // demo sin encoder
  double deadband_{0.02};

  bool pigpio_ready_{false};

  // Helpers
  bool hw_init_();
  void hw_stop_() noexcept;
  void apply_command_(double u) noexcept;  // [-1..1]
};

}  // namespace actuadorinterface

#endif  // ACTUADORINTERFACE_BTS7960_ACTUATOR_HPP_
