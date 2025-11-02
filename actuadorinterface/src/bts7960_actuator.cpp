#include "actuadorinterface/bts7960_actuator.hpp"

#include <pluginlib/class_list_macros.hpp>

// pigpio C API (modo directo: requiere root y pigpiod APAGADO)
extern "C" {
#include <pigpio.h>
}

#include <algorithm>
#include <cmath>

using rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;

namespace actuadorinterface
{

hardware_interface::CallbackReturn
BTS7960Actuator::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::ActuatorInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Leer parámetros de URDF (obligatorios)
  try {
    gpio_lpwm_ = std::stoi(info.hardware_parameters.at("gpio_lpwm"));
    gpio_rpwm_ = std::stoi(info.hardware_parameters.at("gpio_rpwm"));
    gpio_pwm_  = std::stoi(info.hardware_parameters.at("gpio_pwm"));       // usaremos como ENABLE
    pwm_freq_  = std::stoi(info.hardware_parameters.at("pwm_frequency"));  // Hz
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("BTS7960Actuator"),
                 "Faltan parámetros gpio_lpwm/gpio_rpwm/gpio_pwm/pwm_frequency en URDF.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_configure(const rclcpp_lifecycle::State &)
{
  if (!hw_init_()) {
    RCLCPP_ERROR(rclcpp::get_logger("BTS7960Actuator"), "No se pudo inicializar pigpio");
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_cleanup(const rclcpp_lifecycle::State &)
{
  hw_stop_();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_activate(const rclcpp_lifecycle::State &)
{
  cmd_vel_ = 0.0;
  apply_command_(0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_deactivate(const rclcpp_lifecycle::State &)
{
  apply_command_(0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_shutdown(const rclcpp_lifecycle::State &)
{
  apply_command_(0.0);
  hw_stop_();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BTS7960Actuator::on_error(const rclcpp_lifecycle::State &)
{
  apply_command_(0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
BTS7960Actuator::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;
  si.emplace_back(hardware_interface::StateInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &state_vel_));
  return si;
}

std::vector<hardware_interface::CommandInterface>
BTS7960Actuator::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;
  ci.emplace_back(hardware_interface::CommandInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_));
  return ci;
}

hardware_interface::return_type
BTS7960Actuator::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  state_vel_ = cmd_vel_;  // sin encoder: eco del setpoint
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
BTS7960Actuator::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  double u = std::clamp(cmd_vel_, -1.0, 1.0);
  if (std::abs(u) < deadband_) u = 0.0;
  apply_command_(u);
  return hardware_interface::return_type::OK;
}

bool BTS7960Actuator::hw_init_()
{
  if (pigpio_ready_) return true;

  // Inicializa pigpio (API directa) → requiere root, y que NO esté corriendo pigpiod.
  if (gpioInitialise() < 0) return false;

  // LPWM / RPWM como salidas PWM (usaremos PWM en estos pines)
  gpioSetMode(gpio_lpwm_, PI_OUTPUT);
  gpioSetMode(gpio_rpwm_, PI_OUTPUT);
  gpioSetPWMfrequency(gpio_lpwm_, pwm_freq_);
  gpioSetPWMfrequency(gpio_rpwm_, pwm_freq_);
  gpioSetPWMrange(gpio_lpwm_, 255);
  gpioSetPWMrange(gpio_rpwm_, 255);

  // gpio_pwm_ se usa como ENABLE digital del puente H
  gpioSetMode(gpio_pwm_, PI_OUTPUT);
  gpioWrite(gpio_pwm_, 0);  // deshabilitado al inicio

  // Estado inicial de PWM
  gpioPWM(gpio_lpwm_, 0);
  gpioPWM(gpio_rpwm_, 0);

  pigpio_ready_ = true;
  return true;
}

void BTS7960Actuator::hw_stop_() noexcept
{
  if (!pigpio_ready_) return;
  try {
    // Apaga PWM y deshabilita el puente
    gpioPWM(gpio_lpwm_, 0);
    gpioPWM(gpio_rpwm_, 0);
    gpioWrite(gpio_pwm_, 0);
    gpioTerminate();
  } catch (...) {}
  pigpio_ready_ = false;
}

void BTS7960Actuator::apply_command_(double u) noexcept
{
  if (!pigpio_ready_) return;

  // Duty 0..255
  unsigned duty = static_cast<unsigned>(std::round(std::abs(u) * 255.0));

  if (duty == 0)
  {
    // Paro total
    gpioPWM(gpio_lpwm_, 0);
    gpioPWM(gpio_rpwm_, 0);
    gpioWrite(gpio_pwm_, 0);   // deshabilita puente
    return;
  }

  // Habilita puente
  gpioWrite(gpio_pwm_, 1);

  if (u > 0.0)
  {
    // Adelante: PWM en LPWM, RPWM a 0
    gpioPWM(gpio_lpwm_, duty);
    gpioPWM(gpio_rpwm_, 0);
  }
  else
  {
    // Atrás: PWM en RPWM, LPWM a 0
    gpioPWM(gpio_lpwm_, 0);
    gpioPWM(gpio_rpwm_, duty);
  }
}

}  // namespace actuadorinterface

PLUGINLIB_EXPORT_CLASS(actuadorinterface::BTS7960Actuator, hardware_interface::ActuatorInterface)
