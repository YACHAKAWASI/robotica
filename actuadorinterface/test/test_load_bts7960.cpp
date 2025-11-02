#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <hardware_interface/actuator_interface.hpp>

TEST(PluginLoad, CanLoadBTS7960)
{
  pluginlib::ClassLoader<hardware_interface::ActuatorInterface> loader(
    "hardware_interface", "hardware_interface::ActuatorInterface");
  auto instance = loader.createSharedInstance("actuadorinterface/BTS7960Actuator");
  ASSERT_TRUE(instance != nullptr);
}
