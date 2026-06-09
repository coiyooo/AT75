#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace at75_cannode_hw
{

class AT75CanopenSystem : public hardware_interface::SystemInterface
{
public:
  ~AT75CanopenSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  static constexpr size_t NUM_JOINTS = 7;

  bool configure_tpdo_feedback_();
  bool configure_csp_rpdo_();
  bool read_actual_positions_sdo_();
  bool enable_motors_();
  bool disable_motors_();
  bool send_target_position_(size_t joint_index, int32_t raw_position);
  bool send_sync_();

  int32_t rad_to_raw_(size_t joint_index, double rad) const;
  double raw_to_rad_(size_t joint_index, int32_t raw) const;

  std::string can_interface_ = "can0";  // 仅用于日志/配置说明；SDK 按 dev_index 打开 SocketCAN/CANable
  std::string control_mode_ = "csp";

  uint8_t dev_index_ = 0;
  int baudrate_kbps_ = 1000;
  int cycle_ms_ = 10;
  int report_ms_ = 20;
  bool sync_ = true;
  double max_position_step_rad_ = 0.05;  // 每个 ros2_control 周期最大位置跳变，先保守

  std::array<double, NUM_JOINTS> hw_positions_{};
  std::array<double, NUM_JOINTS> hw_velocities_{};
  std::array<double, NUM_JOINTS> hw_commands_{};
  std::array<double, NUM_JOINTS> last_positions_{};

  std::array<int, NUM_JOINTS> node_ids_{1, 2, 3, 4, 5, 6, 7};
  std::array<double, NUM_JOINTS> counts_per_rad_{
    100000.0, 100000.0, 100000.0, 100000.0, 100000.0, 100000.0, 100000.0
  };
  std::array<int32_t, NUM_JOINTS> zero_plus_{0, 0, 0, 0, 0, 0, 0};
  std::array<int, NUM_JOINTS> signs_{1, 1, 1, 1, 1, 1, 1};
  std::array<int32_t, NUM_JOINTS> last_raw_positions_{0, 0, 0, 0, 0, 0, 0};
  std::array<int32_t, NUM_JOINTS> last_sent_raw_positions_{0, 0, 0, 0, 0, 0, 0};

  bool sdk_opened_ = false;
  bool active_ = false;
};

}  // namespace at75_cannode_hw
