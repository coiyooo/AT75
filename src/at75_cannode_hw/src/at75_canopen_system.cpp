#include "at75_cannode_hw/at75_canopen_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include "eu_canopen.h"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace at75_cannode_hw
{
namespace
{

rclcpp::Logger logger()
{
  return rclcpp::get_logger("AT75CanopenSystem");
}

std::vector<double> parse_number_list(const std::string & text)
{
  std::vector<double> values;
  const std::regex number_re(R"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)");
  auto begin = std::sregex_iterator(text.begin(), text.end(), number_re);
  auto end = std::sregex_iterator();
  for (auto it = begin; it != end; ++it)
  {
    values.push_back(std::stod(it->str()));
  }
  return values;
}

bool parse_bool(const std::string & text, bool fallback)
{
  std::string s = text;
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  if (s == "true" || s == "1" || s == "yes" || s == "on") return true;
  if (s == "false" || s == "0" || s == "no" || s == "off") return false;
  return fallback;
}

canopen_Baudrate to_canopen_baudrate(int kbps)
{
  switch (kbps)
  {
    case 10: return canopen_Baudrate_10;
    case 20: return canopen_Baudrate_20;
    case 50: return canopen_Baudrate_50;
    case 100: return canopen_Baudrate_100;
    case 250: return canopen_Baudrate_250;
    case 500: return canopen_Baudrate_500;
    case 800: return canopen_Baudrate_800;
    case 1000:
    default: return canopen_Baudrate_1000;
  }
}

bool check_canopen(int ret, const std::string & what, int id = -1)
{
  if (ret == CANOPEN_SUCCESS)
  {
    return true;
  }
  if (id >= 0)
  {
    RCLCPP_ERROR(logger(), "%s failed, id=%d, ret=%d", what.c_str(), id, ret);
  }
  else
  {
    RCLCPP_ERROR(logger(), "%s failed, ret=%d", what.c_str(), ret);
  }
  return false;
}

}  // namespace

AT75CanopenSystem::~AT75CanopenSystem()
{
  if (sdk_opened_)
  {
    disable_motors_();
    canopen_freeDLL(dev_index_);
    sdk_opened_ = false;
  }
}

hardware_interface::CallbackReturn AT75CanopenSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != NUM_JOINTS)
  {
    RCLCPP_ERROR(logger(), "Expected %zu joints, but got %zu joints.", NUM_JOINTS, info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & hp = info_.hardware_parameters;
  if (hp.count("can_interface")) can_interface_ = hp.at("can_interface");
  if (hp.count("control_mode")) control_mode_ = hp.at("control_mode");
  if (hp.count("dev_index")) dev_index_ = static_cast<uint8_t>(std::stoi(hp.at("dev_index")));
  if (hp.count("baudrate_kbps")) baudrate_kbps_ = std::stoi(hp.at("baudrate_kbps"));
  if (hp.count("cycle_ms")) cycle_ms_ = std::stoi(hp.at("cycle_ms"));
  if (hp.count("report_ms")) report_ms_ = std::stoi(hp.at("report_ms"));
  if (hp.count("sync")) sync_ = parse_bool(hp.at("sync"), sync_);
  if (hp.count("max_position_step_rad")) max_position_step_rad_ = std::stod(hp.at("max_position_step_rad"));

  auto fill_int_array = [](auto & array, const std::vector<double> & values) {
    for (size_t i = 0; i < array.size() && i < values.size(); ++i)
    {
      array[i] = static_cast<typename std::remove_reference<decltype(array[i])>::type>(std::llround(values[i]));
    }
  };
  auto fill_double_array = [](auto & array, const std::vector<double> & values) {
    for (size_t i = 0; i < array.size() && i < values.size(); ++i)
    {
      array[i] = values[i];
    }
  };

  // 兼容当前 xacro 中把数组放在 <hardware><param> 里的写法
  if (hp.count("node_ids")) fill_int_array(node_ids_, parse_number_list(hp.at("node_ids")));
  if (hp.count("signs")) fill_int_array(signs_, parse_number_list(hp.at("signs")));
  if (hp.count("zero_plus")) fill_int_array(zero_plus_, parse_number_list(hp.at("zero_plus")));
  if (hp.count("counts_per_rad")) fill_double_array(counts_per_rad_, parse_number_list(hp.at("counts_per_rad")));

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    const auto & joint = info_.joints[i];

    // 也兼容将参数写在每个 joint 里的方式
    if (joint.parameters.count("node_id")) node_ids_[i] = std::stoi(joint.parameters.at("node_id"));
    if (joint.parameters.count("counts_per_rad")) counts_per_rad_[i] = std::stod(joint.parameters.at("counts_per_rad"));
    if (joint.parameters.count("zero_plus")) zero_plus_[i] = std::stoi(joint.parameters.at("zero_plus"));
    if (joint.parameters.count("sign")) signs_[i] = std::stoi(joint.parameters.at("sign"));

    double initial_position = 0.0;
    for (const auto & state_if : joint.state_interfaces)
    {
      if (state_if.name == hardware_interface::HW_IF_POSITION &&
          state_if.parameters.count("initial_value"))
      {
        initial_position = std::stod(state_if.parameters.at("initial_value"));
      }
    }

    hw_positions_[i] = initial_position;
    hw_velocities_[i] = 0.0;
    hw_commands_[i] = initial_position;
    last_positions_[i] = initial_position;
    last_raw_positions_[i] = rad_to_raw_(i, initial_position);
    last_sent_raw_positions_[i] = last_raw_positions_[i];
  }

  if (control_mode_ != "csp")
  {
    RCLCPP_ERROR(logger(), "Only control_mode=csp is implemented now, got: %s", control_mode_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    logger(),
    "Initialized AT75 CSP hardware: dev_index=%u, can_interface=%s, baud=%d kbps, cycle=%d ms, report=%d ms, sync=%s",
    static_cast<unsigned>(dev_index_), can_interface_.c_str(), baudrate_kbps_, cycle_ms_, report_ms_, sync_ ? "true" : "false");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> AT75CanopenSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> AT75CanopenSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn AT75CanopenSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (sdk_opened_)
  {
    canopen_freeDLL(dev_index_);
    sdk_opened_ = false;
  }

  if (!check_canopen(
        canopen_initDLL(canopen_DeviceType_Canable, dev_index_, to_canopen_baudrate(baudrate_kbps_)),
        "canopen_initDLL"))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  sdk_opened_ = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // 可选：打开后先整体进入预操作/复位，再配置 PDO
  check_canopen(canopen_setNodeState(dev_index_, 0, canopen_NMTState_Enter_PreOperational), "NMT pre-operational all");
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  if (!configure_tpdo_feedback_()) return hardware_interface::CallbackReturn::ERROR;
  if (!configure_csp_rpdo_()) return hardware_interface::CallbackReturn::ERROR;

  // 配好 PDO 后启动节点
  if (!check_canopen(canopen_setNodeState(dev_index_, 0, canopen_NMTState_Start_Node), "NMT start all"))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  RCLCPP_INFO(logger(), "Configured AT75 CANopen CSP PDO mapping.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AT75CanopenSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!sdk_opened_)
  {
    RCLCPP_ERROR(logger(), "SDK is not opened. on_configure() must succeed before activation.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 激活时先读真实当前位置，避免一上来从 0 rad 突跳
  if (!read_actual_positions_sdo_())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    hw_commands_[i] = hw_positions_[i];
    last_positions_[i] = hw_positions_[i];
    last_sent_raw_positions_[i] = last_raw_positions_[i];
  }

  if (!enable_motors_())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  active_ = true;
  RCLCPP_INFO(logger(), "Activated AT75 CANopen CSP hardware. Commands are initialized to actual joint positions.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AT75CanopenSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  disable_motors_();
  RCLCPP_INFO(logger(), "Deactivated AT75 CANopen CSP hardware.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type AT75CanopenSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  double dt = period.seconds();
  if (dt <= 0.0) dt = 0.01;

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    last_positions_[i] = hw_positions_[i];

    hint32 raw_pos = 0;
    const int ret = canopen_getLocalMutiMotorPos(static_cast<huint16>(i), &raw_pos);
    if (ret == CANOPEN_SUCCESS)
    {
      last_raw_positions_[i] = static_cast<int32_t>(raw_pos);
      hw_positions_[i] = raw_to_rad_(i, last_raw_positions_[i]);
    }
    // 如果本周期还没有新的 TPDO，本周期保留上一帧位置，不在 100Hz read 中刷屏报错

    hw_velocities_[i] = (hw_positions_[i] - last_positions_[i]) / dt;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type AT75CanopenSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_)
  {
    return hardware_interface::return_type::OK;
  }

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    double cmd_rad = hw_commands_[i];
    if (!std::isfinite(cmd_rad))
    {
      cmd_rad = hw_positions_[i];
    }

    int32_t target_raw = rad_to_raw_(i, cmd_rad);

    // 第一版先加一个很保守的 raw 限幅，防止 MoveIt/初值错误造成瞬间大跳
    if (max_position_step_rad_ > 0.0)
    {
      const int32_t max_step_raw = static_cast<int32_t>(std::llround(
        std::abs(max_position_step_rad_ * counts_per_rad_[i])));
      const int32_t last_raw = last_sent_raw_positions_[i];
      if (target_raw > last_raw + max_step_raw) target_raw = last_raw + max_step_raw;
      if (target_raw < last_raw - max_step_raw) target_raw = last_raw - max_step_raw;
    }

    if (!send_target_position_(i, target_raw))
    {
      return hardware_interface::return_type::ERROR;
    }
    last_sent_raw_positions_[i] = target_raw;
  }

  if (sync_ && !send_sync_())
  {
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

bool AT75CanopenSystem::configure_tpdo_feedback_()
{
  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    const int id = node_ids_[i];

    // 先关闭电机侧 TPDO1：COB-ID 最高位置 1
    if (!check_canopen(canopen_setTPDOCobId(dev_index_, id, 0, (0x80u << 24) + 0x180 + id), "disable TPDO1", id)) return false;
    if (!check_canopen(canopen_setTPDOTransmitType(dev_index_, id, 0, 0xFF), "set TPDO1 type", id)) return false;
    if (!check_canopen(canopen_setTPDOEventTimer(dev_index_, id, 0, static_cast<huint16>(report_ms_)), "set TPDO1 event timer", id)) return false;

    // 本地 RPDO 用来接收 0x180+id，并映射到 SDK 的 local multi motor 缓存
    const huint16 local_index = static_cast<huint16>(i);
    check_canopen(canopen_setLocalRPDOCobId(local_index, (0x80u << 24) + 0x180 + id), "disable local RPDO");
    check_canopen(canopen_setLocalRPDOMaxMappedCount(local_index, 0), "clear local RPDO map");
    check_canopen(canopen_setLocalRPDOTransmitType(local_index, 0xFF), "set local RPDO type");
    check_canopen(canopen_setLocalRPDOInhibitTime(local_index, 0), "set local RPDO inhibit");
    check_canopen(canopen_setLocalRPDOEventTimer(local_index, static_cast<huint16>(report_ms_)), "set local RPDO timer");
    check_canopen(canopen_setLocalRPDOSYNCStartValue(local_index, 0), "set local RPDO sync start");
    check_canopen(canopen_setLocalRPDOMapped(local_index, 0, (0x5000u << 16) + ((0x1u + i) << 8) + 0x20), "map local motor pos");
    check_canopen(canopen_setLocalRPDOMapped(local_index, 1, (0x5002u << 16) + ((0x1u + i) << 8) + 0x10), "map local motor torque");
    check_canopen(canopen_setLocalRPDOMaxMappedCount(local_index, 2), "enable local RPDO map");
    check_canopen(canopen_setLocalRPDOCobId(local_index, 0x180 + id), "enable local RPDO");

    // 电机侧 TPDO1: Actual Position 0x6064/32bit + Actual Torque 0x6077/16bit
    if (!check_canopen(canopen_setTPDOMapped(dev_index_, id, 0, 0, (0x6064u << 16) + 0x20), "map TPDO actual pos", id)) return false;
    if (!check_canopen(canopen_setTPDOMapped(dev_index_, id, 0, 1, (0x6077u << 16) + 0x10), "map TPDO actual torque", id)) return false;
    if (!check_canopen(canopen_setTPDOMaxMappedCount(dev_index_, id, 0, 2), "enable TPDO map", id)) return false;
    if (!check_canopen(canopen_setTPDOCobId(dev_index_, id, 0, 0x180 + id), "enable TPDO1", id)) return false;
  }
  return true;
}

bool AT75CanopenSystem::configure_csp_rpdo_()
{
  const huint8 type = sync_ ? 0x01 : 0xFF;

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    const int id = node_ids_[i];

    if (!check_canopen(canopen_setOperateMode(dev_index_, id, canopen_OperateMode_CyclicSyncPosition), "set CSP mode", id)) return false;
    if (!check_canopen(canopen_setInterpolationTimePeriodValue(dev_index_, id, static_cast<huint8>(cycle_ms_)), "set interpolation period", id)) return false;
    if (!check_canopen(canopen_setSyncCounter(dev_index_, id, 0), "set sync counter", id)) return false;

    // RxPDO1: host -> drive, 0x200+id, 映射 Target Position 0x607A/32bit
    if (!check_canopen(canopen_setRPDOCobId(dev_index_, id, 0, (0x80u << 24) + 0x200 + id), "disable RPDO1", id)) return false;
    if (!check_canopen(canopen_setRPDOMaxMappedCount(dev_index_, id, 0, 0), "clear RPDO map", id)) return false;
    if (!check_canopen(canopen_setRPDOTransmitType(dev_index_, id, 0, type), "set RPDO type", id)) return false;
    if (!check_canopen(canopen_setRPDOMapped(dev_index_, id, 0, 0, (0x607Au << 16) + 0x20), "map RPDO target pos", id)) return false;
    if (!check_canopen(canopen_setRPDOMaxMappedCount(dev_index_, id, 0, 1), "enable RPDO map", id)) return false;
    if (!check_canopen(canopen_setRPDOCobId(dev_index_, id, 0, 0x200 + id), "enable RPDO1", id)) return false;
  }
  return true;
}

bool AT75CanopenSystem::read_actual_positions_sdo_()
{
  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    const int id = node_ids_[i];
    hint32 raw = 0;
    if (!check_canopen(canopen_getActualPos(dev_index_, id, &raw), "get actual position", id))
    {
      return false;
    }
    last_raw_positions_[i] = static_cast<int32_t>(raw);
    last_sent_raw_positions_[i] = last_raw_positions_[i];
    hw_positions_[i] = raw_to_rad_(i, last_raw_positions_[i]);
  }
  return true;
}

bool AT75CanopenSystem::enable_motors_()
{
  for (int cw : {0x06, 0x07, 0x0F})
  {
    for (size_t i = 0; i < NUM_JOINTS; ++i)
    {
      const int id = node_ids_[i];
      if (!check_canopen(canopen_setControlword(dev_index_, id, static_cast<huint16>(cw)), "set controlword", id))
      {
        return false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

bool AT75CanopenSystem::disable_motors_()
{
  if (!sdk_opened_) return true;
  bool ok = true;
  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    const int id = node_ids_[i];
    ok = check_canopen(canopen_setControlword(dev_index_, id, 0x07), "disable operation", id) && ok;
  }
  return ok;
}

bool AT75CanopenSystem::send_target_position_(size_t joint_index, int32_t raw_position)
{
  const int id = node_ids_[joint_index];
  huint8 data[4];
  const uint32_t u = static_cast<uint32_t>(raw_position);
  data[0] = static_cast<huint8>(u & 0xFF);
  data[1] = static_cast<huint8>((u >> 8) & 0xFF);
  data[2] = static_cast<huint8>((u >> 16) & 0xFF);
  data[3] = static_cast<huint8>((u >> 24) & 0xFF);
  return check_canopen(canopen_writeCanData(dev_index_, static_cast<huint16>(0x200 + id), data, 4), "write target position PDO", id);
}

bool AT75CanopenSystem::send_sync_()
{
  static const huint8 data[1] = {0};
  return check_canopen(canopen_writeCanData(dev_index_, 0x80, data, 1), "write SYNC");
}

int32_t AT75CanopenSystem::rad_to_raw_(size_t joint_index, double rad) const
{
  const double raw = static_cast<double>(zero_plus_[joint_index]) +
    static_cast<double>(signs_[joint_index]) * rad * counts_per_rad_[joint_index];

  const double clamped = std::max(
    static_cast<double>(std::numeric_limits<int32_t>::min()),
    std::min(static_cast<double>(std::numeric_limits<int32_t>::max()), raw));
  return static_cast<int32_t>(std::llround(clamped));
}

double AT75CanopenSystem::raw_to_rad_(size_t joint_index, int32_t raw) const
{
  if (std::abs(counts_per_rad_[joint_index]) < 1e-9)
  {
    return 0.0;
  }
  return static_cast<double>(signs_[joint_index]) *
    (static_cast<double>(raw) - static_cast<double>(zero_plus_[joint_index])) /
    counts_per_rad_[joint_index];
}

}  // namespace at75_cannode_hw

PLUGINLIB_EXPORT_CLASS(
  at75_cannode_hw::AT75CanopenSystem,
  hardware_interface::SystemInterface)
