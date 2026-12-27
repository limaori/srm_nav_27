#include "referee_2027.hpp"
#include "srm27_nav_protocol.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>

#include "crc_func.h"
#include "packet_typedef.hpp"

// 发送线程与 cmd_vel 回调之间共享发送状态的互斥量
std::mutex send_mutex_;

#define USB_NOT_OK_SLEEP_TIME 1000   // (ms)
#define USB_PROTECT_SLEEP_TIME 1000  // (ms)

namespace srm27_nav_protocol
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kPassageYawTolerance =
  srm27_minco_interfaces::msg::PassageHeading::YAW_TOLERANCE_RAD;

// 把角度折算到 (-π, π]。
// 关节角在 ±π 处会整圈跳变，直接下发会让 TF 跳一整圈、yaw 差分出尖峰，
// 所以发出去之前一定先归一化。
// 注意区间是 (-π, π] 而不是 [-π, π)：-π 落到 +π，避免出现两个等价的端点。
double wrapToPi(double angle)
{
  double wrapped = std::fmod(angle, 2.0 * kPi);
  if (wrapped < 0.0) {
    wrapped += 2.0 * kPi;  // [0, 2π)
  }
  return wrapped > kPi ? wrapped - 2.0 * kPi : wrapped;
}
}  // namespace

Srm27NavProtocolNode::Srm27NavProtocolNode(const rclcpp::NodeOptions & options)
: Node("Srm27NavProtocolNode", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start Srm27NavProtocolNode!");

  getParams();
  passage_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  passage_tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*passage_tf_buffer_, this, true);
  createPublisher();
  createSubscription();

  serial_port_protect_thread_ = std::thread(&Srm27NavProtocolNode::serialPortProtect, this);
  receive_thread_ = std::thread(&Srm27NavProtocolNode::receiveData, this);
  send_thread_ = std::thread(&Srm27NavProtocolNode::sendData, this);

  // 启动时把"接收侧到底在发什么"打出来：现场排查时这一行比翻文档快。
  if (publish_chassis_speed_) {
    RCLCPP_INFO(
      get_logger(),
      "接收侧 0x0010 底盘速度反馈 -> [%s](TwistStamped, frame_id=%s, vx/vy 云台系 + wz 底盘), "
      "[%s](Float32, 底盘相对云台, 度) 与 [%s](Float32, gimbal_yaw_joint, 弧度, sign=%+.1f)，"
      "[%s](TwistStamped, 云台陀螺仪 yaw 转速, 旧帧 16 字节时不发); 失联门限 %.2f s",
      chassis_speed_topic_.c_str(), chassis_speed_frame_.c_str(),
      chassis_to_gimbal_yaw_topic_.c_str(), gimbal_joint_topic_.c_str(), gimbal_joint_sign_,
      gimbal_yaw_rate_topic_.c_str(), chassis_speed_timeout_sec_);
  } else {
    RCLCPP_INFO(
      get_logger(), "接收侧 0x0010 底盘速度反馈: 已关闭 (publish_chassis_speed=false)");
  }
}

Srm27NavProtocolNode::~Srm27NavProtocolNode()
{
  // 注意顺序: 必须先 join 发送线程 —— 它退出前会补发零速帧 (协议 §6.3),
  // 而这需要串口还开着。端口在下面所有线程 join 完之后才 close。
  if (send_thread_.joinable()) send_thread_.join();
  if (receive_thread_.joinable()) receive_thread_.join();
  if (serial_port_protect_thread_.joinable()) serial_port_protect_thread_.join();
  if (serial_driver_->port()->is_open()) serial_driver_->port()->close();
  if (owned_ctx_) owned_ctx_->waitForExit();
}

void Srm27NavProtocolNode::createPublisher()
{
  passage_feedback_pub_ = create_publisher<srm27_minco_interfaces::msg::PassageHeadingFeedback>(
    "passage/heading_feedback", 1);
  event_data_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::EventData>("referee/event_data", 10);
  sefdefined_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::Sefdefined>("/srm/sefdefined", 10);
  // all_robot_hp_pub_ = this->create_publisher<rm_decision_interfaces::msg::AllyRobotHP>("referee/ally_robot_hp", 10);
  all_robot_hp_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::AllyRobotHP>("referee/ally_robot_hp", 10);
  game_status_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::GameStatus>("referee/game_status", 10);
  ground_robot_position_pub_ = this->create_publisher<rm_decision_interfaces::msg::GroundRobotPosition>(
    "referee/ground_robot_position", 10);
  rfid_status_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::RfidStatus>("referee/rfid_status", 10);
  robot_status_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::RobotStatus>("referee/robot_status", 10);
  projectile_allowance_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::ProjectileAllowance>("referee/projectile_allowance", 10);
  switch_position_pub_ =
    this->create_publisher<rm_decision_interfaces::msg::SwitchPosition>("referee/switch_position", 10);

  // 0x0010 底盘速度反馈。**不受 referee 相关开关影响**：它来自底盘，不是裁判系统。
  // 队列深度 1：这是"最新观测值"，积压旧值没有意义（消费方要的是当前速度）。
  chassis_speed_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    chassis_speed_topic_, rclcpp::QoS(1));
  chassis_to_gimbal_yaw_pub_ = this->create_publisher<std_msgs::msg::Float32>(
    chassis_to_gimbal_yaw_topic_, rclcpp::QoS(1));
  // 云台关节角：gimbal_joint_state_relay 的 float32 模式直接订这条（云台相对底盘、弧度）。
  gimbal_joint_pub_ = this->create_publisher<std_msgs::msg::Float32>(
    gimbal_joint_topic_, rclcpp::QoS(1));
  // 2026-11-08（方案 §4.4.1）：云台陀螺仪 yaw 转速。TwistStamped + angular.z，
  // stamp = 收到串口帧的时刻（帧里没有时间字段）。旧帧（data_length=16）不发。
  gimbal_yaw_rate_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    gimbal_yaw_rate_topic_, rclcpp::QoS(1));
}

void Srm27NavProtocolNode::createSubscription()
{
  passage_heading_sub_ = create_subscription<srm27_minco_interfaces::msg::PassageHeading>(
    "passage/heading_request", 1,
    [this](srm27_minco_interfaces::msg::PassageHeading::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(send_mutex_);
      const bool changed = msg->request_id != passage_heading_.request_id ||
        msg->enabled != passage_heading_.enabled || msg->lower_gimbal != passage_heading_.lower_gimbal;
      if (changed || !msg->enabled || (!msg->align_yaw && passage_heading_.align_yaw)) {
        passage_fold_confirmed_ = false;
      }
      if (changed || msg->align_yaw != passage_heading_.align_yaw ||
          (msg->align_yaw && std::abs(wrapToPi(msg->yaw - passage_heading_.yaw)) > 0.001)) {
        ++passage_revision_;
        passage_feedback_flag_ = 0;
        passage_sent_stage_ = PassageStage::inactive;
      }
      passage_heading_ = *msg;
      passage_heading_received_ = std::chrono::steady_clock::now();
    });
  passage_state_sub_ = create_subscription<srm27_minco_interfaces::msg::PassageState>(
    "passage/state", 1,
    [this](srm27_minco_interfaces::msg::PassageState::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(send_mutex_);
      passage_state_ = *msg;
      passage_state_received_ = std::chrono::steady_clock::now();
    });
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_chassis", 10,
    std::bind(&Srm27NavProtocolNode::CmdVelCallback, this, std::placeholders::_1));
  // 移除了 robot_control 订阅 (is_recovering 在标准 19 字节帧里没有位置, 见 hpp 注释)
}

void Srm27NavProtocolNode::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");
    if (fc_string == "none")
      fc = FlowControl::NONE;
    else if (fc_string == "hardware")
      fc = FlowControl::HARDWARE;
    else if (fc_string == "software")
      fc = FlowControl::SOFTWARE;
    else
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");
    if (pt_string == "none")
      pt = Parity::NONE;
    else if (pt_string == "odd")
      pt = Parity::ODD;
    else if (pt_string == "even")
      pt = Parity::EVEN;
    else
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");
    if (sb_string == "1" || sb_string == "1.0")
      sb = StopBits::ONE;
    else if (sb_string == "1.5")
      sb = StopBits::ONE_POINT_FIVE;
    else if (sb_string == "2" || sb_string == "2.0")
      sb = StopBits::TWO;
    else
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);

  try {
    debug_print_hex_ = declare_parameter<bool>("debug_print_hex", false);

  // ---- 接收侧 0x0010 底盘速度反馈 ----
  // 默认开启：这个包只是"看"，不参与控制，开了也不改变车的行为。
  publish_chassis_speed_ = declare_parameter<bool>("publish_chassis_speed", true);
  chassis_speed_topic_ = declare_parameter<std::string>("chassis_speed_topic", "chassis_speed");
  chassis_to_gimbal_yaw_topic_ = declare_parameter<std::string>(
    "chassis_to_gimbal_yaw_topic", "chassis_to_gimbal_yaw_deg");
  chassis_speed_frame_ = declare_parameter<std::string>("chassis_speed_frame", "base_link");
  chassis_speed_timeout_sec_ = declare_parameter<double>("chassis_speed_timeout_sec", 0.5);
  // 云台陀螺仪转速（方案 §4.4.1）：喂 fake_vel_transform 的 yaw 外推。
  // 定义与符号都要上车实测（方案 §8.1）；编码器转速不单独回传（= 关节角变化率）。
  gimbal_yaw_rate_topic_ = declare_parameter<std::string>(
    "gimbal_yaw_rate_topic", "gimbal_yaw_rate");
  // 云台关节角（URDF gimbal_yaw_joint）的换算：joint_rad = sign * deg * π / 180。
  // 下位机给的是"底盘相对云台"，URDF 要的是"云台相对底盘"，所以默认 sign = -1。
  // 符号接反比不接更糟（base_link 反向转，速度方向误差翻倍），所以允许现场用参数翻转：
  //   ros2 run ... --ros-args -p gimbal_joint_sign:=1.0
  gimbal_joint_topic_ = declare_parameter<std::string>(
    "gimbal_joint_topic", "gimbal_joint_angle");
  gimbal_joint_sign_ = declare_parameter<double>("gimbal_joint_sign", -1.0);
  if (!std::isfinite(gimbal_joint_sign_) ||
    std::abs(std::abs(gimbal_joint_sign_) - 1.0) > 1e-9)
  {
    RCLCPP_ERROR(
      get_logger(), "gimbal_joint_sign 只能是 +1.0 或 -1.0, 收到 %f", gimbal_joint_sign_);
    throw std::invalid_argument("gimbal_joint_sign must be +1.0 or -1.0");
  }
  if (!(chassis_speed_timeout_sec_ > 0.0) || !std::isfinite(chassis_speed_timeout_sec_)) {
    RCLCPP_ERROR(get_logger(), "chassis_speed_timeout_sec 必须为正的有限值, 收到 %f",
                 chassis_speed_timeout_sec_);
    throw std::invalid_argument("chassis_speed_timeout_sec must be finite and positive");
  }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "接收侧 0x0010 相关参数类型不合法");
    throw ex;
  }

  // ---- 协议 §3.3 / §6 相关参数 ----
  send_rate_hz_ = declare_parameter<double>("send_rate_hz", 100.0);
  cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.5);
  max_vx_ = declare_parameter<double>("max_vx", max_vx_);
  max_vy_ = declare_parameter<double>("max_vy", max_vy_);
  max_linear_speed_ = declare_parameter<double>("max_linear_speed", max_linear_speed_);
  max_wz_ = declare_parameter<double>("max_wz", max_wz_);
  max_linear_accel_ = declare_parameter<double>("max_linear_accel", max_linear_accel_);
  max_angular_accel_ = declare_parameter<double>("max_angular_accel", max_angular_accel_);
  // 速度对齐系数 (只在出口生效, 见头文件注释)
  linear_velocity_scale_ = declare_parameter<double>("linear_velocity_scale", 1.0);
  angular_velocity_scale_ = declare_parameter<double>("angular_velocity_scale", 1.0);

  if (!(send_rate_hz_ > 0.0)) {
    throw std::invalid_argument{"send_rate_hz 必须 > 0"};
  }
  // 24 字节在 115200 baud 下约占 2.08 ms, 超过 200 Hz 就没有帧间空闲,
  // 会退化成背靠背连发, 违反协议 §6.2。推荐 100 Hz (§6.1)。
  if (send_rate_hz_ > 200.0) {
    throw std::invalid_argument{"send_rate_hz 不能超过 200 (协议 §6.1/§6.2: 推荐 100 Hz 且帧间需空闲)"};
  }
  if (!(cmd_timeout_sec_ > 0.0)) {
    throw std::invalid_argument{"cmd_timeout_sec 必须 > 0"};
  }
  const auto valid_speed_limit = [](double limit) {
    return limit > 0.0 && limit <= std::numeric_limits<float>::max();
  };
  if (!valid_speed_limit(max_vx_) || !valid_speed_limit(max_vy_) ||
    !valid_speed_limit(max_linear_speed_) || !valid_speed_limit(max_wz_))
  {
    throw std::invalid_argument{
      "max_vx / max_vy / max_linear_speed / max_wz 必须为 float32 范围内的正数"};
  }
  if (!std::isfinite(max_linear_accel_) || max_linear_accel_ <= 0.0 ||
    !std::isfinite(max_angular_accel_) || max_angular_accel_ <= 0.0)
  {
    throw std::invalid_argument{"max_linear_accel / max_angular_accel 必须为正的有限值"};
  }
  // 速度对齐系数: 允许 <1 (车实际跑得比指令快时往下压) 与 >1 (反向修正),
  // 但必须是有限正数, 且设了上限 —— 打错的系数会直接改车的行为, 不能无界。
  const auto bad_scale = [](double _value) {
    return !std::isfinite(_value) || _value <= 0.0 || _value > 2.0;
  };
  if (bad_scale(linear_velocity_scale_) || bad_scale(angular_velocity_scale_)) {
    throw std::invalid_argument{
      "linear_velocity_scale / angular_velocity_scale 必须在 (0, 2.0] 内且有限"};
  }

  RCLCPP_INFO(
    get_logger(),
    "协议参数: 上→下 %zu 字节 (data_length=%u), 发送 %.1f Hz, 看门狗 %.0f ms, "
    "限速 |vx|<=%.3f |vy|<=%.3f 平移<=%.3f m/s |wz|<=%.3f rad/s, "
    "限加速度 平移<=%.3f m/s² 自转<=%.3f rad/s²",
    FRAME_LENGTH_CMD, static_cast<unsigned>(DATA_LENGTH_CMD), send_rate_hz_,
    cmd_timeout_sec_ * 1000.0, max_vx_, max_vy_, max_linear_speed_, max_wz_,
    max_linear_accel_, max_angular_accel_);

  // 速度对齐是"改车行为"的开关, 必须显眼: 生效时每次启动都提醒一次,
  // 免得调完忘了改回来 (或以为自己在跑原始标定)。
  if (linear_velocity_scale_ != 1.0 || angular_velocity_scale_ != 1.0) {
    RCLCPP_WARN(
      get_logger(),
      "速度对齐生效: 发往下位机的指令 = 收到值 × (linear %.3f, angular %.3f) —— "
      "平移 %+.1f%% / 角速度 %+.1f%% (改回 1.0 即恢复原行为)",
      linear_velocity_scale_, angular_velocity_scale_,
      (linear_velocity_scale_ - 1.0) * 100.0, (angular_velocity_scale_ - 1.0) * 100.0);
  }
  if (linear_velocity_scale_ > 1.0 || angular_velocity_scale_ > 1.0) {
    RCLCPP_WARN(
      get_logger(),
      "速度对齐系数 > 1.0: 这是**放大**速度, 请确认是有意为之 (例如实测车比指令慢)");
  }
}

void Srm27NavProtocolNode::serialPortProtect()
{
  RCLCPP_INFO(get_logger(), "Start serialPortProtect!");
  serial_driver_->init_port(device_name_, *device_config_);
  try {
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      RCLCPP_INFO(get_logger(), "Serial port opened!");
      is_usb_ok_ = true;
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Open serial port failed : %s", ex.what());
    is_usb_ok_ = false;
  }
  // [修复] 原来这里有一行无条件 `is_usb_ok_ = true;`, 会把上面 catch 里的 false 覆盖掉。
  // 后果: 端口一旦打开失败(或之后失效), 下面的重试分支 `if (!is_usb_ok_)` 永远进不去,
  // 于是【永久静默失败】—— 不再重试、不再报错、也不再自愈(拔插 USB 后必须重启节点)。
  // 删除该行, 让打开失败时能每秒重试并打印错误。
  std::this_thread::sleep_for(std::chrono::milliseconds(USB_PROTECT_SLEEP_TIME));

  while (rclcpp::ok()) {
    if (!is_usb_ok_) {
      try {
        if (serial_driver_->port()->is_open()) serial_driver_->port()->close();
        serial_driver_->port()->open();
        if (serial_driver_->port()->is_open()) {
          RCLCPP_INFO(get_logger(), "Serial port opened!");
          is_usb_ok_ = true;
        }
      } catch (const std::exception & ex) {
        is_usb_ok_ = false;
        RCLCPP_ERROR(get_logger(), "Open serial port failed : %s", ex.what());
      }
    };
    std::this_thread::sleep_for(std::chrono::milliseconds(USB_PROTECT_SLEEP_TIME));
  }
}

/********************************************************/
/* Receive data                                         */
/********************************************************/

void Srm27NavProtocolNode::receiveData()
{
  RCLCPP_INFO(get_logger(), "Start receiveData with Sliding Window!");

  int retry_count = 0;
  std::deque<uint8_t> rx_buffer;
  std::vector<uint8_t> read_buf;
  read_buf.reserve(1024);

  while (rclcpp::ok()) {
    if (!is_usb_ok_) {
      RCLCPP_WARN(get_logger(), "receive: usb is not ok! Retry count: %d", retry_count++);
      std::this_thread::sleep_for(std::chrono::milliseconds(USB_NOT_OK_SLEEP_TIME));
      rx_buffer.clear();
      continue;
    }

    try {
      // 1. 从串口读取所有可用数据
      read_buf.resize(1024);
      int received_len = 0;
      try {
        received_len = serial_driver_->port()->receive(read_buf);
      } catch (const std::exception & ex) {
        RCLCPP_ERROR(get_logger(), "Error reading from serial port: %s", ex.what());
        is_usb_ok_ = false;
        continue;
      }

      if (received_len > 0) {
        // 高效插入 deque
        rx_buffer.insert(rx_buffer.end(), read_buf.begin(), read_buf.begin() + received_len);
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }

      // 2. 滑动窗口解析
      while (rx_buffer.size() >= 5) {
        // 查找帧头 SOF
        if (rx_buffer.front() != SOF_RECEIVE) {
          rx_buffer.pop_front();
          continue;
        }

        // 提取前5字节 Header 用于 CRC8 校验
        std::vector<uint8_t> header_bytes(rx_buffer.begin(), rx_buffer.begin() + 5);
        if (!verify_CRC8_check_sum(header_bytes.data(), 5)) {
          // 伪造包头，丢弃1个字节，继续滑动
          RCLCPP_WARN(get_logger(), "Receive Header CRC8 FAIL! Dropping 1 byte.");
          rx_buffer.pop_front();
          continue;
        }

        HeaderFrame header_frame = fromVector<HeaderFrame>(header_bytes);
        
        // 检查 data_length 是否合法，防止恶意数据耗尽内存
        if (header_frame.data_length > 2048) {
          RCLCPP_WARN(get_logger(), "Invalid data length: %d", header_frame.data_length);
          rx_buffer.pop_front();
          continue;
        }

        // 完整包所需长度：Header(5) + CmdID(2) + Data(data_length) + CRC16(2)
        size_t total_packet_len = 5 + 2 + header_frame.data_length + 2;

        // 断帧处理：长度不够，跳出循环等待更多数据
        if (rx_buffer.size() < total_packet_len) {
          break;
        }

        // 提取全包用于 CRC16 校验
        std::vector<uint8_t> full_packet(rx_buffer.begin(), rx_buffer.begin() + total_packet_len);
        if (!verify_CRC16_check_sum(full_packet.data(), total_packet_len)) {
          // 校验失败，可能是错位或者丢包，丢弃头部 1 个字节，继续滑动查找下一个 SOF
          RCLCPP_WARN(get_logger(), "Receive CRC16 FAIL! Dropping 1 byte and sliding.");
          rx_buffer.pop_front();
          continue;
        }

        // --- 成功解析出完整帧 ---
        // 从 rx_buffer 中移除已被解析的完整帧
        rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + total_packet_len);

        // 获取 CmdID，小端序解析
        uint16_t cmd_id = static_cast<uint16_t>(full_packet[5]) | (static_cast<uint16_t>(full_packet[6]) << 8);

        // 打印调试信息
        if (debug_print_hex_) {
          printHex("RECV", cmd_id, full_packet);
        }

        // 8. 解析数据
        switch (cmd_id) {
          case ID_EVENT_DATA: {
            if (receive_length_matches<ReceiveEventData2027>(header_frame.data_length)) {
              event_data_pub_->publish(decodeEvent2027(fromVector<ReceiveEventData2027>(full_packet)));
            } else if (receive_length_matches<ReceiveEventData>(header_frame.data_length)) {
              auto event_data = fromVector<ReceiveEventData>(full_packet);
              publishEventData(event_data);
            } else {
              RCLCPP_WARN(get_logger(), "Rejected event payload length: %u", header_frame.data_length);
            }
          } break;
          case ID_ALL_ROBOT_HP: {
            if (receive_length_matches<ReceiveAllRobotHp2027>(header_frame.data_length)) {
              all_robot_hp_pub_->publish(decodeHp2027(fromVector<ReceiveAllRobotHp2027>(full_packet)));
            } else if (receive_length_matches<ReceiveAllRobotHpData>(header_frame.data_length)) {
              auto all_robot_hp_data = fromVector<ReceiveAllRobotHpData>(full_packet);
              publishAllRobotHp(all_robot_hp_data);
            } else {
              RCLCPP_WARN(get_logger(), "Rejected HP payload length: %u", header_frame.data_length);
            }
          } break;
          case ID_GAME_STATUS: {
            ReceiveGameStatusData game_status_data = fromVector<ReceiveGameStatusData>(full_packet);
            publishGameStatus(game_status_data);
          } break;
          case ID_GROUND_ROBOT_POSITION: {
            ReceiveGroundRobotPosition ground_robot_position_data =
              fromVector<ReceiveGroundRobotPosition>(full_packet);
            publishGroundRobotPosition(ground_robot_position_data);
          } break;
          case ID_RFID_STATUS: {
            ReceiveRfidStatus rfid_status_data = fromVector<ReceiveRfidStatus>(full_packet);
            publishRfidStatus(rfid_status_data);
          } break;
          case ID_ROBOT_STATUS: {
            ReceiveRobotStatus robot_status_data = fromVector<ReceiveRobotStatus>(full_packet);
            publishRobotStatus(robot_status_data);
          } break;
          case ID_PROJECTILE_ALLOWANCE: {
            ReceiveProjectileAllowance projectile_allowance_data =
              fromVector<ReceiveProjectileAllowance>(full_packet);
            publishProjectileAllowance(projectile_allowance_data);
          } break;
          case ID_SWITCH_POSITION: {
            ReceiveSwitchPosition switch_position_data = fromVector<ReceiveSwitchPosition>(full_packet);
            publishSwitchPosition(switch_position_data);
          } break;
          case ID_CHASSIS_SPEED: {
            // 长度必须精确匹配: data_length 写错时 fromVector 只会部分拷贝,
            // 那样 vx/vy/wz/yaw 会是"帧里其它字节"的误读值, 比丢包更难查。
            //
            // 21 字节含过洞状态。兼容原 20 字节速度/云台反馈和无云台转速的 16 字节旧帧。
            if (receive_length_matches<ReceivePassageFeedbackData>(header_frame.data_length)) {
              const auto data = fromVector<ReceivePassageFeedbackData>(full_packet).data;
              if (std::isfinite(data.vx) && std::isfinite(data.vy) && std::isfinite(data.wz) &&
                  std::isfinite(data.chassis_to_gimbal_yaw_deg) &&
                  std::isfinite(data.gimbal_yaw_rate_imu)) {
                publishPassageFeedback(data.passage_flag);
              }
              publishChassisSpeed(data.vx, data.vy, data.wz, data.chassis_to_gimbal_yaw_deg,
                true, data.gimbal_yaw_rate_imu);
            } else if (receive_length_matches<ReceiveChassisSpeedData>(header_frame.data_length)) {
              ReceiveChassisSpeedData chassis_speed_data =
                fromVector<ReceiveChassisSpeedData>(full_packet);
              publishChassisSpeed(
                chassis_speed_data.data.vx, chassis_speed_data.data.vy,
                chassis_speed_data.data.wz, chassis_speed_data.data.chassis_to_gimbal_yaw_deg,
                true, chassis_speed_data.data.gimbal_yaw_rate_imu);
            } else if (
              receive_length_matches<ReceiveChassisSpeedDataV1>(header_frame.data_length))
            {
              ReceiveChassisSpeedDataV1 legacy_data =
                fromVector<ReceiveChassisSpeedDataV1>(full_packet);
              chassis_speed_legacy_count_.fetch_add(1);
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 10000,
                "0x0010 是旧帧（data_length=%u）：云台转速不可用，yaw 外推请用 "
                "yaw_rate_source=imu 或升级下位机固件（累计 %lu 帧）",
                static_cast<unsigned>(header_frame.data_length),
                static_cast<unsigned long>(chassis_speed_legacy_count_.load()));
              publishChassisSpeed(
                legacy_data.data.vx, legacy_data.data.vy, legacy_data.data.wz,
                legacy_data.data.chassis_to_gimbal_yaw_deg, false, 0.0F);
            } else {
              chassis_speed_bad_length_.fetch_add(1);
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "0x0010 长度不符: data_length=%u, 期望 21（过洞反馈）或 %u（整帧 %zu）或 %u（整帧 %zu）, 已丢弃",
                static_cast<unsigned>(header_frame.data_length),
                static_cast<unsigned>(DATA_LENGTH_CHASSIS_SPEED),
                sizeof(ReceiveChassisSpeedData),
                static_cast<unsigned>(DATA_LENGTH_CHASSIS_SPEED_V1),
                sizeof(ReceiveChassisSpeedDataV1));
            }
          } break;
          case ID_SEFDEFINED:
          case ID_ROBOT_STATUS_V1: {
            ReceiveSefdefinedData sefdefined_data = fromVector<ReceiveSefdefinedData>(full_packet);
            publishSefdefined(sefdefined_data);
          } break;
          default: {
            RCLCPP_DEBUG(get_logger(), "Unknown CmdID: 0x%04X", cmd_id);
          } break;
        }
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Error receiving data: %s", ex.what());
      is_usb_ok_ = false;
    }
  }
}

/********************************************************/
/* Publish data                                         */
/********************************************************/

void Srm27NavProtocolNode::publishChassisSpeed(
  float _vx, float _vy, float _wz, float _chassis_to_gimbal_yaw_deg,
  bool _has_rate, float _rate_imu)
{
  const double vx = static_cast<double>(_vx);
  const double vy = static_cast<double>(_vy);
  const double wz = static_cast<double>(_wz);
  const double chassis_to_gimbal_yaw_deg = static_cast<double>(_chassis_to_gimbal_yaw_deg);
  const double rate_imu = static_cast<double>(_rate_imu);
  // 旧帧没有这个转速：NaN 是"不可用"的显式标记，不要伪装成 0 rad/s 的观测值。
  const double kNan = std::numeric_limits<double>::quiet_NaN();
  const double published_rate_imu = _has_rate ? rate_imu : kNan;

  chassis_speed_count_.fetch_add(1);
  chassis_speed_last_steady_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count(),
    std::memory_order_relaxed);

  // 串口里出现 NaN/Inf（下位机解算异常、字节错位）时不要往下游传：
  // 下游（示波/标定脚本）拿 NaN 做统计会静默污染结果。
  // 注意是**整帧丢弃**：速度、度数、关节角三条话题都不发，避免下游拿半帧数据。
  const bool rate_finite = !_has_rate || std::isfinite(rate_imu);
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz) ||
    !std::isfinite(chassis_to_gimbal_yaw_deg) || !rate_finite)
  {
    chassis_speed_nonfinite_.fetch_add(1);
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "0x0010 含 NaN/Inf (vx=%.3f vy=%.3f wz=%.3f chassis_to_gimbal_yaw=%.1f "
      "rate_imu=%.3f), 本帧丢弃 (累计 %lu)",
      vx, vy, wz, chassis_to_gimbal_yaw_deg, rate_imu,
      static_cast<unsigned long>(chassis_speed_nonfinite_.load()));
    return;
  }

  if (!publish_chassis_speed_) {
    return;
  }

  // 时间戳取收到时刻（下位机帧里没有时间字段；协议 §4.1 的 9+len 帧格式里没有留给它的位置）。
  // 因此这个 stamp 反映"上位机收到的时刻"，做延迟测量时要把它和发送时刻一起算。
  const rclcpp::Time stamp = this->now();

  geometry_msgs::msg::TwistStamped speed;
  speed.header.stamp = stamp;
  speed.header.frame_id = chassis_speed_frame_;
  speed.twist.linear.x = vx;
  speed.twist.linear.y = vy;
  speed.twist.linear.z = 0.0;
  speed.twist.angular.x = 0.0;
  speed.twist.angular.y = 0.0;
  speed.twist.angular.z = wz;
  chassis_speed_pub_->publish(speed);

  // 度数话题保留下位机口径（度），方便现场用眼睛核对（对正 ≈ 0，底盘逆时针 45° ≈ +45）。
  // 这里**故意不**转成弧度：一旦在传输环节换了单位，现场对"这 90 是度还是弧度"就没有唯一答案了。
  std_msgs::msg::Float32 chassis_to_gimbal_yaw_msg;
  chassis_to_gimbal_yaw_msg.data = static_cast<float>(chassis_to_gimbal_yaw_deg);
  chassis_to_gimbal_yaw_pub_->publish(chassis_to_gimbal_yaw_msg);

  // URDF 的 gimbal_yaw_joint：parent = base_link、child = gimbal_yaw、绕 +z、单位弧度，
  // 描述的是"云台相对底盘"；下位机给的是"底盘相对云台"，两者**互为相反数**。
  //   joint_rad = gimbal_joint_sign(-1) × chassis_to_gimbal_yaw_deg × π / 180
  // 例：云台不动、底盘被推着逆时针转 45° ⇒ 下位机 +45 ⇒ joint = -0.785 rad。
  // 符号写反的话 base_link 会往反方向转（速度误差变成 90°），比不接还糟；
  // 所以符号做成参数，现场核对后可用 gimbal_joint_sign 翻转，不用重新编译。
  const double joint_rad = wrapToPi(
    gimbal_joint_sign_ * chassis_to_gimbal_yaw_deg * kPi / 180.0);
  std_msgs::msg::Float32 gimbal_joint_msg;
  gimbal_joint_msg.data = static_cast<float>(joint_rad);
  gimbal_joint_pub_->publish(gimbal_joint_msg);

  // 云台陀螺仪 yaw 转速（方案 §4.4.1）：与上面几条共用一个 stamp，便于对时。
  // 旧帧（16 字节）没有这个字段 -> 这里不发，下游按"不可用"处理（不是 0 rad/s）。
  if (_has_rate) {
    geometry_msgs::msg::TwistStamped rate_imu_msg;
    rate_imu_msg.header.stamp = stamp;
    rate_imu_msg.header.frame_id = chassis_speed_frame_;
    rate_imu_msg.twist.angular.z = published_rate_imu;
    gimbal_yaw_rate_pub_->publish(rate_imu_msg);
  }

  RCLCPP_DEBUG(
    get_logger(),
    "0x0010 底盘/云台反馈: vx=%.3f vy=%.3f wz=%.3f chassis_to_gimbal_yaw=%.2f deg "
    "gimbal_yaw_rate=%s → gimbal_yaw_joint=%.4f rad",
    vx, vy, wz, chassis_to_gimbal_yaw_deg,
    _has_rate ? std::to_string(published_rate_imu).c_str() : "N/A",
    joint_rad);
}

void Srm27NavProtocolNode::checkChassisSpeedFreshness()
{
  if (!is_usb_ok_ || !publish_chassis_speed_) {
    return;
  }
  const int64_t last_ns = chassis_speed_last_steady_ns_.load(std::memory_order_relaxed);
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const bool stale = (last_ns == 0) ||
    (static_cast<double>(now_ns - last_ns) * 1e-9 > chassis_speed_timeout_sec_);

  if (stale && !chassis_speed_stale_) {
    chassis_speed_stale_ = true;
    RCLCPP_WARN(
      get_logger(),
      "底盘速度反馈 (0x0010) 中断超过 %.2f s（累计收到 %lu 帧）。"
      "速度反馈只影响示波/标定, 不影响控制链; 但此时无法再核对底盘实际速度。",
      chassis_speed_timeout_sec_,
      static_cast<unsigned long>(chassis_speed_count_.load()));
  } else if (!stale && chassis_speed_stale_) {
    chassis_speed_stale_ = false;
    RCLCPP_INFO(
      get_logger(), "底盘速度反馈 (0x0010) 恢复: 累计 %lu 帧, 非法长度 %lu, 非有限 %lu",
      static_cast<unsigned long>(chassis_speed_count_.load()),
      static_cast<unsigned long>(chassis_speed_bad_length_.load()),
      static_cast<unsigned long>(chassis_speed_nonfinite_.load()));
  }
}

void Srm27NavProtocolNode::publishEventData(ReceiveEventData & event_data)
{
  rm_decision_interfaces::msg::EventData msg;
  // 获取 32位 事件数据
  uint32_t bits = event_data.data.event_data;

  // --- 补给区状态 (Bit 0-2) ---
  msg.supply_zone_non_overlap = (bits >> 0) & 1;  // bit 0: 己方与资源区不重叠的补给区 (1为已占领)
  msg.supply_zone_overlap = (bits >> 1) & 1;  // bit 1: 己方与资源区重叠的补给区 (1为已占领)
  msg.supply_zone_rmul = (bits >> 2) & 1;  // bit 2: 己方补给区占领状态 (仅 RMUL 适用)

  // --- 能量机关状态 (Bit 3-6) ---
  // 注意：此处占 2 个 bit，掩码应为 3 (二进制 11)
  // 状态：0为未激活，1为已激活，2为正在激活
  msg.small_energy_status = (bits >> 3) & 3;  // bit 3-4: 己方小能量机关状态
  msg.big_energy_status = (bits >> 5) & 3;    // bit 5-6: 己方大能量机关状态

  // --- 高地占领状态 (Bit 7-10) ---
  // bit 7-8: 1为被己方占领，2为被对方占领
  msg.central_highland_status = (bits >> 7) & 3;
  // bit 9-10: 己方梯形高地占领状态 (1为已占领)
  msg.trapezoidal_highland_status = (bits >> 9) & 3;

  // --- 飞镖相关 (Bit 11-22) ---
  // bit 11-19: 对方飞镖最后一次击中时间 (0-420)，共 9 bit，掩码 0x1FF (511)
  msg.dart_last_hit_time = (bits >> 11) & 0x1FF;

  // bit 20-22: 对方飞镖最后一次击中目标，共 3 bit，掩码 7 (二进制 111)
  // 0:无, 1:前哨站, 2:基地固定, 3:基地随机固定, 4:基地随机移动, 5:基地末端移动
  msg.dart_last_hit_target = (bits >> 20) & 7;

  // --- 增益点状态 (Bit 23-29) ---
  // bit 23-24: 中心增益点 (仅 RMUL) - 0:未占, 1:己方, 2:对方, 3:双方
  msg.center_gain_point_status = (bits >> 23) & 3;

  // bit 25-26: 己方堡垒增益点 - 0:未占, 1:己方, 2:对方, 3:双方
  msg.fortress_gain_point_status = (bits >> 25) & 3;

  // bit 27-28: 己方前哨站增益点 - 0:未占, 1:己方, 2:对方
  msg.outpost_gain_point_status = (bits >> 27) & 3;

  // bit 29: 己方基地增益点 - 1为已占领
  msg.base_gain_point_status = (bits >> 29) & 1;

  // bit 30-31: 保留位，无需读取

  event_data_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishAllRobotHp(ReceiveAllRobotHpData & all_robot_hp)
{
  // rm_decision_interfaces::msg::AllyRobotHP msg;  // 使用新消息类型
  rm_decision_interfaces::msg::AllyRobotHP msg;

  msg.ally_1_robot_hp = all_robot_hp.data.ally_1_robot_hp;
  msg.ally_2_robot_hp = all_robot_hp.data.ally_2_robot_hp;
  msg.ally_3_robot_hp = all_robot_hp.data.ally_3_robot_hp;
  msg.ally_4_robot_hp = all_robot_hp.data.ally_4_robot_hp;
  msg.ally_7_robot_hp = all_robot_hp.data.ally_7_robot_hp;  // 重点关注
  msg.ally_outpost_hp = all_robot_hp.data.ally_outpost_hp;
  msg.ally_base_hp = all_robot_hp.data.ally_base_hp;

  all_robot_hp_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishGameStatus(ReceiveGameStatusData & game_status)
{
  rm_decision_interfaces::msg::GameStatus msg;

  // 1. 比赛类型 (Byte 0, Bit 0-3)
  // 1: RMUC 超级对抗赛, 2: RMUL 高校单项赛, 3: ICRA, 4: RMUL 3V3, 5: RMUL 步兵对抗
  msg.game_type = game_status.data.game_type;

  // 2. 当前比赛阶段 (Byte 0, Bit 4-7)
  // 0: 未开始, 1: 准备阶段, 2: 自检阶段, 3: 5s倒计时, 4: 比赛中, 5: 结算中
  msg.game_progress = game_status.data.game_progress;

  // 3. 当前阶段剩余时间 (Byte 1-2)
  // 单位：秒
  msg.stage_remain_time = game_status.data.stage_remain_time;

  // 4. UNIX 时间戳 (Byte 3-10)
  // 当机器人正确连接到裁判系统的 NTP 服务器后生效
  msg.sync_time_stamp = game_status.data.sync_time_stamp;

  game_status_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishGroundRobotPosition(
  ReceiveGroundRobotPosition & ground_robot_position)
{
  rm_decision_interfaces::msg::GroundRobotPosition msg;
  msg.hero_x = ground_robot_position.data.hero_x;
  msg.hero_y = ground_robot_position.data.hero_y;
  msg.engineer_x = ground_robot_position.data.engineer_x;
  msg.engineer_y = ground_robot_position.data.engineer_y;
  msg.standard_3_x = ground_robot_position.data.standard_3_x;
  msg.standard_3_y = ground_robot_position.data.standard_3_y;
  msg.standard_4_x = ground_robot_position.data.standard_4_x;
  msg.standard_4_y = ground_robot_position.data.standard_4_y;
  msg.standard_5_x = 0;
  msg.standard_5_y = 0;

  ground_robot_position_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishRfidStatus(ReceiveRfidStatus & rfid_status)
{
  rm_decision_interfaces::msg::RfidStatus msg;

  // 获取协议包中的数据
  // 根据图3的结构体定义：rfid_status_t 包含 uint32_t rfid_status 和 uint8_t rfid_status_2
  uint32_t status_1 = rfid_status.data.rfid_status;   // 偏移量 0, 大小 4字节
  uint8_t status_2 = rfid_status.data.rfid_status_2;  // 偏移量 4, 大小 1字节

  // --- Byte Offset 0 (uint32_t status_1) ---

  // 基础增益
  msg.friendly_base_gain_point = (status_1 >> 0) & 1;              // bit 0: 己方基地增益点
  msg.friendly_central_highland_gain_point = (status_1 >> 1) & 1;  // bit 1: 己方中央高地增益点
  msg.enemy_central_highland_gain_point = (status_1 >> 2) & 1;  // bit 2: 对方中央高地增益点
  msg.friendly_trapezoidal_gain_point = (status_1 >> 3) & 1;  // bit 3: 己方梯形高地增益点
  msg.enemy_trapezoidal_gain_point = (status_1 >> 4) & 1;     // bit 4: 对方梯形高地增益点

  // 飞坡增益 (Fly Slope)
  msg.friendly_fly_slope_pre_gain =
    (status_1 >> 5) & 1;  // bit 5: 己方地形跨越增益点（飞坡）（靠近己方一侧飞坡前）
  msg.friendly_fly_slope_post_gain =
    (status_1 >> 6) & 1;  // bit 6: 己方地形跨越增益点（飞坡）（靠近己方一侧飞坡后）
  msg.enemy_fly_slope_pre_gain =
    (status_1 >> 7) & 1;  // bit 7: 对方地形跨越增益点（飞坡）（靠近对方一侧飞坡前）
  msg.enemy_fly_slope_post_gain =
    (status_1 >> 8) & 1;  // bit 8: 对方地形跨越增益点（飞坡）（靠近对方一侧飞坡后）

  // 中央高地上下方 (Central Highland)
  msg.friendly_central_highland_under =
    (status_1 >> 9) & 1;  // bit 9: 己方地形跨越增益点（中央高地下方）
  msg.friendly_central_highland_upper =
    (status_1 >> 10) & 1;  // bit 10: 己方地形跨越增益点（中央高地上方）
  msg.enemy_central_highland_under =
    (status_1 >> 11) & 1;  // bit 11: 对方地形跨越增益点（中央高地下方）
  msg.enemy_central_highland_upper =
    (status_1 >> 12) & 1;  // bit 12: 对方地形跨越增益点（中央高地上方）

  // 公路上下方 (Highway)
  msg.friendly_highway_under = (status_1 >> 13) & 1;  // bit 13: 己方地形跨越增益点（公路下方）
  msg.friendly_highway_upper = (status_1 >> 14) & 1;  // bit 14: 己方地形跨越增益点（公路上方）
  msg.enemy_highway_under = (status_1 >> 15) & 1;  // bit 15: 对方地形跨越增益点（公路下方）
  msg.enemy_highway_upper = (status_1 >> 16) & 1;  // bit 16: 对方地形跨越增益点（公路上方）

  // 建筑与特殊区域
  msg.friendly_fortress_gain = (status_1 >> 17) & 1;  // bit 17: 己方堡垒增益点
  msg.friendly_outpost_gain = (status_1 >> 18) & 1;   // bit 18: 己方前哨站增益点
  msg.friendly_supply_zone_non_overlap =
    (status_1 >> 19) & 1;  // bit 19: 己方与资源区不重叠的补给区/RMUL 补给区
  msg.friendly_supply_zone_overlap = (status_1 >> 20) & 1;  // bit 20: 己方与资源区重叠的补给区

  // 能量机关/装配点
  msg.friendly_energy_mechanism_gain = (status_1 >> 21) & 1;  // bit 21: 己方装配增益点
  msg.enemy_energy_mechanism_gain = (status_1 >> 22) & 1;     // bit 22: 对方装配增益点

  // 其他
  msg.center_gain_point_rmul = (status_1 >> 23) & 1;  // bit 23: 中心增益点（仅 RMUL 适用）
  msg.enemy_fortress_gain = (status_1 >> 24) & 1;     // bit 24: 对方堡垒增益点
  msg.enemy_outpost_gain = (status_1 >> 25) & 1;      // bit 25: 对方前哨站增益点

  // 隧道增益 (Tunnel) - 32位整数的最后部分
  msg.friendly_tunnel_highway_under =
    (status_1 >> 26) & 1;  // bit 26: 己方地形跨越增益点（隧道）（靠近己方一侧公路区下方）
  msg.friendly_tunnel_highway_upper =
    (status_1 >> 27) & 1;  // bit 27: 己方地形跨越增益点（隧道）（靠近己方一侧公路区上方）
  msg.friendly_tunnel_trapezoid_low =
    (status_1 >> 28) & 1;  // bit 28: 己方地形跨越增益点（隧道）（靠近己方梯形高地较低处）
  msg.friendly_tunnel_trapezoid_high =
    (status_1 >> 29) & 1;  // bit 29: 己方地形跨越增益点（隧道）（靠近己方梯形高地较高处）
  msg.enemy_tunnel_highway_under =
    (status_1 >> 30) & 1;  // bit 30: 对方地形跨越增益点（隧道）（靠近对方一侧公路区下方）
  msg.enemy_tunnel_highway_upper =
    (status_1 >> 31) & 1;  // bit 31: 对方地形跨越增益点（隧道）（靠近对方一侧公路区上方）

  // --- Byte Offset 4 (uint8_t status_2) ---

  // 隧道增益 (Tunnel) - 接续的1个字节
  msg.enemy_tunnel_trapezoid_low =
    (status_2 >> 0) & 1;  // bit 0: 对方地形跨越增益点（隧道）（靠近对方梯形高地较低处）
  msg.enemy_tunnel_trapezoid_high =
    (status_2 >> 1) & 1;  // bit 1: 对方地形跨越增益点（隧道）（靠近对方梯形高地较高处）

  rfid_status_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishRobotStatus(ReceiveRobotStatus & robot_status)
{
  robot_status_state_.shooter_heat = robot_status.data.shooter_17mm_1_barrel_heat;
  robot_status_state_.heat_valid = true;
  robot_status_pub_->publish(robot_status_state_);
}

void Srm27NavProtocolNode::publishProjectileAllowance(ReceiveProjectileAllowance & projectile_allowance)
{
  rm_decision_interfaces::msg::ProjectileAllowance msg;
  msg.projectile_allowance_17mm = projectile_allowance.data.projectile_allowance_17mm;
  msg.projectile_allowance_42mm = projectile_allowance.data.projectile_allowance_42mm;
  msg.remaining_gold_coin = projectile_allowance.data.remaining_gold_coin;
  msg.projectile_allowance_fortress = projectile_allowance.data.projectile_allowance_fortress;
  projectile_allowance_pub_->publish(msg);
  robot_status_state_.projectile_allowance_17mm = msg.projectile_allowance_17mm;
  robot_status_state_.remaining_gold_coin = msg.remaining_gold_coin;
  robot_status_state_.ammo_valid = true;
  robot_status_pub_->publish(robot_status_state_);
}

void Srm27NavProtocolNode::publishSwitchPosition(ReceiveSwitchPosition & switch_position)
{
  rm_decision_interfaces::msg::SwitchPosition msg;
  msg.switch_position = switch_position.data.switch_position;
  switch_position_pub_->publish(msg);
}

void Srm27NavProtocolNode::publishSefdefined(ReceiveSefdefinedData & sefdefined)
{
  rm_decision_interfaces::msg::Sefdefined msg;
  msg.robot_id = sefdefined.data.robot_id;
  msg.robot_level = sefdefined.data.robot_level;
  msg.current_hp = sefdefined.data.current_HP;
  msg.maximum_hp = sefdefined.data.maximum_HP;
  msg.shooter_barrel_cooling_value = sefdefined.data.shooter_barrel_cooling_value;
  msg.shooter_barrel_heat_limit = sefdefined.data.shooter_barrel_heat_limit;
  msg.chassis_power_limit = sefdefined.data.chassis_power_limit;
  msg.power_management_gimbal_output = sefdefined.data.power_management_gimbal_output;
  msg.power_management_chassis_output = sefdefined.data.power_management_chassis_output;
  msg.power_management_shooter_output = sefdefined.data.power_management_shooter_output;

  sefdefined_pub_->publish(msg);
  robot_status_state_.robot_id = msg.robot_id;
  robot_status_state_.robot_level = msg.robot_level;
  robot_status_state_.current_hp = msg.current_hp;
  robot_status_state_.maximum_hp = msg.maximum_hp;
  robot_status_state_.shooter_barrel_cooling_value = msg.shooter_barrel_cooling_value;
  robot_status_state_.shooter_barrel_heat_limit = msg.shooter_barrel_heat_limit;
  robot_status_state_.chassis_power_limit = msg.chassis_power_limit;
  robot_status_state_.team_color = msg.robot_id >= 100;
  robot_status_state_.status_valid = true;
  robot_status_pub_->publish(robot_status_state_);
}

/********************************************************/
/* Send data                                         */
/********************************************************/
void Srm27NavProtocolNode::sendData()
{
  RCLCPP_INFO(get_logger(), "Start sendData!");

  // [协议 §2.1] 帧长 24 字节 / 数据段 17 字节, 由 packet_typedef.hpp 里的
  // static_assert 在编译期钉死; 这里不再用 sizeof 现算, 避免将来静默漂移。
  send_robot_cmd_data_.frame_header.sof = SOF_SEND;
  send_robot_cmd_data_.frame_header.seq = 0;
  send_robot_cmd_data_.frame_header.data_length = DATA_LENGTH_CMD;

  SendRobotCmdData local_data_copy{};
  SendRobotCmdData last_sent{};
  std::chrono::steady_clock::time_point last_sent_at{};

  // [协议 §6.1] 定频节奏。周期以"上一帧实际发完之后"为基准计算,
  // 这样任何情况下相邻两帧之间都至少有 period 的空闲, 不会背靠背 (§6.2)。
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / send_rate_hz_));
  int retry_count = 0;
  auto last_chassis_speed_check_ = std::chrono::steady_clock::now();

  while (rclcpp::ok()) {
    if (!is_usb_ok_) {
      last_sent_at = {};
      RCLCPP_WARN(get_logger(), "send: usb is not ok! Retry count: %d", retry_count++);
      std::this_thread::sleep_for(std::chrono::milliseconds(USB_NOT_OK_SLEEP_TIME));
      continue;
    }

    PassageStage stage;
    uint64_t revision;
    {  // 组帧: 只在取状态和递增 seq 时加锁; 打包与 write 都在锁外
      std::lock_guard<std::mutex> lk(send_mutex_);
      // 自增在拷贝前完成，避免循环开始后被拷贝覆盖
      send_robot_cmd_data_.frame_header.seq++;
      local_data_copy = send_robot_cmd_data_;
      fillSpeedVector(local_data_copy, last_sent, last_sent_at);
      revision = passage_revision_;
      stage = fillPassageCommand(local_data_copy);
      if (last_sent_at == std::chrono::steady_clock::time_point{}) {
        local_data_copy.passage_flag = passage_heading_.enabled ? PASSAGE_HOLD : PASSAGE_NORMAL;
        local_data_copy.yaw_delta = 0.0F;
        stage = PassageStage::inactive;
        passage_fold_confirmed_ = false;
      }
      if (stage != passage_sent_stage_) {
        passage_sent_stage_ = PassageStage::inactive;
        passage_feedback_flag_ = 0;
      }
    }

    try {
      // 1. 帧头 CRC8: 覆盖偏移 0-3, 结果写在偏移 4
      append_CRC8_check_sum(
        reinterpret_cast<unsigned char *>(&local_data_copy), sizeof(HeaderFrame));

      // 2. 整包 CRC16: 覆盖偏移 0-21, 低字节写在偏移 22
      append_CRC16_check_sum(
        reinterpret_cast<uint8_t *>(&local_data_copy), sizeof(SendRobotCmdData));

      std::vector<uint8_t> send_data = toVector(local_data_copy);

      // [诊断] 打开 debug_print_hex 时打印实际发出去的整包 hex。
      // 排查"字节根本没发出去"和"发了但下位机不认"时, 这行能直接区分两者。
      // 注意它会影响定频心跳, 平时必须保持 false (§6.6)。
      if (debug_print_hex_) {
        uint16_t crc16_value = (static_cast<uint16_t>(send_data[send_data.size() - 1]) << 8) |
                               send_data[send_data.size() - 2];
        RCLCPP_INFO(
          get_logger(), "SEND len=%zu data_length=%u crc16=0x%04X vx=%.4f vy=%.4f wz=%.4f",
          send_data.size(), static_cast<unsigned>(local_data_copy.frame_header.data_length),
          crc16_value, local_data_copy.speed_vector.vx, local_data_copy.speed_vector.vy,
          local_data_copy.speed_vector.wz);
        printHex("SEND", ID_ROBOT_CMD, send_data);
      }

      if (serial_driver_->port()->send(send_data) != send_data.size()) {
        throw std::runtime_error{"速度指令帧未完整写入串口"};
      }
      last_sent_at = std::chrono::steady_clock::now();
      last_sent = local_data_copy;
      if (stage != PassageStage::inactive) {
        std::lock_guard<std::mutex> lk(send_mutex_);
        // write 期间请求可能已被撤回或切换，不能用旧指令确认新请求。
        if (revision == passage_revision_) {
          passage_sent_stage_ = stage;
        }
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Error sending data: %s", ex.what());
      last_sent_at = {};
      is_usb_ok_ = false;
    }

    // 0x0010 失联检测：挂在**发送线程**上按 1 s 周期调用。
    // 不放在接收循环里（断流时它不跑，报不出"断了"），也不用 rclcpp 的 wall timer
    // （依赖 executor 自旋：组合节点/自旋方式一变就静默失效 —— 本机实测踩到过）。
    {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_chassis_speed_check_ >= std::chrono::seconds(1)) {
        last_chassis_speed_check_ = now;
        checkChassisSpeedFreshness();
      }
    }

    // 等满一个周期再发下一帧。以"上一帧刚发完"为基准, 所以被抢占时
    // 只会顺延、不会补发, 天然满足"每帧之间要有空闲间隔"(§6.2)。
    std::this_thread::sleep_until(std::chrono::steady_clock::now() + period);
  }

  // [协议 §6.3] 正常结束 / Ctrl-C / 异常都要补发零速帧。
  // 此刻串口仍然打开 —— 析构函数是先 join 本线程, 之后才 close 端口。
  sendZeroFramesOnExit();
}

Srm27NavProtocolNode::PassageStage Srm27NavProtocolNode::fillPassageCommand(SendRobotCmdData & frame)
{
  frame.passage_flag = PASSAGE_NORMAL;
  frame.yaw_delta = 0.0F;
  if (!passage_heading_.enabled) {
    return PassageStage::inactive;
  }
  const auto steady_now = std::chrono::steady_clock::now();
  const double request_age = (now() - rclcpp::Time(passage_heading_.stamp)).seconds();
  const bool fresh = has_cmd_vel_ && std::isfinite(cmd_vx_) && std::isfinite(cmd_vy_) && std::isfinite(cmd_wz_) &&
    std::chrono::duration<double>(steady_now - last_cmd_vel_time_).count() <= cmd_timeout_sec_ &&
    std::chrono::duration<double>(steady_now - passage_heading_received_).count() <= 0.18 &&
    request_age >= -0.05 && request_age <= 0.18 && std::isfinite(passage_heading_.yaw);
  bool valid_pose = false;
  if (fresh) {
    try {
      const auto pose = passage_tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const double pose_age = (now() - rclcpp::Time(pose.header.stamp)).seconds();
      const auto & q = pose.transform.rotation;
      const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
      if (pose_age >= -0.05 && pose_age <= 0.25 && std::isfinite(norm) &&
          std::abs(norm - 1.0) <= 0.01) {
        passage_yaw_error_ = wrapToPi(passage_heading_.yaw - tf2::getYaw(q));
        valid_pose = std::isfinite(passage_yaw_error_);
      }
    } catch (const tf2::TransformException &) {
      // 姿态失效时停止平移并保持低姿态，避免横梁下自动抬起。
    }
  }
  if (!valid_pose) {
    frame.speed_vector = {};
    frame.passage_flag = PASSAGE_HOLD;
    passage_feedback_flag_ = 0;
    passage_fold_confirmed_ = false;
    return PassageStage::inactive;
  }
  // HOLD 在原固件中同时请求折叠并保持当前航向，不把洞口角差发给底盘。
  // 请求和实际回包都要有效。即使上游提前授权，仍须先收到本次保姿低头完成的 3。
  frame.speed_vector.wz = 0.0F;
  const bool feedback_fresh =
    std::chrono::duration<double>(steady_now - passage_feedback_received_).count() <= 0.18;
  if (!feedback_fresh) {
    passage_fold_confirmed_ = false;
  }
  // 实车的 HOLD 和 ALIGN 都触发折叠，不能用仿真固定姿态配置跳过实车回包。
  if (!passage_heading_.align_yaw || !passage_fold_confirmed_) {
    frame.passage_flag = PASSAGE_HOLD;
    return PassageStage::folding;
  }
  using State = srm27_minco_interfaces::msg::PassageState;
  const bool traversing =
    (passage_state_.phase == State::PHASE_TRAVERSE || passage_state_.phase == State::PHASE_REVERSE) &&
    std::chrono::duration<double>(steady_now - passage_state_received_).count() <= 0.18 &&
    std::abs(wrapToPi(passage_heading_.yaw - passage_state_.target_yaw)) <= 0.001;
  const bool aligned = passage_sent_stage_ == PassageStage::tracking &&
    feedback_fresh && passage_feedback_flag_ >= 2 &&
    std::abs(passage_yaw_error_) <= kPassageYawTolerance;
  frame.passage_flag = traversing && aligned ? PASSAGE_HOLD : PASSAGE_ALIGN;
  frame.yaw_delta = frame.passage_flag == PASSAGE_ALIGN ? static_cast<float>(passage_yaw_error_) : 0.0F;
  return PassageStage::tracking;
}

void Srm27NavProtocolNode::publishPassageFeedback(uint8_t flag)
{
  std::lock_guard<std::mutex> lock(send_mutex_);
  const auto steady_now = std::chrono::steady_clock::now();
  const double request_age = (now() - rclcpp::Time(passage_heading_.stamp)).seconds();
  const bool active = flag <= 3 && passage_heading_.enabled &&
    passage_sent_stage_ != PassageStage::inactive &&
    std::chrono::duration<double>(steady_now - passage_heading_received_).count() <= 0.18 &&
    request_age >= -0.05 && request_age <= 0.18;
  passage_feedback_flag_ = active ? flag : 0;
  if (active) {
    passage_feedback_received_ = steady_now;
  }
  if (flag == 0 || flag > 3) {
    passage_fold_confirmed_ = false;
  } else if (active && passage_sent_stage_ == PassageStage::folding) {
    passage_fold_confirmed_ = flag == 3;
  }
  srm27_minco_interfaces::msg::PassageHeadingFeedback feedback;
  feedback.stamp = now();
  feedback.request_id = passage_heading_.request_id;
  feedback.aligned = active && passage_sent_stage_ == PassageStage::tracking && flag >= 2 &&
    std::abs(passage_yaw_error_) <= kPassageYawTolerance;
  feedback.gimbal_lowered = active && flag == 3;
  feedback.ready = feedback.aligned && feedback.gimbal_lowered;
  feedback.yaw_rate_command = 0.0;  // 航向闭环在下位机执行，上位机没有额外角速度指令。
  passage_feedback_pub_->publish(feedback);
}

void Srm27NavProtocolNode::fillSpeedVector(
  SendRobotCmdData & frame, const SendRobotCmdData & last_sent,
  std::chrono::steady_clock::time_point last_sent_at)
{
  // 调用者必须已持有 send_mutex_
  const auto now = std::chrono::steady_clock::now();

  // [协议 §6.3] 看门狗: 控制量超过 cmd_timeout_sec_ 没更新就自动归零。
  // 同时覆盖"进程刚起来还没收到 cmd_vel"的情况 —— 启动即发零速帧。
  const bool fresh = has_cmd_vel_ &&
    std::chrono::duration<double>(now - last_cmd_vel_time_).count() <= cmd_timeout_sec_;

  if (fresh) {
    if (watchdog_active_) {
      RCLCPP_INFO(get_logger(), "看门狗解除: cmd_vel 已恢复更新");
      watchdog_active_ = false;
    }
  } else if (!watchdog_active_) {
    if (has_cmd_vel_) {
      RCLCPP_WARN(
        get_logger(), "看门狗触发: %.0f ms 未收到 cmd_vel, 控制量归零 (协议 §6.3)",
        cmd_timeout_sec_ * 1000.0);
    } else {
      RCLCPP_INFO(get_logger(), "尚未收到 cmd_vel, 先发零速帧 (协议 §6.3)");
    }
    watchdog_active_ = true;
  }

  frame.speed_vector = {};
  if (!fresh || last_sent_at == std::chrono::steady_clock::time_point{}) {
    clamping_active_ = false;
    return;
  }

  // 在最终下发量上限速和限加速度。
  double vx = cmd_vx_ * linear_velocity_scale_;
  double vy = cmd_vy_ * linear_velocity_scale_;
  double wz = cmd_wz_ * angular_velocity_scale_;
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
    clamping_active_ = false;
    return;
  }

  // 同比缩放 vx/vy，在满足合速度与单轴上限的同时保留平移方向。
  const double linear_ratio = std::max({
    1.0, std::abs(vx) / max_vx_, std::abs(vy) / max_vy_,
    std::hypot(vx, vy) / max_linear_speed_});
  const bool clamped = linear_ratio > 1.0 || std::abs(wz) > max_wz_;
  vx /= linear_ratio;
  vy /= linear_ratio;
  wz = std::clamp(wz, -max_wz_, max_wz_);
  if (clamped && !clamping_active_) {
    RCLCPP_WARN(
      get_logger(),
      "串口限速: 收到 (%.4f, %.4f, %.4f), 限速后的目标为 (%.3f, %.3f, %.3f)",
      cmd_vx_, cmd_vy_, cmd_wz_, vx, vy, wz);
  }
  clamping_active_ = clamped;

  // 以上一次完整写入串口的帧为基准，按单调时钟限制每帧速度变化量。
  const double elapsed = std::chrono::duration<double>(now - last_sent_at).count();
  const double previous_vx = last_sent.speed_vector.vx;
  const double previous_vy = last_sent.speed_vector.vy;
  const double previous_wz = last_sent.speed_vector.wz;
  const double delta_vx = vx - previous_vx;
  const double delta_vy = vy - previous_vy;
  const double linear_step = std::hypot(delta_vx, delta_vy);
  const double max_linear_step = max_linear_accel_ * elapsed;
  if (linear_step > max_linear_step) {
    const double fraction = max_linear_step / linear_step;
    vx = previous_vx + delta_vx * fraction;
    vy = previous_vy + delta_vy * fraction;
  }
  const double max_angular_step = max_angular_accel_ * elapsed;
  wz = previous_wz + std::clamp(wz - previous_wz, -max_angular_step, max_angular_step);

  frame.speed_vector.vx = static_cast<float>(vx);
  frame.speed_vector.vy = static_cast<float>(vy);
  frame.speed_vector.wz = static_cast<float>(wz);
}

void Srm27NavProtocolNode::sendZeroFramesOnExit()
{
  // [协议 §6.3] 协议没有超时保护 —— 下位机一直使用最后一次收到的有效指令。
  // 所以退出路径必须补发零速帧, 否则底盘会保持退出前的速度一直跑下去。
  if (!is_usb_ok_) {
    RCLCPP_WARN(
      get_logger(),
      "串口不可用, 无法补发零速帧 —— 请立即用物理急停确认底盘已停! (协议 §6.3)");
    return;
  }

  SendRobotCmdData zero{};
  zero.frame_header.sof = SOF_SEND;
  zero.frame_header.data_length = DATA_LENGTH_CMD;
  zero.speed_vector.vx = 0.0f;
  zero.speed_vector.vy = 0.0f;
  zero.speed_vector.wz = 0.0f;
  {
    std::lock_guard<std::mutex> lk(send_mutex_);
    zero.frame_header.seq = send_robot_cmd_data_.frame_header.seq;
    zero.passage_flag = passage_heading_.enabled ? PASSAGE_HOLD : PASSAGE_NORMAL;
  }

  // 连发若干帧, 保证在关串口前下位机一定收到至少一个有效零速帧
  constexpr int kZeroFrameCount = 10;   // 10 帧 × 10 ms ≈ 100 ms
  int sent = 0;
  for (int i = 0; i < kZeroFrameCount; ++i) {
    zero.frame_header.seq++;
    try {
      append_CRC8_check_sum(
        reinterpret_cast<unsigned char *>(&zero), sizeof(HeaderFrame));
      append_CRC16_check_sum(
        reinterpret_cast<uint8_t *>(&zero), sizeof(SendRobotCmdData));
      serial_driver_->port()->send(toVector(zero));
      ++sent;
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "补发零速帧失败: %s", ex.what());
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  if (sent == kZeroFrameCount) {
    RCLCPP_INFO(get_logger(), "退出前已补发 %d 个零速帧 (协议 §6.3)", sent);
  } else {
    RCLCPP_ERROR(
      get_logger(), "退出前只补发了 %d/%d 个零速帧 —— 请用物理急停确认底盘已停!",
      sent, kZeroFrameCount);
  }
}

void Srm27NavProtocolNode::CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  const double vx = msg->linear.x;
  const double vy = msg->linear.y;
  const double wz = msg->angular.z;

  std::lock_guard<std::mutex> lk(send_mutex_);

  // [协议 §6.4] 不要发送 NaN/Inf: 解算异常时退回零速, 而不是把坏值发下去
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "cmd_vel 含 NaN/Inf (vx=%.4f vy=%.4f wz=%.4f), 按零速处理 (协议 §6.4)",
      vx, vy, wz);
  }
  cmd_vx_ = vx;
  cmd_vy_ = vy;
  cmd_wz_ = wz;

  // 异常消息也更新时间戳；发送端立即发零速。
  has_cmd_vel_ = true;
  last_cmd_vel_time_ = std::chrono::steady_clock::now();
}

void Srm27NavProtocolNode::printHex(
  const std::string & tag, uint16_t id, const std::vector<uint8_t> & data)
{
  std::stringstream ss;
  ss << "[" << tag << "] ID:0x" << std::hex << std::uppercase << std::setw(4) << std::setfill('0')
     << (int)id << " TotalLen:" << std::dec << data.size() << " Raw: ";
  for (auto b : data) {
    ss << std::hex << std::setw(2) << std::setfill('0') << (unsigned)b << " ";
  }
  RCLCPP_INFO(get_logger(), "%s", ss.str().c_str());
}

}  // namespace srm27_nav_protocol

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(srm27_nav_protocol::Srm27NavProtocolNode)
