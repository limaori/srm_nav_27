// Copyright 2026 SRM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "SrmVelocitySystem.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <mutex>
#include <string>

#include <ignition/common/Console.hh>
#include <ignition/common/StringUtils.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/AngularVelocity.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <sdf/Element.hh>
#include <rclcpp/rclcpp.hpp>
#include <srm27_minco_interfaces/msg/passage_heading.hpp>
#include <srm27_minco_interfaces/msg/passage_heading_feedback.hpp>

namespace srm27
{
namespace gazebo
{
namespace systems
{
/// \brief SrmVelocitySystem 的私有实现。
class SrmVelocitySystemPrivate
{
  /// \brief 输入缓存与超时判定使用的最近一次命令时间。
  public: void OnCmdVel(const ignition::msgs::Twist &_msg);
  public: void OnGimbalCmd(const ignition::msgs::Double &_msg);
  public: void ClearCommands();
  public: ignition::msgs::Twist CommandAt(const ignition::gazebo::UpdateInfo &_info);

  using Heading = srm27_minco_interfaces::msg::PassageHeading;
  using Feedback = srm27_minco_interfaces::msg::PassageHeadingFeedback;
  public: rclcpp::Context::SharedPtr rosContext;
  public: rclcpp::Node::SharedPtr headingNode;
  public: rclcpp::Subscription<Heading>::SharedPtr headingSub;
  public: rclcpp::Publisher<Feedback>::SharedPtr headingPub;

  public: uint64_t headingRequestId{0};
  public: int64_t headingSampleNs{0};
  public: int64_t headingFeedbackPubNs{0};
  public: int64_t headingDebugNs{0};
  public: int64_t yawTorqueDebugNs{0};
  public: int64_t driveDebugNs{0};
  public: double gimbalLowerProgress{0.0};
  public: ignition::gazebo::Entity bigPitchJoint{ignition::gazebo::kNullEntity};
  public: ignition::gazebo::Entity smallPitchJoint{ignition::gazebo::kNullEntity};
  public: bool articulated{false};
  public: bool lowering{false};
  public: bool atPassagePose{false};
  public: ignition::math::Vector3d passageAngles;
  public: bool headingAligned{false};
  public: bool lastReadyPublished{false};
  public: std::optional<Heading> latestHeadingReq;
  public: std::optional<double> SampleHeadingDelta(
      std::chrono::steady_clock::duration now, double yaw, double yawRate)
  {
    if (!headingSub) {return std::nullopt;}
    Heading req;
    rclcpp::MessageInfo info;
    while (headingSub->take(req, info)) {
      latestHeadingReq = req;
      if (!req.enabled) {lowering = false;}
    }
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    const double dt = headingSampleNs > 0 ? std::clamp((ns - headingSampleNs) * 1e-9, 0.0, 0.05) : 0.002;
    headingSampleNs = ns;
    constexpr double kGimbalActuationTime = 0.15;

    bool active = false;
    if (latestHeadingReq) {
      const auto age = ns - rclcpp::Time(latestHeadingReq->stamp).nanoseconds();
      active = latestHeadingReq->enabled && std::isfinite(latestHeadingReq->yaw) &&
        age >= -50000000 && age <= 250000000;
    }
    if (!active) {
      headingAligned = false;
      lastReadyPublished = false;
      gimbalLowerProgress = std::max(0.0, gimbalLowerProgress - dt / kGimbalActuationTime);
      return std::nullopt;
    }

    const auto & activeReq = *latestHeadingReq;
    const bool wantLower = activeReq.lower_gimbal;
    lowering = wantLower;
    if (wantLower) {
      gimbalLowerProgress = std::min(1.0, gimbalLowerProgress + dt / kGimbalActuationTime);
    } else {
      gimbalLowerProgress = std::max(0.0, gimbalLowerProgress - dt / kGimbalActuationTime);
    }
    const double error = std::remainder(activeReq.yaw - yaw, 2.0 * M_PI);
    const bool newRequest = activeReq.request_id != headingRequestId;
    if (newRequest) {
      headingAligned = false;
      headingRequestId = activeReq.request_id;
    }
    // 首次到位需完成减旋。保持阶段验证当前与短时预测角差，避免坡上转速抖动反复刹停。
    headingAligned = std::abs(error) < 0.05 &&
      (std::abs(yawRate) < 0.16 || (headingAligned && std::abs(error - yawRate * 0.1) < 0.05));
    const bool gimbalLowered = articulated ? (wantLower && atPassagePose) : gimbalLowerProgress >= 0.99;
    const bool ready = headingAligned && (!wantLower || gimbalLowered);
    if (ns - headingDebugNs >= 1000000000) {
      headingDebugNs = ns;
      RCLCPP_INFO(
        headingNode->get_logger(),
        "SrmVelocitySystem 过洞航向请求: id=%ld target=%.3f yaw=%.3f error=%.3f "
        "yaw_rate=%.3f aligned=%d ready=%d",
        static_cast<long>(activeReq.request_id), activeReq.yaw, yaw, error, yawRate,
        headingAligned, ready);
    }
    // 50 Hz（或状态跃迁时立刻）回报统一就绪状态；闭环力矩在 500 Hz 物理步直接施加。
    if (newRequest || ready != lastReadyPublished || (ns - headingFeedbackPubNs) >= 20000000) {
      headingFeedbackPubNs = ns;
      lastReadyPublished = ready;
      Feedback feedback;
      feedback.stamp = rclcpp::Time(ns, RCL_ROS_TIME);
      feedback.request_id = activeReq.request_id;
      feedback.aligned = headingAligned;
      feedback.gimbal_lowered = gimbalLowered;
      feedback.ready = ready;
      // 协议的 ALIGN 字段传当前剩余角差 yaw_delta，不传角速度命令。
      feedback.yaw_rate_command = 0.0;
      headingPub->publish(feedback);
    }
    return error;
  }

  /// \brief 输出真值里程计。
  public: void UpdateOdometry(
      const ignition::gazebo::UpdateInfo &_info,
      const ignition::gazebo::EntityComponentManager &_ecm);

  /// \brief Gazebo Transport 节点。
  public: ignition::transport::Node node;

  /// \brief 真值里程计发布者。
  public: ignition::transport::Node::Publisher odomPub;

  /// \brief 底盘 link 实体。
  public: ignition::gazebo::Entity chassisLink{
    ignition::gazebo::kNullEntity};

  /// \brief 真值里程计使用的 link 实体（默认 = 底盘；云台系导航时填 gimbal_yaw）。
  public: ignition::gazebo::Entity odomLink{
    ignition::gazebo::kNullEntity};

  /// \brief 真值里程计 link 的名字（只用于日志与 child_frame_id）。
  public: std::string odomLinkName{"base_link"};

  /// \brief 模型实体。
  public: ignition::gazebo::Entity modelEntity{
    ignition::gazebo::kNullEntity};

  public: using SimDuration = std::chrono::steady_clock::duration;

  /// \brief 接收线程只保存待采样命令，物理线程以仿真时间排队和执行。
  public: std::mutex targetVelMutex;
  public: std::optional<ignition::msgs::Twist> incoming;
  public: std::deque<std::pair<SimDuration, ignition::msgs::Twist>> pending;
  public: ignition::msgs::Twist applied;
  public: std::optional<SimDuration> lastReceived;
  public: SimDuration previousStep{};
  public: SimDuration actuationDelay{};

  /// \brief 翻车检测：开始倾斜的时刻（仿真时间），0 表示未倾斜。
  public: std::chrono::steady_clock::duration flipSimTime{0};

  /// \brief 翻车检测：是否已在持续倾斜状态。
  public: bool flipping{false};

  /// \brief 命令超时（秒），<= 0 表示不启用超时清零。
  public: double commandTimeout{0.1};

  /// \brief 参与平移的整车质量，含车轮与云台。
  public: double driveMass{0.0};

  /// \brief 平移速度的一阶响应时间（秒），可由 SDF 的 speed_response_time 覆盖。
  public: double speedResponseTime{0.0};

  /// \brief 驱动力除以整车质量的上限（m/s²），可由 max_drive_acceleration 覆盖。
  public: double maxDriveAcceleration{0.0};
  public: double brakingDeceleration{0.0};
  public: double yawResponseTime{0.0};
  public: double maxYawAcceleration{0.0};
  public: double yawInertia{0.0};

  /// \brief 真值里程计发布频率（Hz）。
  public: double odomPublishFrequency{50.0};

  /// \brief 上一次发布里程计的仿真时间。
  public: std::chrono::steady_clock::duration lastOdomSimTime{0};

  /// \brief 上一次发布里程计的位置（世界坐标）。
  public: ignition::math::Vector3d lastOdomPosition;

  /// \brief 是否已经发布过里程计。
  public: bool odomPublishInitialized{false};

  /// \brief 里程计 frame_id。
  public: std::string odomFrameId{"gazebo_world"};

  /// \brief 里程计 child_frame_id。
  public: std::string odomChildFrameId{"base_link"};

  /// \brief 云台关节实体（<gimbal_joint>，默认 gimbal_yaw_joint）。
  public: ignition::gazebo::Entity gimbalJoint{
    ignition::gazebo::kNullEntity};

  /// \brief 云台匀速自转的角速度（rad/s，<gimbal_spin_rate>；0 = 不转）。
  ///
  /// 由**仿真器自己**每步施加，不依赖任何 ROS 话题/桥接/外部脚本：
  /// 小陀螺（--yaw-mode spin）时给正/负值即可让云台连同其上的雷达匀速转，
  /// 点云因此真的在转，Point-LIO 天然"感知到"这个自转。
  public: double gimbalSpinRate{0.0};

  /// \brief 是否已经打过一次"云台自转已启用"的日志。
  public: bool gimbalSpinLogged{false};

  /// \brief 是否已经做过一次"命令 vs 实测"自检。
  public: bool gimbalSpinChecked{false};

  /// \brief 外部模式由 Gazebo Transport 接收转速，本插件统一执行关节命令。
  public: bool gimbalExternalDriver{false};
  public: std::mutex gimbalCommandMutex;
  public: double externalGimbalRate{0.0};
  public: std::chrono::steady_clock::time_point lastGimbalCommand{};

  /// \brief 输入速度（vx/vy）是否按**云台系**解释。
  ///
  /// true = 相当于实车下位机：MCU 接收的是云台系 vx/vy（导航云台系改造后的协议），
  /// 执行前按云台关节角把平移旋到底盘系；wz 始终是底盘角速度，不旋转。
  /// false（默认）= 旧行为，vx/vy 直接按底盘 link 系执行。
  public: bool commandInGimbalFrame{false};

  /// \brief Fixed gimbal mounting yaw, used when no yaw joint is driven.
  public: bool hasFixedGimbalYaw{false};
  public: double fixedGimbalYaw{0.0};

  /// \brief 云台关节角组件缺失时只告警一次。
  public: bool gimbalFrameFallbackLogged{false};
};

//////////////////////////////////////////////////
SrmVelocitySystem::SrmVelocitySystem()
  : dataPtr(std::make_unique<SrmVelocitySystemPrivate>())
{
}

//////////////////////////////////////////////////
SrmVelocitySystem::~SrmVelocitySystem() = default;

//////////////////////////////////////////////////
void SrmVelocitySystem::Configure(
    const ignition::gazebo::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    ignition::gazebo::EntityComponentManager &_ecm,
    ignition::gazebo::EventManager &/*_eventMgr*/)
{
  ignition::gazebo::Model model(_entity);
  if (!model.Valid(_ecm))
  {
    ignerr << "SrmVelocitySystem 需要挂在一个 model 上，插件被忽略。" << std::endl;
    return;
  }
  this->dataPtr->modelEntity = _entity;

  const auto modelName = model.Name(_ecm);
  auto chassisLinkName = std::string("base_link");
  if (_sdf && _sdf->HasElement("chassis_link"))
  {
    chassisLinkName = _sdf->Get<std::string>("chassis_link");
  }
  this->dataPtr->chassisLink = model.LinkByName(_ecm, chassisLinkName);
  if (this->dataPtr->chassisLink == ignition::gazebo::kNullEntity)
  {
    ignerr << "SrmVelocitySystem 找不到底盘 link [" << chassisLinkName
           << "]，插件被忽略。" << std::endl;
    return;
  }

  const auto pivot = ignition::gazebo::worldPose(this->dataPtr->chassisLink, _ecm);
  for (const auto link : model.Links(_ecm))
  {
    const auto *inertial = _ecm.Component<ignition::gazebo::components::Inertial>(link);
    if (inertial)
    {
      const double mass = inertial->Data().MassMatrix().Mass();
      this->dataPtr->driveMass += mass;
      const auto pose = ignition::gazebo::worldPose(link, _ecm);
      const auto center = pose.Pos() + pose.Rot().RotateVector(inertial->Data().Pose().Pos());
      const auto offset = pivot.Rot().RotateVectorReverse(center - pivot.Pos());
      this->dataPtr->yawInertia += inertial->Data().Moi()(2, 2) +
          mass * (offset.X() * offset.X() + offset.Y() * offset.Y());
    }
  }
  if (!std::isfinite(this->dataPtr->driveMass) || this->dataPtr->driveMass <= 0.0)
  {
    ignerr << "SrmVelocitySystem 无法取得有效整车质量，速度插件停用。" << std::endl;
    this->dataPtr->chassisLink = ignition::gazebo::kNullEntity;
    return;
  }

  auto commandTopic = std::string("cmd_vel");
  if (_sdf && _sdf->HasElement("command_topic"))
  {
    commandTopic = _sdf->Get<std::string>("command_topic");
  }
  auto odomTopic = std::string("odometry");
  if (_sdf && _sdf->HasElement("odom_topic"))
  {
    odomTopic = _sdf->Get<std::string>("odom_topic");
  }
  if (_sdf && _sdf->HasElement("command_timeout"))
  {
    this->dataPtr->commandTimeout = _sdf->Get<double>("command_timeout");
  }
  // 动力学由车模生成的 SDF 提供，拒绝缺项，避免控制器和执行端使用不同标定。
  const auto configurePositive = [&](const char *name, double &value)
  {
    value = _sdf && _sdf->HasElement(name) ? _sdf->Get<double>(name) : 0.0;
    if (!std::isfinite(value) || value <= 0.0)
    {
      ignerr << "SrmVelocitySystem: " << name << " 必须为正有限数，速度插件停用。"
             << std::endl;
      return false;
    }
    return true;
  };
  if (!configurePositive("speed_response_time", this->dataPtr->speedResponseTime) ||
      !configurePositive("max_drive_acceleration", this->dataPtr->maxDriveAcceleration) ||
      !configurePositive("braking_deceleration", this->dataPtr->brakingDeceleration) ||
      !configurePositive("yaw_response_time", this->dataPtr->yawResponseTime) ||
      !configurePositive("max_yaw_acceleration", this->dataPtr->maxYawAcceleration))
  {
    this->dataPtr->chassisLink = ignition::gazebo::kNullEntity;
    return;
  }
  if (_sdf && _sdf->HasElement("actuation_delay"))
  {
    const double seconds = _sdf->Get<double>("actuation_delay");
    if (!std::isfinite(seconds) || seconds < 0.0 ||
        (this->dataPtr->commandTimeout > 0.0 && seconds >= this->dataPtr->commandTimeout))
    {
      ignerr << "SrmVelocitySystem: 执行延迟必须非负且小于命令超时，速度插件停用。" << std::endl;
      this->dataPtr->chassisLink = ignition::gazebo::kNullEntity;
      return;
    }
    this->dataPtr->actuationDelay = std::chrono::duration_cast<SrmVelocitySystemPrivate::SimDuration>(
        std::chrono::duration<double>(seconds));
  }
  if (_sdf && _sdf->HasElement("odom_publish_frequency"))
  {
    this->dataPtr->odomPublishFrequency =
        _sdf->Get<double>("odom_publish_frequency");
  }
  if (this->dataPtr->odomPublishFrequency <= 0.0)
  {
    this->dataPtr->odomPublishFrequency = 50.0;
  }

  // 云台：仿真器直接驱动，不走 ROS 命令（小陀螺时由 SDF 给出恒定角速度）。
  // external 模式（LIO 用）由 ROS 门控经 Transport 提供转速。
  if (_sdf && _sdf->HasElement("gimbal_external_driver"))
  {
    this->dataPtr->gimbalExternalDriver = _sdf->Get<bool>("gimbal_external_driver");
  }
  auto gimbalJointName = std::string("gimbal_yaw_joint");
  if (_sdf && _sdf->HasElement("gimbal_joint"))
  {
    gimbalJointName = _sdf->Get<std::string>("gimbal_joint");
  }
  if (_sdf && _sdf->HasElement("passage_angles"))
  {
    this->dataPtr->articulated = true;
    this->dataPtr->passageAngles = _sdf->Get<ignition::math::Vector3d>("passage_angles");
    this->dataPtr->bigPitchJoint = model.JointByName(_ecm, "big_pitch_joint");
    this->dataPtr->smallPitchJoint = model.JointByName(_ecm, "small_pitch_joint");
  }
  if (_sdf && _sdf->HasElement("gimbal_spin_rate"))
  {
    this->dataPtr->gimbalSpinRate = _sdf->Get<double>("gimbal_spin_rate");
  }
  // 只要模型里给了 <gimbal_joint> 就解析（**包括转速为 0 的情形**）：
  // 转速 0 也必须持续写 JointVelocityCmd(0)，等价于把云台锁在"相对底盘不转"，
  // 也就是改造前 fixed 关节的行为。否则那是个自由关节，车一转弯云台会因惯性自己漂，
  // 雷达朝向跟着漂 —— 那会悄悄改变默认行为。
  if (_sdf && _sdf->HasElement("gimbal_joint"))
  {
    this->dataPtr->gimbalJoint = model.JointByName(
        _ecm, _sdf->Get<std::string>("gimbal_joint"));
    if (this->dataPtr->gimbalJoint == ignition::gazebo::kNullEntity)
    {
      ignerr << "SrmVelocitySystem 找不到云台关节 [" << gimbalJointName
             << "]，云台将不被驱动（检查 yaw_envelope.movable 是否为 true）。"
             << std::endl;
    }
  }

  // 输入速度坐标系：云台系导航时，vx/vy 是"云台前/左"，执行前要按云台关节角
  // 旋到底盘 link 系（等价于实车下位机按云台执行）；wz 始终是底盘角速度，不转。
  if (_sdf && _sdf->HasElement("command_in_gimbal_frame"))
  {
    this->dataPtr->commandInGimbalFrame =
        _sdf->Get<bool>("command_in_gimbal_frame");
  }
  if (_sdf && _sdf->HasElement("gimbal_fixed_yaw"))
  {
    this->dataPtr->fixedGimbalYaw = _sdf->Get<double>("gimbal_fixed_yaw");
    this->dataPtr->hasFixedGimbalYaw =
        std::isfinite(this->dataPtr->fixedGimbalYaw);
  }
  if (this->dataPtr->commandInGimbalFrame &&
      !this->dataPtr->hasFixedGimbalYaw &&
      this->dataPtr->gimbalJoint == ignition::gazebo::kNullEntity)
  {
    ignerr << "SrmVelocitySystem: command_in_gimbal_frame=true 但找不到云台关节 ["
           << gimbalJointName << "]，vx/vy 将按底盘系执行（云台系导航会跑偏）。"
           << std::endl;
  }

  // 真值里程计的输出 link：默认底盘；云台系导航填 gimbal_yaw（odom -> gimbal_yaw）。
  auto odomLinkName = chassisLinkName;
  if (_sdf && _sdf->HasElement("odom_link"))
  {
    odomLinkName = _sdf->Get<std::string>("odom_link");
  }
  this->dataPtr->odomLinkName = odomLinkName;
  this->dataPtr->odomLink = this->dataPtr->chassisLink;
  if (odomLinkName != chassisLinkName)
  {
    const auto resolved = model.LinkByName(_ecm, odomLinkName);
    if (resolved == ignition::gazebo::kNullEntity)
    {
      ignerr << "SrmVelocitySystem 找不到里程计 link [" << odomLinkName
             << "]，回退到底盘 [" << chassisLinkName << "]。" << std::endl;
      this->dataPtr->odomLinkName = chassisLinkName;
    }
    else
    {
      this->dataPtr->odomLink = resolved;
    }
  }

  if (_sdf->Get<bool>("passage_alignment", false).first) {
    auto & d = *this->dataPtr;
    d.rosContext = std::make_shared<rclcpp::Context>();
    d.rosContext->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(d.rosContext).use_global_arguments(false);
    d.headingNode = std::make_shared<rclcpp::Node>("chassis_heading", "/" + modelName, options);
    using Heading = srm27_minco_interfaces::msg::PassageHeading;
    using Feedback = srm27_minco_interfaces::msg::PassageHeadingFeedback;
    d.headingSub = d.headingNode->create_subscription<Heading>("passage/heading_request", 1,
        [](Heading::ConstSharedPtr) {});
    d.headingPub = d.headingNode->create_publisher<Feedback>("passage/heading_feedback", 1);
  }
  const auto resolvedCommandTopic = modelName + "/" + commandTopic;
  const auto resolvedOdomTopic = modelName + "/" + odomTopic;

  // ROS/Transport 回调只更新输入缓存，速度在 PreUpdate 中统一施加。
  this->dataPtr->node.Subscribe(
      resolvedCommandTopic, &SrmVelocitySystemPrivate::OnCmdVel,
      this->dataPtr.get());
  if (this->dataPtr->gimbalExternalDriver)
  {
    const auto resolvedGimbalTopic = modelName + "/gimbal_cmd_vel";
    this->dataPtr->node.Subscribe(
        resolvedGimbalTopic, &SrmVelocitySystemPrivate::OnGimbalCmd,
        this->dataPtr.get());
    ignmsg << "SrmVelocitySystem 云台外部命令订阅 [" << resolvedGimbalTopic
           << "]" << std::endl;
  }
  this->dataPtr->odomPub =
      this->dataPtr->node.Advertise<ignition::msgs::Odometry>(
          resolvedOdomTopic);

  this->dataPtr->odomFrameId = modelName + "/odom";
  this->dataPtr->odomChildFrameId = modelName + "/" +
      ignition::common::replaceAll(this->dataPtr->odomLinkName, "::", "/");

  ignmsg << "SrmVelocitySystem 已就绪: 底盘 [" << chassisLinkName
         << ", "
         << (this->dataPtr->commandInGimbalFrame ? "云台系 vx/vy（按关节角旋到底盘）"
                                                 : "车体系速度")
         << "], 订阅 [" << resolvedCommandTopic << "], 发布 ["
         << resolvedOdomTopic << "], 里程计 link ["
         << this->dataPtr->odomLinkName << "], 命令超时 "
         << this->dataPtr->commandTimeout << " s" << std::endl;
}

//////////////////////////////////////////////////
void SrmVelocitySystemPrivate::OnCmdVel(const ignition::msgs::Twist &_msg)
{
  std::lock_guard<std::mutex> lock(this->targetVelMutex);
  this->incoming = _msg;
}

void SrmVelocitySystemPrivate::OnGimbalCmd(const ignition::msgs::Double &_msg)
{
  const double rate = _msg.data();
  if (!std::isfinite(rate)) {return;}
  std::lock_guard<std::mutex> lock(this->gimbalCommandMutex);
  this->externalGimbalRate = std::clamp(rate, -8.0, 8.0);
  this->lastGimbalCommand = std::chrono::steady_clock::now();
}

void SrmVelocitySystemPrivate::ClearCommands()
{
  this->incoming.reset();
  this->pending.clear();
  this->applied.Clear();
  this->lastReceived.reset();
}

ignition::msgs::Twist SrmVelocitySystemPrivate::CommandAt(
    const ignition::gazebo::UpdateInfo &_info)
{
  std::lock_guard<std::mutex> lock(this->targetVelMutex);
  const auto now = _info.simTime;
  if (_info.paused || now < this->previousStep)
  {
    this->ClearCommands();
  }
  this->previousStep = now;
  if (_info.paused)
  {
    return this->applied;
  }

  if (this->incoming)
  {
    this->pending.emplace_back(now + this->actuationDelay, std::move(*this->incoming));
    this->incoming.reset();
    this->lastReceived = now;
  }
  if (this->lastReceived && this->commandTimeout > 0.0 &&
      now - *this->lastReceived > std::chrono::duration<double>(this->commandTimeout))
  {
    this->ClearCommands();
    ignwarn << "SrmVelocitySystem: 仿真时间内未收到新命令，已清空执行队列。" << std::endl;
  }
  while (!this->pending.empty() && this->pending.front().first <= now)
  {
    this->applied = std::move(this->pending.front().second);
    this->pending.pop_front();
  }
  return this->applied;
}

//////////////////////////////////////////////////
void SrmVelocitySystem::PreUpdate(
    const ignition::gazebo::UpdateInfo &_info,
    ignition::gazebo::EntityComponentManager &_ecm)
{
  if (this->dataPtr->chassisLink == ignition::gazebo::kNullEntity)
  {
    return;
  }

  ignition::gazebo::Link chassisLink(this->dataPtr->chassisLink);
  // 与 MecanumDrive2 的速度分支保持一致：确保后续读取的组件存在。
  if (!_ecm.Component<ignition::gazebo::components::WorldPose>(
          this->dataPtr->chassisLink))
  {
    _ecm.CreateComponent(
        this->dataPtr->chassisLink, ignition::gazebo::components::WorldPose());
  }
  if (!_ecm.Component<ignition::gazebo::components::LinearVelocity>(
          this->dataPtr->chassisLink))
  {
    _ecm.CreateComponent(
        this->dataPtr->chassisLink,
        ignition::gazebo::components::LinearVelocity());
  }
  if (!_ecm.Component<ignition::gazebo::components::AngularVelocity>(
          this->dataPtr->chassisLink))
  {
    _ecm.CreateComponent(
        this->dataPtr->chassisLink,
        ignition::gazebo::components::AngularVelocity());
  }
  // 里程计 link 与底盘不同（云台系导航）时，同样保证这三个组件存在。
  if (this->dataPtr->odomLink != ignition::gazebo::kNullEntity &&
      this->dataPtr->odomLink != this->dataPtr->chassisLink)
  {
    if (!_ecm.Component<ignition::gazebo::components::WorldPose>(
            this->dataPtr->odomLink))
    {
      _ecm.CreateComponent(
          this->dataPtr->odomLink, ignition::gazebo::components::WorldPose());
    }
    if (!_ecm.Component<ignition::gazebo::components::LinearVelocity>(
            this->dataPtr->odomLink))
    {
      _ecm.CreateComponent(
          this->dataPtr->odomLink,
          ignition::gazebo::components::LinearVelocity());
    }
    if (!_ecm.Component<ignition::gazebo::components::AngularVelocity>(
            this->dataPtr->odomLink))
    {
      _ecm.CreateComponent(
          this->dataPtr->odomLink,
          ignition::gazebo::components::AngularVelocity());
    }
  }

  const auto targetVel = this->dataPtr->CommandAt(_info);
  if (_info.paused)
  {
    return;
  }

  const auto linearVel =
      _ecm.Component<ignition::gazebo::components::LinearVelocity>(
          this->dataPtr->chassisLink)->Data();
  const auto angularVel =
      _ecm.Component<ignition::gazebo::components::AngularVelocity>(
          this->dataPtr->chassisLink)->Data();

  // 爬坡或碰撞翻倒后，车体接触会阻挡平移。
  // 倾角 >25° 持续 2 sim 秒则扶正：保留 xy 与 yaw，roll/pitch 归零，
  // 抬回安全高度并清空残余速度。
  const auto wpComp =
      _ecm.Component<ignition::gazebo::components::WorldPose>(
          this->dataPtr->chassisLink);
  if (wpComp)
  {
    const ignition::math::Quaterniond rot(wpComp->Data().Rot());
    const double roll = std::atan2(
        2.0 * (rot.W() * rot.X() + rot.Y() * rot.Z()),
        1.0 - 2.0 * (rot.X() * rot.X() + rot.Y() * rot.Y()));
    const double pitch = std::asin(std::max(-1.0, std::min(1.0,
        2.0 * (rot.W() * rot.Y() - rot.Z() * rot.X()))));
    const double tilt = std::max(std::abs(roll), std::abs(pitch));
    if (tilt > 0.44)  // ~25°
    {
      if (!this->dataPtr->flipping)
      {
        this->dataPtr->flipping = true;
        this->dataPtr->flipSimTime = _info.simTime;
      }
      if (_info.simTime - this->dataPtr->flipSimTime >
          std::chrono::duration<double>(2.0))
      {
        ignition::math::Pose3d upright(
            wpComp->Data().Pos().X(), wpComp->Data().Pos().Y(), 0.30,
            0.0, 0.0, rot.Yaw());
        // ign-gazebo 6 的 Link 没有 SetWorldPose，直接改 WorldPose 组件并标记变更。
        auto poseMut =
            _ecm.Component<ignition::gazebo::components::WorldPose>(
                this->dataPtr->chassisLink);
        if (poseMut)
        {
          poseMut->Data() = upright;
          _ecm.SetChanged(
              this->dataPtr->chassisLink,
              ignition::gazebo::components::WorldPose::typeId);
        }
        ignition::gazebo::Link chassisLink(this->dataPtr->chassisLink);
        chassisLink.SetLinearVelocity(
            _ecm, ignition::math::Vector3d::Zero);
        chassisLink.SetAngularVelocity(
            _ecm, ignition::math::Vector3d::Zero);
        {
          std::lock_guard<std::mutex> lock(this->dataPtr->targetVelMutex);
          this->dataPtr->ClearCommands();
        }
        this->dataPtr->flipping = false;
        ignwarn << "SrmVelocitySystem: 检测到翻车（倾角 "
                << tilt * 57.2958 << "°），已自动复位。" << std::endl;
      }
      return;  // 翻车等待复位期间不施加平面速度
    }
    this->dataPtr->flipping = false;
  }

  // 指令与测得的速度均在底盘 link 坐标系，最终只把施加的力转换到世界系。
  // 唯一可能发生的旋转是"云台系 -> 底盘系"（command_in_gimbal_frame），它模拟
  // 实车下位机按云台的"前"执行 vx/vy；wz 始终是底盘角速度，不参与旋转。
  const double vx = std::isfinite(targetVel.linear().x())
      ? targetVel.linear().x() : 0.0;
  const double vy = std::isfinite(targetVel.linear().y())
      ? targetVel.linear().y() : 0.0;
  const double wz = std::isfinite(targetVel.angular().z())
      ? targetVel.angular().z() : 0.0;

  double vxBody = vx;
  double vyBody = vy;
  if (this->dataPtr->commandInGimbalFrame && this->dataPtr->hasFixedGimbalYaw)
  {
    const double c = std::cos(this->dataPtr->fixedGimbalYaw);
    const double s = std::sin(this->dataPtr->fixedGimbalYaw);
    vxBody = c * vx - s * vy;
    vyBody = s * vx + c * vy;
  }
  else if (this->dataPtr->commandInGimbalFrame &&
      this->dataPtr->gimbalJoint != ignition::gazebo::kNullEntity)
  {
    auto *jointPos =
        _ecm.Component<ignition::gazebo::components::JointPosition>(
            this->dataPtr->gimbalJoint);
    if (jointPos == nullptr || jointPos->Data().empty())
    {
      if (!this->dataPtr->gimbalFrameFallbackLogged)
      {
        this->dataPtr->gimbalFrameFallbackLogged = true;
        ignwarn << "SrmVelocitySystem: 云台关节角不可用，vx/vy 暂按底盘系执行。"
                << std::endl;
      }
    }
    else
    {
      // v_body = Rz(theta) · v_gimbal，theta = 云台相对底盘的关节角（+z，右正）。
      const double theta = jointPos->Data()[0];
      const double c = std::cos(theta);
      const double s = std::sin(theta);
      vxBody = c * vx - s * vy;
      vyBody = s * vx + c * vy;
    }
  }

  if (wpComp)
  {
    // 直接覆盖速度时，物理引擎的加速度漏掉驱动分量，IMU 可能只测到反向摩擦。
    // 用有限推力跟踪速度，让加减速经过物理积分并进入原生 IMU。
    const auto headingDelta = this->dataPtr->SampleHeadingDelta(
        _info.simTime, wpComp->Data().Rot().Yaw(), angularVel.Z());
    const auto rotation = wpComp->Data().Rot();
    // WorldLinearVel is expressed in world coordinates, while vxBody/vyBody
    // are chassis coordinates. Compare velocities in one frame before
    // applying the body-frame acceleration as a world wrench. This matters
    // most during passage, where the chassis often turns close to pi radians.
    const auto bodyLinearVel = rotation.RotateVectorReverse(linearVel);
    const double speedResponseTime = this->dataPtr->speedResponseTime;
    ignition::math::Vector3d acceleration(
        (vxBody - bodyLinearVel.X()) / speedResponseTime,
        (vyBody - bodyLinearVel.Y()) / speedResponseTime, 0.0);
    // A protocol yaw is only authorized after the passage controller has
    // stopped the chassis. Contact impulses can still inject a large planar
    // velocity while the body rotates, especially at the entrance wall. Hold
    // the simulated chassis translation at zero for the active yaw request so
    // the simulator follows the same stop-before-yaw contract as the real
    // command mux.
    const bool passage_turn_hold = headingDelta &&
      (std::abs(*headingDelta) > 0.05 || std::abs(angularVel.Z()) > 0.16);
    if (passage_turn_hold) {
      chassisLink.SetLinearVelocity(_ecm, ignition::math::Vector3d::Zero);
      acceleration = ignition::math::Vector3d::Zero;
    }
    const auto simNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
        _info.simTime).count();
    if (this->dataPtr->headingNode && simNs - this->dataPtr->driveDebugNs >= 1000000000)
    {
      this->dataPtr->driveDebugNs = simNs;
      RCLCPP_INFO(
        this->dataPtr->headingNode->get_logger(),
        "SrmVelocitySystem 平移执行诊断: target_gimbal=(%.3f,%.3f) target_body=(%.3f,%.3f) "
        "velocity_world=(%.3f,%.3f) velocity_body=(%.3f,%.3f) acceleration_body=(%.3f,%.3f) "
        "yaw=%.3f",
        vx, vy, vxBody, vyBody, linearVel.X(), linearVel.Y(), bodyLinearVel.X(),
        bodyLinearVel.Y(), acceleration.X(), acceleration.Y(), rotation.Yaw());
    }
    const bool braking =
        acceleration.X() * bodyLinearVel.X() + acceleration.Y() * bodyLinearVel.Y() < 0.0;
    const double limit = braking ? this->dataPtr->brakingDeceleration
                                 : this->dataPtr->maxDriveAcceleration;
    const double norm = acceleration.Length();
    if (norm > limit)
    {
      acceleration *= limit / norm;
    }
    // 平移和 yaw 都通过力/力矩由物理引擎积分，保留接触和 IMU 动态响应。
    double yawAcceleration = headingDelta
        ? std::clamp(
            12.0 * *headingDelta - 5.0 * angularVel.Z(),
            -this->dataPtr->maxYawAcceleration, this->dataPtr->maxYawAcceleration)
        : std::clamp(
            (wz - angularVel.Z()) / this->dataPtr->yawResponseTime,
            -this->dataPtr->maxYawAcceleration, this->dataPtr->maxYawAcceleration);
    // Static friction can hold the chassis a few degrees short of the passage
    // target when the proportional torque falls below breakaway. Preserve the
    // strict 0.05 rad alignment test, while applying a small bounded breakaway
    // acceleration only when the chassis is nearly stopped and still outside
    // that tolerance. The damping term takes over as soon as yaw motion begins.
    if (headingDelta && std::abs(*headingDelta) > 0.05 && std::abs(angularVel.Z()) < 0.08)
    {
      constexpr double kBreakawayYawAcceleration = 2.0;
      const double minimum = std::min(
        kBreakawayYawAcceleration, this->dataPtr->maxYawAcceleration);
      if (std::abs(yawAcceleration) < minimum)
      {
        yawAcceleration = std::copysign(minimum, *headingDelta);
      }
    }
    if (headingDelta && this->dataPtr->headingNode)
    {
      const auto simNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
          _info.simTime).count();
      if (simNs - this->dataPtr->yawTorqueDebugNs >= 1000000000)
      {
        this->dataPtr->yawTorqueDebugNs = simNs;
        const double torque = this->dataPtr->yawInertia * yawAcceleration;
        RCLCPP_INFO(
          this->dataPtr->headingNode->get_logger(),
          "SrmVelocitySystem 航向力矩: yaw_accel=%.3f inertia=%.3f torque=%.3f "
          "angular_z=%.3f command_wz=%.3f",
          yawAcceleration, this->dataPtr->yawInertia, torque, angularVel.Z(), wz);
      }
    }
    chassisLink.AddWorldWrench(_ecm,
        rotation.RotateVector(acceleration) * this->dataPtr->driveMass,
        rotation.RotateVector({0.0, 0.0, this->dataPtr->yawInertia * yawAcceleration}));
  }

  auto &drive = *this->dataPtr;
  if (drive.articulated)
  {
    // Hold the last posture across stale heading packets. Only an explicit
    // release may raise the assembly while the chassis is stopped.
    const auto servo = [&](ignition::gazebo::Entity joint, double angle)
    {
      using namespace ignition::gazebo::components;
      if (joint == ignition::gazebo::kNullEntity) {return false;}
      auto *pos = _ecm.Component<JointPosition>(joint);
      if (!pos) {
        _ecm.CreateComponent(joint, JointPosition());
        return false;
      }
      if (pos->Data().empty() || !std::isfinite(pos->Data()[0])) {return false;}
      const double error = std::remainder(
        (drive.lowering ? angle : 0.0) - pos->Data()[0], 2.0 * M_PI);
      // Normal pitch is baked into the joint origin. Lock at q=0 only
      // after returning smoothly, and never constrain the big yaw here.
      if (!drive.lowering && joint != drive.gimbalJoint && std::abs(error) < 0.002) {
        _ecm.SetComponentData<JointVelocityCmd>(joint, {0.0});
        _ecm.SetComponentData<JointPositionReset>(joint, {0.0});
        return true;
      }
      const double velocity = std::clamp(40.0 * error, -4.0, 4.0);
      _ecm.SetComponentData<JointVelocityCmd>(joint, {velocity});
      return std::abs(error) < 0.002;
    };
    const bool big = servo(drive.bigPitchJoint, drive.passageAngles.X());
    const bool small = servo(drive.smallPitchJoint, drive.passageAngles.Y());
    // 正常姿态只保持 pitch。大 yaw 由云台决策控制，过洞折叠及复位期间
    // 才由姿态控制接管，防止正常姿态每步拉回零位并覆盖决策转速。
    if (drive.lowering || drive.gimbalLowerProgress > 0.0)
    {
      const bool yaw = servo(drive.gimbalJoint, drive.passageAngles.Z());
      drive.atPassagePose = drive.lowering && big && small && yaw;
      return;
    }
    drive.atPassagePose = false;
  }

  // 云台匀速自转或外部决策请求：每个物理步都写一次 JointVelocityCmd。
  // 外部模式使用同一个 Gazebo Transport 插件接收决策转发的速度，避免
  // JointController 在不同 Fortress 版本中的订阅路径差异。
  if (this->dataPtr->gimbalJoint != ignition::gazebo::kNullEntity)
  {
    double gimbalRate = this->dataPtr->gimbalSpinRate;
    bool applyGimbal = !this->dataPtr->gimbalExternalDriver;
    if (this->dataPtr->gimbalExternalDriver)
    {
      std::lock_guard<std::mutex> lock(this->dataPtr->gimbalCommandMutex);
      const auto age = std::chrono::steady_clock::now() - this->dataPtr->lastGimbalCommand;
      if (this->dataPtr->lastGimbalCommand.time_since_epoch().count() != 0 &&
          age <= std::chrono::milliseconds(350))
      {
        gimbalRate = this->dataPtr->externalGimbalRate;
        applyGimbal = true;
      }
    }
    if (!applyGimbal) {gimbalRate = 0.0;}
    auto *jointVelCmd =
        _ecm.Component<ignition::gazebo::components::JointVelocityCmd>(
            this->dataPtr->gimbalJoint);
    if (jointVelCmd == nullptr)
    {
      _ecm.CreateComponent(
          this->dataPtr->gimbalJoint,
          ignition::gazebo::components::JointVelocityCmd({gimbalRate}));
    }
    else
    {
      jointVelCmd->Data() = {gimbalRate};
    }
    if (!this->dataPtr->gimbalSpinLogged)
    {
      // 用 warn 而不是 dbg：默认日志级别下也要能看见，否则"云台为什么不转"
      // 只能靠猜。这一行同时回答两个问题：关节有没有被接管、当前转速是多少。
      ignwarn << "SrmVelocitySystem: 云台关节已接管，角速度 "
              << this->dataPtr->gimbalSpinRate
              << " rad/s（0 = 锁定在相对底盘不转；非零 = 匀速自转）。"
              << std::endl;
      this->dataPtr->gimbalSpinLogged = true;
    }
  }


}

//////////////////////////////////////////////////
void SrmVelocitySystem::PostUpdate(
    const ignition::gazebo::UpdateInfo &_info,
    const ignition::gazebo::EntityComponentManager &_ecm)
{
  // 云台自检（只做一次）：命令了转速但关节实际不动，说明"模型里关节/驱动力路径"有问题，
  // 而不是参数没传到。这样下次一跑就能凭日志区分是"模型没建对"还是"命令没生效"。
  if (!this->dataPtr->gimbalSpinChecked &&
      this->dataPtr->gimbalJoint != ignition::gazebo::kNullEntity &&
      this->dataPtr->gimbalSpinRate != 0.0 &&
      _info.simTime > std::chrono::seconds(2))
  {
    this->dataPtr->gimbalSpinChecked = true;
    const auto *jointVel =
        _ecm.Component<ignition::gazebo::components::JointVelocity>(
            this->dataPtr->gimbalJoint);
    const double measured = (jointVel != nullptr && !jointVel->Data().empty())
        ? jointVel->Data()[0] : 0.0;
    if (std::abs(measured - this->dataPtr->gimbalSpinRate) >
        0.5 * std::abs(this->dataPtr->gimbalSpinRate))
    {
      ignwarn << "SrmVelocitySystem: 云台自检失败 —— 命令 "
              << this->dataPtr->gimbalSpinRate << " rad/s，实测 " << measured
              << " rad/s。关节存在但没被驱动：查 SDF 的关节类型/限位、以及 "
                 "JointVelocityCmd 是否被物理引擎接受。" << std::endl;
    }
    else
    {
      ignwarn << "SrmVelocitySystem: 云台自检通过 —— 实测 " << measured
              << " rad/s（命令 " << this->dataPtr->gimbalSpinRate
              << " rad/s），云台确实在转。" << std::endl;
    }
  }


  this->dataPtr->UpdateOdometry(_info, _ecm);
}

//////////////////////////////////////////////////
void SrmVelocitySystemPrivate::UpdateOdometry(
    const ignition::gazebo::UpdateInfo &_info,
    const ignition::gazebo::EntityComponentManager &_ecm)
{
  if (this->chassisLink == ignition::gazebo::kNullEntity || _info.paused)
  {
    return;
  }
  const auto odomLink = this->odomLink == ignition::gazebo::kNullEntity
      ? this->chassisLink : this->odomLink;
  const auto poseComp =
      _ecm.Component<ignition::gazebo::components::WorldPose>(odomLink);
  const auto linearVelComp =
      _ecm.Component<ignition::gazebo::components::LinearVelocity>(odomLink);
  const auto angularVelComp =
      _ecm.Component<ignition::gazebo::components::AngularVelocity>(odomLink);
  if (!poseComp || !linearVelComp || !angularVelComp)
  {
    return;
  }

  const auto period = std::chrono::duration<double>(
      1.0 / this->odomPublishFrequency);
  const auto elapsed = _info.simTime - this->lastOdomSimTime;
  if (this->odomPublishInitialized && elapsed >= std::chrono::steady_clock::duration::zero() &&
      elapsed <
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(period))
  {
    return;
  }
  const auto chassisPose = poseComp->Data();
  auto linearVel = linearVelComp->Data();
  if (this->odomPublishInitialized && elapsed > std::chrono::steady_clock::duration::zero())
  {
    // DART 在位姿静止时仍可能保留旧线速度，使用同一组里程计位姿和时间差分。
    const auto worldVelocity = (chassisPose.Pos() - this->lastOdomPosition) /
        std::chrono::duration<double>(elapsed).count();
    linearVel = chassisPose.Rot().RotateVectorReverse(worldVelocity);
  }
  this->lastOdomSimTime = _info.simTime;
  this->lastOdomPosition = chassisPose.Pos();
  this->odomPublishInitialized = true;
  const auto angularVel = angularVelComp->Data();

  ignition::msgs::Odometry msg;
  msg.mutable_pose()->mutable_position()->set_x(chassisPose.X());
  msg.mutable_pose()->mutable_position()->set_y(chassisPose.Y());
  msg.mutable_pose()->mutable_position()->set_z(chassisPose.Z());
  // 真值位姿保留**完整三维姿态**（含 roll/pitch），不再压成只有 yaw：
  // 下游真值里程计适配器要用完整底盘位姿组合雷达外参、变换点云并喂给地形分析，
  // 只发 yaw 会让上坡时的雷达位姿失真（实测 pitch 约 -9°，车前方 1 m 的点高度
  // 误差约 0.2 m）。二维导航需要的 x/y/yaw 由状态适配层显式提取，不在这一层压平。
  ignition::msgs::Set(msg.mutable_pose()->mutable_orientation(), chassisPose.Rot());

  // Link 坐标系的真实执行速度，供"实际运动速度"与指令对照；角速度同样保留三维，
  // 便于事后判断爬坡时的俯仰/横滚角速度是真实存在还是链路误差。
  msg.mutable_twist()->mutable_linear()->set_x(linearVel.X());
  msg.mutable_twist()->mutable_linear()->set_y(linearVel.Y());
  msg.mutable_twist()->mutable_linear()->set_z(linearVel.Z());
  msg.mutable_twist()->mutable_angular()->set_x(angularVel.X());
  msg.mutable_twist()->mutable_angular()->set_y(angularVel.Y());
  msg.mutable_twist()->mutable_angular()->set_z(angularVel.Z());

  msg.mutable_header()->mutable_stamp()->CopyFrom(
      ignition::msgs::Convert(_info.simTime));
  auto frame = msg.mutable_header()->add_data();
  frame->set_key("frame_id");
  frame->add_value(this->odomFrameId);
  auto childFrame = msg.mutable_header()->add_data();
  childFrame->set_key("child_frame_id");
  childFrame->add_value(this->odomChildFrameId);

  this->odomPub.Publish(msg);
}
}  // namespace systems
}  // namespace gazebo
}  // namespace srm27

IGNITION_ADD_PLUGIN(
    srm27::gazebo::systems::SrmVelocitySystem,
    ignition::gazebo::System,
    srm27::gazebo::systems::SrmVelocitySystem::ISystemConfigure,
    srm27::gazebo::systems::SrmVelocitySystem::ISystemPreUpdate,
    srm27::gazebo::systems::SrmVelocitySystem::ISystemPostUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
    srm27::gazebo::systems::SrmVelocitySystem,
    "srm27::gazebo::systems::SrmVelocitySystem")
