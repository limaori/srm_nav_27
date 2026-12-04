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

#ifndef SRM27_MINCO_CONTROLLER__MINCO_MPC_CONTROLLER_HPP_
#define SRM27_MINCO_CONTROLLER__MINCO_MPC_CONTROLLER_HPP_

#include <Eigen/Core>
#include <atomic>
#include <cstdint>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <mutex>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "srm27_map_adapter/costmap_adapter.hpp"
#include "srm27_map_core/esdf_2d.hpp"
#include "srm27_minco_controller/command_frame.hpp"
#include "srm27_minco_controller/diagnostics.hpp"
#include "srm27_minco_controller/passage_preview.hpp"
#include "srm27_minco_controller/passage_progress.hpp"
#include "srm27_minco_controller/state_adapter.hpp"
#include "srm27_minco_controller/terminal_stop.hpp"
#include "srm27_minco_controller/yaw_policy.hpp"
#include "srm27_minco_core/minco_optimizer.hpp"
#include "srm27_minco_core/mpc_solver.hpp"
#include "srm27_minco_core/recovery_decider.hpp"
#include "srm27_minco_core/replan_manager.hpp"
#include "srm27_minco_core/tracking_reference.hpp"
#include "srm27_minco_core/trajectory_validator.hpp"
#include "srm27_minco_core/types.hpp"
#include "srm27_minco_interfaces/msg/minco_path_request.hpp"
#include "srm27_minco_interfaces/msg/minco_trajectory.hpp"
#include "srm27_minco_interfaces/msg/passage_heading.hpp"
#include "srm27_minco_interfaces/msg/passage_heading_feedback.hpp"
#include "srm27_minco_pipeline/planning_worker.hpp"
#include "std_msgs/msg/u_int32.hpp"

namespace srm27_minco_controller
{

// MINCO 前端流水线（2026-11-26 抽到 srm27_minco_pipeline，规划器与控制器共用）。
using srm27_minco_pipeline::PlanningRequest;
using srm27_minco_pipeline::PlanningResult;
using srm27_minco_pipeline::PlanningWorker;

/// \brief MINCO + MPC 的 Nav2 `FollowPath` 控制器插件。
///
/// 结构（方案 §4.1、§4.3）：
///  * 控制线程（`computeVelocityCommands`）：取一致状态、维护地图快照与距离场、做
///    轨迹复验、构造跟踪参考、求解 MPC、校验并返回车体系 `TwistStamped`。
///  * 后台线程（`PlanningWorker`）：前端初值 + 两阶段 MINCO + 独立轨迹验证，只产出
///    不可变轨迹快照，不发布任何速度。
///  * 唯一速度出口是 Nav2 标准返回路径；插件不直连串口、Gazebo 或 mux。
class MincoMpcController : public nav2_core::Controller
{
public:
  MincoMpcController() = default;
  ~MincoMpcController() override;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & _parent, std::string _name,
    std::shared_ptr<tf2_ros::Buffer> _tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> _costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & _path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & _pose, const geometry_msgs::msg::Twist & _velocity,
    nav2_core::GoalChecker * _goal_checker) override;

  void setSpeedLimit(const double & _speed_limit, const bool & _percentage) override;

private:
  friend struct CommandContinuityTestPeer;
  /// \brief 声明并读取参数；非法配置直接失败并报清楚原因。
  bool loadParameters(std::string * _reason);

  /// \brief 由配置建立 MPC 模型与求解器。
  bool configureSolver(std::string * _reason);

  /// \brief 构造轨迹校验器配置。
  ///
  /// 控制周期内的复验（`validator_`）与后台工作线程使用**同一份**配置，
  /// 只有速度/加速度上限按当前有效约束覆盖。
  srm27_minco_core::TrajectoryValidatorConfig makeValidatorConfig() const;

  /// \brief 每个控制周期刷新地图快照与距离场。
  void refreshMap(double _stamp);
  void inhibitSpin();

  /// \brief 依据重规划策略提交一次后台规划请求。
  void requestReplan(
    const srm27_minco_core::State2D & _state, const PlanarCommandLimits & _planar,
    double _now_stamp, double _now_steady);

  bool publishExternalRequestIfDue(const PlanarCommandLimits & planar);
  /// \brief 取回并提交后台规划结果。
  ///
  /// `_state` 只用于规划失败时的脱困分诊（读自身净空），不参与轨迹提交。
  void refreshExternalTrajectory(
    const srm27_minco_core::State2D & state, double now_stamp, const PlanarCommandLimits & planar);
  void harvestPlanningResult(const State2D & _state, double _now_stamp);

  /// \brief 把里程计坐标系下的路径转换到规划坐标系。
  bool updatePathInPlanningFrame(double _now_stamp, std::string * _reason);

  /// \brief 轨迹作废（新目标、取消、限速收紧、定位重置、失活）。
  void invalidateTrajectory(const std::string & _reason, double _now_stamp);

  /// \brief 自转请求进线（阶段二小陀螺）：`kSpin` 模式下把新鲜请求喂给航向策略，
  ///   超时视为撤回；其余模式只更新诊断，不触碰策略。
  void refreshSpinRequest();

  /// \brief 组装一条受控零速度命令并记录停止原因。
  geometry_msgs::msg::TwistStamped stopCommand(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node, const std::string & _reason,
    double _now_stamp);

  /// \brief 发布规划器实际使用的局部路径（可视化，不参与控制）。
  void publishPlanningInputPath(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node, double _now_stamp);

  /// \brief 发布 MINCO 轨迹与 MPC 预测轨迹（可视化，不参与控制）。
  void publishVisualization(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node,
    const srm27_minco_core::Trajectory2D & _trajectory,
    const srm27_minco_core::MpcSolution & _solution, double _now_stamp);

  /// \brief 发布诊断。
  void publishDiagnostics(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node, const ControllerDiagnostics & _diag,
    double _now_stamp);

  /// \brief 从已提交轨迹提取热启动初值。
  void updateWarmStart(const srm27_minco_core::Trajectory2D & _trajectory);

  // === 脱困（迁移自 navi_minco_bit 的 RecoverServer + MincoFsm::RECOVERING） ===

  /// \brief 汇报一次规划失败，达标即进入脱困并算出逃逸速度。
  ///
  /// 只在"自身被卡死"（自身净空 < `recovery_stuck_clearance_`）时才计数；
  /// 净空充足但规划失败属于"前方路障"，应交给重规划绕路而不是脱困。
  /// \return 是否已进入脱困状态。
  bool handlePlanningFailure(const State2D & _state, double _now_stamp);

  /// \brief 脱困期间每个控制周期调用：判成功 / 判超时，未退出则输出逃逸命令。
  /// \return `true` 表示本周期命令已由脱困接管，调用方必须直接返回它。
  bool updateRecovery(
    const State2D & _state, double _now_stamp,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node,
    geometry_msgs::msg::TwistStamped * _command);

  /// \brief 将规划系逃逸速度转换到当前 command_frame，自转为零。
  geometry_msgs::msg::TwistStamped makeEscapeCommand(
    const State2D & _state, const Eigen::Vector2d & _escape_velocity,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node);

  /// \brief 发布脱困可视化（逃逸方向箭头 + 当前净空球），不参与控制。
  void publishRecoveryDebug(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & _node, const State2D & _state,
    double _clearance);

  /// \brief 退出脱困并清理状态（成功/超时/新目标/取消/失活共用）。
  void leaveRecovery(const char * _exit_reason, double _now_stamp);

  /// \brief 在读取输入之前清理控制调用长时间中断后留下的恢复状态。
  bool abortStaleRecovery(double _now_stamp, double _call_gap_sec);

  void configurePassages(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
  using HeadingRequest = srm27_minco_interfaces::msg::PassageHeading;
  using HeadingFeedback = srm27_minco_interfaces::msg::PassageHeadingFeedback;
  void publishHeading(const rclcpp::Time & stamp, double yaw, bool enabled);
  void releasePassage(const rclcpp::Time & stamp);
  std::optional<geometry_msgs::msg::TwistStamped> computePassageCommand(
    const State2D & state, double reaction_time, double brake_deceleration,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
  void publishPassageOccupancy(const srm27_map_core::Passage & lane, const rclcpp::Time & stamp);
  void publishPassageCommit(const rclcpp::Time & stamp, bool committed);
  PlanarCommandLimits planarLimits() const;

  std::vector<srm27_map_core::Passage> passage_lanes_;
  std::vector<double> passage_retry_at_;
  uint64_t passage_heading_id_{0};
  rclcpp_lifecycle::LifecyclePublisher<HeadingRequest>::SharedPtr heading_pub_;
  rclcpp::Subscription<HeadingFeedback>::SharedPtr heading_sub_;
  HeadingFeedback::ConstSharedPtr heading_feedback_;
  Eigen::Vector2d passage_half_size_{0.30, 0.30};
  double passage_costmap_period_{0.0};
  double passage_static_half_width_{0.0};
  double passage_corner_cut_{0.0};
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr
    passage_rotation_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
    passage_occupancy_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt32>::SharedPtr passage_exclusion_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr passage_commit_pub_;
  std::optional<PassagePreview> passage_preview_;
  std::optional<PassageEgress> passage_egress_;
  PassageProgress passage_progress_;
  PassageMotionCheck passage_motion_check_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_speed_sub_;
  geometry_msgs::msg::TwistStamped::ConstSharedPtr chassis_speed_;
  struct PassageRegistration
  {
    double live_center;
    double prior_center;
    bool single_wall;
    int observed_side;
    double heading_offset;
  };
  std::optional<PassageRegistration> passage_registration_;
  bool passage_locked_{false};
  bool passage_occupied_{false};
  double passage_heading_{0.0};
  double passage_pose_stamp_{-1.0};
  double passage_yaw_{0.0};
  double passage_yaw_rate_{0.0};

  // 插件与生命周期
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_{};
  std::string plugin_name_{"FollowPath"};
  std::shared_ptr<tf2_ros::Buffer> tf_{};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_{};
  bool configured_{false};
  bool active_{false};

  // 参数
  std::string planning_frame_{"odom"};
  std::string base_frame_{"base_link"};
  /// \brief 速度命令所在的坐标系（方案 §3.2）。
  ///
  /// 等于 `base_frame` 时输出真实车体系速度；等于 `fake_base_frame` 时输出
  /// odom 对齐的平移速度，把唯一的坐标转换留给 `fake_vel_transform`。
  std::string command_frame_{"base_link"};
  /// \brief fakeyaw 迁移用的虚拟车体系名（用于校验 `command_frame`）。
  std::string fake_base_frame_{"base_link_fake"};
  std::string odom_topic_{"odometry"};
  /// \brief 自转请求进线话题（阶段二小陀螺，方案 §4.1.2）。
  ///
  /// 订阅旧链路自转速度链的输出（已含 wz_max / 加速度限幅），`kSpin` 模式下
  /// 每一拍喂给航向策略；其余模式只缓存不进线。
  std::string spin_request_topic_{"rotation_velocity"};
  /// \brief 自转请求新鲜窗口（秒）：超时未更新按"撤回请求"处理（车停止自转）。
  double spin_request_timeout_{0.25};
  double replan_frequency_{10.0};
  double planning_horizon_{2.0};
  /// \brief 局部参考路径向高净空侧预推的最大位移（m）。
  ///
  /// 全局膨胀层与局部 ESDF 在窄道里可能相差一格甚至更多；只挪 1 cm 时
  /// 路径仍贴着硬阈值，随后在裁剪/校验处被反复判死。实车窄道可放大到
  /// 0.10，仿真/默认保持旧行为 0.01。
  double path_centering_max_displacement_{0.01};
  double planning_deadline_ms_{30.0};
  double state_timeout_{0.10};
  double map_timeout_{0.30};
  double trajectory_max_age_{0.30};
  int polynomial_order_{5};
  bool two_stage_optimization_{true};
  bool two_pass_reference_{false};
  bool stop_rotation_on_goal_{true};
  double command_lookahead_{0.0};
  double qp_deadline_ms_{5.0};
  int prediction_steps_{30};
  double prediction_dt_{0.02};
  std::string mpc_model_name_{"velocity_integrator"};
  YawMode yaw_mode_{YawMode::kXyOnly};
  /// \brief 命令系语义（由 `command_frame` 与 frame 名解析得到，方案 §4.1.3）。
  CommandFrameMode command_frame_mode_{CommandFrameMode::kRobotBase};
  bool yaw_allow_reverse_{true};
  double state_max_sample_gap_{0.20};
  double state_max_position_jump_{0.75};
  double state_max_yaw_jump_{1.20};
  double state_velocity_filter_alpha_{0.35};
  double diagnostics_period_{0.5};
  double build_grace_period_{1.0};
  /// \brief 有效制动减速度（m/s^2）；<=0 表示退化为使用 `limits.max_linear_accel`。
  ///
  /// 这个量直接决定"轨迹有效前缀必须覆盖多长才能停车"：取小了会把所有候选轨迹判死
  /// （0.5 m/s 时要求 1.77 s 还能过，1.5 m/s 时要求 5.1 s 就必然失败），
  /// 所以必须显式配置并来自实测，而不是沿用优化器里的加速度上限（方案 §6.1、§10 P5）。
  double braking_deceleration_{0.0};
  double narrow_linear_speed_{0.0};
  /// \brief 有效反应延迟（s）；<=0 表示退化为使用 `state_timeout`。
  ///
  /// 与 `state_timeout` 拆开是实车暴露出来的硬需求：`state_timeout` 必须不小于里程计
  /// 到达周期（实车 10 Hz -> 0.25 s），而"从下发命令到车真正动起来"只有 0.1 s 量级。
  /// 两者混用时终点短轨迹会被一律拒绝（2026-10-09 实车日志 "有效前缀=0.2611s 需要=0.6s"）。
  double reaction_latency_{0.0};
  /// \brief 判定"已到达路径终点"的距离半径（m）。
  double terminal_reached_radius_{0.20};
  /// \brief 判定"同一目标的新路径"与"新目标"的末点位移阈值（m）。
  ///
  /// 必须明显大于全局规划器每次刷新的末点抖动，否则同一个任务会被反复判成新目标、
  /// 清空轨迹/热启动/重规划状态（2026-10-09 实车日志的会话重置）。
  double goal_change_tolerance_{0.10};
  /// \brief 终点急停的原始配置（保留下来供启动时校验）。
  TerminalStop::Config terminal_stop_config_{};
  double release_timeout_{0.20};
  bool publish_visualization_{true};

  // --- 脱困参数（`recovery.*`） ---
  //
  // 判定语义与阈值迁移自 navi_minco_bit 的 `MincoPlanner.recovery_server.*`；
  // 参考实现里硬编码在 FSM 里的 0.25 / 0.40 两个分诊与成功阈值在这里也变成了参数，
  // 因为本工作区没有那层 FSM，没有别的地方能承载它们。
  /// \brief 连续规划失败多少次才允许进入脱困。
  int recovery_fail_threshold_{5};
  /// \brief 两次脱困之间的最小间隔（s）。
  double recovery_cooldown_sec_{1.0};
  /// \brief 一次脱困会话的最长持续时间（s）。
  double recovery_window_sec_{3.0};
  /// \brief 逃逸速度（m/s）。
  double recovery_escape_speed_{0.5};
  /// \brief 卡死分诊阈值（m）：自身净空低于该值才计入失败、才允许脱困。
  double recovery_stuck_clearance_{0.25};
  /// \brief 脱困成功判据（m）：自身净空恢复到该值以上即判成功。
  double recovery_escaped_clearance_{0.40};
  /// \brief 梯度退化时的环形搜索半径（m）。
  double recovery_search_radius_{0.4};
  /// \brief 环形搜索的采样数量。
  int recovery_search_samples_{36};
  /// \brief 是否发布脱困可视化（`recovery_markers`）。
  bool recovery_publish_visualization_{true};

  // 有效约束
  srm27_minco_core::Limits2D base_limits_{};
  srm27_minco_core::Limits2D limits_{};
  std::uint64_t limits_version_{1};
  double applied_speed_scale_{1.0};

  // 子模块
  StateAdapter state_adapter_{};
  srm27_map_adapter::CostmapAdapter costmap_adapter_{};
  YawPolicy yaw_policy_{};
  /// \brief 终点急停：一进入目标检查器的成功区域就立即输出零速，不再追踪末点。
  TerminalStop terminal_stop_{};
  PlanningWorker worker_{};
  srm27_minco_core::MpcModel mpc_model_{};
  srm27_minco_core::MpcSolver mpc_solver_{};
  srm27_minco_core::MpcSolverConfig mpc_config_{};
  srm27_minco_core::TrackingReferenceBuilder reference_builder_{};
  srm27_minco_core::TrajectoryValidator validator_{};
  srm27_minco_core::ReplanManager replan_manager_{};
  /// \brief 脱困判定 / 脱困方向规划 / 脱困成功判定（迁移自 navi_minco_bit 的 RecoverServer）。
  srm27_minco_core::RecoveryDecider recovery_decider_{};
  srm27_minco_core::MincoOptimizerConfig minco_config_{};
  srm27_minco_core::TrajectoryInitializer::Config initializer_config_{};
  srm27_map_core::Esdf2D::Config esdf_config_{};
  double esdf_footprint_offset_{0.0};
  srm27_minco_core::TrackingReferenceConfig reference_config_{};

  // 运行状态
  std::mutex path_mutex_{};
  nav_msgs::msg::Path raw_path_{};
  bool has_raw_path_{false};
  std::vector<Eigen::Vector2d> planning_path_{};
  bool has_planning_path_{false};
  std::string path_source_frame_{};
  std::uint64_t path_version_{0};
  std::uint64_t goal_epoch_{0};
  std::uint64_t trajectory_id_{0};

  std::shared_ptr<const srm27_minco_core::Trajectory2D> trajectory_{};
  std::string trajectory_source_{"internal"};
  std::string trajectory_topic_{"planning/minco_trajectory"};
  std::string path_request_topic_{"planning/follow_path"};
  srm27_minco_interfaces::msg::MincoPathRequest path_request_;
  double last_path_request_steady_{-1.0};
  double last_external_trajectory_stamp_{-1.0};
  std::string last_external_validation_result_{"none"};
  rclcpp_lifecycle::LifecyclePublisher<srm27_minco_interfaces::msg::MincoPathRequest>::SharedPtr
    path_request_pub_;
  rclcpp::Subscription<srm27_minco_interfaces::msg::MincoTrajectory>::SharedPtr
    external_trajectory_sub_;
  srm27_minco_interfaces::msg::MincoTrajectory::ConstSharedPtr external_trajectory_;
  std::shared_ptr<srm27_map_core::Esdf2D> esdf_{};
  double esdf_received_steady_{0.0};
  std::uint64_t map_version_{0};
  double map_stamp_{0.0};
  double last_full_revalidation_stamp_{0.0};
  /// \brief 上次复验之后地图是否变化过（只用于诊断与节流判断）。
  bool map_changed_since_validation_{false};

  std::vector<Eigen::Vector2d> warm_inner_points_{};
  std::vector<double> warm_durations_{};
  bool has_warm_start_{false};

  Eigen::VectorXd previous_applied_input_{};
  bool has_previous_input_{false};
  double last_control_stamp_{0.0};
  bool has_last_control_stamp_{false};
  std::uint64_t last_odom_reset_count_{0};

  std::uint64_t switched_trajectory_count_{0};
  double build_start_stamp_{-1.0};
  bool stopping_{false};
  /// \brief 上一次规划判定"已在终点"，用于受控停车（而非当成控制失败）。
  bool at_goal_stop_{false};
  std::string stop_reason_{"none"};
  double stop_request_stamp_{0.0};
  double output_zero_stamp_{0.0};
  double actual_stop_stamp_{0.0};

  // --- 脱困运行期状态 ---
  /// \brief 最近一次脱困时算出的逃逸方向（规划坐标系，单位向量）。
  Eigen::Vector2d recovery_direction_{Eigen::Vector2d::Zero()};
  /// \brief 最近一次脱困时算出的逃逸速度（规划坐标系，m/s）。
  Eigen::Vector2d recovery_escape_velocity_{Eigen::Vector2d::Zero()};
  /// \brief 进入脱困时自身的净空（m），诊断用。
  double recovery_entry_clearance_{-1.0};
  /// \brief 脱困期间累计的输出周期数，诊断用。
  std::uint64_t recovery_command_count_{0};
  /// \brief 累计进入脱困的次数，诊断用。
  std::uint64_t recovery_enter_count_{0};
  /// \brief `setPlan` 被调用的总次数（含同一目标 3 Hz 刷新），诊断用。
  std::uint64_t plan_delivery_count_{0};
  /// \brief 上一次 `computeVelocityCommands` 的 ROS 时间戳；<0 表示尚未记录。
  ///
  /// 看门狗靠"两帧间隔异常大"判定中间目标被取消过 —— 这是唯一可靠的判据
  /// （见 `abortStaleRecovery` 的注释：用"还没输出过"当判据会掐断正常脱困）。
  double last_compute_call_stamp_{-1.0};
  /// \brief 脱困停滞被复位过多少次，诊断用。
  std::uint64_t recovery_stale_abort_count_{0};

  ControllerDiagnostics diagnostics_{};

  // 发布者
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_{};
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr prediction_pub_{};
  /// \brief 规划器输入的局部路径（诊断用）。
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr planning_input_pub_{};
  std::vector<Eigen::Vector2d> last_local_path_{};
  double last_local_path_stamp_{0.0};
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_{};
  double last_diagnostics_stamp_{0.0};

  // 自转请求缓存（spin_request.topic 的最近一条；stamp 用 steady 时钟）
  std::mutex spin_request_mutex_{};
  double spin_request_value_{0.0};
  double spin_request_stamp_{-1.0};
  /// \brief 自转请求进线订阅（configure 时创建；kSpin 模式消费）。
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr spin_request_sub_{};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Empty>::SharedPtr spin_inhibit_pub_{};

  /// \brief 脱困可视化（逃逸方向箭头 + 净空球）。
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    recovery_marker_pub_{};
};

}  // namespace srm27_minco_controller

#endif  // SRM27_MINCO_CONTROLLER__MINCO_MPC_CONTROLLER_HPP_
