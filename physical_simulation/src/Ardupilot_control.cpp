#include "physical_simulation/Ardupilot_control.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <utility>

using namespace std::chrono_literals;

namespace {

// ArduCopter 飛控模式數值代碼
constexpr uint8_t kCopterModeGuided = 4;  // GUIDED 外部導引模式
constexpr uint8_t kCopterModeRtl = 6;     // RTL 自動返航模式
constexpr uint8_t kCopterModeLand = 9;    // LAND 原地降落模式

constexpr std::chrono::milliseconds kControlPeriod = 20ms;  // 主控制計時器週期 50 Hz

// 物理速度上限（請同步對齊 ArduPilot WPNAV_SPEED / WPNAV_SPEED_UP, DN）
constexpr float kPhysicalMaxHorizSpeed = 8.0f;   // 水平速度上限 (m/s)
constexpr float kPhysicalMaxVertUpSpeed = 2.5f;  // 垂直爬升速度上限 (m/s)
constexpr float kPhysicalMaxVertDnSpeed = 1.5f;  // 垂直下降速度上限 (m/s)
constexpr float kMinFixedSpeedMS = 0.2f;         // CMD_VEL 固定速度下限保護 (m/s)

// 路徑點抵達判定半徑設定
constexpr float kMinManualWaypointRadiusM = 0.1f;  // 自訂判定半徑下限保護 (m)
constexpr float kAutoRadiusStopAndGoM = 0.40f;     // Auto: stop_and_go 固定緊湊半徑 (m)
constexpr float kAutoRadiusFinalM = 0.40f;         // Auto: continuous 終點煞停半徑 (m)
constexpr float kAutoRadiusContBaseM = 0.30f;      // Auto: continuous 中間點基礎誤差餘量 (m)
constexpr float kAutoRadiusContVelGainS = 0.20f;   // Auto: continuous 中間點速度延遲餘量 (s)
constexpr float kAutoRadiusContMinM = 0.45f;       // Auto: continuous 中間點下限 (m)
constexpr float kAutoRadiusContMaxM = 2.50f;       // Auto: continuous 中間點上限 (m)

// 起飛與著陸判定門檻
constexpr float kTakeoffAltToleranceM = 0.5f;     // 起飛完成容許誤差：高度達到 takeoff_alt - 0.5m 即切換至航點飛行
constexpr float kAirborneThresholdM = 1.0f;       // isAirborne() 判定門檻：相對 home 高度大於 1 公尺視為已在空中
constexpr float kLandedAltThresholdM = 0.35f;     // 著陸判定高度上限：相對 Home 高度 <= 0.35 m
constexpr float kLandedSpeedThresholdMS = 0.25f;  // 著陸判定合速度上限：合速度 <= 0.25 m/s
constexpr double kLandedMinWaitSec = 1.0;         // 進入 WAIT_LANDED 後至少等待 1 s 才開始檢核著陸
constexpr double kLandedConfirmSec = 1.5;         // 連續滿足著陸條件 1.5 s 視為著陸完成

// 異常與低電量保護門檻
constexpr float kLowBatteryFailsafePct = 20.0f;  // 低電量觸發保護門檻 (%)
constexpr double kPoseTimeoutSec = 5.0;          // 飛行中 /pose/filtered 斷訊保護逾時 (s)

// 軌跡追蹤與終點煞車參數（CMD_VEL 模式用）
constexpr float kTrackKpXY = 2.0f;          // s^-1
constexpr float kTrackKpZ = 2.5f;           // s^-1
constexpr float kFinalBrakeAccelXY = 4.0f;  // m/s^2
constexpr float kFinalBrakeAccelZ = 2.5f;   // m/s^2
constexpr float kFinalApproachKp = 1.8f;    // s^-1

// 固定速度 Pure-Pursuit 前瞻距離參數（用於 cmd_vel 定速模式）
constexpr float kFixedVelLookaheadTimeS = 0.6f;
constexpr float kFixedVelLookaheadMinM = 1.5f;
constexpr float kFixedVelLookaheadMaxM = 4.0f;

// Yaw 轉向 P 控制參數（用於 face_direction_of_travel）
constexpr float kYawKp = 1.5f;
constexpr float kMaxYawRateRadS = 1.5f;
constexpr float kYawDeadbandM = 1.5f;

// ENU <-> WGS84 經緯度轉換常數
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

// 狀態與 Service 超時保護
constexpr double kReadyTimeoutSec = 60.0;     // 等待 ArduPilot SITL 姿態與 Pre-arm 通過的總超時上限
constexpr double kStateTimeoutSec = 30.0;     // 切模式 / 解鎖 / 起飛各單一狀態的最大停留超時
constexpr double kLandingTimeoutSec = 300.0;  // RTL / LAND 返航與降落最長等待上限
constexpr double kRequestRetrySec = 0.5;      // Service 被拒或失敗後的重試間隔
constexpr double kRequestTimeoutSec = 5.0;    // 單次非同步 Service 請求沒有回應的逾時重試門檻

float wrapPi(float angle_rad) {
  while (angle_rad > static_cast<float>(M_PI)) {
    angle_rad -= static_cast<float>(2.0 * M_PI);
  }
  while (angle_rad < static_cast<float>(-M_PI)) {
    angle_rad += static_cast<float>(2.0 * M_PI);
  }
  return angle_rad;
}

const char *modeName(uint8_t mode) {
  switch (mode) {
    case kCopterModeGuided:
      return "GUIDED";
    case kCopterModeRtl:
      return "RTL";
    case kCopterModeLand:
      return "LAND";
    default:
      return "UNKNOWN";
  }
}

const char *postMissionActionName(ArdupilotPostMissionAction action) {
  switch (action) {
    case ArdupilotPostMissionAction::RTL:
      return "RTL";
    case ArdupilotPostMissionAction::LAND:
      return "LAND";
    case ArdupilotPostMissionAction::HOVER:
      return "HOVER";
    default:
      return "UNKNOWN";
  }
}

}  // namespace

ArdupilotController::ArdupilotController(rclcpp::Node &node, uint16_t uav_id, const std::string &ap_prefix,
                                         rclcpp::CallbackGroup::SharedPtr cb_group, const std::string &battery_topic,
                                         ArdupilotControlMode control_mode, float fixed_speed_m_s,
                                         bool allow_variable_speed, bool waypoint_radius_auto, float waypoint_radius_m,
                                         bool enable_telemetry_csv, bool is_failsafe_rtl,
                                         ArdupilotPostMissionAction post_mission_action)
    : node_(node),
      uav_id_(uav_id),
      ap_prefix_(ap_prefix),
      cb_group_(std::move(cb_group)),
      control_mode_(control_mode),
      fixed_speed_m_s_(std::clamp(fixed_speed_m_s, kMinFixedSpeedMS, kPhysicalMaxHorizSpeed)),
      allow_variable_speed_(control_mode == ArdupilotControlMode::CMD_VEL ? allow_variable_speed : false),
      waypoint_radius_auto_(waypoint_radius_auto),
      waypoint_radius_m_(std::isfinite(waypoint_radius_m) ? std::max(waypoint_radius_m, kMinManualWaypointRadiusM)
                                                          : 1.5f),
      enable_telemetry_csv_(enable_telemetry_csv),
      is_failsafe_rtl_(is_failsafe_rtl),
      post_mission_action_(post_mission_action),
      state_enter_time_(0, 0, node.get_clock()->get_clock_type()),
      last_request_time_(0, 0, node.get_clock()->get_clock_type()),
      segment_start_time_(0, 0, node.get_clock()->get_clock_type()),
      last_pose_time_(0, 0, node.get_clock()->get_clock_type()),
      landed_detect_start_time_(0, 0, node.get_clock()->get_clock_type()) {
  if (!cb_group_) {
    cb_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }

  // 對接外部 micro-ROS Agent 與 ros_gz_bridge，停用 Intra-Process 避免跨程序 QoS 衝突
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

  // 從 ArduPilot 獲得 ENU 位置（供抵達判定、起飛／著陸高度檢查與遙測紀錄）
  pose_sub_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
      ap_prefix_ + "/pose/filtered", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { this->poseCb(msg); }, sub_opts);

  // 從 ArduPilot 獲得 ENU 瞬時線速度
  twist_sub_ = node_.create_subscription<geometry_msgs::msg::TwistStamped>(
      ap_prefix_ + "/twist/filtered", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { this->twistCb(msg); }, sub_opts);

  // 訂閱經 ros_gz_bridge 橋接的 Gazebo 電池狀態（與 MyGotoMode 一致）
  const std::string resolved_battery_topic =
      battery_topic.empty() ? ("/model/H380_" + std::to_string(uav_id_) + "/battery/linear_battery/state")
                            : battery_topic;
  battery_sub_ = node_.create_subscription<sensor_msgs::msg::BatteryState>(
      resolved_battery_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) { this->batteryCb(msg); }, sub_opts);

  rclcpp::PublisherOptions pub_opts;
  pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

  // 依控制模式建立對應的控制介面，避免多機模擬下產生多餘 DDS topic 開銷
  if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
    geopose_sub_ = node_.create_subscription<geographic_msgs::msg::GeoPoseStamped>(
        ap_prefix_ + "/geopose/filtered", rclcpp::SensorDataQoS(),
        [this](const geographic_msgs::msg::GeoPoseStamped::SharedPtr msg) { this->geoposeCb(msg); }, sub_opts);
    cmd_gps_pose_pub_ =
        node_.create_publisher<ardupilot_msgs::msg::GlobalPosition>(ap_prefix_ + "/cmd_gps_pose", 10, pub_opts);
  } else {
    cmd_vel_pub_ = node_.create_publisher<geometry_msgs::msg::TwistStamped>(ap_prefix_ + "/cmd_vel", 10, pub_opts);
  }

  const rclcpp::ServicesQoS srv_qos = rclcpp::ServicesQoS();
  prearm_client_ = node_.create_client<std_srvs::srv::Trigger>(ap_prefix_ + "/prearm_check", srv_qos, cb_group_);
  mode_client_ = node_.create_client<ardupilot_msgs::srv::ModeSwitch>(ap_prefix_ + "/mode_switch", srv_qos, cb_group_);
  arm_client_ = node_.create_client<ardupilot_msgs::srv::ArmMotors>(ap_prefix_ + "/arm_motors", srv_qos, cb_group_);
  takeoff_client_ =
      node_.create_client<ardupilot_msgs::srv::Takeoff>(ap_prefix_ + "/experimental/takeoff", srv_qos, cb_group_);

  timer_ = node_.create_timer(kControlPeriod, std::bind(&ArdupilotController::onTimer, this), cb_group_);
  timer_->cancel();

  // 依設定決定是否開啟 CSV 遙測檔
  if (enable_telemetry_csv_) {
    fileOpen();
  }

  const char *ctrl_desc = (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE)
                              ? "/cmd_gps_pose 原生 Go-To"
                              : (allow_variable_speed_ ? "/cmd_vel 動態變速" : "/cmd_vel 固定速度");
  RCLCPP_INFO(node_.get_logger(),
              "[UAV %u] ArdupilotController 初始化完成 (prefix=%s, 介面=%s, fixed_speed=%.2f m/s, "
              "wp_radius=%s%.2f m, failsafe=%s, post_mission=%s, csv=%s)",
              uav_id_, ap_prefix_.c_str(), ctrl_desc, fixed_speed_m_s_, waypoint_radius_auto_ ? "Auto(fallback " : "",
              waypoint_radius_m_, is_failsafe_rtl_ ? "RTL" : "LAND", postMissionActionName(post_mission_action_),
              enable_telemetry_csv_ ? "on" : "off");
}

ArdupilotController::~ArdupilotController() {
  if (timer_) {
    timer_->cancel();
  }
  if (telemetry_csv_.is_open()) {
    telemetry_csv_.flush();
    telemetry_csv_.close();
  }
}

void ArdupilotController::startConnectionMonitor(ReadyCallback on_ready_cb) {
  std::lock_guard<std::mutex> lock(mtx_);
  on_ready_cb_ = std::move(on_ready_cb);
  is_ready_ = false;
  has_home_ = false;
  transitionToLocked(ArdupilotState::WAIT_READY);
  timer_->reset();
  RCLCPP_INFO(node_.get_logger(), "[UAV %u] 開始等待 ArduPilot SITL 本地姿態與起飛前檢查...", uav_id_);
}

void ArdupilotController::setOnCompletedCallback(CompletedCallback on_completed_cb) {
  std::lock_guard<std::mutex> lock(mtx_);
  on_completed_cb_ = std::move(on_completed_cb);
}

void ArdupilotController::startMission(const std::vector<ArdupilotWaypoint> &waypoints, float takeoff_alt_m,
                                       bool need_takeoff) {
  CompletedCallback fail_cb;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    waypoints_ = waypoints;

    // 第 0 點時間戳防呆（與 PX4 相同）
    if (!waypoints_.empty()) {
      const float wp0_dist_m = waypoints_[0].target_enu_m.norm();
      if (waypoints_[0].desired_duration_s > 15.0f && wp0_dist_m < 100.0f) {
        waypoints_[0].desired_duration_s = std::clamp(wp0_dist_m / 3.0f, 1.5f, 10.0f);
      }
    }

    // 重置任務狀態
    telemetry_reports_.clear();
    telemetry_reports_.reserve(waypoints_.size());
    takeoff_alt_m_ = takeoff_alt_m;
    need_takeoff_ = need_takeoff;
    current_wp_idx_ = 0;
    segment_initialized_ = false;
    has_prev_rel_enu_ = false;
    mission_failed_ = false;
    failsafe_triggered_ = false;
    has_landed_detect_start_ = false;

    if (waypoints_.empty()) {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot startMission 收到空航點清單", uav_id_);
      state_ = ArdupilotState::FAILED;
      timer_->cancel();
      fail_cb = on_completed_cb_;
    } else if (!has_home_) {
      RCLCPP_ERROR(node_.get_logger(), "[UAV %u] 尚未鎖定 ArduPilot Home 座標，無法啟動任務", uav_id_);
      state_ = ArdupilotState::FAILED;
      timer_->cancel();
      fail_cb = on_completed_cb_;
    } else {
      if (need_takeoff_) {
        transitionToLocked(ArdupilotState::SET_MODE_GUIDED);
      } else {
        transitionToLocked(ArdupilotState::FLYING_WAYPOINTS);
      }
      timer_->reset();
      const char *mode_desc = (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE)
                                  ? "/cmd_gps_pose 原生 Go-To"
                                  : (allow_variable_speed_ ? "/cmd_vel 動態變速" : "/cmd_vel 固定速度");
      RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 任務啟動 [%s] (航點數=%zu, 起飛=%.1fm, need_takeoff=%s)",
                  uav_id_, mode_desc, waypoints_.size(), takeoff_alt_m_, need_takeoff_ ? "true" : "false");
    }
  }

  if (fail_cb) {
    fail_cb(false, {});
  }
}

void ArdupilotController::stopMission() {
  std::lock_guard<std::mutex> lock(mtx_);
  if (state_ == ArdupilotState::FLYING_WAYPOINTS) {
    stopMotionLocked(node_.now());
  }
  pending_request_ = false;
  segment_initialized_ = false;
  has_landed_detect_start_ = false;
  if (timer_) {
    timer_->cancel();
  }
  state_ = is_ready_ ? ArdupilotState::READY_IDLE : ArdupilotState::DISCONNECTED;
}

void ArdupilotController::triggerFailsafe(const std::string &reason) {
  CompletedCallback fail_cb;
  std::vector<ArdupilotTelemetryReport> reports_copy;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (failsafe_triggered_ || state_ == ArdupilotState::SET_MODE_RTL || state_ == ArdupilotState::SET_MODE_LAND ||
        state_ == ArdupilotState::WAIT_LANDED || state_ == ArdupilotState::COMPLETED ||
        state_ == ArdupilotState::FAILED) {
      return;
    }

    const rclcpp::Time now = node_.now();
    if (isAirborneLocked() || state_ == ArdupilotState::WAIT_TAKEOFF || state_ == ArdupilotState::FLYING_WAYPOINTS) {
      enterFailsafeLocked(reason, now);
      timer_->reset();
    } else {
      RCLCPP_ERROR(node_.get_logger(), "[UAV %u] 地面觸發異常中止 (%s)，直接結束任務", uav_id_, reason.c_str());
      mission_failed_ = true;
      failsafe_triggered_ = true;
      pending_request_ = false;
      state_ = ArdupilotState::FAILED;
      timer_->cancel();
      fail_cb = on_completed_cb_;
      reports_copy = telemetry_reports_;
    }
  }

  if (fail_cb) {
    fail_cb(false, reports_copy);
  }
}

Eigen::Vector3f ArdupilotController::getCurrentPositionEnu() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return getRelativePositionEnuLocked();
}

Eigen::Vector3f ArdupilotController::getCurrentVelocityEnu() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return cur_vel_enu_;
}

const std::vector<ArdupilotTelemetryReport> &ArdupilotController::getTelemetryReports() const {
  return telemetry_reports_;
}

ArdupilotState ArdupilotController::state() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return state_;
}

bool ArdupilotController::isReady() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return is_ready_;
}

bool ArdupilotController::isAirborne() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return isAirborneLocked();
}

void ArdupilotController::poseCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);
  cur_pos_enu_.x() = static_cast<float>(msg->pose.position.x);
  cur_pos_enu_.y() = static_cast<float>(msg->pose.position.y);
  cur_pos_enu_.z() = static_cast<float>(msg->pose.position.z);

  const double qx = msg->pose.orientation.x;
  const double qy = msg->pose.orientation.y;
  const double qz = msg->pose.orientation.z;
  const double qw = msg->pose.orientation.w;
  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  cur_yaw_enu_rad_ = static_cast<float>(std::atan2(siny_cosp, cosy_cosp));

  last_pose_time_ = node_.now();
  has_pose_ = true;
}

void ArdupilotController::geoposeCb(const geographic_msgs::msg::GeoPoseStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);
  cur_lat_deg_ = msg->pose.position.latitude;
  cur_lon_deg_ = msg->pose.position.longitude;
  cur_alt_amsl_m_ = msg->pose.position.altitude;
  has_geopose_ = true;
}

void ArdupilotController::twistCb(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);
  cur_vel_enu_.x() = static_cast<float>(msg->twist.linear.x);
  cur_vel_enu_.y() = static_cast<float>(msg->twist.linear.y);
  cur_vel_enu_.z() = static_cast<float>(msg->twist.linear.z);
}

void ArdupilotController::batteryCb(const sensor_msgs::msg::BatteryState::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(battery_mtx_);

  bool valid_v = false;
  bool valid_a = false;

  if (std::isfinite(msg->voltage)) {
    battery_voltage_v_ = msg->voltage;
    valid_v = true;
  }
  if (std::isfinite(msg->current)) {
    battery_current_a_ = std::fabs(msg->current);
    valid_a = true;
  }
  if (valid_v && valid_a) {
    seg_voltage_sum_v_ += static_cast<double>(battery_voltage_v_);
    seg_current_sum_a_ += static_cast<double>(battery_current_a_);
    seg_battery_samples_++;
  }
  if (std::isfinite(msg->capacity) && msg->capacity > 0.0f && std::isfinite(msg->charge) && msg->charge >= 0.0f) {
    battery_remaining_pct_ = std::clamp((msg->charge / msg->capacity) * 100.0f, 0.0f, 100.0f);
    battery_discharged_mah_ = std::max(0.0f, (msg->capacity - msg->charge) * 1000.0f);
    has_battery_state_ = true;
  } else if (std::isfinite(msg->percentage) && msg->percentage >= 0.0f) {
    battery_remaining_pct_ = (msg->percentage <= 1.0f) ? (msg->percentage * 100.0f) : msg->percentage;
    has_battery_state_ = true;
  }
}

void ArdupilotController::transitionToLocked(ArdupilotState next_state) {
  state_ = next_state;
  pending_request_ = false;
  has_landed_detect_start_ = false;
  state_enter_time_ = node_.now();
  last_request_time_ = rclcpp::Time(0, 0, node_.get_clock()->get_clock_type());
}

bool ArdupilotController::allServicesReadyLocked() const {
  return prearm_client_->service_is_ready() && mode_client_->service_is_ready() && arm_client_->service_is_ready() &&
         takeoff_client_->service_is_ready();
}

bool ArdupilotController::isAirborneLocked() const {
  return has_home_ && (cur_pos_enu_.z() - home_pos_enu_.z()) > kAirborneThresholdM;
}

Eigen::Vector3f ArdupilotController::getRelativePositionEnuLocked() const {
  if (!has_home_) {
    return Eigen::Vector3f::Zero();
  }
  return cur_pos_enu_ - home_pos_enu_;
}

float ArdupilotController::computeWaypointRadiusLocked(bool is_final_waypoint) const {
  if (!waypoint_radius_auto_) {
    return waypoint_radius_m_;
  }

  // stop_and_go（每點煞車）與 continuous 終點（套用煞車包絡線）皆採用緊湊固定半徑
  if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE || is_final_waypoint) {
    return (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) ? kAutoRadiusStopAndGoM : kAutoRadiusFinalM;
  }

  // continuous 中間航點：依實際速度與航段標稱 3D 速度較大者線性給出過點餘量
  const float nominal_3d_speed = std::hypot(max_horiz_vel_nominal_m_s_, max_vert_vel_nominal_m_s_);
  const float ref_speed_m_s = std::max(cur_vel_enu_.norm(), nominal_3d_speed);
  return std::clamp(kAutoRadiusContBaseM + kAutoRadiusContVelGainS * ref_speed_m_s, kAutoRadiusContMinM,
                    kAutoRadiusContMaxM);
}

bool ArdupilotController::isLowBatteryLocked(float &remaining_pct_out) const {
  std::lock_guard<std::mutex> lock(battery_mtx_);
  remaining_pct_out = battery_remaining_pct_;
  return has_battery_state_ && (battery_remaining_pct_ <= kLowBatteryFailsafePct);
}

void ArdupilotController::enterFailsafeLocked(const std::string &reason, const rclcpp::Time &now) {
  failsafe_triggered_ = true;
  mission_failed_ = true;
  segment_initialized_ = false;

  if (state_ == ArdupilotState::FLYING_WAYPOINTS) {
    stopMotionLocked(now);
  }

  const ArdupilotState next_state = is_failsafe_rtl_ ? ArdupilotState::SET_MODE_RTL : ArdupilotState::SET_MODE_LAND;
  RCLCPP_ERROR(node_.get_logger(), "[UAV %u] 觸發異常／低電量保護 (%s)，執行 %s 策略", uav_id_, reason.c_str(),
               is_failsafe_rtl_ ? "RTL (自動返航)" : "LAND (原地降落)");
  transitionToLocked(next_state);
}

float ArdupilotController::computeFixedSpeedDurationLocked(const Eigen::Vector3f &seg_vec) const {
  const float seg_len = seg_vec.norm();
  const float vert_dist_m = std::fabs(seg_vec.z());
  const float max_vert_limit = (seg_vec.z() >= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;
  const float vert_speed_cap = std::min(fixed_speed_m_s_, max_vert_limit);

  const float t_3d = (seg_len > 1e-3f) ? (seg_len / fixed_speed_m_s_) : 0.0f;
  const float t_vert = (vert_dist_m > 1e-3f) ? (vert_dist_m / vert_speed_cap) : 0.0f;
  return std::max({t_3d, t_vert, 0.2f});
}

void ArdupilotController::onTimer() {
  CompletedCallback completed_cb;
  std::vector<ArdupilotTelemetryReport> reports_copy;
  bool completed_ok = false;

  {
    std::lock_guard<std::mutex> lock(mtx_);
    const rclcpp::Time now = node_.now();

    if (state_enter_time_.nanoseconds() == 0 && now.nanoseconds() > 0) {
      state_enter_time_ = now;
    }

    auto abortMissionNow = [&](const char *reason) {
      RCLCPP_ERROR(node_.get_logger(), "[UAV %u] ArduPilot 任務失敗: %s", uav_id_, reason);
      if (state_ == ArdupilotState::FLYING_WAYPOINTS) {
        stopMotionLocked(now);
      }
      mission_failed_ = true;
      state_ = ArdupilotState::FAILED;
      pending_request_ = false;
      timer_->cancel();
      completed_cb = on_completed_cb_;
      reports_copy = telemetry_reports_;
      completed_ok = false;
    };

    // 1. 連線初始化超時保護
    if (state_ == ArdupilotState::WAIT_READY && state_enter_time_.nanoseconds() > 0 &&
        (now - state_enter_time_).seconds() > kReadyTimeoutSec) {
      RCLCPP_FATAL(node_.get_logger(), "[UAV %u] 等待 ArduPilot SITL 就緒超時 (%.0fs)！", uav_id_, kReadyTimeoutSec);
      state_ = ArdupilotState::DISCONNECTED;
      pending_request_ = false;
      timer_->cancel();
      return;
    }

    // 2. 起飛前置與切換 RTL/LAND 模式超時保護
    if (state_ == ArdupilotState::SET_MODE_GUIDED || state_ == ArdupilotState::ARMING ||
        state_ == ArdupilotState::TAKEOFF_CMD || state_ == ArdupilotState::WAIT_TAKEOFF ||
        state_ == ArdupilotState::SET_MODE_RTL || state_ == ArdupilotState::SET_MODE_LAND) {
      if (state_enter_time_.nanoseconds() > 0 && (now - state_enter_time_).seconds() > kStateTimeoutSec) {
        if (state_ == ArdupilotState::WAIT_TAKEOFF && isAirborneLocked() && !failsafe_triggered_) {
          enterFailsafeLocked("起飛爬升超時（無人機已在空中）", now);
        } else {
          abortMissionNow("飛控狀態切換或起飛超時");
        }
      }
    }

    // 3. 飛行期間異常與低電量監控（僅於 WAIT_TAKEOFF / FLYING_WAYPOINTS 檢核）
    if (!failsafe_triggered_ &&
        (state_ == ArdupilotState::WAIT_TAKEOFF || state_ == ArdupilotState::FLYING_WAYPOINTS)) {
      float remaining_pct = 100.0f;
      if (isLowBatteryLocked(remaining_pct)) {
        enterFailsafeLocked("電量低於門檻 (" + std::to_string(static_cast<int>(remaining_pct)) + "%)", now);
      } else if (last_pose_time_.nanoseconds() > 0 && now.nanoseconds() > 0 &&
                 (now - last_pose_time_).seconds() > kPoseTimeoutSec) {
        enterFailsafeLocked("本地姿態 /pose/filtered 逾時斷訊", now);
      }
    }

    // 4. Service 單次請求逾時重置，允許重試
    if (pending_request_ && last_request_time_.nanoseconds() > 0 &&
        (now - last_request_time_).seconds() > kRequestTimeoutSec) {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot Service 回應超時，準備重試...", uav_id_);
      pending_request_ = false;
    }

    switch (state_) {
      case ArdupilotState::DISCONNECTED:
      case ArdupilotState::READY_IDLE:
      case ArdupilotState::COMPLETED:
      case ArdupilotState::FAILED:
        timer_->cancel();
        break;

      case ArdupilotState::WAIT_READY:
        if (!has_pose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000, "[UAV %u] 等待 %s/pose/filtered ...",
                               uav_id_, ap_prefix_.c_str());
          break;
        }
        if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE && !has_geopose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000, "[UAV %u] 等待 %s/geopose/filtered ...",
                               uav_id_, ap_prefix_.c_str());
          break;
        }
        if (!allServicesReadyLocked()) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000,
                               "[UAV %u] 等待 ArduPilot DDS Services 就緒...", uav_id_);
          break;
        }
        if (!pending_request_ &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendPrearmCheck();
        }
        break;

      case ArdupilotState::SET_MODE_GUIDED:
        if (!pending_request_ && mode_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendModeSwitch(kCopterModeGuided, ArdupilotState::SET_MODE_GUIDED, ArdupilotState::ARMING);
        }
        break;

      case ArdupilotState::ARMING:
        if (!pending_request_ && arm_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendArmMotors(true);
        }
        break;

      case ArdupilotState::TAKEOFF_CMD:
        if (!pending_request_ && takeoff_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendTakeoff(takeoff_alt_m_);
        }
        break;

      case ArdupilotState::WAIT_TAKEOFF:
        if ((cur_pos_enu_.z() - home_pos_enu_.z()) >= (takeoff_alt_m_ - kTakeoffAltToleranceM)) {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 起飛完成，開始航點追蹤 (%zu 個航點)", uav_id_,
                      waypoints_.size());
          segment_initialized_ = false;
          transitionToLocked(ArdupilotState::FLYING_WAYPOINTS);
        }
        break;

      case ArdupilotState::FLYING_WAYPOINTS: {
        auto finishAllWaypoints = [&]() {
          // 先發煞停指令，確保進收尾狀態前無殘餘速度命令
          if (control_mode_ == ArdupilotControlMode::CMD_VEL) {
            publishZeroVelocityLocked(now);
          }

          if (post_mission_action_ == ArdupilotPostMissionAction::RTL) {
            RCLCPP_INFO(node_.get_logger(), "[UAV %u] 所有航點完成，開始執行任務後 RTL 返航...", uav_id_);
            transitionToLocked(ArdupilotState::SET_MODE_RTL);
          } else if (post_mission_action_ == ArdupilotPostMissionAction::LAND) {
            RCLCPP_INFO(node_.get_logger(), "[UAV %u] 所有航點完成，開始執行任務後原地降落 (LAND)...", uav_id_);
            transitionToLocked(ArdupilotState::SET_MODE_LAND);
          } else {
            RCLCPP_INFO(node_.get_logger(), "[UAV %u] 所有航點完成，維持原地懸停待命 (HOVER)", uav_id_);
            state_ = ArdupilotState::COMPLETED;
            timer_->cancel();
            completed_cb = on_completed_cb_;
            reports_copy = telemetry_reports_;
            completed_ok = true;
          }
        };

        if (current_wp_idx_ >= waypoints_.size()) {
          finishAllWaypoints();
          break;
        }

        const ArdupilotWaypoint &wp = waypoints_[current_wp_idx_];

        // 切換到新航點的第一個 tick 初始化航段；CMD_GPS_POSE 模式僅在此時單次發布該航點 GPS
        if (!segment_initialized_) {
          initCurrentSegmentLocked(now);
          segment_initialized_ = true;
          if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
            publishGpsPoseEnuLocked(wp.target_enu_m, now);
          }
        }

        const Eigen::Vector3f current_rel_enu = getRelativePositionEnuLocked();
        const float cur_dist_3d = (wp.target_enu_m - current_rel_enu).norm();
        const bool is_final_waypoint = (current_wp_idx_ == waypoints_.size() - 1);

        // 1. CMD_VEL 維持 50 Hz 閉迴路速度控制；CMD_GPS_POSE 已於上方單次發布，此處不重複下發
        if (control_mode_ == ArdupilotControlMode::CMD_VEL) {
          if (allow_variable_speed_) {
            stepCmdVelVariableLocked(wp, current_rel_enu, is_final_waypoint, now);
          } else {
            stepCmdVelFixedLocked(wp, current_rel_enu, is_final_waypoint, now);
          }
        }

        // 2. 抵達判定：使用 [prev_rel_enu_, current_rel_enu] 線段到目標的最近距離，對照 Auto / 自訂判定半徑
        float min_dist_to_target = cur_dist_3d;
        if (has_prev_rel_enu_) {
          const Eigen::Vector3f step = current_rel_enu - prev_rel_enu_;
          const float step_len_sq = step.squaredNorm();
          if (step_len_sq > 1e-6f) {
            const float t = std::clamp((wp.target_enu_m - prev_rel_enu_).dot(step) / step_len_sq, 0.0f, 1.0f);
            const Eigen::Vector3f closest_pt = prev_rel_enu_ + t * step;
            min_dist_to_target = std::min(min_dist_to_target, (wp.target_enu_m - closest_pt).norm());
          }
        }
        prev_rel_enu_ = current_rel_enu;
        has_prev_rel_enu_ = true;

        const float wp_radius_m = computeWaypointRadiusLocked(is_final_waypoint);
        if (min_dist_to_target < wp_radius_m) {
          ArdupilotTelemetryReport rep = recordReportLocked(current_wp_idx_, wp.target_enu_m, now);
          telemetry_reports_.push_back(rep);

          ++current_wp_idx_;
          segment_initialized_ = false;

          if (current_wp_idx_ >= waypoints_.size()) {
            finishAllWaypoints();
          }
        }
        break;
      }

      case ArdupilotState::SET_MODE_RTL:
        if (!pending_request_ && mode_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendModeSwitch(kCopterModeRtl, ArdupilotState::SET_MODE_RTL, ArdupilotState::WAIT_LANDED);
        }
        break;

      case ArdupilotState::SET_MODE_LAND:
        if (!pending_request_ && mode_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendModeSwitch(kCopterModeLand, ArdupilotState::SET_MODE_LAND, ArdupilotState::WAIT_LANDED);
        }
        break;

      case ArdupilotState::WAIT_LANDED: {
        const double wait_elapsed_s = (state_enter_time_.nanoseconds() > 0) ? (now - state_enter_time_).seconds() : 0.0;
        if (wait_elapsed_s > kLandingTimeoutSec) {
          abortMissionNow("等待返航／降落著陸超時");
          break;
        }

        if (wait_elapsed_s < kLandedMinWaitSec) {
          break;
        }

        const float rel_z_m = cur_pos_enu_.z() - home_pos_enu_.z();
        const float speed_m_s = cur_vel_enu_.norm();
        if (rel_z_m <= kLandedAltThresholdM && speed_m_s <= kLandedSpeedThresholdMS) {
          if (!has_landed_detect_start_) {
            landed_detect_start_time_ = now;
            has_landed_detect_start_ = true;
          } else if ((now - landed_detect_start_time_).seconds() >= kLandedConfirmSec) {
            if (mission_failed_) {
              RCLCPP_WARN(node_.get_logger(), "[UAV %u] 異常／低電量保護著陸完成，任務以失敗結束", uav_id_);
              state_ = ArdupilotState::FAILED;
              completed_ok = false;
            } else {
              RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 任務後降落完成", uav_id_);
              state_ = ArdupilotState::COMPLETED;
              completed_ok = true;
            }
            timer_->cancel();
            completed_cb = on_completed_cb_;
            reports_copy = telemetry_reports_;
          }
        } else {
          has_landed_detect_start_ = false;
        }
        break;
      }
    }
  }

  if (completed_cb) {
    completed_cb(completed_ok, reports_copy);
  }
}

void ArdupilotController::stepCmdVelVariableLocked(const ArdupilotWaypoint &wp, const Eigen::Vector3f &current_rel_enu,
                                                   bool is_final_waypoint, const rclcpp::Time &now) {
  const Eigen::Vector3f pos_err_enu = wp.target_enu_m - current_rel_enu;
  const Eigen::Vector2f horiz_vec = pos_err_enu.head<2>();
  const float horiz_dist_m = horiz_vec.norm();

  const Eigen::Vector3f seg_vec = wp.target_enu_m - segment_start_pos_enu_;
  const float seg_len = seg_vec.norm();
  const Eigen::Vector3f seg_dir =
      (seg_len > 1e-3f) ? Eigen::Vector3f(seg_vec / seg_len) : Eigen::Vector3f(0.0f, 0.0f, 0.0f);

  const float desired_duration_s = std::max(wp.desired_duration_s, 0.2f);
  const float elapsed_s = static_cast<float>((now - segment_start_time_).seconds());

  // 時間參數化參考點 + 前饋速度 + 位置回饋（消除 1/remaining_time 暴衝與彎道側偏）
  const float alpha = std::clamp(elapsed_s / desired_duration_s, 0.0f, 1.0f);
  const Eigen::Vector3f ref_pos_enu = segment_start_pos_enu_ + alpha * seg_vec;
  const Eigen::Vector3f track_err_enu = ref_pos_enu - current_rel_enu;

  Eigen::Vector3f vel_ff_enu = Eigen::Vector3f::Zero();
  if (elapsed_s <= desired_duration_s) {
    vel_ff_enu = seg_vec / desired_duration_s;
  } else if (!is_final_waypoint && pos_err_enu.dot(seg_dir) > 0.0f) {
    vel_ff_enu = (seg_vec / desired_duration_s) * 0.6f;
  }

  Eigen::Vector3f vel_cmd_enu;
  vel_cmd_enu.x() = vel_ff_enu.x() + kTrackKpXY * track_err_enu.x();
  vel_cmd_enu.y() = vel_ff_enu.y() + kTrackKpXY * track_err_enu.y();
  vel_cmd_enu.z() = vel_ff_enu.z() + kTrackKpZ * track_err_enu.z();

  // 僅最後一點套用煞車包絡線，平順減速停在終點
  if (is_final_waypoint) {
    const float brake_v_xy =
        std::min(kFinalApproachKp * horiz_dist_m, std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
    const float cmd_xy_norm = vel_cmd_enu.head<2>().norm();
    if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
      vel_cmd_enu.head<2>() *= (brake_v_xy / cmd_xy_norm);
    }

    const float abs_z = std::fabs(pos_err_enu.z());
    const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
    vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -brake_v_z, brake_v_z);
  }

  // 物理速度限幅
  const float horiz_cmd_speed = vel_cmd_enu.head<2>().norm();
  if (horiz_cmd_speed > kPhysicalMaxHorizSpeed) {
    vel_cmd_enu.head<2>() *= (kPhysicalMaxHorizSpeed / horiz_cmd_speed);
  }
  vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -kPhysicalMaxVertDnSpeed, kPhysicalMaxVertUpSpeed);

  // 機頭朝向 (Yaw 角速度 P 控制)
  float yaw_rate_rad_s = 0.0f;
  if (wp.face_direction_of_travel && horiz_dist_m >= kYawDeadbandM) {
    const float target_yaw_enu = std::atan2(horiz_vec.y(), horiz_vec.x());
    const float yaw_err = wrapPi(target_yaw_enu - cur_yaw_enu_rad_);
    yaw_rate_rad_s = std::clamp(kYawKp * yaw_err, -kMaxYawRateRadS, kMaxYawRateRadS);
  }

  publishVelocityMapLocked(vel_cmd_enu, yaw_rate_rad_s, now);
}

void ArdupilotController::stepCmdVelFixedLocked(const ArdupilotWaypoint &wp, const Eigen::Vector3f &current_rel_enu,
                                                bool is_final_waypoint, const rclcpp::Time &now) {
  const Eigen::Vector3f pos_err_enu = wp.target_enu_m - current_rel_enu;
  const Eigen::Vector2f horiz_vec = pos_err_enu.head<2>();
  const float horiz_dist_m = horiz_vec.norm();

  const Eigen::Vector3f seg_vec = wp.target_enu_m - segment_start_pos_enu_;
  const float seg_len = seg_vec.norm();

  // 以航段上的前瞻點 (Pure-Pursuit) 導引，抑制側偏同時嚴格維持 fixed_speed_m_s_
  Eigen::Vector3f aim_pt_enu = wp.target_enu_m;
  if (seg_len > 1e-3f) {
    const Eigen::Vector3f seg_dir = seg_vec / seg_len;
    const float proj = std::clamp((current_rel_enu - segment_start_pos_enu_).dot(seg_dir), 0.0f, seg_len);
    const float lookahead_m =
        std::clamp(fixed_speed_m_s_ * kFixedVelLookaheadTimeS, kFixedVelLookaheadMinM, kFixedVelLookaheadMaxM);
    const float target_s = std::min(proj + lookahead_m, seg_len);
    aim_pt_enu = segment_start_pos_enu_ + target_s * seg_dir;
  }

  const Eigen::Vector3f aim_vec = aim_pt_enu - current_rel_enu;
  const float aim_dist = aim_vec.norm();
  Eigen::Vector3f vel_cmd_enu = Eigen::Vector3f::Zero();
  if (aim_dist > 1e-3f) {
    vel_cmd_enu = (aim_vec / aim_dist) * fixed_speed_m_s_;
  }

  // 等比例縮放以維持 3D 航線斜率，同時不超出垂直爬升／下降物理上限
  if (vel_cmd_enu.z() > kPhysicalMaxVertUpSpeed) {
    vel_cmd_enu *= (kPhysicalMaxVertUpSpeed / vel_cmd_enu.z());
  } else if (vel_cmd_enu.z() < -kPhysicalMaxVertDnSpeed) {
    vel_cmd_enu *= (kPhysicalMaxVertDnSpeed / -vel_cmd_enu.z());
  }

  // 僅最後一點套用煞車包絡線，平順減速停在終點
  if (is_final_waypoint) {
    const float brake_v_xy =
        std::min(kFinalApproachKp * horiz_dist_m, std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
    const float cmd_xy_norm = vel_cmd_enu.head<2>().norm();
    if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
      vel_cmd_enu.head<2>() *= (brake_v_xy / cmd_xy_norm);
    }

    const float abs_z = std::fabs(pos_err_enu.z());
    const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
    vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -brake_v_z, brake_v_z);
  }

  const float max_horiz = std::min(fixed_speed_m_s_, kPhysicalMaxHorizSpeed);
  const float horiz_cmd_speed = vel_cmd_enu.head<2>().norm();
  if (horiz_cmd_speed > max_horiz && horiz_cmd_speed > 1e-3f) {
    vel_cmd_enu.head<2>() *= (max_horiz / horiz_cmd_speed);
  }
  vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -kPhysicalMaxVertDnSpeed, kPhysicalMaxVertUpSpeed);

  // 機頭朝向 (Yaw 角速度 P 控制)
  float yaw_rate_rad_s = 0.0f;
  if (wp.face_direction_of_travel && horiz_dist_m >= kYawDeadbandM) {
    const float target_yaw_enu = std::atan2(horiz_vec.y(), horiz_vec.x());
    const float yaw_err = wrapPi(target_yaw_enu - cur_yaw_enu_rad_);
    yaw_rate_rad_s = std::clamp(kYawKp * yaw_err, -kMaxYawRateRadS, kMaxYawRateRadS);
  }

  publishVelocityMapLocked(vel_cmd_enu, yaw_rate_rad_s, now);
}

void ArdupilotController::initCurrentSegmentLocked(const rclcpp::Time &now) {
  segment_start_pos_enu_ = getRelativePositionEnuLocked();
  segment_start_time_ = now;
  has_prev_rel_enu_ = false;

  {
    std::lock_guard<std::mutex> lock(battery_mtx_);
    seg_voltage_sum_v_ = 0.0;
    seg_current_sum_a_ = 0.0;
    seg_battery_samples_ = 0;
    seg_start_discharged_mah_ = battery_discharged_mah_;
  }

  if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
    // 原生 Go-To 模式由飛控參數（如 WP_SPD / WP_SPD_UP / WP_SPD_DN）決定航速
    max_horiz_vel_nominal_m_s_ = 0.0f;
    max_vert_vel_nominal_m_s_ = 0.0f;
    return;
  }

  const ArdupilotWaypoint &wp = waypoints_[current_wp_idx_];
  const Eigen::Vector3f delta = wp.target_enu_m - segment_start_pos_enu_;
  const float horiz_dist_m = delta.head<2>().norm();
  const float vert_dist_m = std::fabs(delta.z());

  const float duration_s =
      allow_variable_speed_ ? std::max(wp.desired_duration_s, 0.2f) : computeFixedSpeedDurationLocked(delta);
  const float max_horiz_limit =
      allow_variable_speed_ ? kPhysicalMaxHorizSpeed : std::min(fixed_speed_m_s_, kPhysicalMaxHorizSpeed);
  const float max_vert_limit = (delta.z() >= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;

  max_horiz_vel_nominal_m_s_ = std::clamp(horiz_dist_m / duration_s, 0.0f, max_horiz_limit);
  max_vert_vel_nominal_m_s_ = std::clamp(vert_dist_m / duration_s, 0.0f, max_vert_limit);
}

void ArdupilotController::publishVelocityMapLocked(const Eigen::Vector3f &vel_enu, float yaw_rate_rad_s,
                                                   const rclcpp::Time &now) {
  if (!cmd_vel_pub_) {
    return;
  }
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = "map";
  msg.twist.linear.x = vel_enu.x();
  msg.twist.linear.y = vel_enu.y();
  msg.twist.linear.z = vel_enu.z();
  msg.twist.angular.z = yaw_rate_rad_s;
  cmd_vel_pub_->publish(msg);
}

void ArdupilotController::publishZeroVelocityLocked(const rclcpp::Time &now) {
  if (!cmd_vel_pub_) {
    return;
  }
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = "map";
  cmd_vel_pub_->publish(msg);
}

void ArdupilotController::publishGpsPoseEnuLocked(const Eigen::Vector3f &rel_enu, const rclcpp::Time &now) {
  if (!cmd_gps_pose_pub_ || !has_home_) {
    return;
  }

  const double home_lat_rad = home_lat_deg_ * kDegToRad;
  const double cos_lat = std::max(std::cos(home_lat_rad), 1e-6);

  // ENU: x = East, y = North, z = Up (相對 Home 高度)
  const double target_lat_deg = home_lat_deg_ + (static_cast<double>(rel_enu.y()) / kEarthRadiusM) * kRadToDeg;
  const double target_lon_deg =
      home_lon_deg_ + (static_cast<double>(rel_enu.x()) / (kEarthRadiusM * cos_lat)) * kRadToDeg;

  ardupilot_msgs::msg::GlobalPosition msg;
  msg.header.stamp = now;
  msg.header.frame_id = "map";
  msg.coordinate_frame = ardupilot_msgs::msg::GlobalPosition::FRAME_GLOBAL_REL_ALT;
  msg.type_mask = ardupilot_msgs::msg::GlobalPosition::IGNORE_VX | ardupilot_msgs::msg::GlobalPosition::IGNORE_VY |
                  ardupilot_msgs::msg::GlobalPosition::IGNORE_VZ | ardupilot_msgs::msg::GlobalPosition::IGNORE_AFX |
                  ardupilot_msgs::msg::GlobalPosition::IGNORE_AFY | ardupilot_msgs::msg::GlobalPosition::IGNORE_AFZ |
                  ardupilot_msgs::msg::GlobalPosition::IGNORE_YAW |
                  ardupilot_msgs::msg::GlobalPosition::IGNORE_YAW_RATE;
  msg.latitude = target_lat_deg;
  msg.longitude = target_lon_deg;
  msg.altitude = rel_enu.z();

  cmd_gps_pose_pub_->publish(msg);
}

void ArdupilotController::stopMotionLocked(const rclcpp::Time &now) {
  if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
    publishGpsPoseEnuLocked(getRelativePositionEnuLocked(), now);
  } else {
    publishZeroVelocityLocked(now);
  }
}

ArdupilotTelemetryReport ArdupilotController::recordReportLocked(size_t wp_index, const Eigen::Vector3f &target_enu,
                                                                 const rclcpp::Time &now) {
  ArdupilotTelemetryReport report;
  report.waypoint_index = wp_index;
  report.target_position_enu_m = target_enu;
  report.actual_position_enu_m = getRelativePositionEnuLocked();
  report.position_error_enu_m = report.actual_position_enu_m - target_enu;
  report.position_error_norm_m = report.position_error_enu_m.norm();
  report.actual_velocity_enu_m_s = cur_vel_enu_;
  report.actual_speed_norm_m_s = cur_vel_enu_.norm();
  report.configured_max_horiz_speed_m_s = max_horiz_vel_nominal_m_s_;
  report.desired_duration_s = waypoints_[wp_index].desired_duration_s;
  report.actual_duration_s = (now - segment_start_time_).seconds();
  report.time_error_s = report.actual_duration_s - report.desired_duration_s;

  {
    std::lock_guard<std::mutex> lock(battery_mtx_);
    report.battery_remaining_pct = battery_remaining_pct_;
    report.battery_discharged_mah = battery_discharged_mah_;
    report.segment_discharged_mah = std::max(0.0f, battery_discharged_mah_ - seg_start_discharged_mah_);
    if (seg_battery_samples_ > 0) {
      report.battery_voltage_v = static_cast<float>(seg_voltage_sum_v_ / static_cast<double>(seg_battery_samples_));
      report.battery_current_a = static_cast<float>(seg_current_sum_a_ / static_cast<double>(seg_battery_samples_));
    } else {
      report.battery_voltage_v = battery_voltage_v_;
      report.battery_current_a = battery_current_a_;
    }
  }

  if (enable_telemetry_csv_ && telemetry_csv_.is_open()) {
    telemetry_csv_ << report.waypoint_index << ',' << std::fixed << std::setprecision(3)
                   << report.target_position_enu_m.y() << ',' << report.target_position_enu_m.x() << ','
                   << -report.target_position_enu_m.z() << ',' << report.actual_position_enu_m.y() << ','
                   << report.actual_position_enu_m.x() << ',' << -report.actual_position_enu_m.z() << ','
                   << report.position_error_enu_m.x() << ',' << report.position_error_enu_m.y() << ','
                   << report.position_error_enu_m.z() << ',' << report.position_error_norm_m << ','
                   << report.actual_velocity_enu_m_s.x() << ',' << report.actual_velocity_enu_m_s.y() << ','
                   << report.actual_velocity_enu_m_s.z() << ',' << report.actual_speed_norm_m_s << ','
                   << std::setprecision(2) << report.desired_duration_s << ',' << report.configured_max_horiz_speed_m_s
                   << ',' << report.actual_duration_s << ',' << report.time_error_s << ','
                   << report.battery_remaining_pct << ',' << report.battery_voltage_v << ',' << report.battery_current_a
                   << ',' << report.segment_discharged_mah << ',' << report.battery_discharged_mah << '\n';
    telemetry_csv_.flush();
  }

  return report;
}

void ArdupilotController::sendPrearmCheck() {
  std::shared_ptr<std_srvs::srv::Trigger_Request> req = std::make_shared<std_srvs::srv::Trigger::Request>();
  prearm_client_->async_send_request(req, [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
    ReadyCallback ready_cb;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      pending_request_ = false;
      if (state_ != ArdupilotState::WAIT_READY) {
        return;
      }
      const std::shared_ptr<std_srvs::srv::Trigger_Response> res = fut.get();
      if (res->success) {
        if (!has_pose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                               "[UAV %u] Pre-arm 通過但尚未收到 /pose/filtered，持續等待...", uav_id_);
          return;
        }
        if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE && !has_geopose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                               "[UAV %u] Pre-arm 通過但尚未收到 /geopose/filtered，持續等待...", uav_id_);
          return;
        }

        home_pos_enu_ = cur_pos_enu_;
        if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
          home_lat_deg_ = cur_lat_deg_;
          home_lon_deg_ = cur_lon_deg_;
          home_alt_amsl_m_ = cur_alt_amsl_m_;
        }
        has_home_ = true;
        is_ready_ = true;
        state_ = ArdupilotState::READY_IDLE;
        timer_->cancel();

        if (control_mode_ == ArdupilotControlMode::CMD_GPS_POSE) {
          RCLCPP_INFO(node_.get_logger(),
                      "[UAV %u] EKF/Pre-arm 就緒，鎖定 Home (ENU=[%.2f, %.2f, %.2f], GPS=[%.7f, %.7f, %.2f])", uav_id_,
                      home_pos_enu_.x(), home_pos_enu_.y(), home_pos_enu_.z(), home_lat_deg_, home_lon_deg_,
                      home_alt_amsl_m_);
        } else {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] EKF/Pre-arm 就緒，鎖定 Home (ENU): [%.2f, %.2f, %.2f]", uav_id_,
                      home_pos_enu_.x(), home_pos_enu_.y(), home_pos_enu_.z());
        }
        ready_cb = on_ready_cb_;
      } else {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000, "[UAV %u] 等待 ArduPilot pre-arm: %s",
                             uav_id_, res->message.c_str());
      }
    }
    if (ready_cb) {
      ready_cb();
    }
  });
}

void ArdupilotController::sendModeSwitch(uint8_t mode, ArdupilotState expected_state, ArdupilotState next_state) {
  std::shared_ptr<ardupilot_msgs::srv::ModeSwitch_Request> req =
      std::make_shared<ardupilot_msgs::srv::ModeSwitch::Request>();
  req->mode = mode;
  mode_client_->async_send_request(
      req, [this, mode, expected_state, next_state](rclcpp::Client<ardupilot_msgs::srv::ModeSwitch>::SharedFuture fut) {
        std::lock_guard<std::mutex> lock(mtx_);
        pending_request_ = false;
        if (state_ != expected_state) {
          return;
        }
        const std::shared_ptr<ardupilot_msgs::srv::ModeSwitch_Response> res = fut.get();
        if (res->status || res->curr_mode == mode) {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] 已切換至 %s 模式 (mode=%u)", uav_id_, modeName(mode), mode);
          transitionToLocked(next_state);
        } else {
          RCLCPP_WARN(node_.get_logger(), "[UAV %u] 切換 %s 失敗 (curr_mode=%u)，重試中...", uav_id_, modeName(mode),
                      res->curr_mode);
        }
      });
}

void ArdupilotController::sendArmMotors(bool arm) {
  std::shared_ptr<ardupilot_msgs::srv::ArmMotors_Request> req =
      std::make_shared<ardupilot_msgs::srv::ArmMotors::Request>();
  req->arm = arm;
  arm_client_->async_send_request(req, [this](rclcpp::Client<ardupilot_msgs::srv::ArmMotors>::SharedFuture fut) {
    std::lock_guard<std::mutex> lock(mtx_);
    pending_request_ = false;
    if (state_ != ArdupilotState::ARMING) {
      return;
    }
    if (fut.get()->result) {
      RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 馬達解鎖成功", uav_id_);
      transitionToLocked(ArdupilotState::TAKEOFF_CMD);
    } else {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot 解鎖被拒，重試中...", uav_id_);
    }
  });
}

void ArdupilotController::sendTakeoff(float alt_m) {
  std::shared_ptr<ardupilot_msgs::srv::Takeoff_Request> req = std::make_shared<ardupilot_msgs::srv::Takeoff::Request>();
  req->alt = alt_m;
  takeoff_client_->async_send_request(
      req, [this, alt_m](rclcpp::Client<ardupilot_msgs::srv::Takeoff>::SharedFuture fut) {
        std::lock_guard<std::mutex> lock(mtx_);
        pending_request_ = false;
        if (state_ != ArdupilotState::TAKEOFF_CMD) {
          return;
        }
        if (fut.get()->status) {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 起飛指令已接受 (目標高度 %.1fm)", uav_id_, alt_m);
          transitionToLocked(ArdupilotState::WAIT_TAKEOFF);
        } else {
          RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot 起飛指令被拒，重試中...", uav_id_);
        }
      });
}

void ArdupilotController::fileOpen() {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories("telemetry_logs", ec);

  const std::string csv_path = "telemetry_logs/ap_uav_" + std::to_string(uav_id_) + ".csv";
  telemetry_csv_.open(csv_path, std::ios::out | std::ios::trunc);

  if (telemetry_csv_.is_open()) {
    telemetry_csv_ << "wp_idx,"
                   << "target_x,target_y,target_z,"
                   << "actual_x,actual_y,actual_z,"
                   << "err_x,err_y,err_z,err_norm,"
                   << "vx,vy,vz,speed,"
                   << "expected_dt,target_speed,actual_dt,time_err,"
                   << "battery_pct,battery_avg_v,battery_avg_a,"
                   << "segment_discharged_mah,battery_discharged_mah\n";
  }
}