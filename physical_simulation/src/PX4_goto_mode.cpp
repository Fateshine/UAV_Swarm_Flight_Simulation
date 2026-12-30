#include "physical_simulation/PX4_goto_mode.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <optional>
#include <string>

namespace {
const std::string kTrajectoryModeName = "Trajectory Mode";
const std::string kGotoModeName = "Goto Mode";

// 物理速度上限（以 ArduPilot 為準；請確認 PX4 MPC_XY_VEL_MAX / MPC_Z_VEL_MAX_UP, DN 不低於此值）
constexpr float kPhysicalMaxHorizSpeed = 8.0f;   // 水平速度上限 (m/s)
constexpr float kPhysicalMaxVertUpSpeed = 2.5f;  // 垂直爬升速度上限 (m/s)
constexpr float kPhysicalMaxVertDnSpeed = 1.5f;  // 垂直下降速度上限 (m/s)
constexpr float kMinFixedSpeedMS = 0.2f;         // TRAJECTORY_SETPOINT 固定速度下限保護 (m/s)

// 路徑點抵達判定半徑設定（對齊 Ardupilot_control.cpp 最新版）
constexpr float kMinManualWaypointRadiusM = 0.1f;  // 自訂判定半徑下限保護 (m)
constexpr float kStartSettlingRadiusM = 1.5f;      // 起飛後 SettlingAtStart 穩定判定半徑 (m)
constexpr float kAutoRadiusStopAndGoM = 0.40f;     // Auto: stop_and_go 固定緊湊半徑 (m)
constexpr float kAutoRadiusFinalM = 0.40f;         // Auto: continuous 終點煞停半徑 (m)
constexpr float kAutoRadiusContBaseM = 0.30f;      // Auto: continuous 中間點基礎誤差餘量 (m)
constexpr float kAutoRadiusContVelGainS = 0.20f;   // Auto: continuous 中間點速度延遲餘量 (s)，6 m/s 時為 1.50 m
constexpr float kAutoRadiusContMinM = 0.45f;       // Auto: continuous 中間點下限 (m)
constexpr float kAutoRadiusContMaxM = 2.50f;       // Auto: continuous 中間點上限 (m)

// 異常與低電量保護門檻（對齊 Ardupilot_control.cpp）
constexpr float kLowBatteryFailsafePct = 20.0f;  // 低電量觸發保護門檻 (%)
constexpr double kLocalPosTimeoutSec = 5.0;      // 飛行中本地位置異常 (NaN/Inf) 逾時保護 (s)

// 前饋 + 位置回饋追蹤增益（對齊 ArduPilot）
constexpr float kTrackKpXY = 2.0f;  // s^-1
constexpr float kTrackKpZ = 2.5f;   // s^-1

// 最後航點煞車包絡線參數（對齊 ArduPilot）
constexpr float kFinalBrakeAccelXY = 4.0f;  // m/s^2
constexpr float kFinalBrakeAccelZ = 2.5f;   // m/s^2
constexpr float kFinalApproachKp = 1.8f;    // s^-1

// 固定速度 Pure-Pursuit 前瞻距離參數（對齊 ArduPilot）
constexpr float kFixedVelLookaheadTimeS = 0.6f;
constexpr float kFixedVelLookaheadMinM = 1.5f;
constexpr float kFixedVelLookaheadMaxM = 4.0f;

// Yaw 轉向死區半徑（對齊 ArduPilot，避免接近目標時機頭抖動）
constexpr float kYawDeadbandM = 1.5f;
}  // namespace

MyGotoMode::MyGotoMode(rclcpp::Node &node, PX4ControlMode control_mode, float fixed_speed_m_s,
                       bool allow_variable_speed, bool waypoint_radius_auto, float waypoint_radius_m,
                       bool enable_telemetry_csv)
    : ModeBase(node, control_mode == PX4ControlMode::GOTO_SETPOINT ? kGotoModeName : kTrajectoryModeName),
      UAV_ID(static_cast<uint16_t>(node.get_parameter("UAV_id").as_int())),
      _segment_start_time(0, 0, node.get_clock()->get_clock_type()),
      _last_valid_pos_time(0, 0, node.get_clock()->get_clock_type()),
      _control_mode(control_mode),
      _fixed_speed_m_s(std::clamp(fixed_speed_m_s, kMinFixedSpeedMS, kPhysicalMaxHorizSpeed)),
      // GOTO_SETPOINT 模式直接指定目標點，不套用固定／動態速度設定
      _allow_variable_speed(control_mode == PX4ControlMode::TRAJECTORY_SETPOINT ? allow_variable_speed : false),
      _waypoint_radius_auto(waypoint_radius_auto),
      _waypoint_radius_m(std::isfinite(waypoint_radius_m) ? std::max(waypoint_radius_m, kMinManualWaypointRadiusM)
                                                          : 1.5f),
      _enable_telemetry_csv(enable_telemetry_csv) {
  // 依控制模式只註冊對應的 SetpointType，避免 ModeBase 旗標衝突與多餘 DDS topic 開銷
  if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
    _goto_setpoint = std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
  } else {
    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
  }

  _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);

  // 訂閱經 ros_gz_bridge 橋接過來的 Gazebo 電池狀態（絕對路徑避免被加上 /px4_<id>/ 前綴）
  const std::string battery_topic = "/model/H380_" + std::to_string(UAV_ID) + "/battery/linear_battery/state";

  _battery_sub = node.create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
        std::scoped_lock<std::mutex> lock(_battery_mutex);

        bool valid_v = false;
        bool valid_a = false;

        if (std::isfinite(msg->voltage)) {
          _battery_voltage_v = msg->voltage;
          valid_v = true;
        }
        if (std::isfinite(msg->current)) {
          // Gazebo 放電電流為負值，取絕對值顯示實際放電電流 (A)
          _battery_current_a = std::fabs(msg->current);
          valid_a = true;
        }
        if (valid_v && valid_a) {
          _seg_voltage_sum_v += static_cast<double>(_battery_voltage_v);
          _seg_current_sum_a += static_cast<double>(_battery_current_a);
          _seg_battery_samples++;
        }
        if (std::isfinite(msg->capacity) && msg->capacity > 0.0f && std::isfinite(msg->charge) && msg->charge >= 0.0f) {
          _battery_remaining_pct = std::clamp((msg->charge / msg->capacity) * 100.0f, 0.0f, 100.0f);
          _battery_discharged_mah = std::max(0.0f, (msg->capacity - msg->charge) * 1000.0f);
          _has_battery_state = true;
        } else if (std::isfinite(msg->percentage) && msg->percentage >= 0.0f) {
          _battery_remaining_pct = (msg->percentage <= 1.0f) ? (msg->percentage * 100.0f) : msg->percentage;
          _has_battery_state = true;
        }
      });

  // 依設定決定是否開啟 CSV 遙測檔
  if (_enable_telemetry_csv) {
    file_open();
  }

  const char *ctrl_desc =
      (_control_mode == PX4ControlMode::GOTO_SETPOINT)
          ? "MulticopterGotoSetpointType"
          : (_allow_variable_speed ? "TrajectorySetpointType (動態變速)" : "TrajectorySetpointType (固定速度)");
  RCLCPP_INFO(node.get_logger(),
              "[UAV %u] MyGotoMode 初始化完成 (介面=%s, fixed_speed=%.2f m/s, wp_radius=%s%.2f m, csv=%s)", UAV_ID,
              ctrl_desc, _fixed_speed_m_s, _waypoint_radius_auto ? "Auto(fallback " : "", _waypoint_radius_m,
              _enable_telemetry_csv ? "on" : "off");
}

MyGotoMode::~MyGotoMode() {
  if (telemetry_csv_.is_open()) {
    telemetry_csv_.flush();
    telemetry_csv_.close();
  }
}

void MyGotoMode::setWaypoints(const std::vector<WaypointTask> &waypoints) {
  _waypoints = waypoints;

  // 第 0 點時間戳防呆
  if (!_waypoints.empty()) {
    const float wp0_dist_m = _waypoints[0].target_offset_ned_m.norm();
    if (_waypoints[0].desired_duration_s > 15.0f && wp0_dist_m < 100.0f) {
      _waypoints[0].desired_duration_s = std::clamp(wp0_dist_m / 3.0f, 1.5f, 10.0f);
    }
  }
}

const std::vector<WaypointTelemetryReport> &MyGotoMode::getTelemetryReports() const { return _reports; }
Eigen::Vector3f MyGotoMode::getCurrentPositionNed() const { return _vehicle_local_position->positionNed(); }
Eigen::Vector3f MyGotoMode::getCurrentVelocityNed() const { return _vehicle_local_position->velocityNed(); }

void MyGotoMode::triggerFailsafe(const std::string &reason) {
  bool expected = false;
  if (_failsafe_triggered.compare_exchange_strong(expected, true)) {
    {
      std::scoped_lock<std::mutex> lock(_failsafe_mutex);
      _failsafe_reason = reason;
    }
    RCLCPP_ERROR(node().get_logger(), "[UAV %u] MyGotoMode 收到異常／低電量保護觸發: %s", UAV_ID, reason.c_str());
  }
}

bool MyGotoMode::isFailsafeTriggered() const { return _failsafe_triggered.load(); }

std::string MyGotoMode::getFailsafeReason() const {
  std::scoped_lock<std::mutex> lock(_failsafe_mutex);
  return _failsafe_reason;
}

void MyGotoMode::onActivate() {
  _state = State::SettlingAtStart;
  _start_position_set = false;
  _completed_sent = false;
  _current_wp_index = 0;
  _segment_initialized = false;
  _has_prev_pos_ned = false;
  _last_valid_pos_time = rclcpp::Time(0, 0, node().get_clock()->get_clock_type());
  _failsafe_triggered = false;
  {
    std::scoped_lock<std::mutex> lock(_failsafe_mutex);
    _failsafe_reason.clear();
  }
  _reports.clear();
  _reports.reserve(_waypoints.size());
}

void MyGotoMode::onDeactivate() {}

void MyGotoMode::updateSetpoint(float dt_s) {
  (void)dt_s;

  const rclcpp::Time now = node().get_clock()->now();
  const Eigen::Vector3f current_pos_m = _vehicle_local_position->positionNed();

  if (!_start_position_set) {
    if (!current_pos_m.allFinite()) {
      return;
    }
    _start_position_m = current_pos_m;
    _start_position_set = true;
    _last_valid_pos_time = now;
  }

  const Eigen::Vector3f hold_pos_m =
      current_pos_m.allFinite() ? current_pos_m : (_has_prev_pos_ned ? _prev_pos_ned_m : _start_position_m);

  // 已送出 completed() 後僅維持煞停 setpoint，避免重複觸發完成事件
  if (_completed_sent) {
    stopMotion(hold_pos_m);
    return;
  }

  // 飛行期間異常／低電量監控（SettlingAtStart 與 ExecutingWaypoints 皆檢核）
  if (checkFailsafeConditions(current_pos_m, now)) {
    stopMotion(hold_pos_m);
    _completed_sent = true;
    completed(px4_ros2::Result::Interrupted);
    return;
  }

  // 暫時性 NaN/Inf 位置資料不送入控制迴路，先原地煞停等待恢復（逾時由上方 checkFailsafeConditions 接手）
  if (!current_pos_m.allFinite()) {
    stopMotion(hold_pos_m);
    return;
  }

  switch (_state) {
    case State::SettlingAtStart: {
      if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
        if (_goto_setpoint) {
          _goto_setpoint->update(_start_position_m);
        }
      } else {
        if (_trajectory_setpoint) {
          _trajectory_setpoint->updatePosition(_start_position_m);
        }
      }

      if (positionReached(_start_position_m)) {
        _state = State::ExecutingWaypoints;
        _segment_initialized = false;
      }
    } break;

    case State::ExecutingWaypoints: {
      if (_current_wp_index >= _waypoints.size()) {
        const Eigen::Vector3f final_hold_m =
            _waypoints.empty() ? _start_position_m : (_start_position_m + _waypoints.back().target_offset_ned_m);
        stopMotion(final_hold_m);
        _completed_sent = true;
        completed(px4_ros2::Result::Success);
        return;
      }

      const WaypointTask &task = _waypoints[_current_wp_index];
      const Eigen::Vector3f target_position_m = _start_position_m + task.target_offset_ned_m;

      if (!_segment_initialized) {
        initCurrentSegment(target_position_m);
        _segment_initialized = true;
      }

      const float cur_dist_3d = (target_position_m - current_pos_m).norm();
      const bool is_final_waypoint = (_current_wp_index == _waypoints.size() - 1);

      // 1. 依控制介面與速度模式更新 Setpoint
      if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
        stepGotoSetpoint(task, target_position_m, current_pos_m);
      } else if (_allow_variable_speed) {
        stepTrajectoryVariable(task, target_position_m, current_pos_m, is_final_waypoint, now);
      } else {
        stepTrajectoryFixed(task, target_position_m, current_pos_m, is_final_waypoint);
      }

      // 2. 抵達判定：使用 [_prev_pos_ned_m, current_pos_m] 線段到目標的最近距離，對照 Auto / 自訂判定半徑
      float min_dist_to_target = cur_dist_3d;
      if (_has_prev_pos_ned) {
        const Eigen::Vector3f step = current_pos_m - _prev_pos_ned_m;
        const float step_len_sq = step.squaredNorm();
        if (step_len_sq > 1e-6f) {
          const float t = std::clamp((target_position_m - _prev_pos_ned_m).dot(step) / step_len_sq, 0.0f, 1.0f);
          const Eigen::Vector3f closest_pt = _prev_pos_ned_m + t * step;
          min_dist_to_target = std::min(min_dist_to_target, (target_position_m - closest_pt).norm());
        }
      }
      _prev_pos_ned_m = current_pos_m;
      _has_prev_pos_ned = true;

      const float wp_radius_m = computeWaypointRadius(is_final_waypoint);
      if (min_dist_to_target < wp_radius_m) {
        _reports.push_back(recordAndPrintReport(_current_wp_index, target_position_m));
        _current_wp_index++;
        _segment_initialized = false;

        if (_current_wp_index >= _waypoints.size()) {
          stopMotion(target_position_m);
          _completed_sent = true;
          completed(px4_ros2::Result::Success);
          return;
        }
      }
    } break;
  }
}

float MyGotoMode::computeWaypointRadius(bool is_final_waypoint) const {
  if (!_waypoint_radius_auto) {
    return _waypoint_radius_m;
  }

  // stop_and_go（每點煞車）與 continuous 終點（套用煞車包絡線）皆採用緊湊固定半徑
  if (_control_mode == PX4ControlMode::GOTO_SETPOINT || is_final_waypoint) {
    return (_control_mode == PX4ControlMode::GOTO_SETPOINT) ? kAutoRadiusStopAndGoM : kAutoRadiusFinalM;
  }

  // continuous 中間航點：依實際速度與航段標稱 3D 速度較大者線性給出過點餘量
  const float nominal_3d_speed = std::hypot(_max_horizontal_velocity_m_s, _max_vertical_velocity_m_s);
  const Eigen::Vector3f cur_vel_ned = _vehicle_local_position->velocityNed();
  const float cur_speed = cur_vel_ned.allFinite() ? cur_vel_ned.norm() : 0.0f;
  const float ref_speed_m_s = std::max(cur_speed, nominal_3d_speed);
  return std::clamp(kAutoRadiusContBaseM + kAutoRadiusContVelGainS * ref_speed_m_s, kAutoRadiusContMinM,
                    kAutoRadiusContMaxM);
}

bool MyGotoMode::isLowBattery(float &remaining_pct_out) const {
  std::scoped_lock<std::mutex> lock(_battery_mutex);
  remaining_pct_out = _battery_remaining_pct;
  return _has_battery_state && (_battery_remaining_pct <= kLowBatteryFailsafePct);
}

bool MyGotoMode::checkFailsafeConditions(const Eigen::Vector3f &current_pos_m, const rclcpp::Time &now) {
  if (_failsafe_triggered.load()) {
    return true;
  }

  float remaining_pct = -1.0f;
  if (isLowBattery(remaining_pct)) {
    triggerFailsafe("電量低於門檻 (" + std::to_string(static_cast<int>(remaining_pct)) + "%)");
    return true;
  }

  if (current_pos_m.allFinite()) {
    _last_valid_pos_time = now;
  } else if (_last_valid_pos_time.nanoseconds() > 0 && now.nanoseconds() > 0 &&
             (now - _last_valid_pos_time).seconds() > kLocalPosTimeoutSec) {
    triggerFailsafe("本地位置資料異常 (NaN/Inf 逾時)");
    return true;
  }

  return false;
}

float MyGotoMode::computeFixedSpeedDuration(const Eigen::Vector3f &seg_vec) const {
  const float seg_len = seg_vec.norm();
  const float vert_dist_m = std::fabs(seg_vec.z());
  // NED 座標系：z <= 0 代表爬升，z > 0 代表下降
  const float max_vert_limit = (seg_vec.z() <= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;
  const float vert_speed_cap = std::min(_fixed_speed_m_s, max_vert_limit);

  const float t_3d = (seg_len > 1e-3f) ? (seg_len / _fixed_speed_m_s) : 0.0f;
  const float t_vert = (vert_dist_m > 1e-3f) ? (vert_dist_m / vert_speed_cap) : 0.0f;
  return std::max({t_3d, t_vert, 0.2f});
}

void MyGotoMode::stepTrajectoryVariable(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                                        const Eigen::Vector3f &current_pos_m, bool is_final_waypoint,
                                        const rclcpp::Time &now) {
  if (!_trajectory_setpoint) {
    return;
  }

  const Eigen::Vector3f pos_err_ned = target_position_m - current_pos_m;
  const Eigen::Vector2f horiz_vec = pos_err_ned.head<2>();
  const float horiz_dist_m = horiz_vec.norm();

  const Eigen::Vector3f seg_vec = target_position_m - _segment_start_pos_m;
  const float seg_len = seg_vec.norm();
  const Eigen::Vector3f seg_dir = (seg_len > 1e-3f) ? Eigen::Vector3f(seg_vec / seg_len) : Eigen::Vector3f::Zero();

  const float desired_duration_s = std::max(task.desired_duration_s, 0.2f);
  const float elapsed_s = static_cast<float>((now - _segment_start_time).seconds());

  // 1. 時間參數化參考點 + 前饋速度 + 位置回饋
  const float alpha = std::clamp(elapsed_s / desired_duration_s, 0.0f, 1.0f);
  const Eigen::Vector3f ref_pos_ned = _segment_start_pos_m + alpha * seg_vec;
  const Eigen::Vector3f track_err_ned = ref_pos_ned - current_pos_m;

  Eigen::Vector3f vel_ff_ned = Eigen::Vector3f::Zero();
  if (elapsed_s <= desired_duration_s) {
    vel_ff_ned = seg_vec / desired_duration_s;
  } else if (!is_final_waypoint && pos_err_ned.dot(seg_dir) > 0.0f) {
    vel_ff_ned = (seg_vec / desired_duration_s) * 0.6f;
  }

  Eigen::Vector3f vel_cmd_ned;
  vel_cmd_ned.x() = vel_ff_ned.x() + kTrackKpXY * track_err_ned.x();
  vel_cmd_ned.y() = vel_ff_ned.y() + kTrackKpXY * track_err_ned.y();
  vel_cmd_ned.z() = vel_ff_ned.z() + kTrackKpZ * track_err_ned.z();

  // 2. 僅最後一點套用開方+線性煞車包絡線，平順減速停在終點
  if (is_final_waypoint) {
    const float brake_v_xy =
        std::min(kFinalApproachKp * horiz_dist_m, std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
    const float cmd_xy_norm = vel_cmd_ned.head<2>().norm();
    if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
      vel_cmd_ned.head<2>() *= (brake_v_xy / cmd_xy_norm);
    }

    const float abs_z = std::fabs(pos_err_ned.z());
    const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
    vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -brake_v_z, brake_v_z);
  }

  // 物理速度限幅（NED: -z 為爬升上限，+z 為下降上限）
  const float horiz_cmd_speed = vel_cmd_ned.head<2>().norm();
  if (horiz_cmd_speed > kPhysicalMaxHorizSpeed) {
    vel_cmd_ned.head<2>() *= (kPhysicalMaxHorizSpeed / horiz_cmd_speed);
  }
  vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -kPhysicalMaxVertUpSpeed, kPhysicalMaxVertDnSpeed);

  if (!task.face_direction_of_travel || horiz_dist_m < kYawDeadbandM) {
    _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, std::nullopt);
  } else {
    const float heading_target_rad = std::atan2(horiz_vec.y(), horiz_vec.x());
    _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, heading_target_rad);
  }
}

void MyGotoMode::stepTrajectoryFixed(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                                     const Eigen::Vector3f &current_pos_m, bool is_final_waypoint) {
  if (!_trajectory_setpoint) {
    return;
  }

  const Eigen::Vector3f pos_err_ned = target_position_m - current_pos_m;
  const Eigen::Vector2f horiz_vec = pos_err_ned.head<2>();
  const float horiz_dist_m = horiz_vec.norm();

  const Eigen::Vector3f seg_vec = target_position_m - _segment_start_pos_m;
  const float seg_len = seg_vec.norm();

  // 以航段上的前瞻點 (Pure-Pursuit) 導引，抑制側偏同時維持 _fixed_speed_m_s
  Eigen::Vector3f aim_pt_ned = target_position_m;
  if (seg_len > 1e-3f) {
    const Eigen::Vector3f seg_dir = seg_vec / seg_len;
    const float proj = std::clamp((current_pos_m - _segment_start_pos_m).dot(seg_dir), 0.0f, seg_len);
    const float lookahead_m =
        std::clamp(_fixed_speed_m_s * kFixedVelLookaheadTimeS, kFixedVelLookaheadMinM, kFixedVelLookaheadMaxM);
    const float target_s = std::min(proj + lookahead_m, seg_len);
    aim_pt_ned = _segment_start_pos_m + target_s * seg_dir;
  }

  const Eigen::Vector3f aim_vec = aim_pt_ned - current_pos_m;
  const float aim_dist = aim_vec.norm();
  Eigen::Vector3f vel_cmd_ned = Eigen::Vector3f::Zero();
  if (aim_dist > 1e-3f) {
    vel_cmd_ned = (aim_vec / aim_dist) * _fixed_speed_m_s;
  }

  // 等比例縮放以維持 3D 航線斜率，同時不超出垂直爬升／下降物理上限（NED: 負為上升，正為下降）
  if (vel_cmd_ned.z() < -kPhysicalMaxVertUpSpeed) {
    vel_cmd_ned *= (kPhysicalMaxVertUpSpeed / -vel_cmd_ned.z());
  } else if (vel_cmd_ned.z() > kPhysicalMaxVertDnSpeed) {
    vel_cmd_ned *= (kPhysicalMaxVertDnSpeed / vel_cmd_ned.z());
  }

  // 僅最後一點套用開方+線性煞車包絡線，平順減速停在終點
  if (is_final_waypoint) {
    const float brake_v_xy =
        std::min(kFinalApproachKp * horiz_dist_m, std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
    const float cmd_xy_norm = vel_cmd_ned.head<2>().norm();
    if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
      vel_cmd_ned.head<2>() *= (brake_v_xy / cmd_xy_norm);
    }

    const float abs_z = std::fabs(pos_err_ned.z());
    const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
    vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -brake_v_z, brake_v_z);
  }

  const float max_horiz = std::min(_fixed_speed_m_s, kPhysicalMaxHorizSpeed);
  const float horiz_cmd_speed = vel_cmd_ned.head<2>().norm();
  if (horiz_cmd_speed > max_horiz && horiz_cmd_speed > 1e-3f) {
    vel_cmd_ned.head<2>() *= (max_horiz / horiz_cmd_speed);
  }
  vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -kPhysicalMaxVertUpSpeed, kPhysicalMaxVertDnSpeed);

  if (!task.face_direction_of_travel || horiz_dist_m < kYawDeadbandM) {
    _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, std::nullopt);
  } else {
    const float heading_target_rad = std::atan2(horiz_vec.y(), horiz_vec.x());
    _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, heading_target_rad);
  }
}

void MyGotoMode::stepGotoSetpoint(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                                  const Eigen::Vector3f &current_pos_m) {
  if (!_goto_setpoint) {
    return;
  }

  const Eigen::Vector2f horiz_vec = (target_position_m - current_pos_m).head<2>();
  const float horiz_dist_m = horiz_vec.norm();

  std::optional<float> heading_opt = std::nullopt;
  if (task.face_direction_of_travel && horiz_dist_m >= kYawDeadbandM) {
    heading_opt = std::atan2(horiz_vec.y(), horiz_vec.x());
  }

  // 直接指定下一航點；速度限制參數留空交由 PX4 原生參數控制
  _goto_setpoint->update(target_position_m, heading_opt);
}

void MyGotoMode::stopMotion(const Eigen::Vector3f &hold_pos_m) {
  if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
    if (_goto_setpoint && hold_pos_m.allFinite()) {
      _goto_setpoint->update(hold_pos_m);
    }
  } else {
    if (_trajectory_setpoint) {
      _trajectory_setpoint->update(Eigen::Vector3f::Zero());
    }
  }
}

void MyGotoMode::initCurrentSegment(const Eigen::Vector3f &target_position_m) {
  _segment_start_pos_m = _vehicle_local_position->positionNed();
  _segment_start_time = node().get_clock()->now();
  _has_prev_pos_ned = false;

  {
    std::scoped_lock<std::mutex> lock(_battery_mutex);
    _seg_voltage_sum_v = 0.0;
    _seg_current_sum_a = 0.0;
    _seg_battery_samples = 0;
    _seg_start_discharged_mah = _battery_discharged_mah;
  }

  if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
    // Goto 模式由 PX4 飛控參數決定航速
    _max_horizontal_velocity_m_s = 0.0f;
    _max_vertical_velocity_m_s = 0.0f;
    return;
  }

  const WaypointTask &task = _waypoints[_current_wp_index];
  const Eigen::Vector3f delta = target_position_m - _segment_start_pos_m;
  const float horiz_distance_m = delta.head<2>().norm();
  const float vert_distance_m = std::fabs(delta.z());

  const float duration_s =
      _allow_variable_speed ? std::max(task.desired_duration_s, 0.2f) : computeFixedSpeedDuration(delta);
  const float max_horiz_limit =
      _allow_variable_speed ? kPhysicalMaxHorizSpeed : std::min(_fixed_speed_m_s, kPhysicalMaxHorizSpeed);
  const float max_vert_limit = (delta.z() <= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;

  _max_horizontal_velocity_m_s = std::clamp(horiz_distance_m / duration_s, 0.0f, max_horiz_limit);
  _max_vertical_velocity_m_s = std::clamp(vert_distance_m / duration_s, 0.0f, max_vert_limit);
}

bool MyGotoMode::positionReached(const Eigen::Vector3f &target_position_m) const {
  const float position_error = (target_position_m - _vehicle_local_position->positionNed()).norm();
  return position_error < kStartSettlingRadiusM;
}

WaypointTelemetryReport MyGotoMode::recordAndPrintReport(size_t wp_index, const Eigen::Vector3f &target_position_m) {
  const rclcpp::Time now = node().get_clock()->now();
  WaypointTelemetryReport report;

  report.waypoint_index = wp_index;
  report.target_position_ned_m = target_position_m;
  report.actual_position_ned_m = _vehicle_local_position->positionNed();
  report.position_error_ned_m = report.actual_position_ned_m - target_position_m;
  report.position_error_norm_m = report.position_error_ned_m.norm();
  report.actual_velocity_ned_m_s = _vehicle_local_position->velocityNed();
  report.actual_speed_norm_m_s = report.actual_velocity_ned_m_s.norm();
  report.configured_max_horiz_speed_m_s = _max_horizontal_velocity_m_s;
  report.desired_duration_s = _waypoints[wp_index].desired_duration_s;
  report.actual_duration_s = (now - _segment_start_time).seconds();
  report.time_error_s = report.actual_duration_s - report.desired_duration_s;

  {
    std::scoped_lock<std::mutex> lock(_battery_mutex);
    report.battery_remaining_pct = _battery_remaining_pct;
    report.battery_discharged_mah = _battery_discharged_mah;
    report.segment_discharged_mah = std::max(0.0f, _battery_discharged_mah - _seg_start_discharged_mah);

    if (_seg_battery_samples > 0) {
      report.battery_voltage_v = static_cast<float>(_seg_voltage_sum_v / static_cast<double>(_seg_battery_samples));
      report.battery_current_a = static_cast<float>(_seg_current_sum_a / static_cast<double>(_seg_battery_samples));
    } else {
      report.battery_voltage_v = _battery_voltage_v;
      report.battery_current_a = _battery_current_a;
    }
  }

  if (_enable_telemetry_csv && telemetry_csv_.is_open()) {
    telemetry_csv_ << report.waypoint_index << ',' << std::fixed << std::setprecision(3)
                   << report.target_position_ned_m.x() << ',' << report.target_position_ned_m.y() << ','
                   << report.target_position_ned_m.z() << ',' << report.actual_position_ned_m.x() << ','
                   << report.actual_position_ned_m.y() << ',' << report.actual_position_ned_m.z() << ','
                   << report.position_error_ned_m.x() << ',' << report.position_error_ned_m.y() << ','
                   << report.position_error_ned_m.z() << ',' << report.position_error_norm_m << ','
                   << report.actual_velocity_ned_m_s.x() << ',' << report.actual_velocity_ned_m_s.y() << ','
                   << report.actual_velocity_ned_m_s.z() << ',' << report.actual_speed_norm_m_s << ','
                   << std::setprecision(2) << report.desired_duration_s << ',' << report.configured_max_horiz_speed_m_s
                   << ',' << report.actual_duration_s << ',' << report.time_error_s << ','
                   << report.battery_remaining_pct << ',' << report.battery_voltage_v << ',' << report.battery_current_a
                   << ',' << report.segment_discharged_mah << ',' << report.battery_discharged_mah << '\n';
    telemetry_csv_.flush();
  }

  return report;
}

void MyGotoMode::file_open() {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories("telemetry_logs", ec);

  const std::string csv_path = "telemetry_logs/uav_" + std::to_string(UAV_ID) + ".csv";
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