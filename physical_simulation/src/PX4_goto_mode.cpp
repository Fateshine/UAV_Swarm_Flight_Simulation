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
                       bool allow_variable_speed)
    : ModeBase(node, control_mode == PX4ControlMode::GOTO_SETPOINT ? kGotoModeName : kTrajectoryModeName),
      _control_mode(control_mode),
      _fixed_speed_m_s(std::clamp(fixed_speed_m_s, kMinFixedSpeedMS, kPhysicalMaxHorizSpeed)),
      // GOTO_SETPOINT 模式直接指定目標點，不套用固定／動態速度設定
      _allow_variable_speed(control_mode == PX4ControlMode::TRAJECTORY_SETPOINT ? allow_variable_speed : false) {
  // 依控制模式只註冊對應的 SetpointType，避免 ModeBase 旗標衝突與多餘 DDS topic 開銷
  if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
    _goto_setpoint = std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
  } else {
    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
  }

  _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
  // _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);

  UAV_ID = static_cast<uint16_t>(node.get_parameter("UAV_id").as_int());

  // 訂閱經 ros_gz_bridge 橋接過來的 Gazebo 電池狀態
  // 開頭必須加 "/" 作為絕對路徑，才不會被加上 /px4_<id>/ 前綴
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
        } else if (std::isfinite(msg->percentage) && msg->percentage >= 0.0f) {
          _battery_remaining_pct = (msg->percentage <= 1.0f) ? (msg->percentage * 100.0f) : msg->percentage;
        }
      });

  // 寫入 Telemetry 資料用
  file_open();

  if (_control_mode == PX4ControlMode::GOTO_SETPOINT) {
    RCLCPP_INFO(node.get_logger(),
                "[UAV %u] MyGotoMode 初始化完成 (介面: MulticopterGotoSetpointType，直接指定航點，航速由飛控參數決定)",
                UAV_ID);
  } else {
    RCLCPP_INFO(node.get_logger(),
                "[UAV %u] MyGotoMode 初始化完成 (介面: TrajectorySetpointType, 模式: %s, 固定速度設定: %.2f m/s)",
                UAV_ID, _allow_variable_speed ? "動態變速" : "固定速度", _fixed_speed_m_s);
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

void MyGotoMode::onActivate() {
  _state = State::SettlingAtStart;
  _start_position_set = false;
  _current_wp_index = 0;
  _segment_initialized = false;
  _has_prev_pos_ned = false;
  _reports.clear();
  _reports.reserve(_waypoints.size());
}

void MyGotoMode::onDeactivate() {}

void MyGotoMode::updateSetpoint(float dt_s) {
  (void)dt_s;

  if (!_start_position_set) {
    _start_position_m = _vehicle_local_position->positionNed();
    _start_position_set = true;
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
        const Eigen::Vector3f hold_pos_m =
            _waypoints.empty() ? _start_position_m : (_start_position_m + _waypoints.back().target_offset_ned_m);
        stopMotion(hold_pos_m);
        completed(px4_ros2::Result::Success);
        return;
      }

      const WaypointTask &task = _waypoints[_current_wp_index];
      const Eigen::Vector3f target_position_m = _start_position_m + task.target_offset_ned_m;

      if (!_segment_initialized) {
        initCurrentSegment(target_position_m);
        _segment_initialized = true;
      }

      const rclcpp::Time now = node().get_clock()->now();
      const Eigen::Vector3f current_pos_m = _vehicle_local_position->positionNed();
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

      // 2. 抵達判定：使用 [_prev_pos_ned_m, current_pos_m] 線段到目標的最近距離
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

      if (min_dist_to_target < kPositionErrorThreshold) {
        _reports.push_back(recordAndPrintReport(_current_wp_index, target_position_m));
        _current_wp_index++;
        _segment_initialized = false;

        if (_current_wp_index >= _waypoints.size()) {
          stopMotion(target_position_m);
          completed(px4_ros2::Result::Success);
          return;
        }
      }
    } break;
  }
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

  // 1. 時間參數化參考點 + 前饋速度 + 位置回饋（消除 1/remaining_time 暴衝與彎道側偏）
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

  // 機頭朝向控制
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

  // 機頭朝向控制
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
    if (_goto_setpoint) {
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

  // 重置本航段的電池平均統計與起始消耗量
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

  // 記錄該航段的理論標稱平均速度（供遙測報告與 CSV 記錄用）
  _max_horizontal_velocity_m_s = std::clamp(horiz_distance_m / duration_s, 0.0f, max_horiz_limit);
  _max_vertical_velocity_m_s = std::clamp(vert_distance_m / duration_s, 0.0f, max_vert_limit);
}

bool MyGotoMode::positionReached(const Eigen::Vector3f &target_position_m) const {
  const float position_error = (target_position_m - _vehicle_local_position->positionNed()).norm();
  return position_error < kPositionErrorThreshold;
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

  if (telemetry_csv_.is_open()) {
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