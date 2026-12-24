#include "physical_simulation/PX4_goto_mode.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

static const std::string kModeName = "Trajectory Mode";

namespace {
// 物理速度上限（以 ArduPilot 為準；請確認 PX4 MPC_XY_VEL_MAX / MPC_Z_VEL_MAX_UP, DN 不低於此值）
constexpr float kPhysicalMaxHorizSpeed = 8.0f;   // 水平速度上限 (m/s)
constexpr float kPhysicalMaxVertUpSpeed = 2.5f;  // 垂直爬升速度上限 (m/s)
constexpr float kPhysicalMaxVertDnSpeed = 1.5f;  // 垂直下降速度上限 (m/s)

// 前饋 + 位置回饋追蹤增益（對齊 ArduPilot）
constexpr float kTrackKpXY = 2.0f;  // s^-1
constexpr float kTrackKpZ = 2.5f;   // s^-1

// 最後航點煞車包絡線參數（對齊 ArduPilot）
constexpr float kFinalBrakeAccelXY = 4.0f;  // m/s^2
constexpr float kFinalBrakeAccelZ = 2.5f;   // m/s^2
constexpr float kFinalApproachKp = 1.8f;    // s^-1

// Yaw 轉向死區半徑（對齊 ArduPilot，避免接近目標時機頭抖動）
constexpr float kYawDeadbandM = 1.5f;
}  // namespace

MyGotoMode::MyGotoMode(rclcpp::Node &node) : ModeBase(node, kModeName) {
  _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
  _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
  // _vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);

  UAV_ID = static_cast<uint16_t>(node.get_parameter("UAV_id").as_int());

  // 訂閱經 ros_gz_bridge 橋接過來的 Gazebo 電池狀態
  // 開頭必須加 "/" 作為絕對路徑，才不會被加上 /px4_<id>/ 前綴
  const std::string battery_topic = "/model/H380_" + std::to_string(UAV_ID) + "/battery/linear_battery/state";

  _battery_sub = node.create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
        std::scoped_lock<std::mutex> lock(_battery_mutex);

        // 確定為有效數值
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
        // 電壓與電流都有效時累加數值
        if (valid_v && valid_a) {
          _seg_voltage_sum_v += static_cast<double>(_battery_voltage_v);
          _seg_current_sum_a += static_cast<double>(_battery_current_a);
          _seg_battery_samples++;  // 取樣數增加
        }
        // 優先使用 charge / capacity 計算剩餘百分比（夾在 0~100%），並由
        // (capacity - charge) * 1000 算出累計消耗 mAh。
        if (std::isfinite(msg->capacity) && msg->capacity > 0.0f && std::isfinite(msg->charge) && msg->charge >= 0.0f) {
          _battery_remaining_pct = std::clamp((msg->charge / msg->capacity) * 100.0f, 0.0f, 100.0f);
          _battery_discharged_mah = std::max(0.0f, (msg->capacity - msg->charge) * 1000.0f);
        }
        // 若 capacity/charge 無效，退而讀取 msg->percentage（相容 0~1 與 0~100
        // 兩種慣例）。
        else if (std::isfinite(msg->percentage) && msg->percentage >= 0.0f) {
          _battery_remaining_pct = (msg->percentage <= 1.0f) ? (msg->percentage * 100.0f) : msg->percentage;
        }
      });

  // 寫入Telemetry 資料用
  file_open();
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
      _trajectory_setpoint->updatePosition(_start_position_m);
      if (positionReached(_start_position_m)) {
        _state = State::ExecutingWaypoints;
        _segment_initialized = false;
      }
    } break;

    case State::ExecutingWaypoints: {
      if (_current_wp_index >= _waypoints.size()) {
        _trajectory_setpoint->update(Eigen::Vector3f::Zero());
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
      const Eigen::Vector3f pos_err_ned = target_position_m - current_pos_m;
      const Eigen::Vector2f horiz_vec = pos_err_ned.head<2>();
      const float horiz_dist_m = horiz_vec.norm();
      const float cur_dist_3d = pos_err_ned.norm();

      const Eigen::Vector3f seg_vec = target_position_m - _segment_start_pos_m;
      const float seg_len = seg_vec.norm();
      const Eigen::Vector3f seg_dir = (seg_len > 1e-3f) ? Eigen::Vector3f(seg_vec / seg_len) : Eigen::Vector3f::Zero();

      const float desired_duration_s = std::max(task.desired_duration_s, 0.2f);
      const float elapsed_s = static_cast<float>((now - _segment_start_time).seconds());
      const bool is_final_waypoint = (_current_wp_index == _waypoints.size() - 1);

      // 1. 時間參數化參考點 + 前饋速度 + 位置回饋（對齊 ArduPilot，消除
      //    1/remaining_time 暴衝與彎道側偏）
      const float alpha = std::clamp(elapsed_s / desired_duration_s, 0.0f, 1.0f);
      const Eigen::Vector3f ref_pos_ned = _segment_start_pos_m + alpha * seg_vec;
      const Eigen::Vector3f track_err_ned = ref_pos_ned - current_pos_m;

      Eigen::Vector3f vel_ff_ned = Eigen::Vector3f::Zero();
      if (elapsed_s <= desired_duration_s) {
        vel_ff_ned = seg_vec / desired_duration_s;
      } else if (!is_final_waypoint && pos_err_ned.dot(seg_dir) > 0.0f) {
        // 中間航點微幅超時且尚未越過目標時維持 60% 前饋；一旦越過 (dot <= 0)
        // 立即撤除前饋改由純位置回饋平順拉回
        vel_ff_ned = (seg_vec / desired_duration_s) * 0.6f;
      }

      Eigen::Vector3f vel_cmd_ned;
      vel_cmd_ned.x() = vel_ff_ned.x() + kTrackKpXY * track_err_ned.x();
      vel_cmd_ned.y() = vel_ff_ned.y() + kTrackKpXY * track_err_ned.y();
      vel_cmd_ned.z() = vel_ff_ned.z() + kTrackKpZ * track_err_ned.z();

      // 2. 僅最後一點套用開方+線性煞車包絡線，平順減速停在終點
      if (is_final_waypoint) {
        const float brake_v_xy = std::min(kFinalApproachKp * horiz_dist_m,
                                          std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
        const float cmd_xy_norm = vel_cmd_ned.head<2>().norm();
        if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
          vel_cmd_ned.head<2>() *= (brake_v_xy / cmd_xy_norm);
        }

        const float abs_z = std::fabs(pos_err_ned.z());
        const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
        vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -brake_v_z, brake_v_z);
      }

      // 物理速度限幅（以 ArduPilot 8.0 / 2.5 m/s 為準）
      const float horiz_cmd_speed = vel_cmd_ned.head<2>().norm();
      if (horiz_cmd_speed > kPhysicalMaxHorizSpeed) {
        vel_cmd_ned.head<2>() *= (kPhysicalMaxHorizSpeed / horiz_cmd_speed);
      }
      vel_cmd_ned.z() = std::clamp(vel_cmd_ned.z(), -kPhysicalMaxVertUpSpeed, kPhysicalMaxVertDnSpeed);

      // 機頭朝向控制（交由 PX4 內部追蹤目標航向角，死區對齊 ArduPilot 1.5m）
      if (!task.face_direction_of_travel || horiz_dist_m < kYawDeadbandM) {
        _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, std::nullopt);
      } else {
        const float heading_target_rad = std::atan2(horiz_vec.y(), horiz_vec.x());
        _trajectory_setpoint->update(vel_cmd_ned, std::nullopt, heading_target_rad);
      }

      // 3. 抵達判定：使用 [_prev_pos_ned_m, current_pos_m] 線段到目標的最近距離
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
          _trajectory_setpoint->update(Eigen::Vector3f::Zero());
          completed(px4_ros2::Result::Success);
          return;
        }
      }
    } break;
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

  const WaypointTask &task = _waypoints[_current_wp_index];
  const Eigen::Vector3f delta = target_position_m - _segment_start_pos_m;
  const float horiz_distance_m = delta.head<2>().norm();
  const float vert_distance_m = std::fabs(delta.z());
  const float duration_s = std::max(task.desired_duration_s, 0.2f);

  const float max_vert_limit = (delta.z() <= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;
  // 記錄該航段的理論標稱平均速度（供遙測報告與 CSV 記錄用）
  _max_horizontal_velocity_m_s = std::clamp(horiz_distance_m / duration_s, 0.0f, kPhysicalMaxHorizSpeed);
  _max_vertical_velocity_m_s = std::clamp(vert_distance_m / duration_s, 0.0f, max_vert_limit);
}

bool MyGotoMode::positionReached(const Eigen::Vector3f &target_position_m) const {
  const float position_error = (target_position_m - _vehicle_local_position->positionNed()).norm();
  return position_error < kPositionErrorThreshold;
}

// bool MyGotoMode::headingReached(float target_heading_rad) const {
//   const float heading_error_wrapped =
//       px4_ros2::wrapPi(target_heading_rad - _vehicle_attitude->yaw());
//   return std::fabs(heading_error_wrapped) < kHeadingErrorThreshold;
// }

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

  // 結算本航段平均電壓、平均電流與耗電量（若該段未收到新樣本則退回最新快照）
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

  // RCLCPP_INFO(node().get_logger(),
  //             "\n================ [路徑點 #%zu 抵達遙測結算報告] ================\n"
  //             "  指定目標位置 (NED) : [%.3f, %.3f, %.3f] m\n"
  //             "  實際抵達位置 (NED) : [%.3f, %.3f, %.3f] m\n"
  //             "  各軸位置誤差 (XYZ) : [%.3f, %.3f, %.3f] m (總歐氏誤差: %.3f m)\n"
  //             "  抵達瞬間速度 (NED) : [%.3f, %.3f, %.3f] m/s (合速度: %.3f m/s)\n"
  //             "  期望抵達時間       : %.2f s (目標速度: %.2f m/s)\n"
  //             "  實際飛行時間       : %.2f s (時間誤差: %+.2f s)\n"
  //             "  航段電池統計       : 剩餘 %.1f%% | 平均 %.2f V, %.2f A | 本段耗 "
  //             "%.1fmAh(累計 % .1f mAh)\n"
  //             "==============================================================",
  //             report.waypoint_index, report.target_position_ned_m.x(), report.target_position_ned_m.y(),
  //             report.target_position_ned_m.z(), report.actual_position_ned_m.x(), report.actual_position_ned_m.y(),
  //             report.actual_position_ned_m.z(), report.position_error_ned_m.x(), report.position_error_ned_m.y(),
  //             report.position_error_ned_m.z(), report.position_error_norm_m, report.actual_velocity_ned_m_s.x(),
  //             report.actual_velocity_ned_m_s.y(), report.actual_velocity_ned_m_s.z(), report.actual_speed_norm_m_s,
  //             report.desired_duration_s, report.configured_max_horiz_speed_m_s, report.actual_duration_s,
  //             report.time_error_s, report.battery_remaining_pct, report.battery_voltage_v, report.battery_current_a,
  //             report.segment_discharged_mah, report.battery_discharged_mah);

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
    telemetry_csv_.flush();  // 確保 Ctrl+C 中止模擬時不漏掉最後幾筆
  }

  return report;
}

void MyGotoMode::file_open() {
  // 1. 先建立資料夾（傳入 error_code 避免多執行緒同時建目錄拋出例外）
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories("telemetry_logs", ec);

  // 2. 再開啟對應 UAV_ID 的檔案
  const std::string csv_path = "telemetry_logs/uav_" + std::to_string(UAV_ID) + ".csv";
  telemetry_csv_.open(csv_path, std::ios::out | std::ios::trunc);

  // 3. 確認開檔成功後寫入表頭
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