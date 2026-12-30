#pragma once

#include <Eigen/Core>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/geometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <string>
#include <vector>

using namespace px4_ros2::literals;  // NOLINT

// 控制介面模式列舉（對齊 ArdupilotControlMode）
enum class PX4ControlMode {
  TRAJECTORY_SETPOINT,  // 使用 px4_ros2::TrajectorySetpointType（支援固定速度或動態變速）
  GOTO_SETPOINT,        // 使用 px4_ros2::MulticopterGotoSetpointType（直接指定下一航點，航速由飛控決定）
};

// 定義單一路徑點輸入結構，供外部 Action Server 傳入
struct WaypointTask {
  Eigen::Vector3f target_offset_ned_m;  // 相對於模式啟動點的 NED 偏移座標 [北, 東, 下] (m)
  float desired_duration_s;             // 期望抵達此路徑點所花費的時間 (s)
  bool face_direction_of_travel{true};  // 是否讓機頭自動朝向飛行方向
};

// 單一路徑點抵達時的遙測與誤差結算報告 (供外部 Node 讀取，方便數據蒐集)
struct WaypointTelemetryReport {
  size_t waypoint_index{0};
  Eigen::Vector3f target_position_ned_m{0.f, 0.f, 0.f};    // 指定目標
  Eigen::Vector3f actual_position_ned_m{0.f, 0.f, 0.f};    // 實際抵達位置
  Eigen::Vector3f position_error_ned_m{0.f, 0.f, 0.f};     // 三軸位置誤差
  float position_error_norm_m{0.f};                        // 總歐氏距離誤差
  Eigen::Vector3f actual_velocity_ned_m_s{0.f, 0.f, 0.f};  // 抵達瞬間速度向量
  float actual_speed_norm_m_s{0.f};                        // 抵達瞬間合速度
  float actual_yaw_deg{0.f};                               // 抵達瞬間機頭朝向 (度)
  float configured_max_horiz_speed_m_s{0.f};               // 換算出的水平限速
  double desired_duration_s{0.0};                          // 期望耗時
  double actual_duration_s{0.0};                           // 實際耗時
  double time_error_s{0.0};                                // 時間誤差 (正值代表延遲)
  float battery_remaining_pct = -1.0f;                     // 剩餘電量 (%)，未收到或未知為 -1
  float battery_voltage_v = 0.0f;                          // 本航段平均電壓 (V)
  float battery_current_a = -1.0f;                         // 本航段平均電流 (A)
  float battery_discharged_mah = 0.0f;                     // 累計已耗電量 (mAh)
  float segment_discharged_mah = 0.0f;                     // 本航段消耗電量 (mAh)
};

/**
 * @class MyGotoMode
 * @brief 自訂飛行模式，讓無人機朝向指定連續軌跡點或 Go-To 航點飛行
 * 注意：本類別並非獨立的 rclcpp::Node，而是掛載於外部 Component 之下的邏輯實體
 */
class MyGotoMode : public px4_ros2::ModeBase {
 public:
  explicit MyGotoMode(rclcpp::Node &node, PX4ControlMode control_mode = PX4ControlMode::TRAJECTORY_SETPOINT,
                      float fixed_speed_m_s = 5.0f, bool allow_variable_speed = true, bool waypoint_radius_auto = true,
                      float waypoint_radius_m = 1.5f, bool enable_telemetry_csv = true);
  ~MyGotoMode() override;

  void onActivate() override;
  void onDeactivate() override;
  void updateSetpoint(float dt_s) override;

  // ================= 供 MyGotoExecutor (及外部 Component) 呼叫的 API =================
  void setWaypoints(const std::vector<WaypointTask> &waypoints);
  const std::vector<WaypointTelemetryReport> &getTelemetryReports() const;
  Eigen::Vector3f getCurrentPositionNed() const;
  Eigen::Vector3f getCurrentVelocityNed() const;

  // 供外部異常（如碰撞偵測）主動觸發保護，於下一 updateSetpoint() 週期安全煞停並退出模式
  void triggerFailsafe(const std::string &reason = "外部觸發緊急保護");
  bool isFailsafeTriggered() const;
  std::string getFailsafeReason() const;

 private:
  std::ofstream telemetry_csv_;
  uint16_t UAV_ID{1};

  // 狀態機：模式啟動後先穩定懸停，再開始執行路徑點
  enum class State { SettlingAtStart = 0, ExecutingWaypoints } _state{State::SettlingAtStart};

  void initCurrentSegment(const Eigen::Vector3f &target_position_m);
  bool positionReached(const Eigen::Vector3f &target_position_m) const;
  float computeWaypointRadius(bool is_final_waypoint) const;
  bool isLowBattery(float &remaining_pct_out) const;
  bool checkFailsafeConditions(const Eigen::Vector3f &current_pos_m, const rclcpp::Time &now);

  float computeFixedSpeedDuration(const Eigen::Vector3f &seg_vec) const;
  void stepTrajectoryVariable(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                              const Eigen::Vector3f &current_pos_m, bool is_final_waypoint, const rclcpp::Time &now);
  void stepTrajectoryFixed(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                           const Eigen::Vector3f &current_pos_m, bool is_final_waypoint);
  void stepGotoSetpoint(const WaypointTask &task, const Eigen::Vector3f &target_position_m,
                        const Eigen::Vector3f &current_pos_m);
  void stopMotion(const Eigen::Vector3f &hold_pos_m);

  WaypointTelemetryReport recordAndPrintReport(size_t wp_index, const Eigen::Vector3f &target_position_m);
  void file_open();

  // ================= PX4 官方介面 =================
  std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto_setpoint;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr _battery_sub;

  // 記錄模式剛啟動時的起始位置
  Eigen::Vector3f _start_position_m{0.f, 0.f, 0.f};
  bool _start_position_set{false};
  bool _completed_sent{false};

  // 無人機電池資訊（嚴格避免與 _failsafe_mutex 巢狀上鎖）
  mutable std::mutex _battery_mutex;
  bool _has_battery_state{false};
  float _battery_remaining_pct{-1.0f};
  float _battery_voltage_v{0.0f};
  float _battery_current_a{-1.0f};
  float _battery_discharged_mah{-1.0f};
  double _seg_voltage_sum_v{0.0};
  double _seg_current_sum_a{0.0};
  size_t _seg_battery_samples{0};
  float _seg_start_discharged_mah{0.0f};

  // 異常／低電量保護狀態
  std::atomic<bool> _failsafe_triggered{false};
  mutable std::mutex _failsafe_mutex;
  std::string _failsafe_reason;

  // 航段執行狀態紀錄
  std::vector<WaypointTask> _waypoints;
  std::vector<WaypointTelemetryReport> _reports;
  size_t _current_wp_index{0};
  bool _segment_initialized{false};

  Eigen::Vector3f _segment_start_pos_m{0.f, 0.f, 0.f};
  rclcpp::Time _segment_start_time{};
  rclcpp::Time _last_valid_pos_time{};

  // 透過距離/時間換算出來的標稱平均速度 (供遙測與 Auto 半徑參考)
  float _max_horizontal_velocity_m_s{3.0f};
  float _max_vertical_velocity_m_s{1.5f};

  // 連續線段抵達判定用（紀錄上一控制週期 NED 位置）
  Eigen::Vector3f _prev_pos_ned_m{Eigen::Vector3f::Zero()};
  bool _has_prev_pos_ned{false};

  // 控制模式與任務設定參數（_fixed_speed_m_s / _allow_variable_speed 僅於 TRAJECTORY_SETPOINT 生效）
  PX4ControlMode _control_mode{PX4ControlMode::TRAJECTORY_SETPOINT};
  float _fixed_speed_m_s{5.0f};
  bool _allow_variable_speed{true};
  bool _waypoint_radius_auto{true};
  float _waypoint_radius_m{1.5f};
  bool _enable_telemetry_csv{true};

  static constexpr float kHeadingErrorThreshold = 7.0_deg;
  static constexpr float kRampCompensation = 1.20f;
};