#pragma once

#include <Eigen/Core>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "ardupilot_msgs/msg/global_position.hpp"
#include "ardupilot_msgs/srv/arm_motors.hpp"
#include "ardupilot_msgs/srv/mode_switch.hpp"
#include "ardupilot_msgs/srv/takeoff.hpp"
#include "geographic_msgs/msg/geo_pose_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_srvs/srv/trigger.hpp"

// 控制介面模式列舉
enum class ArdupilotControlMode {
  CMD_VEL,       // 使用 <ap_prefix>/cmd_vel（支援固定速度或動態變速）
  CMD_GPS_POSE,  // 使用 <ap_prefix>/cmd_gps_pose（原生 Go-To，每航點單次發布，航速由飛控參數決定）
};

// 任務完成後動作列舉
enum class ArdupilotPostMissionAction {
  RTL,    // 飛完航點後自動返航並降落
  LAND,   // 飛完航點後原地降落
  HOVER,  // 飛完航點後原地懸停待命，不降落
};

struct ArdupilotWaypoint {
  Eigen::Vector3f target_enu_m{0.0f, 0.0f, 0.0f};  // 相對起飛點 Home 的 ENU (East, North, Up)
  float desired_duration_s{1.0f};
  bool face_direction_of_travel{true};
};

struct ArdupilotTelemetryReport {
  size_t waypoint_index{0};
  Eigen::Vector3f target_position_enu_m{0.0f, 0.0f, 0.0f};
  Eigen::Vector3f actual_position_enu_m{0.0f, 0.0f, 0.0f};
  Eigen::Vector3f position_error_enu_m{0.0f, 0.0f, 0.0f};
  float position_error_norm_m{0.0f};
  Eigen::Vector3f actual_velocity_enu_m_s{0.0f, 0.0f, 0.0f};
  float actual_speed_norm_m_s{0.0f};
  float configured_max_horiz_speed_m_s{0.0f};
  float desired_duration_s{0.0f};
  double actual_duration_s{0.0};
  double time_error_s{0.0};
  float battery_remaining_pct{100.0f};
  float battery_voltage_v{0.0f};
  float battery_current_a{0.0f};
  float segment_discharged_mah{0.0f};
  float battery_discharged_mah{0.0f};
};

enum class ArdupilotState : uint8_t {
  DISCONNECTED,      // 尚未建立可用連線
  WAIT_READY,        // 等待 /pose/filtered 姿態進來且 4 個 DDS Service 全就緒，並每 0.5s 呼叫 prearm_check
  READY_IDLE,        // 飛控已就緒且 Home 原點已鎖定，靜候上層派發新任務
  SET_MODE_GUIDED,   // 每 0.5s 呼叫 mode_switch（mode = 4），把飛控切到 GUIDED 外部導引模式
  ARMING,            // 每 0.5s 呼叫 arm_motors（arm = true），請求解鎖馬達
  TAKEOFF_CMD,       // 每 0.5s 呼叫 /experimental/takeoff，送出目標起飛高度 takeoff_alt_m_
  WAIT_TAKEOFF,      // 監控是否爬升到起飛位置附近
  FLYING_WAYPOINTS,  // 主任務階段，執行自訂義飛行計畫
  SET_MODE_RTL,      // 每 0.5s 呼叫 mode_switch（mode = 6），請求飛控執行自動返航 (RTL)
  SET_MODE_LAND,     // 每 0.5s 呼叫 mode_switch（mode = 9），請求飛控執行原地降落 (LAND)
  WAIT_LANDED,       // 監控 RTL / LAND 直到著陸停穩，再依是否異常轉為 COMPLETED 或 FAILED
  COMPLETED,         // 所有航點與收尾動作順利完成
  FAILED             // 啟動失敗、逾時或觸發低電量／異常保護
};

class ArdupilotController {
 public:
  using ReadyCallback = std::function<void()>;
  using CompletedCallback = std::function<void(bool success, const std::vector<ArdupilotTelemetryReport> &reports)>;

  // fixed_speed_m_s 與 allow_variable_speed 僅於 CMD_VEL 模式生效；
  // CMD_GPS_POSE 為原生 Go-To，每航點僅發布一次目標 GPS，航速由飛控參數控制
  explicit ArdupilotController(rclcpp::Node &node, uint16_t uav_id, const std::string &ap_prefix = "/ap",
                               rclcpp::CallbackGroup::SharedPtr cb_group = nullptr,
                               const std::string &battery_topic = "",
                               ArdupilotControlMode control_mode = ArdupilotControlMode::CMD_VEL,
                               float fixed_speed_m_s = 5.0f, bool allow_variable_speed = true,
                               bool waypoint_radius_auto = true, float waypoint_radius_m = 1.5f,
                               bool enable_telemetry_csv = true, bool is_failsafe_rtl = true,
                               ArdupilotPostMissionAction post_mission_action = ArdupilotPostMissionAction::RTL);
  ~ArdupilotController();

  // 非阻塞啟動連線與 Pre-arm 監控；通過後鎖定 Home 並觸發 on_ready_cb
  void startConnectionMonitor(ReadyCallback on_ready_cb);

  // 設定任務完成或失敗的回呼（回傳逐點遙測報告）
  void setOnCompletedCallback(CompletedCallback on_completed_cb);

  // 非阻塞啟動軌跡點任務（need_takeoff=false 時若已在空中可直接接管控制）
  void startMission(const std::vector<ArdupilotWaypoint> &waypoints, float takeoff_alt_m = 5.0f,
                    bool need_takeoff = true);

  // 中止目前任務、煞停懸停並停止 Timer（供 Action Cancel 使用）
  void stopMission();

  // 供外部異常（如碰撞偵測、上層緊急中止）主動觸發已設定的 Failsafe 策略（RTL 或 LAND）
  void triggerFailsafe(const std::string &reason = "外部觸發緊急保護");

  // 供 UAVNode 的 1Hz Feedback Timer 讀取即時位置（相對 Home ENU）
  Eigen::Vector3f getCurrentPositionEnu() const;
  // 供 UAVNode 的 1Hz Feedback Timer 讀取即時速度 (ENU)
  Eigen::Vector3f getCurrentVelocityEnu() const;
  const std::vector<ArdupilotTelemetryReport> &getTelemetryReports() const;
  // 讀取當前狀態機
  ArdupilotState state() const;
  // 讀取 sitl 是否已就緒
  bool isReady() const;
  // 確認已鎖定 Home 以及高度
  bool isAirborne() const;

 private:
  // 獲取當前位置
  void poseCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  // 獲取當前速度
  void twistCb(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  // 獲取當前電池資訊（與 PX4 邏輯相同）
  void batteryCb(const sensor_msgs::msg::BatteryState::SharedPtr msg);
  // 核心 50 Hz 狀態機與控制迴路
  void onTimer();
  // 檢查是否能解鎖
  void sendPrearmCheck();
  // 切換 ArduPilot 模式（支援 GUIDED / RTL / LAND）
  void sendModeSwitch(uint8_t mode, ArdupilotState expected_state, ArdupilotState next_state);
  // 要求馬達解鎖
  void sendArmMotors(bool arm);
  // 下達起飛指令
  void sendTakeoff(float alt_m);
  // 切換自訂狀態
  void transitionToLocked(ArdupilotState next_state);
  // 檢查 4 個 ArduPilot DDS Service Client 是否全都已在 DDS 網路上發現對應 Server
  bool allServicesReadyLocked() const;
  bool isAirborneLocked() const;
  Eigen::Vector3f getRelativePositionEnuLocked() const;
  // 依 waypoint_radius_auto_ 與當前飛行速度計算本 tick 的航點抵達判定半徑
  float computeWaypointRadiusLocked(bool is_final_waypoint) const;
  // 檢查是否觸發低電量保護（需在持有 mtx_ 下呼叫）
  bool isLowBatteryLocked(float &remaining_pct_out) const;
  // 進入異常／低電量保護流程（依 is_failsafe_rtl_ 切至 RTL 或 LAND）
  void enterFailsafeLocked(const std::string &reason, const rclcpp::Time &now);
  // 航段初始化
  void initCurrentSegmentLocked(const rclcpp::Time &now);
  // 發布線速度與角速度控制給 ArduPilot
  void publishVelocityMapLocked(const Eigen::Vector3f &vel_enu, float yaw_rate_rad_s, const rclcpp::Time &now);
  // 讓飛控在 GUIDED 模式下煞停懸停
  void publishZeroVelocityLocked(const rclcpp::Time &now);
  // 遙測結算與 CSV 紀錄
  ArdupilotTelemetryReport recordReportLocked(size_t wp_index, const Eigen::Vector3f &target_enu,
                                              const rclcpp::Time &now);
  // 獲取當前 GPS 位置 (CMD_GPS_POSE)
  void geoposeCb(const geographic_msgs::msg::GeoPoseStamped::SharedPtr msg);
  float computeFixedSpeedDurationLocked(const Eigen::Vector3f &seg_vec) const;
  void stepCmdVelVariableLocked(const ArdupilotWaypoint &wp, const Eigen::Vector3f &current_rel_enu,
                                bool is_final_waypoint, const rclcpp::Time &now);
  void stepCmdVelFixedLocked(const ArdupilotWaypoint &wp, const Eigen::Vector3f &current_rel_enu,
                             bool is_final_waypoint, const rclcpp::Time &now);
  void publishGpsPoseEnuLocked(const Eigen::Vector3f &rel_enu, const rclcpp::Time &now);
  void stopMotionLocked(const rclcpp::Time &now);

  void fileOpen();

  rclcpp::Node &node_;
  uint16_t uav_id_;
  std::string ap_prefix_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;

  // GPS 控制介面所需訂閱與發布者
  rclcpp::Subscription<geographic_msgs::msg::GeoPoseStamped>::SharedPtr geopose_sub_;
  rclcpp::Publisher<ardupilot_msgs::msg::GlobalPosition>::SharedPtr cmd_gps_pose_pub_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr prearm_client_;
  rclcpp::Client<ardupilot_msgs::srv::ModeSwitch>::SharedPtr mode_client_;
  rclcpp::Client<ardupilot_msgs::srv::ArmMotors>::SharedPtr arm_client_;
  rclcpp::Client<ardupilot_msgs::srv::Takeoff>::SharedPtr takeoff_client_;

  // 控制模式與任務設定參數（fixed_speed_m_s_ / allow_variable_speed_ 僅用於 CMD_VEL）
  ArdupilotControlMode control_mode_{ArdupilotControlMode::CMD_VEL};
  float fixed_speed_m_s_{5.0f};
  bool allow_variable_speed_{true};
  bool waypoint_radius_auto_{true};
  float waypoint_radius_m_{1.5f};
  bool enable_telemetry_csv_{true};
  bool is_failsafe_rtl_{true};
  ArdupilotPostMissionAction post_mission_action_{ArdupilotPostMissionAction::RTL};

  mutable std::mutex mtx_;
  ArdupilotState state_{ArdupilotState::DISCONNECTED};
  bool is_ready_{false};
  bool pending_request_{false};
  bool need_takeoff_{true};
  bool segment_initialized_{false};
  bool mission_failed_{false};
  bool failsafe_triggered_{false};
  bool has_landed_detect_start_{false};
  float takeoff_alt_m_{5.0f};
  size_t current_wp_idx_{0};

  std::vector<ArdupilotWaypoint> waypoints_;
  std::vector<ArdupilotTelemetryReport> telemetry_reports_;
  ReadyCallback on_ready_cb_;
  CompletedCallback on_completed_cb_;

  rclcpp::Time state_enter_time_;
  rclcpp::Time last_request_time_;
  rclcpp::Time segment_start_time_;
  rclcpp::Time last_pose_time_;
  rclcpp::Time landed_detect_start_time_;
  Eigen::Vector3f segment_start_pos_enu_{0.0f, 0.0f, 0.0f};
  float max_horiz_vel_nominal_m_s_{0.0f};
  float max_vert_vel_nominal_m_s_{0.0f};

  bool has_prev_rel_enu_{false};
  Eigen::Vector3f prev_rel_enu_{Eigen::Vector3f::Zero()};

  // 本地 ENU 狀態（由 /ap/pose/filtered 與 /ap/twist/filtered 更新）
  bool has_pose_{false};
  bool has_home_{false};
  Eigen::Vector3f home_pos_enu_{0.0f, 0.0f, 0.0f};
  Eigen::Vector3f cur_pos_enu_{0.0f, 0.0f, 0.0f};
  Eigen::Vector3f cur_vel_enu_{0.0f, 0.0f, 0.0f};
  float cur_yaw_enu_rad_{0.0f};

  // GPS 狀態與 Home 基準點（供 ENU <-> 經緯度轉換）
  bool has_geopose_{false};
  double cur_lat_deg_{0.0};
  double cur_lon_deg_{0.0};
  double cur_alt_amsl_m_{0.0};
  double home_lat_deg_{0.0};
  double home_lon_deg_{0.0};
  double home_alt_amsl_m_{0.0};

  // 電池統計（獨立鎖，鎖定順序嚴格為 mtx_ -> battery_mtx_）
  mutable std::mutex battery_mtx_;
  bool has_battery_state_{false};
  float battery_voltage_v_{0.0f};
  float battery_current_a_{0.0f};
  float battery_remaining_pct_{100.0f};
  float battery_discharged_mah_{0.0f};
  double seg_voltage_sum_v_{0.0};
  double seg_current_sum_a_{0.0};
  size_t seg_battery_samples_{0};
  float seg_start_discharged_mah_{0.0f};

  std::ofstream telemetry_csv_;
};