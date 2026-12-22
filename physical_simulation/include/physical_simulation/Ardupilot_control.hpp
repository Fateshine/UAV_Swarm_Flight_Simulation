#pragma once

#include <Eigen/Core>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "ardupilot_msgs/srv/arm_motors.hpp"
#include "ardupilot_msgs/srv/mode_switch.hpp"
#include "ardupilot_msgs/srv/takeoff.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_srvs/srv/trigger.hpp"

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
                     // 確認飛控通過起飛前檢查
  READY_IDLE,        // 飛控已就緒且 Home 原點已鎖定，停在地面（或任務中止後）靜候上層派發新任務
  SET_MODE_GUIDED,   // 每 0.5s 呼叫 mode_switch（mode = 4），把飛控切到 GUIDED 外部導引模式
  ARMING,            // 每 0.5s 呼叫 arm_motors（arm = true），請求解鎖馬達。
  TAKEOFF_CMD,       // 每 0.5s 呼叫 /experimental/takeoff，送出目標起飛高度 takeoff_alt_m_
  WAIT_TAKEOFF,      // 監控是否爬升到起飛位置附近
  FLYING_WAYPOINTS,  // 主任務階段，執行自訂義飛行計畫
  COMPLETED,         // 所有航點順利抵達並已發布零速度懸停
  FAILED             // 啟動條件不符（空航點或無 Home）或起飛前置任一狀態超過 30s
};

class ArdupilotController {
 public:
  using ReadyCallback = std::function<void()>;
  using CompletedCallback = std::function<void(bool success, const std::vector<ArdupilotTelemetryReport> &reports)>;

  explicit ArdupilotController(rclcpp::Node &node, uint16_t uav_id, const std::string &ap_prefix = "/ap",
                               rclcpp::CallbackGroup::SharedPtr cb_group = nullptr,
                               const std::string &battery_topic = "");
  ~ArdupilotController();

  // 非阻塞啟動連線與 Pre-arm 監控；通過後鎖定 Home 並觸發 on_ready_cb
  void startConnectionMonitor(ReadyCallback on_ready_cb);

  // 設定任務完成或失敗的回呼（回傳逐點遙測報告）
  void setOnCompletedCallback(CompletedCallback on_completed_cb);

  // 非阻塞啟動軌跡點任務（need_takeoff=false 時若已在空中可直接接管速度控制）
  void startMission(const std::vector<ArdupilotWaypoint> &waypoints, float takeoff_alt_m = 5.0f,
                    bool need_takeoff = true);

  // 中止目前任務、發布零速度煞停並停止 Timer（供 Action Cancel 使用）
  void stopMission();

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
  // 獲取當前電池資訊 與 px4 邏輯相同
  void batteryCb(const sensor_msgs::msg::BatteryState::SharedPtr msg);
  // 核心 50 Hz 狀態機與閉迴路控制
  void onTimer();
  // 檢查是否能解鎖
  void sendPrearmCheck();
  // 切換Ardupilot狀態
  void sendModeSwitch(uint8_t mode);
  // 要求馬達解鎖
  void sendArmMotors(bool arm);
  // 下達起飛指令
  void sendTakeoff(float alt_m);
  // 切換自訂狀態
  void transitionToLocked(ArdupilotState next_state);
  // 檢查 4 個 ArduPilot DDS Service Client 是否全都已在 DDS 網路上發現對應
  // Server
  bool allServicesReadyLocked() const;
  Eigen::Vector3f getRelativePositionEnuLocked() const;
  // 航段初始化
  void initCurrentSegmentLocked(const rclcpp::Time &now);
  // 發布線速度與角速度控制給Ardupilot
  void publishVelocityMapLocked(const Eigen::Vector3f &vel_enu, float yaw_rate_rad_s, const rclcpp::Time &now);
  // 讓飛控在 GUIDED 模式下煞停懸停
  void publishZeroVelocityLocked(const rclcpp::Time &now);
  // 遙測結算與 CSV 紀錄
  ArdupilotTelemetryReport recordReportLocked(size_t wp_index, const Eigen::Vector3f &target_enu,
                                              const rclcpp::Time &now);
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

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr prearm_client_;
  rclcpp::Client<ardupilot_msgs::srv::ModeSwitch>::SharedPtr mode_client_;
  rclcpp::Client<ardupilot_msgs::srv::ArmMotors>::SharedPtr arm_client_;
  rclcpp::Client<ardupilot_msgs::srv::Takeoff>::SharedPtr takeoff_client_;

  mutable std::mutex mtx_;
  ArdupilotState state_{ArdupilotState::DISCONNECTED};
  bool is_ready_{false};
  bool pending_request_{false};
  bool need_takeoff_{true};
  bool segment_initialized_{false};
  float takeoff_alt_m_{5.0f};
  size_t current_wp_idx_{0};

  std::vector<ArdupilotWaypoint> waypoints_;
  std::vector<ArdupilotTelemetryReport> telemetry_reports_;
  ReadyCallback on_ready_cb_;
  CompletedCallback on_completed_cb_;

  rclcpp::Time state_enter_time_;
  rclcpp::Time last_request_time_;
  rclcpp::Time segment_start_time_;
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

  // 電池統計（獨立鎖，鎖定順序嚴格為 mtx_ -> battery_mtx_）
  mutable std::mutex battery_mtx_;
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