#pragma once

#include <atomic>
#include <numeric>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_ros2/components/wait_for_fmu.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <string>
#include <thread>

#include "custom_interfaces/action/flight.hpp"
#include "physical_simulation/Ardupilot_control.hpp"
#include "physical_simulation/PX4_executor.hpp"

/**
- @class UAVNode
- @brief 用於控制飛控，讓無人機飛行，並接收來自maincontrol的指令
 */
class UAVNode final : public rclcpp::Node {
 public:
  using FlightAction = custom_interfaces::action::Flight;
  using FlightGoalHandle = rclcpp_action::ServerGoalHandle<FlightAction>;

  /**
- @brief 初始化
   *
- @param options Node設定細節(Component,Zero copy)
   */
  explicit UAVNode(const rclcpp::NodeOptions &options);
  virtual ~UAVNode() override = default;

 private:
  // 無人機ID
  uint16_t UAV_ID_;
  // 單次飛行計畫會有的路徑點數量
  uint16_t Waypoint_num_;
  // 無人機的飛行計畫 (格式詳情參閱
  // https://docs.ros.org/en/jazzy/p/nav_msgs/msg/Trajectory.html)
  nav_msgs::msg::Trajectory::ConstSharedPtr Trajectorys_UAV_flight_plan_;
  // 當前的無人機狀態 (格式詳情參閱
  // https://docs.ros.org/en/jazzy/p/nav_msgs/msg/TrajectoryPoint.html)
  FlightAction::Feedback::SharedPtr UAV_feedback_;
  // 無人機的飛行結果及狀態 (格式詳情參閱
  // ros2_ws/src/custom_interfaces/action/Flight.action)
  FlightAction::Result::SharedPtr UAV_result_status_;

  // 無人機的 Action server
  rclcpp_action::Server<FlightAction>::SharedPtr Action_servers_;
  // 無人機的 Action client 號碼牌
  std::shared_ptr<FlightGoalHandle> Current_goal_handle_;
  // 給 maincontrol 傳遞 ready 的 publisher
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr ready_pub_;

  // 回調函數群組
  rclcpp::CallbackGroup::SharedPtr callback_group_MutuallyExclusive_;
  // 用來在背景定時發送 Feedback
  rclcpp::TimerBase::SharedPtr _feedback_timer;

  // ===== PX4 成員 =====
  // 發送PX4指令topic
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr _vehicle_command_pub;
  // 接收 PX4 是否就緒的 topic
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  // 用來在背景定時檢查是否到達起飛時間
  rclcpp::TimerBase::SharedPtr _start_timer;
  // Px4 id
  uint8_t mode_id;
  // 模擬開始時間
  rclcpp::Time start_time_;
  // 判斷是否已經註冊成功
  std::atomic<bool> mode_registered_{false};
  // 平行註冊
  std::thread init_thread_;
  // 內部自訂義 PX4 class
  std::unique_ptr<MyGotoMode> _goto_mode;
  // 內部自訂義 PX4 class
  std::unique_ptr<MyGotoExecutor> _goto_executor;
  // 確認有無傳遞ready訊息
  std::atomic<bool> ready_sent_{false};
  std::atomic<bool> last_preflight_pass_{false};

  // 是否使用 ArduPilot（由 config 檔 flight_controller 決定，預設 false=PX4）
  bool is_ardupilot_{false};
  // 新增：航點切換與速度策略參數
  std::string waypoint_mode_{"continuous"};  // "stop_and_go" or "continuous"
  std::string flight_priority_{"speed"};     // "speed" or "time"
  float fixed_speed_m_s_{6.0f};              // m/s (ROS 2 參數為 double，讀取後轉 float)
  bool is_stop_and_go_{false};               // true: stop_and_go, false: continuous
  bool allow_variable_speed_{false};         // true: time 優先（動態變速）, false: speed 優先（定速）

  bool waypoint_radius_auto_{true};         // true: 依速度自動決定抵達半徑, false: 使用 waypoint_radius_m_
  float waypoint_radius_m_{1.5f};           // 手動指定的航點抵達判定半徑 (m)
  std::string failsafe_action_{"rtl"};      // "rtl" or "land"
  bool is_failsafe_rtl_{true};              // true: RTL 返航, false: 原地降落
  std::string post_mission_action_{"rtl"};  // "rtl", "land", or "hover"
  bool enable_action_feedback_{true};       // 是否發布 ROS 2 Action 即時狀態回饋
  bool enable_telemetry_csv_{true};         // 是否輸出詳細遙測 CSV 報告

  // ===== ArduPilot 成員 =====
  // ArduPilot 多機命名空間前綴（多機為 "/ap_"，對應 /ap_1 ~ /ap_10）
  std::string ap_ns_prefix_{"/ap_"};
  // 內部自訂義 ArduPilot class
  std::unique_ptr<ArdupilotController> ardupilot_controller_;

  /**
   * @brief 接收所有參數
   *
   */
  void ParmInit();

  /**
   * @brief 預先配置記憶體，避免動態擴容造成記憶體碎片化
   *
   */
  void MemoryInit();

  /**
   * @brief 初始化所有Ros2訊息
   *
   */
  void Ros2MsgInit();

  /**
   * @brief 註冊 PX4 並建立連線
   *
   */
  void initPX4Connection();

  /**
   * @brief 啟動 ArduPilot 連線與起飛前檢查監控
   *
   */
  void initArdupilotConnection();

  /**
   * @brief 處理目標訊息
   *
   * @param uuid 辨識目標
   * @param goal 目標
   * @return rclcpp_action::GoalResponse
   */
  rclcpp_action::GoalResponse HandleGoal(const rclcpp_action::GoalUUID &uuid, FlightAction::Goal::ConstSharedPtr goal);

  /**
   * @brief 處理目標取消
   *
   * @param goal_handle 用於追蹤、控制和更新一個特定 Action Goal 的生命週期狀態
   * @return rclcpp_action::CancelResponse
   */
  rclcpp_action::CancelResponse HandleCancel(const std::shared_ptr<FlightGoalHandle> goal_handle);

  /**
   * @brief 確認目標後執行
   *
   * @param goal_handle 用於追蹤、控制和更新一個特定 Action Goal 的生命週期狀態
   */
  void HandleAccepted(const std::shared_ptr<FlightGoalHandle> goal_handle);

  /**
   * @brief 實際目標執行函式
   *
   * @param goal_handle 用於追蹤、控制和更新一個特定 Action Goal 的生命週期狀態
   */
  void ExecutePX4Flight(const std::shared_ptr<FlightGoalHandle> goal_handle);

  /**
   * @brief ArduPilot 實際目標執行函式
   *
   * @param goal_handle 用於追蹤、控制和更新一個特定 Action Goal 的生命週期狀態
   */
  void ExecuteArdupilotFlight(const std::shared_ptr<FlightGoalHandle> goal_handle);

  /**
   * @brief 下達 PX4 飛行指令
   *
   */
  void PX4StartFlight();
};