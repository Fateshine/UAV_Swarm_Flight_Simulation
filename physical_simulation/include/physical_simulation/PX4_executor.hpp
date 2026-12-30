#pragma once

#include <atomic>
#include <functional>
#include <px4_ros2/components/mode_executor.hpp>
#include <string>
#include <vector>

#include "physical_simulation/PX4_goto_mode.hpp"

// 任務完成後動作列舉（對齊 ArdupilotPostMissionAction）
enum class PX4PostMissionAction {
  RTL,    // 飛完航點後自動返航並降落上鎖
  LAND,   // 飛完航點後原地降落上鎖
  HOVER,  // 飛完航點後原地懸停待命，不降落
};

/**
 * @class MyGotoExecutor
 * @brief 模式執行器，負責管理高階狀態 (解鎖 -> 起飛 -> 執行自訂 Mode -> RTL/LAND/HOVER -> 上鎖)
 * 注意：本類別並非獨立的 rclcpp::Node，而是掛載於外部 Component 之下的邏輯實體
 */
class MyGotoExecutor : public px4_ros2::ModeExecutorBase {
 public:
  using CompletedCallback = std::function<void(px4_ros2::Result, const std::vector<WaypointTelemetryReport> &)>;

  // enable_takeoff 僅控制是否執行 Arm -> Takeoff；任務結束動作改由 post_mission_action 決定
  explicit MyGotoExecutor(MyGotoMode &owned_mode, bool enable_takeoff = true, bool is_failsafe_rtl = true,
                          PX4PostMissionAction post_mission_action = PX4PostMissionAction::RTL);
  ~MyGotoExecutor() override = default;

  enum class State {
    Reset,              // 初始/重置狀態
    Arming,             // 解鎖
    TakingOff,          // 自動起飛
    MyMode,             // 排程執行 MyGotoMode (飛完所有 Waypoints)
    RTL,                // 自動返航模式
    Land,               // 原地降落模式
    WaitUntilDisarmed,  // 等待著陸並上鎖
  };

  void onActivate() override;
  void onDeactivate(DeactivateReason reason) override;
  void runState(State state, px4_ros2::Result previous_result);

  // ================= 供外部 Composable Node (Action Server) 操作的 API =================
  void setWaypoints(const std::vector<WaypointTask> &waypoints);
  void setOnCompletedCallback(CompletedCallback callback);
  void triggerFailsafe(const std::string &reason = "外部觸發緊急保護");

  Eigen::Vector3f getCurrentPositionNed() const;
  Eigen::Vector3f getCurrentVelocityNed() const;

 private:
  void enterFailsafe(const std::string &reason, px4_ros2::Result fail_result);
  bool isAirborneAfterTakeoff() const;

  rclcpp::Node &_node;
  MyGotoMode &_custom_mode;
  bool _enable_takeoff{true};
  bool _is_failsafe_rtl{true};
  PX4PostMissionAction _post_mission_action{PX4PostMissionAction::RTL};
  CompletedCallback _on_completed_callback{nullptr};

  std::atomic<State> _current_state{State::Reset};
  std::atomic<bool> _failsafe_requested{false};
  std::atomic<bool> _mission_failed{false};
  px4_ros2::Result _final_result{px4_ros2::Result::Success};

  bool _has_takeoff_start_z{false};
  float _takeoff_start_z_ned{0.0f};
};