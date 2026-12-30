#include "physical_simulation/PX4_executor.hpp"

namespace {
constexpr float kAirborneThresholdM = 1.0f;  // 相對起飛前高度爬升超過 1 m 視為已離地

const char *postMissionActionName(PX4PostMissionAction action) {
  switch (action) {
    case PX4PostMissionAction::RTL:
      return "RTL";
    case PX4PostMissionAction::LAND:
      return "LAND";
    case PX4PostMissionAction::HOVER:
      return "HOVER";
    default:
      return "UNKNOWN";
  }
}
}  // namespace

MyGotoExecutor::MyGotoExecutor(MyGotoMode &owned_mode, bool enable_takeoff, bool is_failsafe_rtl,
                               PX4PostMissionAction post_mission_action)
    : ModeExecutorBase(px4_ros2::ModeExecutorBase::Settings{}.activate(
                           px4_ros2::ModeExecutorBase::Settings::Activation::ActivateAlways),
                       owned_mode),
      _node(owned_mode.node()),
      _custom_mode(owned_mode),
      _enable_takeoff(enable_takeoff),
      _is_failsafe_rtl(is_failsafe_rtl),
      _post_mission_action(post_mission_action) {
  RCLCPP_INFO(_node.get_logger(), "MyGotoExecutor 初始化完成 (takeoff=%s, failsafe=%s, post_mission=%s)",
              _enable_takeoff ? "true" : "false", _is_failsafe_rtl ? "RTL" : "LAND",
              postMissionActionName(_post_mission_action));
}

void MyGotoExecutor::onActivate() {
  _failsafe_requested = false;
  _mission_failed = false;
  _final_result = px4_ros2::Result::Success;
  _has_takeoff_start_z = false;

  if (_enable_takeoff) {
    runState(State::Arming, px4_ros2::Result::Success);
  } else {
    // 若無人機已在空中，略過起飛直接進入自訂飛行模式
    runState(State::MyMode, px4_ros2::Result::Success);
  }
}

void MyGotoExecutor::onDeactivate(DeactivateReason reason) {
  (void)reason;
  _current_state = State::Reset;
}

void MyGotoExecutor::triggerFailsafe(const std::string &reason) {
  const State cur = _current_state.load();
  if (cur == State::Reset || cur == State::RTL || cur == State::Land || cur == State::WaitUntilDisarmed) {
    return;
  }

  bool expected = false;
  if (!_failsafe_requested.compare_exchange_strong(expected, true)) {
    return;
  }

  if (cur == State::MyMode) {
    // 轉由 MyGotoMode 在下一 updateSetpoint() 週期安全煞停並退出，避免跨執行緒呼叫 completed()
    _custom_mode.triggerFailsafe(reason);
    return;
  }

  RCLCPP_WARN(_node.get_logger(), "已記錄外部異常保護請求 (%s)，將於當前階段回呼後執行 %s 策略", reason.c_str(),
              _is_failsafe_rtl ? "RTL" : "LAND");
}

void MyGotoExecutor::enterFailsafe(const std::string &reason, px4_ros2::Result fail_result) {
  _mission_failed = true;
  _final_result = (fail_result != px4_ros2::Result::Success) ? fail_result : px4_ros2::Result::Interrupted;
  _failsafe_requested = true;

  const State next_state = _is_failsafe_rtl ? State::RTL : State::Land;
  RCLCPP_ERROR(_node.get_logger(), "觸發異常／低電量保護 (%s)，執行 %s 策略", reason.c_str(),
               _is_failsafe_rtl ? "RTL (自動返航)" : "LAND (原地降落)");
  runState(next_state, px4_ros2::Result::Success);
}

bool MyGotoExecutor::isAirborneAfterTakeoff() const {
  if (!_has_takeoff_start_z) {
    return false;
  }
  const Eigen::Vector3f pos_ned = _custom_mode.getCurrentPositionNed();
  if (!pos_ned.allFinite()) {
    return false;
  }
  // NED 座標系：爬升時 z 為負向變化，故起飛基準 z 減當前 z 大於門檻代表已離地
  return (_takeoff_start_z_ned - pos_ned.z()) > kAirborneThresholdM;
}

void MyGotoExecutor::runState(State state, px4_ros2::Result previous_result) {
  if (previous_result != px4_ros2::Result::Success) {
    RCLCPP_ERROR(_node.get_logger(), "狀態機異常中斷，前一狀態回傳失敗: %s", px4_ros2::resultToString(previous_result));
    _current_state = State::Reset;
    if (_on_completed_callback) {
      _on_completed_callback(previous_result, _custom_mode.getTelemetryReports());
    }
    return;
  }

  _current_state = state;
  RCLCPP_DEBUG(_node.get_logger(), "準備執行狀態機階段: %i", static_cast<int>(state));

  switch (state) {
    case State::Reset:
      break;

    case State::Arming:
      RCLCPP_INFO(_node.get_logger(), "正在發送解鎖 (Arm) 指令...");
      arm([this](px4_ros2::Result result) {
        if (_failsafe_requested.load()) {
          RCLCPP_ERROR(_node.get_logger(), "解鎖期間觸發異常中止（仍在地面），直接結束任務");
          _current_state = State::Reset;
          if (_on_completed_callback) {
            _on_completed_callback((result != px4_ros2::Result::Success) ? result : px4_ros2::Result::Interrupted,
                                   _custom_mode.getTelemetryReports());
          }
          return;
        }
        runState(State::TakingOff, result);
      });
      break;

    case State::TakingOff: {
      _has_takeoff_start_z = false;
      const Eigen::Vector3f pos_ned = _custom_mode.getCurrentPositionNed();
      if (pos_ned.allFinite()) {
        _takeoff_start_z_ned = pos_ned.z();
        _has_takeoff_start_z = true;
      }

      RCLCPP_INFO(_node.get_logger(), "正在發送起飛 (TakingOff) 指令...");
      takeoff([this](px4_ros2::Result result) {
        RCLCPP_INFO(_node.get_logger(), "TakingOff 結果: %s", px4_ros2::resultToString(result));
        if (_failsafe_requested.load()) {
          if (isAirborneAfterTakeoff()) {
            enterFailsafe("起飛期間觸發異常保護",
                          (result != px4_ros2::Result::Success) ? result : px4_ros2::Result::Interrupted);
          } else {
            _current_state = State::Reset;
            if (_on_completed_callback) {
              _on_completed_callback((result != px4_ros2::Result::Success) ? result : px4_ros2::Result::Interrupted,
                                     _custom_mode.getTelemetryReports());
            }
          }
          return;
        }
        if (result != px4_ros2::Result::Success && isAirborneAfterTakeoff()) {
          enterFailsafe("起飛階段異常中斷（無人機已在空中）", result);
          return;
        }
        runState(State::MyMode, result);
      });
      break;
    }

    case State::MyMode:
      if (_failsafe_requested.load()) {
        enterFailsafe("進入航點模式前已觸發異常保護", px4_ros2::Result::Interrupted);
        return;
      }
      RCLCPP_INFO(_node.get_logger(), "開始自訂義飛行");
      scheduleMode(ownedMode().id(), [this](px4_ros2::Result result) {
        if (_custom_mode.isFailsafeTriggered() || _failsafe_requested.load()) {
          const std::string reason =
              _custom_mode.isFailsafeTriggered() ? _custom_mode.getFailsafeReason() : "外部觸發異常保護";
          const px4_ros2::Result fail_res =
              (result != px4_ros2::Result::Success) ? result : px4_ros2::Result::Interrupted;
          enterFailsafe(reason, fail_res);
          return;
        }

        if (result != px4_ros2::Result::Success) {
          enterFailsafe("航點飛行模式異常中斷: " + std::string(px4_ros2::resultToString(result)), result);
          return;
        }

        RCLCPP_INFO(_node.get_logger(), "所有路徑點完成 (%s)", px4_ros2::resultToString(result));
        switch (_post_mission_action) {
          case PX4PostMissionAction::RTL:
            RCLCPP_INFO(_node.get_logger(), "任務後策略: RTL 自動返航");
            runState(State::RTL, px4_ros2::Result::Success);
            break;

          case PX4PostMissionAction::LAND:
            RCLCPP_INFO(_node.get_logger(), "任務後策略: LAND 原地降落");
            runState(State::Land, px4_ros2::Result::Success);
            break;

          case PX4PostMissionAction::HOVER:
            RCLCPP_INFO(_node.get_logger(), "任務後策略: HOVER 原地懸停待命，任務結束");
            _current_state = State::Reset;
            if (_on_completed_callback) {
              _on_completed_callback(result, _custom_mode.getTelemetryReports());
            }
            break;
        }
      });
      break;

    case State::RTL:
      RCLCPP_INFO(_node.get_logger(), "正在發送 RTL 自動返航指令...");
      rtl([this](px4_ros2::Result result) {
        if (result != px4_ros2::Result::Success) {
          RCLCPP_ERROR(_node.get_logger(), "RTL 執行失敗: %s", px4_ros2::resultToString(result));
          _current_state = State::Reset;
          if (_on_completed_callback) {
            _on_completed_callback(_mission_failed.load() ? _final_result : result, _custom_mode.getTelemetryReports());
          }
          return;
        }
        runState(State::WaitUntilDisarmed, result);
      });
      break;

    case State::Land:
      RCLCPP_INFO(_node.get_logger(), "正在發送 LAND 原地降落指令...");
      land([this](px4_ros2::Result result) {
        if (result != px4_ros2::Result::Success) {
          RCLCPP_ERROR(_node.get_logger(), "LAND 執行失敗: %s", px4_ros2::resultToString(result));
          _current_state = State::Reset;
          if (_on_completed_callback) {
            _on_completed_callback(_mission_failed.load() ? _final_result : result, _custom_mode.getTelemetryReports());
          }
          return;
        }
        runState(State::WaitUntilDisarmed, result);
      });
      break;

    case State::WaitUntilDisarmed:
      waitUntilDisarmed([this](px4_ros2::Result result) {
        _current_state = State::Reset;
        if (_mission_failed.load()) {
          RCLCPP_WARN(_node.get_logger(), "異常／低電量保護著陸並上鎖完成，任務以失敗結束 (%s)",
                      px4_ros2::resultToString(_final_result));
          if (_on_completed_callback) {
            _on_completed_callback(_final_result, _custom_mode.getTelemetryReports());
          }
        } else {
          RCLCPP_INFO(_node.get_logger(), "任務後降落並上鎖完成，完整飛行任務結束 (%s)",
                      px4_ros2::resultToString(result));
          if (_on_completed_callback) {
            _on_completed_callback(result, _custom_mode.getTelemetryReports());
          }
        }
      });
      break;
  }
}

// ================= 外部 Composable Node 呼叫介面轉發 =================
void MyGotoExecutor::setWaypoints(const std::vector<WaypointTask> &waypoints) { _custom_mode.setWaypoints(waypoints); }

void MyGotoExecutor::setOnCompletedCallback(CompletedCallback callback) {
  _on_completed_callback = std::move(callback);
}

Eigen::Vector3f MyGotoExecutor::getCurrentPositionNed() const { return _custom_mode.getCurrentPositionNed(); }
Eigen::Vector3f MyGotoExecutor::getCurrentVelocityNed() const { return _custom_mode.getCurrentVelocityNed(); }