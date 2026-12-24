#include "physical_simulation/Main_control.hpp"

MainControl::MainControl(const rclcpp::NodeOptions &options) : Node("MainControl", options) {
  ParmInit();
  MemoryInit();
  Ros2MsgInit();
  GzMsgInit();

  ready_timer_ = this->create_timer(std::chrono::milliseconds(500), std::bind(&MainControl::checkReadyBarrier, this));
}

void MainControl::ParmInit() {
  rcl_interfaces::msg::ParameterDescriptor param_desc = rcl_interfaces::msg::ParameterDescriptor{};
  param_desc.description = "The UAV's total number.";
  param_desc.read_only = true;
  this->declare_parameter<int>("UAV_count", param_desc);
  UAV_num_ = static_cast<uint16_t>(this->get_parameter("UAV_count").as_int());
}

void MainControl::MemoryInit() {
  Action_clients_.resize(UAV_num_ + 1);
  Trajectorys_all_UAV_flight_plan_.resize(UAV_num_ + 1);
  Trajectorys_all_UAV_result_.resize(UAV_num_ + 1);
  UAV_all_result_status_.resize(UAV_num_ + 1);
  goal_handles_.resize(UAV_num_ + 1);
  for (size_t i = 1; i <= UAV_num_; ++i) {
    Trajectorys_all_UAV_result_[i] = std::make_shared<nav_msgs::msg::Trajectory>();
    UAV_all_result_status_[i] = std::make_shared<custom_interfaces::action::Flight_Result>();
  }
}

void MainControl::Ros2MsgInit() {
  // 多台無人機回傳的 feedback / result 可在多條執行緒同時處理
  callback_group_Reentrant_ = rclcpp::Node::create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  for (size_t i = 1; i <= UAV_num_; ++i) {
    std::string action_name = "/uav_" + std::to_string(i) + "/navigate";
    std::shared_ptr<rclcpp_action::Client<FlightAction>> action_client = rclcpp_action::create_client<FlightAction>(
        this, action_name, callback_group_Reentrant_, rcl_action_client_get_default_options());
    Action_clients_[i] = action_client;
  }

  callback_group_MutuallyExclusive_ = rclcpp::Node::create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions ready_options;
  ready_options.callback_group = callback_group_MutuallyExclusive_;
  ready_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  // 2. 訂閱全員就緒訊號（TransientLocal 確保晚啟動也能收到已就緒的 UAV）
  rclcpp::QoS ready_qos(UAV_num_);
  ready_qos.reliability(rclcpp::ReliabilityPolicy::Reliable);
  ready_qos.durability(rclcpp::DurabilityPolicy::TransientLocal);
  ready_sub_ = this->create_subscription<std_msgs::msg::UInt16>(
      "/swarm/uav_ready", ready_qos,
      [this](const std_msgs::msg::UInt16::SharedPtr msg) { ready_uavs_.insert(msg->data); }, ready_options);
}

void MainControl::GzMsgInit() {
  callback_group_MutuallyExclusive_Gz =
      rclcpp::Node::create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  Gazebo_control_ = std::make_unique<GazeboSimController>(*this, callback_group_MutuallyExclusive_Gz);
}

void MainControl::checkReadyBarrier() {
  // 條件 A：所有 UAV 完成 doRegister() 且 pre_flight_checks_pass == true
  if (static_cast<int>(ready_uavs_.size()) < UAV_num_) return;

  // 條件 B：所有 Action Server 皆已上線
  for (size_t i = 1; i <= UAV_num_; ++i)
    if (!Action_clients_[i]->action_server_is_ready()) return;

  ready_timer_->cancel();

  RCLCPP_INFO(this->get_logger(), "全員 %d 台無人機準備就緒，觸發同步起飛", UAV_num_);
  SendTestTrajectory();
}

void MainControl::GetFlightPlan(std::vector<nav_msgs::msg::Trajectory::ConstSharedPtr> flight_plan) {
  // Trajectorys_all_UAV_flight_plan_.clear();
  // Trajectorys_all_UAV_result_.clear();
  // UAV_all_result_status_.clear();
  for (size_t i = 1; i < UAV_num_; ++i)
    Trajectorys_all_UAV_flight_plan_[i] = std::make_shared<nav_msgs::msg::Trajectory>();

  size_t maxLen = 0;

  // 加上 const auto& 避免複製內層 vector
  for (const auto &row : flight_plan) maxLen = std::max(maxLen, row->points.size());

  Waypoint_num_ = maxLen;

  for (size_t i = 1; i <= UAV_num_; ++i) {
    Trajectorys_all_UAV_result_[i]->points.reserve(Waypoint_num_);
    UAV_all_result_status_[i]->waypoint_time_difference.reserve(Waypoint_num_);
    UAV_all_result_status_[i]->waypoint_distance_difference.reserve(Waypoint_num_);
  }

  for (size_t i = 1; i <= UAV_num_; ++i) Trajectorys_all_UAV_flight_plan_[i] = flight_plan[i - 1];

  SendGoalAllUAV();

  Trajectorys_all_UAV_flight_plan_.clear();
}

void MainControl::SendGoalAllUAV() {
  // 設定比當下模擬時間晚 1.0 秒的共同出發時間戳，吸收多機排程延遲
  rclcpp::Time sync_start_time = this->now() + rclcpp::Duration::from_seconds(5.0);
  for (size_t i = 1; i <= UAV_num_; ++i) SendGoal(i, sync_start_time);
}

void MainControl::SendGoal(int16_t UAV_id, rclcpp::Time start_time) {
  FlightAction::Goal flight_plan = FlightAction::Goal();

  flight_plan.trajectory = *Trajectorys_all_UAV_flight_plan_[UAV_id];
  flight_plan.start_time = start_time;
  rclcpp_action::Client<FlightAction>::SendGoalOptions send_goal_options =
      rclcpp_action::Client<FlightAction>::SendGoalOptions();

  send_goal_options.goal_response_callback = [this, UAV_id](const FlightGoalHandle::SharedPtr &goal_handle) -> void {
    return this->GoalResponseCallback(UAV_id, goal_handle);
  };

  send_goal_options.feedback_callback = [this, UAV_id](
                                            FlightGoalHandle::SharedPtr,
                                            const std::shared_ptr<const FlightAction::Feedback> feedback) -> void {
    return this->FeedbackCallback(UAV_id, feedback);
  };

  send_goal_options.result_callback = [this, UAV_id](const FlightGoalHandle::WrappedResult &result) -> void {
    return this->ResultCallback(UAV_id, result);
  };

  Action_clients_[UAV_id]->async_send_goal(flight_plan, send_goal_options);

  RCLCPP_INFO(this->get_logger(), "=== 開始派發UAV %d 群飛任務 ===", UAV_id);
}

void MainControl::GoalResponseCallback(int16_t UAV_id, const FlightGoalHandle::SharedPtr &goal_handle) {
  if (!goal_handle)
    RCLCPP_ERROR(this->get_logger(), "UAV %d Goal was rejected by server", UAV_id);
  else
    RCLCPP_INFO(this->get_logger(), "UAV %d Goal accepted by server, waiting for result", UAV_id);

  goal_handles_[UAV_id] = goal_handle;
}

void MainControl::FeedbackCallback(int16_t UAV_id, const std::shared_ptr<const FlightAction::Feedback> feedback) {
  Trajectorys_all_UAV_result_[UAV_id]->points.push_back(feedback->trajectorypoint);

  // RCLCPP_INFO(this->get_logger(), "Time %d.%09u UAV %d position %f %f %f, UAV
  // velocity %f %f %f",
  //             feedback->trajectorypoint.header.stamp.sec,
  //             feedback->trajectorypoint.header.stamp.nanosec,
  //             UAV_id,
  //             feedback->trajectorypoint.pose.position.x,
  //             feedback->trajectorypoint.pose.position.y,
  //             feedback->trajectorypoint.pose.position.z,
  //             feedback->trajectorypoint.velocity.linear.x,
  //             feedback->trajectorypoint.velocity.linear.y,
  //             feedback->trajectorypoint.velocity.linear.z);
}

void MainControl::ResultCallback(int16_t UAV_id, const FlightGoalHandle::WrappedResult &result) {
  UAV_all_result_status_[UAV_id] = result.result;

  RCLCPP_INFO(this->get_logger(), "UAV %d Result 平均距離誤差: %f 公尺 平均時間誤差: %f 秒", UAV_id,
              UAV_all_result_status_[UAV_id]->waypoint_distance_difference_all,
              UAV_all_result_status_[UAV_id]->waypoint_time_difference_all);

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "[無人機 %d] 任務成功完成", UAV_id);
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(this->get_logger(), "[無人機 %d] 任務異常中止(失敗)", UAV_id);
      return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(this->get_logger(), "[無人機 %d] 任務被取消", UAV_id);
      return;
    case rclcpp_action::ResultCode::UNKNOWN:
    default:
      RCLCPP_ERROR(this->get_logger(), "[無人機 %d] 未知狀態", UAV_id);
      return;
  }
}

void MainControl::CancelGoal(int16_t UAV_id) {
  // 檢查是否沒在執行任務
  if (!goal_handles_[UAV_id]) {
    RCLCPP_WARN(this->get_logger(), "UAV %d 目前沒有進行中的任務可取消", UAV_id);
    return;
  }

  // 檢查 Goal 狀態
  const int8_t status = goal_handles_[UAV_id]->get_status();
  if (status != action_msgs::msg::GoalStatus::STATUS_ACCEPTED &&
      status != action_msgs::msg::GoalStatus::STATUS_EXECUTING) {
    // 若已在取消中（STATUS_CANCELING）或已結束（SUCCEEDED / CANCELED /
    // ABORTED），直接略過
    RCLCPP_INFO(this->get_logger(), "UAV %d 任務狀態為 %d，不需重複發送取消", UAV_id, status);
    return;
  }

  Action_clients_[UAV_id]->async_cancel_goal(
      goal_handles_[UAV_id], [this, UAV_id](action_msgs::srv::CancelGoal_Response::SharedPtr cancel_response) {
        switch (cancel_response->return_code) {
          case action_msgs::srv::CancelGoal_Response::ERROR_NONE:
            RCLCPP_INFO(this->get_logger(), "UAV %d  成功受理飛行計畫取消請求！", UAV_id);
            break;
          case action_msgs::srv::CancelGoal_Response::ERROR_REJECTED:
            RCLCPP_ERROR(this->get_logger(), "UAV %d 取消請求失敗！取消請求被 Server 拒絕", UAV_id);
            return;
          case action_msgs::srv::CancelGoal_Response::ERROR_UNKNOWN_GOAL_ID:
            RCLCPP_ERROR(this->get_logger(), "UAV %d 取消請求失敗！找不到這個任務", UAV_id);
            return;
          case action_msgs::srv::CancelGoal_Response::ERROR_GOAL_TERMINATED:
            RCLCPP_ERROR(this->get_logger(), "UAV %d 取消請求失敗！任務已經終止", UAV_id);
            return;
        }
      });
}

void MainControl::ResumeSimulation() {
  using SimState = GazeboSimController::SimulationState;

  Gazebo_control_->setSimulationState(SimState::STATE_PLAYING, [this](bool ok) {
    if (!ok) {
      RCLCPP_ERROR(this->get_logger(), "切換模擬繼續失敗。");
      return;
    }

    // 非同步串接查詢，確認 Gazebo 確實處於 PLAYING 狀態
    GetSimulationState([this](bool get_ok, SimState state) {
      if (get_ok && state.state == SimState::STATE_PLAYING) {
        RCLCPP_INFO(this->get_logger(), "已確認模擬繼續，可安全進行後續處理。");
      } else {
        RCLCPP_WARN(this->get_logger(), "模擬狀態與預期不符（目前：%u）。", state.state);
      }
    });
  });
}

void MainControl::PauseSimulation() {
  using SimState = GazeboSimController::SimulationState;

  Gazebo_control_->setSimulationState(SimState::STATE_PAUSED, [this](bool ok) {
    if (!ok) {
      RCLCPP_ERROR(this->get_logger(), "切換模擬暫停失敗。");
      return;
    }

    // 非同步串接查詢，確認 Gazebo 確實處於 PAUSED 狀態
    GetSimulationState([this](bool get_ok, SimState state) {
      if (get_ok && state.state == SimState::STATE_PAUSED) {
        RCLCPP_INFO(this->get_logger(), "已確認模擬暫停，可安全進行後續處理。");
      } else {
        RCLCPP_WARN(this->get_logger(), "模擬狀態與預期不符（目前：%u）。", state.state);
      }
    });
  });
}

void MainControl::GetSimulationState(GazeboSimController::StateCallback on_result) {
  Gazebo_control_->getSimulationState(std::move(on_result));
}

void MainControl::SendTestTrajectory() {
  if (UAV_num_ == 0) {
    return;
  }

  std::vector<nav_msgs::msg::Trajectory::ConstSharedPtr> traj_ptr_all;
  traj_ptr_all.reserve(UAV_num_ + 1);
  for (size_t i = 1; i <= UAV_num_; i++) {
    nav_msgs::msg::Trajectory::ConstSharedPtr traj_ptr = TestTrajectory(this->get_clock()->now(), false);
    traj_ptr_all.push_back(traj_ptr);
  }
  GetFlightPlan(traj_ptr_all);
}

nav_msgs::msg::Trajectory::ConstSharedPtr MainControl::TestTrajectory(const rclcpp::Time &start_time,
                                                                      bool variable_speed, const std::string &frame_id,
                                                                      double altitude_z) {
  auto traj = std::make_shared<nav_msgs::msg::Trajectory>();
  traj->header.stamp = start_time;
  traj->header.frame_id = frame_id;

  constexpr int kNumPoints = 31;                             // t = 0, 2, ..., 60 s
  constexpr double kDt = 2.0;                                // 路徑點間隔 2 秒
  constexpr double kTotalDuration = (kNumPoints - 1) * kDt;  // 60.0 s
  constexpr int kSubSteps = 100;                             // 積分細分步數 (0.02s/step)
  constexpr double kSubDt = kDt / kSubSteps;
  constexpr double kConstSpeed = 6.0;  // 等速巡航：6.0 m/s

  // 溫和的左右轉航向規劃（分段平滑插值，避免特技式迴轉）
  // 0~10s: 直飛 (0 rad) -> 10~22s: 緩左轉 (+0.50 rad, ~28.6°)
  // 22~32s: 平穩航向持平 -> 32~46s: 緩右轉 (-0.45 rad, ~-25.8°) -> 46~60s: 漸回正 (0 rad)
  auto getHeadingRad = [](double t) -> double {
    auto smoothstep = [](double x) {
      const double c = std::clamp(x, 0.0, 1.0);
      return c * c * (3.0 - 2.0 * c);
    };
    if (t < 10.0) {
      return 0.0;
    }
    if (t < 22.0) {
      return 0.50 * smoothstep((t - 10.0) / 12.0);
    }
    if (t < 32.0) {
      return 0.50;
    }
    if (t < 46.0) {
      return 0.50 - 0.95 * smoothstep((t - 32.0) / 14.0);
    }
    return -0.45 * (1.0 - smoothstep((t - 46.0) / 14.0));
  };

  auto getHeadingRate = [&](double t) -> double {
    constexpr double kEps = 1e-3;
    const double t0 = std::max(0.0, t - kEps);
    const double t1 = std::min(kTotalDuration, t + kEps);
    return (t1 > t0) ? (getHeadingRad(t1) - getHeadingRad(t0)) / (t1 - t0) : 0.0;
  };

  // 溫和垂直高度變化：全程僅 [altitude_z, altitude_z + 6.0] m（1.5 個緩慢週期）
  // 以 max |vz| <= 1.0 m/s 作為硬上限（同時滿足 <= 1.5 m/s 要求）
  constexpr double kMaxVertSpeed = 1.0;
  constexpr double kZCycles = 1.5;
  constexpr double kZOmega = kZCycles * (2.0 * M_PI / kTotalDuration);  // ~0.157 rad/s
  const double z_amp = std::min(6.0, kMaxVertSpeed / kZOmega);          // 約 6.0 m

  double x = 0.0;
  double y = 0.0;
  double prev_psi = getHeadingRad(0.0);

  traj->points.reserve(kNumPoints);

  for (int i = 0; i < kNumPoints; ++i) {
    const double t = i * kDt;

    if (i > 0) {
      double t_sub = (i - 1) * kDt;
      for (int step = 0; step < kSubSteps; ++step) {
        const double t_mid = t_sub + 0.5 * kSubDt;
        const double v_mid = variable_speed ? getVariableSpeedProfile(t_mid).first : kConstSpeed;
        const double psi_mid = getHeadingRad(t_mid);

        x += v_mid * std::cos(psi_mid) * kSubDt;
        y += v_mid * std::sin(psi_mid) * kSubDt;
        t_sub += kSubDt;
      }
    }

    const auto [v, a_t] = variable_speed ? getVariableSpeedProfile(t) : std::make_pair(kConstSpeed, 0.0);
    const double psi = getHeadingRad(t);
    const double yaw_rate = getHeadingRate(t);
    const double yaw_accel = (i == 0) ? 0.0 : (yaw_rate - (prev_psi - getHeadingRad(std::max(0.0, t - kDt))) / kDt);
    prev_psi = psi;

    const double a_normal = v * yaw_rate;

    // Z 軸：起點與終點平滑過渡，|vz| 嚴格 <= 1.0 m/s
    const double z_phase = kZOmega * t;
    const double z = altitude_z + 0.5 * z_amp * (1.0 - std::cos(z_phase));
    const double vz = std::clamp(0.5 * z_amp * kZOmega * std::sin(z_phase), -kMaxVertSpeed, kMaxVertSpeed);
    const double az = 0.5 * z_amp * kZOmega * kZOmega * std::cos(z_phase);

    nav_msgs::msg::TrajectoryPoint pt;
    pt.header.stamp = start_time + rclcpp::Duration::from_seconds(t);
    pt.header.frame_id = frame_id;

    // 1. Pose (ENU)
    pt.pose.position.x = x;
    pt.pose.position.y = y;
    pt.pose.position.z = z;
    pt.pose.orientation.x = 0.0;
    pt.pose.orientation.y = 0.0;
    pt.pose.orientation.z = std::sin(0.5 * psi);
    pt.pose.orientation.w = std::cos(0.5 * psi);

    // 2. Velocity (ENU)
    pt.velocity.linear.x = v * std::cos(psi);
    pt.velocity.linear.y = v * std::sin(psi);
    pt.velocity.linear.z = vz;
    pt.velocity.angular.z = yaw_rate;

    // 3. Acceleration (ENU)
    pt.acceleration.linear.x = a_t * std::cos(psi) - a_normal * std::sin(psi);
    pt.acceleration.linear.y = a_t * std::sin(psi) + a_normal * std::cos(psi);
    pt.acceleration.linear.z = az;
    pt.acceleration.angular.z = yaw_accel;

    traj->points.push_back(std::move(pt));
  }

  return traj;
}
std::pair<double, double> MainControl::getVariableSpeedProfile(double t) {
  if (t < 10.0) {
    return {8.0, 0.0};  // 0~10s: 等速 8.0 m/s (弧長 80m)
  } else if (t < 20.0) {
    constexpr double a_t = (14.0 - 8.0) / 10.0;  // +0.60 m/s^2
    return {8.0 + a_t * (t - 10.0), a_t};        // 10~20s: 加速 8.0 -> 14.0 m/s (弧長 110m)
  } else if (t < 30.0) {
    constexpr double a_t = (16.0 - 14.0) / 10.0;  // +0.20 m/s^2
    return {14.0 + a_t * (t - 20.0), a_t};        // 20~30s: 加速 14.0 -> 16.0 m/s (弧長 150m)
  } else if (t < 40.0) {
    return {16.0, 0.0};  // 30~40s: 極速巡航 16.0 m/s (弧長 160m)
  } else if (t < 50.0) {
    constexpr double a_t = (10.0 - 16.0) / 10.0;  // -0.60 m/s^2
    return {16.0 + a_t * (t - 40.0), a_t};        // 40~50s: 減速 16.0 -> 10.0 m/s (弧長 130m)
  } else {
    constexpr double a_t = (5.0 - 10.0) / 10.0;  // -0.50 m/s^2
    return {10.0 + a_t * (t - 50.0), a_t};       // 50~60s: 減速 10.0 -> 5.0 m/s (弧長 75m)
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(MainControl)
