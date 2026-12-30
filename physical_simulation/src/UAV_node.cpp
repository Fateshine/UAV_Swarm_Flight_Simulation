#include "physical_simulation/UAV_node.hpp"

#include <algorithm>
#include <cctype>

UAVNode::UAVNode(const rclcpp::NodeOptions &options) : Node("UAVNode", options) {
  ParmInit();
  MemoryInit();
  Ros2MsgInit();
  if (is_ardupilot_)
    initArdupilotConnection();
  else
    initPX4Connection();
}

void UAVNode::ParmInit() {
  auto toLower = [](std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
  };

  // --- UAV_id ---
  rcl_interfaces::msg::ParameterDescriptor param_desc = rcl_interfaces::msg::ParameterDescriptor{};
  param_desc.description =
      "The UAV's unique identifier starts with 1 to match the flight control "
      "system.";
  param_desc.read_only = true;
  this->declare_parameter<int>("UAV_id", param_desc);
  UAV_ID_ = static_cast<uint16_t>(this->get_parameter("UAV_id").as_int());

  // --- flight_controller ---
  rcl_interfaces::msg::ParameterDescriptor fc_desc{};
  fc_desc.description = "Flight controller backend: \"ardupilot\" or \"px4\".";
  fc_desc.read_only = true;
  this->declare_parameter<std::string>("flight_controller", "ardupilot", fc_desc);
  std::string fc = toLower(this->get_parameter("flight_controller").as_string());
  if (fc != "ardupilot" && fc != "px4") {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 未知的 flight_controller '%s'，已回退為 'ardupilot'", UAV_ID_,
                fc.c_str());
    fc = "ardupilot";
  }
  is_ardupilot_ = (fc == "ardupilot");

  // --- waypoint_mode ---
  rcl_interfaces::msg::ParameterDescriptor wp_mode_desc{};
  wp_mode_desc.description =
      "Waypoint transition mode: \"stop_and_go\" (ArduPilot /cmd_gps_pose or PX4 MulticopterGotoSetpointType) "
      "or \"continuous\" (continuous velocity tracking).";
  wp_mode_desc.read_only = true;
  this->declare_parameter<std::string>("waypoint_mode", "continuous", wp_mode_desc);
  waypoint_mode_ = toLower(this->get_parameter("waypoint_mode").as_string());
  if (waypoint_mode_ != "stop_and_go" && waypoint_mode_ != "continuous") {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 未知的 waypoint_mode '%s'，已回退為 'continuous'", UAV_ID_,
                waypoint_mode_.c_str());
    waypoint_mode_ = "continuous";
  }
  is_stop_and_go_ = (waypoint_mode_ == "stop_and_go");

  // --- flight_priority ---
  rcl_interfaces::msg::ParameterDescriptor priority_desc{};
  priority_desc.description =
      "Flight priority in continuous mode: \"speed\" (fixed speed) or \"time\" (variable speed).";
  priority_desc.read_only = true;
  this->declare_parameter<std::string>("flight_priority", "speed", priority_desc);
  flight_priority_ = toLower(this->get_parameter("flight_priority").as_string());
  if (flight_priority_ != "speed" && flight_priority_ != "time") {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 未知的 flight_priority '%s'，已回退為 'speed'", UAV_ID_,
                flight_priority_.c_str());
    flight_priority_ = "speed";
  }
  allow_variable_speed_ = (flight_priority_ == "time");

  // --- fixed_speed_m_s ---
  rcl_interfaces::msg::ParameterDescriptor speed_desc{};
  speed_desc.description = "Desired fixed flight speed in m/s (used when flight_priority is \"speed\").";
  speed_desc.read_only = true;
  this->declare_parameter<double>("fixed_speed_m_s", 6.0, speed_desc);
  fixed_speed_m_s_ = static_cast<float>(this->get_parameter("fixed_speed_m_s").as_double());
  if (!(fixed_speed_m_s_ > 0.0f && std::isfinite(fixed_speed_m_s_))) {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 無效的 fixed_speed_m_s (%.2f)，已回退為 6.00 m/s", UAV_ID_,
                fixed_speed_m_s_);
    fixed_speed_m_s_ = 6.0f;
  }

  // --- waypoint_radius_auto ---
  rcl_interfaces::msg::ParameterDescriptor wp_radius_auto_desc{};
  wp_radius_auto_desc.description = "Automatically compute waypoint acceptance radius from flight speed when true.";
  wp_radius_auto_desc.read_only = true;
  this->declare_parameter<bool>("waypoint_radius_auto", true, wp_radius_auto_desc);
  waypoint_radius_auto_ = this->get_parameter("waypoint_radius_auto").as_bool();

  // --- waypoint_radius_m ---
  rcl_interfaces::msg::ParameterDescriptor wp_radius_m_desc{};
  wp_radius_m_desc.description =
      "Manual waypoint acceptance radius in meters (used when waypoint_radius_auto is false).";
  wp_radius_m_desc.read_only = true;
  this->declare_parameter<double>("waypoint_radius_m", 1.5, wp_radius_m_desc);
  waypoint_radius_m_ = static_cast<float>(this->get_parameter("waypoint_radius_m").as_double());
  if (!(waypoint_radius_m_ > 0.0f && std::isfinite(waypoint_radius_m_))) {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 無效的 waypoint_radius_m (%.2f)，已回退為 1.50 m", UAV_ID_,
                waypoint_radius_m_);
    waypoint_radius_m_ = 1.5f;
  }

  // --- failsafe_action ---
  rcl_interfaces::msg::ParameterDescriptor failsafe_desc{};
  failsafe_desc.description = "Emergency or low-battery failsafe action: \"rtl\" or \"land\".";
  failsafe_desc.read_only = true;
  this->declare_parameter<std::string>("failsafe_action", "rtl", failsafe_desc);
  failsafe_action_ = toLower(this->get_parameter("failsafe_action").as_string());
  if (failsafe_action_ != "rtl" && failsafe_action_ != "land") {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 未知的 failsafe_action '%s'，已回退為 'rtl'", UAV_ID_,
                failsafe_action_.c_str());
    failsafe_action_ = "rtl";
  }
  is_failsafe_rtl_ = (failsafe_action_ == "rtl");

  // --- post_mission_action ---
  rcl_interfaces::msg::ParameterDescriptor post_mission_desc{};
  post_mission_desc.description =
      "Action after completing all waypoints: \"rtl\" (return to launch), \"land\" (land in place), "
      "or \"hover\" (hold position without landing).";
  post_mission_desc.read_only = true;
  this->declare_parameter<std::string>("post_mission_action", "rtl", post_mission_desc);
  post_mission_action_ = toLower(this->get_parameter("post_mission_action").as_string());
  if (post_mission_action_ != "rtl" && post_mission_action_ != "land" && post_mission_action_ != "hover") {
    RCLCPP_WARN(this->get_logger(), "[UAV %u] 未知的 post_mission_action '%s'，已回退為 'rtl'", UAV_ID_,
                post_mission_action_.c_str());
    post_mission_action_ = "rtl";
  }

  // --- enable_action_feedback ---
  rcl_interfaces::msg::ParameterDescriptor feedback_desc{};
  feedback_desc.description = "Enable real-time ROS 2 Action feedback publishing.";
  feedback_desc.read_only = true;
  this->declare_parameter<bool>("enable_action_feedback", true, feedback_desc);
  enable_action_feedback_ = this->get_parameter("enable_action_feedback").as_bool();

  // --- enable_telemetry_csv ---
  rcl_interfaces::msg::ParameterDescriptor csv_desc{};
  csv_desc.description = "Enable exporting detailed waypoint telemetry reports to CSV.";
  csv_desc.read_only = true;
  this->declare_parameter<bool>("enable_telemetry_csv", true, csv_desc);
  enable_telemetry_csv_ = this->get_parameter("enable_telemetry_csv").as_bool();

  if (is_stop_and_go_) {
    RCLCPP_WARN(this->get_logger(),
                "[UAV %u] waypoint_mode=stop_and_go 使用 %s，"
                "flight_priority (%s) 與 fixed_speed_m_s (%.2f) 不會套用至航速控制",
                UAV_ID_, is_ardupilot_ ? "/cmd_gps_pose 原生 Go-To" : "MulticopterGotoSetpointType",
                flight_priority_.c_str(), fixed_speed_m_s_);
  }

  RCLCPP_INFO(this->get_logger(),
              "[UAV %u] 參數載入完成: fc=%s, waypoint_mode=%s, flight_priority=%s, fixed_speed=%.2f m/s, "
              "wp_radius_auto=%s (manual=%.2f m), failsafe=%s, post_mission=%s, action_feedback=%s, telemetry_csv=%s",
              UAV_ID_, is_ardupilot_ ? "ardupilot" : "px4", waypoint_mode_.c_str(), flight_priority_.c_str(),
              fixed_speed_m_s_, waypoint_radius_auto_ ? "true" : "false", waypoint_radius_m_, failsafe_action_.c_str(),
              post_mission_action_.c_str(), enable_action_feedback_ ? "true" : "false",
              enable_telemetry_csv_ ? "true" : "false");
}

void UAVNode::MemoryInit() {
  UAV_feedback_ = std::make_shared<FlightAction::Feedback>();
  UAV_result_status_ = std::make_shared<FlightAction::Result>();

  const PX4ControlMode px4_control_mode =
      is_stop_and_go_ ? PX4ControlMode::GOTO_SETPOINT : PX4ControlMode::TRAJECTORY_SETPOINT;

  PX4PostMissionAction px4_post_mission_action = PX4PostMissionAction::RTL;
  if (post_mission_action_ == "land") {
    px4_post_mission_action = PX4PostMissionAction::LAND;
  } else if (post_mission_action_ == "hover") {
    px4_post_mission_action = PX4PostMissionAction::HOVER;
  }

  if (!is_ardupilot_) {
    // 建立 MyGotoMode (注入 *this) 與 MyGotoExecutor
    _goto_mode = std::make_unique<MyGotoMode>(*this, px4_control_mode, fixed_speed_m_s_, allow_variable_speed_,
                                              waypoint_radius_auto_, waypoint_radius_m_, enable_telemetry_csv_);

    _goto_executor = std::make_unique<MyGotoExecutor>(*_goto_mode, true, is_failsafe_rtl_, px4_post_mission_action);
  }
}

void UAVNode::Ros2MsgInit() {
  // 單機內部依序執行，保護單機飛控狀態機與任務切換免於競爭，省去內部鎖開銷。
  callback_group_MutuallyExclusive_ = rclcpp::Node::create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  std::string action_name = "/uav_" + std::to_string(UAV_ID_) + "/navigate";
  Action_servers_ = rclcpp_action::create_server<FlightAction>(
      this, action_name,
      // (1) handle_goal: 接收 uuid 和 goal_msg
      [this](const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const FlightAction::Goal> goal)
          -> rclcpp_action::GoalResponse { return this->HandleGoal(uuid, goal); },

      // (2) handle_cancel: 接收 goal_handle
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FlightAction>> goal_handle)
          -> rclcpp_action::CancelResponse { return this->HandleCancel(goal_handle); },

      // (3) handle_accepted: 接收 goal_handle
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FlightAction>> goal_handle) -> void {
        this->HandleAccepted(goal_handle);
      },
      rcl_action_server_get_default_options(), callback_group_MutuallyExclusive_);

  // 建立傳送 ready 給 main control 的 publisher
  rclcpp::QoS ready_qos(1);
  ready_qos.reliability(rclcpp::ReliabilityPolicy::Reliable);
  ready_qos.durability(rclcpp::DurabilityPolicy::TransientLocal);
  rclcpp::PublisherOptions ready_options;
  ready_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  ready_pub_ = this->create_publisher<std_msgs::msg::UInt16>("/swarm/uav_ready", ready_qos, ready_options);

  if (!is_ardupilot_) {
    //  建立 PX4 指令Publisher
    rclcpp::PublisherOptions PX4_pub_options;
    PX4_pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

    std::string Publish_name = "/px4_" + std::to_string(UAV_ID_) + "/fmu/in/vehicle_command";
    _vehicle_command_pub = this->create_publisher<px4_msgs::msg::VehicleCommand>(Publish_name, 10, PX4_pub_options);

    // 2. 監控 pre_flight_checks_pass，搭配 doRegister() 結果決定是否廣播就緒
    rclcpp::SubscriptionOptions PX4_sub_options;
    PX4_sub_options.callback_group = callback_group_MutuallyExclusive_;
    PX4_sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

    std::string Sub_name = "/px4_" + std::to_string(UAV_ID_) + "/fmu/out/vehicle_status_v4";
    status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        Sub_name, rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
          // 當註冊成功且起飛檢查通過，且未發送過ready訊息時，發送ready訊息
          if (!ready_sent_.load(std::memory_order_relaxed) && mode_registered_.load(std::memory_order_acquire) &&
              msg->pre_flight_checks_pass) {
            ready_sent_.store(true, std::memory_order_release);
            last_preflight_pass_.store(true, std::memory_order_release);
            std_msgs::msg::UInt16 ready_msg;
            ready_msg.data = static_cast<uint16_t>(UAV_ID_);
            ready_pub_->publish(ready_msg);

            RCLCPP_INFO(this->get_logger(), "[UAV %d] 起飛前檢查通過，已廣播就緒訊號至 /swarm/uav_ready", UAV_ID_);
          }
        },
        PX4_sub_options);
  } else {
    // 建立 ArduPilot Controller (/ap_1 ~ /ap_10)
    const std::string ap_prefix = ap_ns_prefix_ + std::to_string(UAV_ID_);
    const ArdupilotControlMode ap_control_mode =
        is_stop_and_go_ ? ArdupilotControlMode::CMD_GPS_POSE : ArdupilotControlMode::CMD_VEL;

    ArdupilotPostMissionAction ap_post_mission_action = ArdupilotPostMissionAction::RTL;
    if (post_mission_action_ == "land") {
      ap_post_mission_action = ArdupilotPostMissionAction::LAND;
    } else if (post_mission_action_ == "hover") {
      ap_post_mission_action = ArdupilotPostMissionAction::HOVER;
    }

    ardupilot_controller_ = std::make_unique<ArdupilotController>(
        *this, UAV_ID_, ap_prefix, callback_group_MutuallyExclusive_,
        "",  // battery_topic 留空，維持預設 /model/H380_<id>/battery/linear_battery/state
        ap_control_mode, fixed_speed_m_s_, allow_variable_speed_, waypoint_radius_auto_, waypoint_radius_m_,
        enable_telemetry_csv_, is_failsafe_rtl_, ap_post_mission_action);
  }
}

void UAVNode::initPX4Connection() {
  // 1. 分段等待 FMU 確認 ROS 2 與飛控（FMU）的 DDS 連線已經暢通
  constexpr int kMaxWaitAttempts = 12;
  bool fmu_ready = false;
  for (size_t attempt = 1; attempt <= kMaxWaitAttempts && rclcpp::ok(); ++attempt) {
    if (px4_ros2::waitForFMU(*this, std::chrono::seconds(5), std::chrono::seconds(5), "")) {
      fmu_ready = true;
      break;
    }
    RCLCPP_WARN(this->get_logger(), "[UAV %d] 等待 PX4 FMU 中 嘗試次數(%d/%d)...", UAV_ID_, attempt, kMaxWaitAttempts);
  }

  if (!fmu_ready) {
    RCLCPP_FATAL(this->get_logger(), "[UAV %d] 等待 PX4 FMU 連線超時！", UAV_ID_);
    return;
  }

  // 2. 向 PX4 註冊 Executor（多機高負載下加上重試）
  constexpr int kMaxRegAttempts = 5;
  bool registered = false;
  for (size_t attempt = 1; attempt <= kMaxRegAttempts && rclcpp::ok(); ++attempt) {
    if (_goto_executor->doRegister()) {
      registered = true;
      break;
    }
    RCLCPP_WARN(this->get_logger(), "[UAV %d] 註冊 MyGotoExecutor 失敗，即將重試，嘗試次數 (%d/%d)...", UAV_ID_,
                attempt, kMaxRegAttempts);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  if (!registered) {
    RCLCPP_FATAL(this->get_logger(), "[UAV %d] 註冊MyGotoExecutor最終失敗！", UAV_ID_);
    return;
  }

  // 3. 取得 mode_id 後才立起旗標，讓 status_sub_ 在 pre_flight_checks_pass
  // 時發送 ready
  mode_id = _goto_executor->ownedMode().id();
  mode_registered_.store(true, std::memory_order_release);

  RCLCPP_INFO(this->get_logger(), "[UAV %d] MyGotoExecutor 註冊成功 (mode_id=%d)，等待起飛前檢查通過...", UAV_ID_,
              mode_id);
}

void UAVNode::initArdupilotConnection() {
  // 當控制器內部確認 ArduPilot 通過起飛前檢查時發布ready訊息
  ardupilot_controller_->startConnectionMonitor([this]() {
    std_msgs::msg::UInt16 ready_msg;
    ready_msg.data = static_cast<uint16_t>(UAV_ID_);
    ready_pub_->publish(ready_msg);

    RCLCPP_INFO(this->get_logger(), "[UAV %d] ArduPilot 起飛前檢查通過，已廣播就緒訊號至 /swarm/uav_ready", UAV_ID_);
  });
}

rclcpp_action::GoalResponse UAVNode::HandleGoal(const rclcpp_action::GoalUUID &uuid,
                                                FlightAction::Goal::ConstSharedPtr goal) {
  RCLCPP_INFO(this->get_logger(), "UAV %d Received goal request", UAV_ID_);
  (void)uuid;

  // 檢查軌跡是否為空
  if (goal->trajectory.points.empty()) {
    RCLCPP_ERROR(this->get_logger(), "[UAV %d] 軌跡為空，拒絕任務", UAV_ID_);
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (is_ardupilot_) {
    if (!ardupilot_controller_->isReady()) {
      RCLCPP_WARN(this->get_logger(), "[UAV %d] ArduPilot 尚未通過起飛前檢查，拒絕任務", UAV_ID_);
      return rclcpp_action::GoalResponse::REJECT;
    }
  } else {
    if (!mode_registered_.load(std::memory_order_acquire)) {
      RCLCPP_WARN(this->get_logger(), "[UAV %d] PX4 模式尚未註冊完成，拒絕任務", UAV_ID_);
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!last_preflight_pass_.load(std::memory_order_relaxed)) {
      RCLCPP_WARN(this->get_logger(), "[UAV %d] PX4 尚未通過起飛前檢查，拒絕任務", UAV_ID_);
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  Trajectorys_UAV_flight_plan_ = std::shared_ptr<const nav_msgs::msg::Trajectory>(goal, &(goal->trajectory));
  start_time_ = goal->start_time;

  Waypoint_num_ = Trajectorys_UAV_flight_plan_->points.size();
  UAV_result_status_->trajectoryresult.points.reserve(Waypoint_num_);

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse UAVNode::HandleCancel(const std::shared_ptr<FlightGoalHandle> goal_handle) {
  RCLCPP_INFO(this->get_logger(), "[UAV %d] 收到取消任務請求", UAV_ID_);
  (void)goal_handle;

  return rclcpp_action::CancelResponse::ACCEPT;
}

void UAVNode::HandleAccepted(const std::shared_ptr<FlightGoalHandle> goal_handle) {
  // 更新當前控制的 handle，用於 cancel 判斷
  Current_goal_handle_ = goal_handle;
  // 開一條獨立的 Thread 來啟動 ExecuteFlight
  // 這條 Thread 存在的時間極短，只要 ExecuteFlight 執行完 (幾微秒)
  // 它就會自動消滅，使其盡快返回
  if (is_ardupilot_)
    ExecuteArdupilotFlight(goal_handle);
  else
    ExecutePX4Flight(goal_handle);
}

void UAVNode::ExecutePX4Flight(const std::shared_ptr<FlightGoalHandle> goal_handle) {
  RCLCPP_INFO(this->get_logger(), "[UAV %d] 開始執行PX4飛行任務，總航點數: %d", UAV_ID_, Waypoint_num_);

  if (_feedback_timer) {
    _feedback_timer->cancel();
  }
  if (_start_timer) {
    _start_timer->cancel();
  }
  // 1. 取得內部 points 陣列的參考 (ROS 2 ENU 座標系)
  const std::vector<nav_msgs::msg::TrajectoryPoint> &Trajectory_points_plan = Trajectorys_UAV_flight_plan_->points;

  // 清空上一回合的 Result 誤差紀錄並預留空間
  UAV_result_status_->waypoint_time_difference.clear();
  UAV_result_status_->waypoint_distance_difference.clear();
  UAV_result_status_->waypoint_time_difference.reserve(Waypoint_num_);
  UAV_result_status_->waypoint_distance_difference.reserve(Waypoint_num_);

  // 確保模擬器結果陣列大小對齊航點數量
  UAV_result_status_->trajectoryresult.points.resize(Waypoint_num_);

  // =========================================================================
  // 2. 座標與時間轉換：nav_msgs::msg::TrajectoryPoint (ENU) -> WaypointTask
  // (NED)
  // =========================================================================
  std::vector<WaypointTask> px4_tasks;
  px4_tasks.reserve(Waypoint_num_);

  double prev_stamp_s = 0.0;

  for (int i = 0; i < Waypoint_num_; ++i) {
    const nav_msgs::msg::TrajectoryPoint &pt_enu = Trajectory_points_plan[i];
    WaypointTask task;

    // (a) 位置轉換：ROS 2 ENU (x:東, y:北, z:上) -> PX4 NED (x:北, y:東, z:下)
    task.target_offset_ned_m = Eigen::Vector3f(static_cast<float>(pt_enu.pose.position.y),  // North = ENU_Y
                                               static_cast<float>(pt_enu.pose.position.x),  // East  = ENU_X
                                               static_cast<float>(-pt_enu.pose.position.z)  // Down  = -ENU_Z
    );

    // (b) 期望時間提取：由 header.stamp 轉換為秒數
    // 若 header.stamp 存的是「該段航程期望花費時間 (Duration)」，直接使用
    // stamp_s； 若存的是「從 0 開始累加的相對時間戳」，可改用 (stamp_s -
    // prev_stamp_s)
    const double stamp_s =
        static_cast<double>(pt_enu.header.stamp.sec) + static_cast<double>(pt_enu.header.stamp.nanosec) * 1e-9;

    // 此處以 header.stamp 直接代表該點期望花費時間為例 (並設 0.5
    // 秒最小防呆下限)
    task.desired_duration_s = static_cast<float>(std::max(stamp_s, 0.5));
    // 此處以 header.stamp 代表從 0 開始累加的相對時間戳」
    task.desired_duration_s = static_cast<float>(std::max(stamp_s - prev_stamp_s, 0.5));
    prev_stamp_s = stamp_s;

    // (c) 預設讓機頭朝向飛行方向
    task.face_direction_of_travel = true;

    px4_tasks.push_back(task);
  }

  // 3. 將轉換好的 NED 航點任務陣列注入給 PX4 Executor
  _goto_executor->setWaypoints(px4_tasks);

  // =========================================================================
  // 4. 註冊 CompletedCallback：當 PX4 飛完所有航點或異常中斷時自動觸發
  // =========================================================================
  _goto_executor->setOnCompletedCallback(
      [this, goal_handle](px4_ros2::Result px4_result, const std::vector<WaypointTelemetryReport> &reports) {
        // (a) 停止 Feedback Timer
        if (_feedback_timer) {
          _feedback_timer->cancel();
        }

        // (b) 將每個航點抵達時的 PX4 遙測報告寫回 Trajectorys_UAV_result_ 與
        // UAV_result_status_
        const size_t report_count = std::min(reports.size(), static_cast<size_t>(Waypoint_num_));
        for (size_t i = 0; i < report_count; ++i) {
          const auto &rep = reports[i];

          // 將抵達瞬間的實際位置與速度由 PX4 (NED) 轉回 ROS 2 (ENU)
          // 存入結果陣列
          auto &res_pt = UAV_result_status_->trajectoryresult.points[i];
          res_pt.pose.position.x = rep.actual_position_ned_m.y();   // East  = NED_Y
          res_pt.pose.position.y = rep.actual_position_ned_m.x();   // North = NED_X
          res_pt.pose.position.z = -rep.actual_position_ned_m.z();  // Up    = -NED_Z

          res_pt.velocity.linear.x = rep.actual_velocity_ned_m_s.y();
          res_pt.velocity.linear.y = rep.actual_velocity_ned_m_s.x();
          res_pt.velocity.linear.z = -rep.actual_velocity_ned_m_s.z();

          // 寫入實際抵達花費時間至 header.stamp
          const int32_t sec = static_cast<int32_t>(rep.actual_duration_s);
          const uint32_t nanosec = static_cast<uint32_t>((rep.actual_duration_s - sec) * 1e9);
          res_pt.header.stamp.sec = sec;
          res_pt.header.stamp.nanosec = nanosec;

          // 記錄此航點的時間誤差 (秒) 與歐氏距離誤差 (公尺)
          UAV_result_status_->waypoint_time_difference.push_back(static_cast<float>(rep.time_error_s));
          UAV_result_status_->waypoint_distance_difference.push_back(rep.position_error_norm_m);
        }

        // 計算平均絕對時間和距離誤差
        const auto &time_diffs = UAV_result_status_->waypoint_time_difference;
        const double sum = std::transform_reduce(time_diffs.begin(), time_diffs.end(), 0.0, std::plus<>(),
                                                 [](double val) { return std::fabs(val); });
        UAV_result_status_->waypoint_time_difference_all =
            time_diffs.empty() ? 0.0 : (sum / static_cast<double>(time_diffs.size()));

        const auto &dist_diffs = UAV_result_status_->waypoint_distance_difference;
        const double sum2 = std::transform_reduce(dist_diffs.begin(), dist_diffs.end(), 0.0, std::plus<>(),
                                                  [](double val) { return std::fabs(val); });
        UAV_result_status_->waypoint_distance_difference_all =
            dist_diffs.empty() ? 0.0 : (sum2 / static_cast<double>(dist_diffs.size()));

        // (c) 檢查是否因 Client 取消而結束
        if (goal_handle->is_canceling()) {
          RCLCPP_WARN(this->get_logger(), "[UAV %d] 飛行任務已取消，回傳目前累積結果", UAV_ID_);
          goal_handle->canceled(UAV_result_status_);
          return;
        }

        // (d) 判斷最終目標達成或失敗 (碰撞 / 斷線 / 拒絕切換)
        if (px4_result == px4_ros2::Result::Success) {
          RCLCPP_INFO(this->get_logger(), "[UAV %d] 抵達最後目標！任務成功，寫回 Result", UAV_ID_);
          goal_handle->succeed(UAV_result_status_);
        } else {
          RCLCPP_ERROR(this->get_logger(), "[UAV %d] 飛行異常中斷 (%s)，回傳 Abort", UAV_ID_,
                       px4_ros2::resultToString(px4_result));
          goal_handle->abort(UAV_result_status_);
        }
      });

  // =========================================================================
  // 5. 啟動 非同步 Timer：定期檢查 Cancel 並發布即時遙測 Feedback
  // =========================================================================
  if (enable_action_feedback_) {
    _feedback_timer =
        this->create_timer(std::chrono::milliseconds(1000),  // 1Hz (1000ms)
                           [this, goal_handle]() {
                             // (a) 檢查 Client 是否發送了取消請求
                             if (goal_handle->is_canceling()) {
                               if (_feedback_timer) {
                                 _feedback_timer->cancel();
                               }
                               _goto_executor->onDeactivate(px4_ros2::ModeExecutorBase::DeactivateReason::Other);
                               goal_handle->canceled(UAV_result_status_);
                               return;
                             }

                             // (b) 從 PX4 Executor 讀取即時模擬器位置與速度 (NED)
                             const Eigen::Vector3f curr_pos_ned = _goto_executor->getCurrentPositionNed();
                             const Eigen::Vector3f curr_vel_ned = _goto_executor->getCurrentVelocityNed();

                             // (c) 轉換為 ROS 2 ENU 座標並填入 UAV_feedback_->trajectorypoint
                             auto &fb_pt = UAV_feedback_->trajectorypoint;
                             fb_pt.header.stamp = this->get_clock()->now();
                             fb_pt.header.frame_id = "map";

                             fb_pt.pose.position.x = curr_pos_ned.y();   // East  = NED_Y
                             fb_pt.pose.position.y = curr_pos_ned.x();   // North = NED_X
                             fb_pt.pose.position.z = -curr_pos_ned.z();  // Up    = -NED_Z

                             fb_pt.velocity.linear.x = curr_vel_ned.y();
                             fb_pt.velocity.linear.y = curr_vel_ned.x();
                             fb_pt.velocity.linear.z = -curr_vel_ned.z();

                             // (d) 發布 Feedback 給 Action Client
                             goal_handle->publish_feedback(UAV_feedback_);
                           });
  }

  // =========================================================================
  // 6. 啟動 PX4 Executor 狀態機 (非阻塞，立即返回並釋放 Thread)
  // =========================================================================
  std::shared_ptr<rclcpp::Time> last_cmd_time =
      std::make_shared<rclcpp::Time>(0, 0, this->get_clock()->get_clock_type());
  // 時間未到 start_time_ 前不動作
  _start_timer = this->create_timer(std::chrono::milliseconds(50), [this, last_cmd_time]() {
    // 確認PX4 已正式接管飛行
    if (_goto_executor->isInCharge()) {
      status_sub_.reset();
      _start_timer->cancel();
      return;
    }
    const rclcpp::Time now = this->now();
    if (now < start_time_) {
      return;
    }
    if (last_cmd_time->nanoseconds() == 0 || (now - *last_cmd_time).seconds() >= 1.0) {
      *last_cmd_time = now;
      PX4StartFlight();
    }
  });
}

void UAVNode::ExecuteArdupilotFlight(const std::shared_ptr<FlightGoalHandle> goal_handle) {
  RCLCPP_INFO(this->get_logger(), "[UAV %d] 開始執行 ArduPilot 飛行任務，總航點數: %d", UAV_ID_, Waypoint_num_);

  if (_feedback_timer) {
    _feedback_timer->cancel();
  }
  if (_start_timer) {
    _start_timer->cancel();
  }

  const std::vector<nav_msgs::msg::TrajectoryPoint> &Trajectory_points_plan = Trajectorys_UAV_flight_plan_->points;

  UAV_result_status_->waypoint_time_difference.clear();
  UAV_result_status_->waypoint_distance_difference.clear();
  UAV_result_status_->waypoint_time_difference.reserve(Waypoint_num_);
  UAV_result_status_->waypoint_distance_difference.reserve(Waypoint_num_);
  UAV_result_status_->trajectoryresult.points.resize(Waypoint_num_);

  // 1. 整理 ENU 航點清單
  auto ap_waypoints = std::make_shared<std::vector<ArdupilotWaypoint>>();
  ap_waypoints->reserve(Waypoint_num_);

  double prev_stamp_s = 0.0;
  for (uint16_t i = 0; i < Waypoint_num_; ++i) {
    const nav_msgs::msg::TrajectoryPoint &pt_enu = Trajectory_points_plan[i];
    ArdupilotWaypoint wp;
    wp.target_enu_m =
        Eigen::Vector3f(static_cast<float>(pt_enu.pose.position.x), static_cast<float>(pt_enu.pose.position.y),
                        static_cast<float>(pt_enu.pose.position.z));

    const double stamp_s =
        static_cast<double>(pt_enu.header.stamp.sec) + static_cast<double>(pt_enu.header.stamp.nanosec) * 1e-9;
    wp.desired_duration_s = static_cast<float>(std::max(stamp_s - prev_stamp_s, 0.5));
    prev_stamp_s = stamp_s;

    ap_waypoints->push_back(wp);
  }

  // 2. 註冊完成回呼，寫回與 PX4 相同格式的 Result
  ardupilot_controller_->setOnCompletedCallback(
      [this, goal_handle](bool success, const std::vector<ArdupilotTelemetryReport> &reports) {
        if (_feedback_timer) {
          _feedback_timer->cancel();
        }

        const size_t report_count = std::min(reports.size(), static_cast<size_t>(Waypoint_num_));
        for (size_t i = 0; i < report_count; ++i) {
          const auto &rep = reports[i];
          auto &res_pt = UAV_result_status_->trajectoryresult.points[i];

          res_pt.pose.position.x = rep.actual_position_enu_m.x();
          res_pt.pose.position.y = rep.actual_position_enu_m.y();
          res_pt.pose.position.z = rep.actual_position_enu_m.z();

          res_pt.velocity.linear.x = rep.actual_velocity_enu_m_s.x();
          res_pt.velocity.linear.y = rep.actual_velocity_enu_m_s.y();
          res_pt.velocity.linear.z = rep.actual_velocity_enu_m_s.z();

          const int32_t sec = static_cast<int32_t>(rep.actual_duration_s);
          const uint32_t nanosec = static_cast<uint32_t>((rep.actual_duration_s - sec) * 1e9);
          res_pt.header.stamp.sec = sec;
          res_pt.header.stamp.nanosec = nanosec;

          UAV_result_status_->waypoint_time_difference.push_back(static_cast<float>(rep.time_error_s));
          UAV_result_status_->waypoint_distance_difference.push_back(rep.position_error_norm_m);
        }

        const auto &time_diffs = UAV_result_status_->waypoint_time_difference;
        const double sum = std::transform_reduce(time_diffs.begin(), time_diffs.end(), 0.0, std::plus<>(),
                                                 [](double val) { return std::fabs(val); });
        UAV_result_status_->waypoint_time_difference_all =
            time_diffs.empty() ? 0.0 : (sum / static_cast<double>(time_diffs.size()));

        const auto &dist_diffs = UAV_result_status_->waypoint_distance_difference;
        const double sum2 = std::transform_reduce(dist_diffs.begin(), dist_diffs.end(), 0.0, std::plus<>(),
                                                  [](double val) { return std::fabs(val); });
        UAV_result_status_->waypoint_distance_difference_all =
            dist_diffs.empty() ? 0.0 : (sum2 / static_cast<double>(dist_diffs.size()));

        if (goal_handle->is_canceling()) {
          RCLCPP_WARN(this->get_logger(), "[UAV %d] ArduPilot 任務已取消，回傳目前累積結果", UAV_ID_);
          goal_handle->canceled(UAV_result_status_);
          return;
        }

        if (success) {
          RCLCPP_INFO(this->get_logger(), "[UAV %d] ArduPilot 抵達最後目標！任務成功，寫回 Result", UAV_ID_);
          goal_handle->succeed(UAV_result_status_);
        } else {
          RCLCPP_ERROR(this->get_logger(), "[UAV %d] ArduPilot 飛行異常中斷，回傳 Abort", UAV_ID_);
          goal_handle->abort(UAV_result_status_);
        }
      });

  // 3. 啟動 1Hz Feedback Timer
  if (enable_action_feedback_) {
    _feedback_timer = this->create_timer(
        std::chrono::milliseconds(1000),
        [this, goal_handle]() {
          if (goal_handle->is_canceling()) {
            ardupilot_controller_->stopMission();
            goal_handle->canceled(UAV_result_status_);
            return;
          }

          const Eigen::Vector3f curr_pos_enu = ardupilot_controller_->getCurrentPositionEnu();
          const Eigen::Vector3f curr_vel_enu = ardupilot_controller_->getCurrentVelocityEnu();

          auto &fb_pt = UAV_feedback_->trajectorypoint;
          fb_pt.header.stamp = this->get_clock()->now();
          fb_pt.header.frame_id = "map";

          fb_pt.pose.position.x = curr_pos_enu.x();
          fb_pt.pose.position.y = curr_pos_enu.y();
          fb_pt.pose.position.z = curr_pos_enu.z();

          fb_pt.velocity.linear.x = curr_vel_enu.x();
          fb_pt.velocity.linear.y = curr_vel_enu.y();
          fb_pt.velocity.linear.z = curr_vel_enu.z();

          goal_handle->publish_feedback(UAV_feedback_);
        },
        callback_group_MutuallyExclusive_);
  }

  // 4. 等待共同起飛時間戳 start_time_ 後觸發 ArduPilot 任務
  const float takeoff_alt = ap_waypoints->front().target_enu_m.z();
  _start_timer = this->create_timer(
      std::chrono::milliseconds(50),
      [this, ap_waypoints, takeoff_alt]() {
        if (this->now() < start_time_) {
          return;
        }
        _start_timer->cancel();
        // 判斷是否需要起飛
        const bool need_takeoff = !ardupilot_controller_->isAirborne();
        // 交由控制器接手後續飛行流程
        ardupilot_controller_->startMission(*ap_waypoints, takeoff_alt, need_takeoff);
      },
      callback_group_MutuallyExclusive_);
}

void UAVNode::PX4StartFlight() {
  px4_msgs::msg::VehicleCommand cmd{};
  cmd.timestamp = 0;                                                       // 使用Gazebo 模擬時間
  cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;  // 用來直接切換 PX4 的內部狀態機
  cmd.param1 = static_cast<float>(mode_id);
  cmd.param2 = 0.0f;
  cmd.param3 = 0.0f;

  // 因為 topic 已隔離在 /px4_1/... 下，target_system 設 0 (廣播) 可避免多機 ID
  // 不符被忽略
  cmd.target_system = 0;     // Broadcast 模式，已用namespace將通訊通道分開
  cmd.target_component = 1;  // 指定目標組件 ID 1代表飛控主程式本身。
  cmd.source_system = 1;     // 標示發送端（機載電腦或地面站）的系統與組件 ID，供
                             // PX4 回傳執行結果（VehicleCommandAck）時辨識來源。
  cmd.source_component = 1;
  cmd.from_external = true;  // 指令來自飛控外部（ROS 2 node）

  _vehicle_command_pub->publish(cmd);
  RCLCPP_INFO(this->get_logger(), "已發送切模式指令，等待 PX4 進入 onActivate()...");
}

RCLCPP_COMPONENTS_REGISTER_NODE(UAVNode)