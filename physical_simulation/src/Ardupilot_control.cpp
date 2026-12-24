#include "physical_simulation/Ardupilot_control.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <utility>

using namespace std::chrono_literals;

namespace {

constexpr uint8_t kCopterModeGuided = 4;                    // ArduCopter 中 GUIDED 模式的數值代碼
constexpr std::chrono::milliseconds kControlPeriod = 20ms;  // 主控制計時器週期 50 Hz 閉迴路速度更新

// 物理速度上限（請同步對齊 ArduPilot WPNAV_SPEED / WPNAV_SPEED_UP, DN）
constexpr float kPhysicalMaxHorizSpeed = 8.0f;   // 水平速度上限
constexpr float kPhysicalMaxVertUpSpeed = 2.5f;  // 垂直爬升速度上限 (m/s)
constexpr float kPhysicalMaxVertDnSpeed = 1.5f;  // 垂直下降速度上限 (m/s)

// 抵達判定與起飛門檻（請對齊 PX4_goto_mode.hpp 的 kPositionErrorThreshold）
constexpr float kPositionErrorThresholdM = 1.5f;  // 航點抵達判定半徑，小於此值即視為通過該航點
constexpr float kTakeoffAltToleranceM = 0.5f;     // 起飛完成容許誤差：高度達到 takeoff_alt - 0.5m 即切換至航點飛行
constexpr float kAirborneThresholdM = 1.0f;       // isAirborne() 判定門檻：相對 home 高度大於 1 公尺視為已在空中

// Yaw 轉向 P 控制參數（用於 face_direction_of_travel）
constexpr float kYawKp = 1.5f;
constexpr float kMaxYawRateRadS = 1.5f;

// 狀態與 Service 超時保護
constexpr double kReadyTimeoutSec = 60.0;   // 等待 ArduPilot SITL 姿態與 Pre-arm 通過的總超時上限
constexpr double kStateTimeoutSec = 30.0;   // 切模式 / 解鎖 / 起飛各單一狀態的最大停留超時
constexpr double kRequestRetrySec = 0.5;    // Service 被拒或失敗後的重試間隔
constexpr double kRequestTimeoutSec = 5.0;  // 單次非同步 Service 請求沒有回應的逾時重試門檻

float wrapPi(float angle_rad) {
  while (angle_rad > static_cast<float>(M_PI)) {
    angle_rad -= static_cast<float>(2.0 * M_PI);
  }
  while (angle_rad < static_cast<float>(-M_PI)) {
    angle_rad += static_cast<float>(2.0 * M_PI);
  }
  return angle_rad;
}
}  // namespace

ArdupilotController::ArdupilotController(rclcpp::Node &node, uint16_t uav_id, const std::string &ap_prefix,
                                         rclcpp::CallbackGroup::SharedPtr cb_group, const std::string &battery_topic)
    : node_(node),
      uav_id_(uav_id),
      ap_prefix_(ap_prefix),
      cb_group_(std::move(cb_group)),
      state_enter_time_(0, 0, node.get_clock()->get_clock_type()),     // 初始化為模擬時間
      last_request_time_(0, 0, node.get_clock()->get_clock_type()),    // 初始化為模擬時間
      segment_start_time_(0, 0, node.get_clock()->get_clock_type()) {  // 初始化為模擬時間
  if (!cb_group_) {
    cb_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }

  // 對接外部 micro-ROS Agent 與 ros_gz_bridge，停用 Intra-Process 避免跨程序
  // 因為通訊對象在外部程序停用避免 QoS 衝突
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  // 從 Ardupilot 獲得 ENU 位置
  pose_sub_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
      ap_prefix_ + "/pose/filtered", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { this->poseCb(msg); }, sub_opts);

  // 從 Ardupilot 獲得 ENU 瞬時線速度
  twist_sub_ = node_.create_subscription<geometry_msgs::msg::TwistStamped>(
      ap_prefix_ + "/twist/filtered", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { this->twistCb(msg); }, sub_opts);

  // 訂閱經 ros_gz_bridge 橋接的 Gazebo 電池狀態（與 MyGotoMode 一致）
  const std::string resolved_battery_topic =
      battery_topic.empty() ? ("/model/H380_" + std::to_string(uav_id_) + "/battery/linear_battery/state")
                            : battery_topic;
  battery_sub_ = node_.create_subscription<sensor_msgs::msg::BatteryState>(
      resolved_battery_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) { this->batteryCb(msg); }, sub_opts);

  rclcpp::PublisherOptions pub_opts;
  pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  // 發布三軸線速度與 Yaw 角速度給Ardupilot
  cmd_vel_pub_ = node_.create_publisher<geometry_msgs::msg::TwistStamped>(ap_prefix_ + "/cmd_vel", 10, pub_opts);

  const rclcpp::ServicesQoS srv_qos = rclcpp::ServicesQoS();
  // 輪詢起飛前檢查是否通過
  prearm_client_ = node_.create_client<std_srvs::srv::Trigger>(ap_prefix_ + "/prearm_check", srv_qos, cb_group_);
  // 請求切換模式
  mode_client_ = node_.create_client<ardupilot_msgs::srv::ModeSwitch>(ap_prefix_ + "/mode_switch", srv_qos, cb_group_);
  // 馬達解鎖
  arm_client_ = node_.create_client<ardupilot_msgs::srv::ArmMotors>(ap_prefix_ + "/arm_motors", srv_qos, cb_group_);
  // 下發起飛目標高度
  takeoff_client_ =
      node_.create_client<ardupilot_msgs::srv::Takeoff>(ap_prefix_ + "/experimental/takeoff", srv_qos, cb_group_);
  // 建立 20 ms 的 timer_ 綁定 onTimer()
  timer_ = node_.create_timer(kControlPeriod, std::bind(&ArdupilotController::onTimer, this), cb_group_);
  // 先暫停，等外部明確啟動監控或任務才開啟
  timer_->cancel();

  // 需要寫出 CSV 遙測檔時可解除註解
  fileOpen();

  RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArdupilotController 初始化完成 (prefix: %s, 50Hz 速度閉迴路)", uav_id_,
              ap_prefix_.c_str());
}

ArdupilotController::~ArdupilotController() {
  if (timer_) {
    timer_->cancel();
  }
}

void ArdupilotController::startConnectionMonitor(ReadyCallback on_ready_cb) {
  std::lock_guard<std::mutex> lock(mtx_);
  on_ready_cb_ = std::move(on_ready_cb);
  is_ready_ = false;
  has_home_ = false;
  transitionToLocked(ArdupilotState::WAIT_READY);
  // 啟動 50 Hz 狀態機開始輪詢連線
  timer_->reset();
  RCLCPP_INFO(node_.get_logger(), "[UAV %u] 開始等待 ArduPilot SITL 本地姿態與起飛前檢查...", uav_id_);
}

void ArdupilotController::setOnCompletedCallback(CompletedCallback on_completed_cb) {
  std::lock_guard<std::mutex> lock(mtx_);
  on_completed_cb_ = std::move(on_completed_cb);
}

void ArdupilotController::startMission(const std::vector<ArdupilotWaypoint> &waypoints, float takeoff_alt_m,
                                       bool need_takeoff) {
  CompletedCallback fail_cb;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    waypoints_ = waypoints;

    // 第 0 點時間戳防呆（與 PX4 相同） 若第 0 點的 desired_duration_s > 15s
    // 且距離小於 100m（防止上層誤把絕對時間戳或過長等待時間塞進 WP #0），會以 3
    // m/s 估算並夾在 [1.5, 10.0] 秒之間
    if (!waypoints_.empty()) {
      const float wp0_dist_m = waypoints_[0].target_enu_m.norm();
      if (waypoints_[0].desired_duration_s > 15.0f && wp0_dist_m < 100.0f) {
        waypoints_[0].desired_duration_s = std::clamp(wp0_dist_m / 3.0f, 1.5f, 10.0f);
      }
    }

    // --------------重置任務狀態--------------------
    telemetry_reports_.clear();
    telemetry_reports_.reserve(waypoints_.size());
    takeoff_alt_m_ = takeoff_alt_m;
    need_takeoff_ = need_takeoff;
    current_wp_idx_ = 0;
    segment_initialized_ = false;
    // 檢查航點是否為空
    if (waypoints_.empty()) {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot startMission 收到空航點清單", uav_id_);
      state_ = ArdupilotState::FAILED;
      timer_->cancel();
      fail_cb = on_completed_cb_;
    } else if (!has_home_) {
      RCLCPP_ERROR(node_.get_logger(), "[UAV %u] 尚未鎖定 ArduPilot Home 座標，無法啟動任務", uav_id_);
      state_ = ArdupilotState::FAILED;
      timer_->cancel();
      fail_cb = on_completed_cb_;
    } else {
      if (need_takeoff_) {
        // 在地面：走完整切模式 → 解鎖 → 起飛流程
        transitionToLocked(ArdupilotState::SET_MODE_GUIDED);
      } else {
        // 已在空中續飛：直接進 FLYING_WAYPOINTS
        transitionToLocked(ArdupilotState::FLYING_WAYPOINTS);
      }
      timer_->reset();
      RCLCPP_INFO(node_.get_logger(),
                  "[UAV %u] ArduPilot 速度閉迴路任務啟動 (航點數=%zu, 起飛=%.1fm, "
                  "need_takeoff=%s)",
                  uav_id_, waypoints_.size(), takeoff_alt_m_, need_takeoff_ ? "true" : "false");
    }
  }

  if (fail_cb) {
    fail_cb(false, {});
  }
}

void ArdupilotController::stopMission() {
  std::lock_guard<std::mutex> lock(mtx_);
  if (state_ == ArdupilotState::FLYING_WAYPOINTS) {
    publishZeroVelocityLocked(node_.now());
  }
  pending_request_ = false;
  segment_initialized_ = false;
  if (timer_) {
    timer_->cancel();
  }
  state_ = is_ready_ ? ArdupilotState::READY_IDLE : ArdupilotState::DISCONNECTED;
}

Eigen::Vector3f ArdupilotController::getCurrentPositionEnu() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return getRelativePositionEnuLocked();
}

Eigen::Vector3f ArdupilotController::getCurrentVelocityEnu() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return cur_vel_enu_;
}

const std::vector<ArdupilotTelemetryReport> &ArdupilotController::getTelemetryReports() const {
  return telemetry_reports_;
}

ArdupilotState ArdupilotController::state() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return state_;
}

bool ArdupilotController::isReady() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return is_ready_;
}

bool ArdupilotController::isAirborne() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return has_home_ && (cur_pos_enu_.z() - home_pos_enu_.z()) > kAirborneThresholdM;
}

void ArdupilotController::poseCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);
  cur_pos_enu_.x() = static_cast<float>(msg->pose.position.x);
  cur_pos_enu_.y() = static_cast<float>(msg->pose.position.y);
  cur_pos_enu_.z() = static_cast<float>(msg->pose.position.z);
  // 將姿態四元數轉換成 ENU 座標系下的偏航角 Yaw
  const double qx = msg->pose.orientation.x;
  const double qy = msg->pose.orientation.y;
  const double qz = msg->pose.orientation.z;
  const double qw = msg->pose.orientation.w;
  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  cur_yaw_enu_rad_ = static_cast<float>(std::atan2(siny_cosp, cosy_cosp));

  has_pose_ = true;
}

void ArdupilotController::twistCb(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mtx_);
  cur_vel_enu_.x() = static_cast<float>(msg->twist.linear.x);
  cur_vel_enu_.y() = static_cast<float>(msg->twist.linear.y);
  cur_vel_enu_.z() = static_cast<float>(msg->twist.linear.z);
}

void ArdupilotController::batteryCb(const sensor_msgs::msg::BatteryState::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(battery_mtx_);

  bool valid_v = false;
  bool valid_a = false;

  if (std::isfinite(msg->voltage)) {
    battery_voltage_v_ = msg->voltage;
    valid_v = true;
  }
  if (std::isfinite(msg->current)) {
    // Gazebo 放電電流為負值，取絕對值顯示實際放電電流 (A)
    battery_current_a_ = std::fabs(msg->current);
    valid_a = true;
  }
  // 電壓與電流都有效時累加數值
  if (valid_v && valid_a) {
    seg_voltage_sum_v_ += static_cast<double>(battery_voltage_v_);
    seg_current_sum_a_ += static_cast<double>(battery_current_a_);
    seg_battery_samples_++;  // 取樣數增加
  }
  // 優先使用 charge / capacity 計算剩餘百分比（夾在 0~100%），並由
  // (capacity - charge) * 1000 算出累計消耗 mAh。
  if (std::isfinite(msg->capacity) && msg->capacity > 0.0f && std::isfinite(msg->charge) && msg->charge >= 0.0f) {
    battery_remaining_pct_ = std::clamp((msg->charge / msg->capacity) * 100.0f, 0.0f, 100.0f);
    battery_discharged_mah_ = std::max(0.0f, (msg->capacity - msg->charge) * 1000.0f);
  }
  // 若 capacity/charge 無效，退而讀取 msg->percentage（相容 0~1 與 0~100
  // 兩種慣例）。
  else if (std::isfinite(msg->percentage) && msg->percentage >= 0.0f) {
    battery_remaining_pct_ = (msg->percentage <= 1.0f) ? (msg->percentage * 100.0f) : msg->percentage;
  }
}

void ArdupilotController::transitionToLocked(ArdupilotState next_state) {
  state_ = next_state;  // 切換 state_
  pending_request_ = false;
  state_enter_time_ = node_.now();  // 記下進入新狀態的時間
  last_request_time_ = rclcpp::Time(0, 0,
                                    node_.get_clock()->get_clock_type());  // 歸零（讓新狀態立刻就能發出第一次
                                                                           // Service 請求，不必等 0.5 秒）
}

bool ArdupilotController::allServicesReadyLocked() const {
  return prearm_client_->service_is_ready() && mode_client_->service_is_ready() && arm_client_->service_is_ready() &&
         takeoff_client_->service_is_ready();
}

Eigen::Vector3f ArdupilotController::getRelativePositionEnuLocked() const {
  // 若尚未鎖定 Home 回傳零向量，否則回傳 cur_pos_enu_ - home_pos_enu_
  if (!has_home_) {
    return Eigen::Vector3f::Zero();
  }
  return cur_pos_enu_ - home_pos_enu_;
}

void ArdupilotController::onTimer() {
  CompletedCallback completed_cb;
  std::vector<ArdupilotTelemetryReport> reports_copy;
  bool completed_ok = false;

  {
    std::lock_guard<std::mutex> lock(mtx_);
    const rclcpp::Time now = node_.now();

    // 等 /clock 開始推進後才起算超時，避免 use_sim_time 初始 0 造成瞬間假超時
    if (state_enter_time_.nanoseconds() == 0 && now.nanoseconds() > 0) {
      state_enter_time_ = now;
    }
    // 統一處理異常終止
    std::function<void(const char *)> failMission = [&](const char *reason) {
      RCLCPP_ERROR(node_.get_logger(), "[UAV %u] ArduPilot 任務失敗: %s", uav_id_, reason);
      // 若在飛行中先發零速度
      if (state_ == ArdupilotState::FLYING_WAYPOINTS) {
        publishZeroVelocityLocked(now);
      }
      state_ = ArdupilotState::FAILED;
      pending_request_ = false;
      timer_->cancel();
      completed_cb = on_completed_cb_;
      reports_copy = telemetry_reports_;
      completed_ok = false;
    };
    // WAIT_READY 超過 60 秒
    if (state_ == ArdupilotState::WAIT_READY && state_enter_time_.nanoseconds() > 0 &&
        (now - state_enter_time_).seconds() > kReadyTimeoutSec) {
      RCLCPP_FATAL(node_.get_logger(), "[UAV %u] 等待 ArduPilot SITL 就緒超時 (%.0fs)！", uav_id_, kReadyTimeoutSec);
      state_ = ArdupilotState::DISCONNECTED;
      pending_request_ = false;
      timer_->cancel();
      return;
    }
    // SET_MODE_GUIDED / ARMING / TAKEOFF_CMD / WAIT_TAKEOFF 任一狀態超過 30 秒
    // → 呼叫 failMission 防止單機狀態機與上層 ROS 2 Action 永遠卡死
    if (state_ == ArdupilotState::SET_MODE_GUIDED || state_ == ArdupilotState::ARMING ||
        state_ == ArdupilotState::TAKEOFF_CMD || state_ == ArdupilotState::WAIT_TAKEOFF) {
      if (state_enter_time_.nanoseconds() > 0 && (now - state_enter_time_).seconds() > kStateTimeoutSec) {
        failMission("飛控狀態切換或起飛超時");
      }
    }
    // 任一 pending_request_ 發出後超過 5 秒還沒收到回覆 → 印 WARN 並把
    // pending_request_ 重置為 false，允許下個週期重發
    if (pending_request_ && last_request_time_.nanoseconds() > 0 &&
        (now - last_request_time_).seconds() > kRequestTimeoutSec) {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot Service 回應超時，準備重試...", uav_id_);
      pending_request_ = false;
    }

    switch (state_) {
      case ArdupilotState::DISCONNECTED:
      case ArdupilotState::READY_IDLE:
      case ArdupilotState::COMPLETED:
      case ArdupilotState::FAILED:
        timer_->cancel();
        break;

      case ArdupilotState::WAIT_READY:
        // 等收到/pose/filtered
        if (!has_pose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000, "[UAV %u] 等待 %s/pose/filtered ...",
                               uav_id_, ap_prefix_.c_str());
          break;
        }
        // 等4個 Service就緒
        if (!allServicesReadyLocked()) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000,
                               "[UAV %u] 等待 ArduPilot DDS Services 就緒...", uav_id_);
          break;
        }
        // 每 0.5s 呼叫 prearm_check
        if (!pending_request_ &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendPrearmCheck();
        }
        break;
      // 每 0.5s 呼叫 mode_switch(4) ──► ARMING
      case ArdupilotState::SET_MODE_GUIDED:
        if (!pending_request_ && mode_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendModeSwitch(kCopterModeGuided);
        }
        break;
      // 每 0.5s 呼叫 arm_motors(true)    ──► TAKEOFF_CMD
      case ArdupilotState::ARMING:
        if (!pending_request_ && arm_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendArmMotors(true);
        }
        break;
      // 每 0.5s 呼叫 takeoff(alt) ──► WAIT_TAKEOFF
      case ArdupilotState::TAKEOFF_CMD:
        if (!pending_request_ && takeoff_client_->service_is_ready() &&
            (last_request_time_.nanoseconds() == 0 || (now - last_request_time_).seconds() >= kRequestRetrySec)) {
          pending_request_ = true;
          last_request_time_ = now;
          sendTakeoff(takeoff_alt_m_);
        }
        break;
      // 檢查到達起飛高度 ──► FLYING_WAYPOINTS
      case ArdupilotState::WAIT_TAKEOFF:
        if ((cur_pos_enu_.z() - home_pos_enu_.z()) >= (takeoff_alt_m_ - kTakeoffAltToleranceM)) {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 起飛完成，切換為速度閉迴路追蹤 (%zu 個航點)", uav_id_,
                      waypoints_.size());
          segment_initialized_ = false;
          transitionToLocked(ArdupilotState::FLYING_WAYPOINTS);
        }
        break;

      case ArdupilotState::FLYING_WAYPOINTS: {
        // 若 current_wp_idx_ >=
        // waypoints_.size()（邊界保護），直接煞停並結束任務。
        if (current_wp_idx_ >= waypoints_.size()) {
          publishZeroVelocityLocked(now);
          state_ = ArdupilotState::COMPLETED;
          timer_->cancel();
          completed_cb = on_completed_cb_;
          reports_copy = telemetry_reports_;
          completed_ok = true;
          break;
        }
        // 每切換到新航點的第一個 tick，呼叫 initCurrentSegmentLocked(now)
        // 記錄起點與起始時間。
        if (!segment_initialized_) {
          initCurrentSegmentLocked(now);
          segment_initialized_ = true;
        }

        const ArdupilotWaypoint &wp = waypoints_[current_wp_idx_];
        const Eigen::Vector3f current_rel_enu = getRelativePositionEnuLocked();
        const Eigen::Vector3f pos_err_enu = wp.target_enu_m - current_rel_enu;
        const Eigen::Vector2f horiz_vec = pos_err_enu.head<2>();
        const float horiz_dist_m = horiz_vec.norm();
        const float cur_dist_3d = pos_err_enu.norm();

        const Eigen::Vector3f seg_vec = wp.target_enu_m - segment_start_pos_enu_;
        const float seg_len = seg_vec.norm();
        const Eigen::Vector3f seg_dir =
            (seg_len > 1e-3f) ? Eigen::Vector3f(seg_vec / seg_len) : Eigen::Vector3f(0.0f, 0.0f, 0.0f);

        const float desired_duration_s = std::max(wp.desired_duration_s, 0.2f);
        const float elapsed_s = static_cast<float>((now - segment_start_time_).seconds());
        const bool is_final_waypoint = (current_wp_idx_ == waypoints_.size() - 1);

        // 1. 時間參數化參考點 + 前饋速度 + 位置回饋（消除 1/remaining_time
        // 暴衝與彎道側偏）
        const float alpha = std::clamp(elapsed_s / desired_duration_s, 0.0f, 1.0f);
        const Eigen::Vector3f ref_pos_enu = segment_start_pos_enu_ + alpha * seg_vec;
        const Eigen::Vector3f track_err_enu = ref_pos_enu - current_rel_enu;

        Eigen::Vector3f vel_ff_enu = Eigen::Vector3f::Zero();
        if (elapsed_s <= desired_duration_s) {
          vel_ff_enu = seg_vec / desired_duration_s;
        } else if (!is_final_waypoint && pos_err_enu.dot(seg_dir) > 0.0f) {
          // 中間航點微幅超時且尚未越過目標時（如 WP #1
          // 從靜止起步），維持適度前饋； 一旦越過目標 (dot <= 0)
          // 立即撤除前饋，改由純位置回饋平順拉回
          vel_ff_enu = (seg_vec / desired_duration_s) * 0.6f;
        }

        constexpr float kTrackKpXY = 2.0f;  // s^-1
        constexpr float kTrackKpZ = 2.5f;   // s^-1

        Eigen::Vector3f vel_cmd_enu;
        vel_cmd_enu.x() = vel_ff_enu.x() + kTrackKpXY * track_err_enu.x();
        vel_cmd_enu.y() = vel_ff_enu.y() + kTrackKpXY * track_err_enu.y();
        vel_cmd_enu.z() = vel_ff_enu.z() + kTrackKpZ * track_err_enu.z();

        // 僅最後一點套用煞車包絡線，平順減速停在終點
        if (is_final_waypoint) {
          constexpr float kFinalBrakeAccelXY = 4.0f;
          constexpr float kFinalBrakeAccelZ = 2.5f;
          constexpr float kFinalApproachKp = 1.8f;

          const float brake_v_xy = std::min(kFinalApproachKp * horiz_dist_m,
                                            std::sqrt(2.0f * kFinalBrakeAccelXY * std::max(horiz_dist_m, 0.0f)));
          const float cmd_xy_norm = vel_cmd_enu.head<2>().norm();
          if (cmd_xy_norm > brake_v_xy && cmd_xy_norm > 1e-3f) {
            vel_cmd_enu.head<2>() *= (brake_v_xy / cmd_xy_norm);
          }

          const float abs_z = std::fabs(pos_err_enu.z());
          const float brake_v_z = std::min(kFinalApproachKp * abs_z, std::sqrt(2.0f * kFinalBrakeAccelZ * abs_z));
          vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -brake_v_z, brake_v_z);
        }

        // 物理速度限幅
        const float horiz_cmd_speed = vel_cmd_enu.head<2>().norm();
        if (horiz_cmd_speed > kPhysicalMaxHorizSpeed) {
          vel_cmd_enu.head<2>() *= (kPhysicalMaxHorizSpeed / horiz_cmd_speed);
        }
        vel_cmd_enu.z() = std::clamp(vel_cmd_enu.z(), -kPhysicalMaxVertDnSpeed, kPhysicalMaxVertUpSpeed);

        // 2. 機頭朝向 (Yaw 角速度 P 控制)
        float yaw_rate_rad_s = 0.0f;
        if (wp.face_direction_of_travel && horiz_dist_m >= 1.5f) {
          const float target_yaw_enu = std::atan2(horiz_vec.y(), horiz_vec.x());
          const float yaw_err = wrapPi(target_yaw_enu - cur_yaw_enu_rad_);
          yaw_rate_rad_s = std::clamp(kYawKp * yaw_err, -kMaxYawRateRadS, kMaxYawRateRadS);
        }

        publishVelocityMapLocked(vel_cmd_enu, yaw_rate_rad_s, now);

        // 3. 抵達判定：使用 [prev_rel_enu_, current_rel_enu]
        // 線段到目標的最近距離
        float min_dist_to_target = cur_dist_3d;
        if (has_prev_rel_enu_) {
          const Eigen::Vector3f step = current_rel_enu - prev_rel_enu_;
          const float step_len_sq = step.squaredNorm();
          if (step_len_sq > 1e-6f) {
            const float t = std::clamp((wp.target_enu_m - prev_rel_enu_).dot(step) / step_len_sq, 0.0f, 1.0f);
            const Eigen::Vector3f closest_pt = prev_rel_enu_ + t * step;
            min_dist_to_target = std::min(min_dist_to_target, (wp.target_enu_m - closest_pt).norm());
          }
        }
        prev_rel_enu_ = current_rel_enu;
        has_prev_rel_enu_ = true;

        if (min_dist_to_target < kPositionErrorThresholdM) {
          ArdupilotTelemetryReport rep = recordReportLocked(current_wp_idx_, wp.target_enu_m, now);
          telemetry_reports_.push_back(rep);

          ++current_wp_idx_;
          segment_initialized_ = false;

          if (current_wp_idx_ >= waypoints_.size()) {
            publishZeroVelocityLocked(now);
            RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 所有航點飛行完成", uav_id_);
            state_ = ArdupilotState::COMPLETED;
            timer_->cancel();
            completed_cb = on_completed_cb_;
            reports_copy = telemetry_reports_;
            completed_ok = true;
          }
        }
        break;
      }
    }
  }

  if (completed_cb) {
    completed_cb(completed_ok, reports_copy);
  }
}

void ArdupilotController::initCurrentSegmentLocked(const rclcpp::Time &now) {
  // 記下本航段起始相對位置
  segment_start_pos_enu_ = getRelativePositionEnuLocked();
  // 記下本航段起始時間
  segment_start_time_ = now;
  has_prev_rel_enu_ = false;
  // 歸零電池資訊
  {
    std::lock_guard<std::mutex> lock(battery_mtx_);
    seg_voltage_sum_v_ = 0.0;
    seg_current_sum_a_ = 0.0;
    seg_battery_samples_ = 0;
    seg_start_discharged_mah_ = battery_discharged_mah_;  // 記下本段開始時的累計耗電量
  }

  // 依航段水平/垂直距離除以 desired_duration_s 算出理論名義速度
  const ArdupilotWaypoint &wp = waypoints_[current_wp_idx_];
  const Eigen::Vector3f delta = wp.target_enu_m - segment_start_pos_enu_;
  const float horiz_dist_m = delta.head<2>().norm();
  const float vert_dist_m = std::fabs(delta.z());
  const float duration_s = std::max(wp.desired_duration_s, 0.2f);

  max_horiz_vel_nominal_m_s_ = std::clamp(horiz_dist_m / duration_s, 0.0f, kPhysicalMaxHorizSpeed);
  const float max_vert_limit = (delta.z() >= 0.0f) ? kPhysicalMaxVertUpSpeed : kPhysicalMaxVertDnSpeed;
  max_vert_vel_nominal_m_s_ = std::clamp(vert_dist_m / duration_s, 0.0f, max_vert_limit);
}

void ArdupilotController::publishVelocityMapLocked(const Eigen::Vector3f &vel_enu, float yaw_rate_rad_s,
                                                   const rclcpp::Time &now) {
  // 直接以大地座標 ENU ("map") 送出，由 AP_DDS 轉為 NED
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = "map";
  msg.twist.linear.x = vel_enu.x();
  msg.twist.linear.y = vel_enu.y();
  msg.twist.linear.z = vel_enu.z();
  msg.twist.angular.z = yaw_rate_rad_s;
  cmd_vel_pub_->publish(msg);
}

void ArdupilotController::publishZeroVelocityLocked(const rclcpp::Time &now) {
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = "map";
  cmd_vel_pub_->publish(msg);
}

ArdupilotTelemetryReport ArdupilotController::recordReportLocked(size_t wp_index, const Eigen::Vector3f &target_enu,
                                                                 const rclcpp::Time &now) {
  ArdupilotTelemetryReport report;
  report.waypoint_index = wp_index;
  report.target_position_enu_m = target_enu;
  report.actual_position_enu_m = getRelativePositionEnuLocked();
  report.position_error_enu_m = report.actual_position_enu_m - target_enu;
  report.position_error_norm_m = report.position_error_enu_m.norm();
  report.actual_velocity_enu_m_s = cur_vel_enu_;
  report.actual_speed_norm_m_s = cur_vel_enu_.norm();
  report.configured_max_horiz_speed_m_s = max_horiz_vel_nominal_m_s_;
  report.desired_duration_s = waypoints_[wp_index].desired_duration_s;
  report.actual_duration_s = (now - segment_start_time_).seconds();
  report.time_error_s = report.actual_duration_s - report.desired_duration_s;

  {
    std::lock_guard<std::mutex> lock(battery_mtx_);
    report.battery_remaining_pct = battery_remaining_pct_;
    report.battery_discharged_mah = battery_discharged_mah_;
    report.segment_discharged_mah = std::max(0.0f, battery_discharged_mah_ - seg_start_discharged_mah_);
    if (seg_battery_samples_ > 0) {
      report.battery_voltage_v = static_cast<float>(seg_voltage_sum_v_ / static_cast<double>(seg_battery_samples_));
      report.battery_current_a = static_cast<float>(seg_current_sum_a_ / static_cast<double>(seg_battery_samples_));
    } else {
      report.battery_voltage_v = battery_voltage_v_;
      report.battery_current_a = battery_current_a_;
    }
  }

  // RCLCPP_INFO(node_.get_logger(),
  //             "\n================ [UAV %u | 路徑點 #%zu 抵達遙測結算報告] "
  //             "================\n"
  //             "  指定目標位置 (ENU) : [%.3f, %.3f, %.3f] m\n"
  //             "  實際抵達位置 (ENU) : [%.3f, %.3f, %.3f] m\n"
  //             "  各軸位置誤差 (XYZ) : [%.3f, %.3f, %.3f] m (總歐氏誤差: %.3f m)\n"
  //             "  抵達瞬間速度 (ENU) : [%.3f, %.3f, %.3f] m/s (合速度: %.3f m/s)\n"
  //             "  期望抵達時間       : %.2f s (目標速度: %.2f m/s)\n"
  //             "  實際飛行時間       : %.2f s (時間誤差: %+.2f s)\n"
  //             "  航段電池統計       : 剩餘 %.1f%% | 平均 %.2f V, %.2f A | 本段耗 "
  //             "%.1f mAh (累計 %.1f mAh)\n"
  //             "========================================================================"
  //             "==",
  //             uav_id_, report.waypoint_index, report.target_position_enu_m.x(), report.target_position_enu_m.y(),
  //             report.target_position_enu_m.z(), report.actual_position_enu_m.x(), report.actual_position_enu_m.y(),
  //             report.actual_position_enu_m.z(), report.position_error_enu_m.x(), report.position_error_enu_m.y(),
  //             report.position_error_enu_m.z(), report.position_error_norm_m, report.actual_velocity_enu_m_s.x(),
  //             report.actual_velocity_enu_m_s.y(), report.actual_velocity_enu_m_s.z(), report.actual_speed_norm_m_s,
  //             report.desired_duration_s, report.configured_max_horiz_speed_m_s, report.actual_duration_s,
  //             report.time_error_s, report.battery_remaining_pct, report.battery_voltage_v, report.battery_current_a,
  //             report.segment_discharged_mah, report.battery_discharged_mah);

  if (telemetry_csv_.is_open()) {
    telemetry_csv_ << report.waypoint_index << ',' << std::fixed << std::setprecision(3)
                   << report.target_position_enu_m.y() << ',' << report.target_position_enu_m.x() << ','
                   << -report.target_position_enu_m.z() << ',' << report.actual_position_enu_m.y() << ','
                   << report.actual_position_enu_m.x() << ',' << -report.actual_position_enu_m.z() << ','
                   << report.position_error_enu_m.x() << ',' << report.position_error_enu_m.y() << ','
                   << report.position_error_enu_m.z() << ',' << report.position_error_norm_m << ','
                   << report.actual_velocity_enu_m_s.x() << ',' << report.actual_velocity_enu_m_s.y() << ','
                   << report.actual_velocity_enu_m_s.z() << ',' << report.actual_speed_norm_m_s << ','
                   << std::setprecision(2) << report.desired_duration_s << ',' << report.configured_max_horiz_speed_m_s
                   << ',' << report.actual_duration_s << ',' << report.time_error_s << ','
                   << report.battery_remaining_pct << ',' << report.battery_voltage_v << ',' << report.battery_current_a
                   << ',' << report.segment_discharged_mah << ',' << report.battery_discharged_mah << '\n';
    telemetry_csv_.flush();
  }

  return report;
}

void ArdupilotController::sendPrearmCheck() {
  std::shared_ptr<std_srvs::srv::Trigger_Request> req = std::make_shared<std_srvs::srv::Trigger::Request>();
  prearm_client_->async_send_request(req, [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
    ReadyCallback ready_cb;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      pending_request_ = false;
      if (state_ != ArdupilotState::WAIT_READY) {
        return;
      }
      const std::shared_ptr<std_srvs::srv::Trigger_Response> res = fut.get();
      // 收到起飛前檢查成功且確認已收到姿態 has_pose_後，在此刻把當前位置鎖定為 home_pos_enu_（確保 EKF
      // 已收斂才抓原點）
      if (res->success) {
        if (!has_pose_) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                               "[UAV %u] Pre-arm 通過但尚未收到 /pose/filtered，持續等待...", uav_id_);
          return;
        }
        // 在 EKF 與 Pre-arm 雙雙就緒時才鎖定地面 Home
        home_pos_enu_ = cur_pos_enu_;
        has_home_ = true;
        is_ready_ = true;
        state_ = ArdupilotState::READY_IDLE;
        timer_->cancel();
        RCLCPP_INFO(node_.get_logger(), "[UAV %u] EKF/Pre-arm 就緒，鎖定 Home (ENU): [%.2f, %.2f, %.2f]", uav_id_,
                    home_pos_enu_.x(), home_pos_enu_.y(), home_pos_enu_.z());
        ready_cb = on_ready_cb_;
      } else {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000, "[UAV %u] 等待 ArduPilot pre-arm: %s",
                             uav_id_, res->message.c_str());
      }
    }
    // 呼叫 ready_cb() 通知 UAVNode 廣播 /swarm/uav_ready
    if (ready_cb) {
      ready_cb();
    }
  });
}

void ArdupilotController::sendModeSwitch(uint8_t mode) {
  std::shared_ptr<ardupilot_msgs::srv::ModeSwitch_Request> req =
      std::make_shared<ardupilot_msgs::srv::ModeSwitch::Request>();
  req->mode = mode;
  mode_client_->async_send_request(req, [this,
                                         mode](rclcpp::Client<ardupilot_msgs::srv::ModeSwitch>::SharedFuture fut) {
    std::lock_guard<std::mutex> lock(mtx_);
    pending_request_ = false;
    if (state_ != ArdupilotState::SET_MODE_GUIDED) {
      return;
    }
    const std::shared_ptr<ardupilot_msgs::srv::ModeSwitch_Response> res = fut.get();
    // 當切換模式成功或目前模式已經是目標模式
    if (res->status || res->curr_mode == mode) {
      RCLCPP_INFO(node_.get_logger(), "[UAV %u] 已切換至 GUIDED 模式", uav_id_);
      transitionToLocked(ArdupilotState::ARMING);
    } else {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] 切換 GUIDED 失敗 (curr_mode=%u)，重試中...", uav_id_, res->curr_mode);
    }
  });
}

void ArdupilotController::sendArmMotors(bool arm) {
  std::shared_ptr<ardupilot_msgs::srv::ArmMotors_Request> req =
      std::make_shared<ardupilot_msgs::srv::ArmMotors::Request>();
  req->arm = arm;
  arm_client_->async_send_request(req, [this](rclcpp::Client<ardupilot_msgs::srv::ArmMotors>::SharedFuture fut) {
    std::lock_guard<std::mutex> lock(mtx_);
    pending_request_ = false;
    if (state_ != ArdupilotState::ARMING) {
      return;
    }
    if (fut.get()->result) {
      RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 馬達解鎖成功", uav_id_);
      transitionToLocked(ArdupilotState::TAKEOFF_CMD);
    } else {
      RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot 解鎖被拒，重試中...", uav_id_);
    }
  });
}

void ArdupilotController::sendTakeoff(float alt_m) {
  std::shared_ptr<ardupilot_msgs::srv::Takeoff_Request> req = std::make_shared<ardupilot_msgs::srv::Takeoff::Request>();
  req->alt = alt_m;
  takeoff_client_->async_send_request(
      req, [this, alt_m](rclcpp::Client<ardupilot_msgs::srv::Takeoff>::SharedFuture fut) {
        std::lock_guard<std::mutex> lock(mtx_);
        pending_request_ = false;
        if (state_ != ArdupilotState::TAKEOFF_CMD) {
          return;
        }
        if (fut.get()->status) {
          RCLCPP_INFO(node_.get_logger(), "[UAV %u] ArduPilot 起飛指令已接受 (目標高度 %.1fm)", uav_id_, alt_m);
          transitionToLocked(ArdupilotState::WAIT_TAKEOFF);
        } else {
          RCLCPP_WARN(node_.get_logger(), "[UAV %u] ArduPilot 起飛指令被拒，重試中...", uav_id_);
        }
      });
}

void ArdupilotController::fileOpen() {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories("telemetry_logs", ec);

  const std::string csv_path = "telemetry_logs/ap_uav_" + std::to_string(uav_id_) + ".csv";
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