#include "physical_simulation/Dynamic_power_load_plugin.hpp"

#include <algorithm>
#include <cmath>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/BatteryPowerLoad.hh>
#include <gz/sim/components/BatterySoC.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>

namespace h380_plugins {

// 限制本CPP才能存取
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;

// 接收 SDF 節點指標 _sdf、標籤名稱 _name 與預設值 _default
template <typename T>
T readSdfParam(const std::shared_ptr<const sdf::Element> &_sdf,
               const std::string &_name, const T &_default) {
  // 確認 _sdf 非空且 SDF 內確實寫了該標籤，若是就依型別 T 解析並回傳該標籤數值
  if (_sdf && _sdf->HasElement(_name)) {
    return _sdf->Get<T>(_name);
  }
  return _default;
}
}  // namespace

// Gazebo 生成每個無人機模型時僅呼叫一次
// 傳入該模型實體 _entity、外掛的 SDF 區塊 _sdf 與實體元件管理器 _ecm
void DynamicPowerLoadPlugin::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager & /*_eventMgr*/) {
  model_ = gz::sim::Model(_entity);
  // 確認此外掛確實掛在模型層級
  if (!model_.Valid(_ecm)) {
    gzerr << "[DynamicPowerLoadPlugin] 必須掛載在 <model> 標籤底下。\n";
    return;
  }

  // 1. 讀取所有 SDF 可調物理參數
  params_.battery_name =
      readSdfParam(_sdf, "battery_name", params_.battery_name);
  params_.base_link_name =
      readSdfParam(_sdf, "base_link_name", params_.base_link_name);
  params_.rotor_velocity_slowdown_sim = readSdfParam(
      _sdf, "rotor_velocity_slowdown_sim", params_.rotor_velocity_slowdown_sim);
  params_.motor_constant_kf =
      readSdfParam(_sdf, "motor_constant_kf", params_.motor_constant_kf);
  params_.idle_omega_threshold_rad_s = readSdfParam(
      _sdf, "idle_omega_threshold_rad_s", params_.idle_omega_threshold_rad_s);

  params_.air_density_kg_m3 =
      readSdfParam(_sdf, "air_density", params_.air_density_kg_m3);
  params_.wind_world_m_s =
      readSdfParam(_sdf, "wind_world", params_.wind_world_m_s);

  params_.rotor_radius_m =
      readSdfParam(_sdf, "rotor_radius", params_.rotor_radius_m);
  params_.num_blades = readSdfParam(_sdf, "num_blades", params_.num_blades);
  params_.mean_chord_m = readSdfParam(_sdf, "mean_chord", params_.mean_chord_m);
  params_.induced_power_factor_kappa = readSdfParam(
      _sdf, "induced_power_factor", params_.induced_power_factor_kappa);
  params_.profile_drag_coeff_cd0 =
      readSdfParam(_sdf, "profile_drag_coeff", params_.profile_drag_coeff_cd0);
  params_.advance_ratio_coeff_kmu = readSdfParam(
      _sdf, "advance_ratio_coeff", params_.advance_ratio_coeff_kmu);
  params_.rotor_inertia_kg_m2 =
      readSdfParam(_sdf, "rotor_inertia", params_.rotor_inertia_kg_m2);

  params_.body_drag_area_m2 =
      readSdfParam(_sdf, "body_drag_area", params_.body_drag_area_m2);

  params_.motor_kv_rpm_per_v =
      readSdfParam(_sdf, "motor_kv", params_.motor_kv_rpm_per_v);
  params_.motor_resistance_ohm =
      readSdfParam(_sdf, "motor_resistance", params_.motor_resistance_ohm);
  params_.motor_no_load_current_a = readSdfParam(
      _sdf, "motor_no_load_current", params_.motor_no_load_current_a);
  params_.esc_resistance_ohm =
      readSdfParam(_sdf, "esc_resistance", params_.esc_resistance_ohm);
  params_.esc_switching_efficiency = readSdfParam(
      _sdf, "esc_switching_efficiency", params_.esc_switching_efficiency);
  params_.esc_idle_power_w =
      readSdfParam(_sdf, "esc_idle_power", params_.esc_idle_power_w);
  params_.avionics_power_w =
      readSdfParam(_sdf, "avionics_power", params_.avionics_power_w);
  params_.omega_dot_lpf_tau_s =
      readSdfParam(_sdf, "omega_dot_lpf_tau", params_.omega_dot_lpf_tau_s);

  // 若 SDF 有自行指定多個 rotor_joint 標籤，則清空預設的 4 顆旋翼名稱清單
  if (_sdf && _sdf->HasElement("rotor_joint")) {
    params_.rotor_joint_names.clear();
    auto elem = _sdf->FindElement("rotor_joint");
    while (elem) {
      params_.rotor_joint_names.push_back(elem->Get<std::string>());
      elem = elem->GetNextElement("rotor_joint");
    }
  }

  // 2. 預計算常數
  // 預先計算單顆旋翼槳盤面積 A_r = pi R^2，避免每個物理步重算。
  rotor_disk_area_m2_ = kPi * params_.rotor_radius_m * params_.rotor_radius_m;
  // 預先計算旋翼實度（Solidity）s = N_b c / pi
  // R，代表葉片總面積占槳盤面積的比例。
  rotor_solidity_ =
      (static_cast<double>(params_.num_blades) * params_.mean_chord_m) /
      (kPi * params_.rotor_radius_m);
  // 由馬達 K_v（RPM/V）換算轉矩常數與反電動勢常數
  // K_Q = K_E = 30 / (pi * KV) [N*m/A 或 V*s/rad]
  motor_kq_nm_per_a_ = 30.0 / (kPi * std::max(params_.motor_kv_rpm_per_v, 1.0));

  // 3. 綁定 base_link 並啟用世界線速度與姿態追蹤
  // 依名稱尋找 base_link 實體；若找不到，自動退回該模型的標準主
  // link（CanonicalLink）。
  gz::sim::Entity base_link_entity =
      model_.LinkByName(_ecm, params_.base_link_name);
  if (base_link_entity == gz::sim::kNullEntity) {
    base_link_entity = model_.CanonicalLink(_ecm);
  }
  // 將找到的 link 包裝為 gz::sim::Link，並呼叫 EnableVelocityChecks(_ecm,
  // true)，在 Gazebo Harmonic
  // 中必須明確開啟此旗標，物理引擎才會在每步把世界線速度寫入 ECM 供外掛讀取
  base_link_ = gz::sim::Link(base_link_entity);
  if (base_link_.Valid(_ecm)) {
    base_link_.EnableVelocityChecks(_ecm, true);
  } else {
    gzerr << "[DynamicPowerLoadPlugin] 找不到 base_link ["
          << params_.base_link_name << "]。\n";
  }

  // 4. 綁定所有旋翼關節並確保建立 JointVelocity 元件
  // 清空並走訪所有旋翼關節名稱：呼叫 JointByName
  // 取得關節實體，找不到的印警告並跳過
  rotor_joints_.clear();
  for (const auto &joint_name : params_.rotor_joint_names) {
    const gz::sim::Entity j_ent = model_.JointByName(_ecm, joint_name);
    if (j_ent == gz::sim::kNullEntity) {
      gzwarn << "[DynamicPowerLoadPlugin] 模型 [" << model_.Name(_ecm)
             << "] 找不到旋翼關節 [" << joint_name << "]，已略過。\n";
      continue;
    }
    // 若該關節尚未建立 JointVelocity
    // 元件，主動建立一個空元件通知物理引擎每步填入即時轉速，再把實體
    // ID 存入 rotor_joints_
    if (!_ecm.Component<gz::sim::components::JointVelocity>(j_ent)) {
      _ecm.CreateComponent(j_ent, gz::sim::components::JointVelocity());
    }
    rotor_joints_.push_back(j_ent);
  }

  // 依實際找到的旋翼數量配置「前一步有效轉速」與「濾波後角加速度」陣列並歸零，將
  // has_prev_state_ 設為 false（標記尚未有歷史資料）。
  prev_omega_eff_.assign(rotor_joints_.size(), 0.0);
  filtered_omega_dot_.assign(rotor_joints_.size(), 0.0);
  has_prev_state_ = false;

  // 印出初始化成功資訊
  gzmsg << "[DynamicPowerLoadPlugin] 已為模型 [" << model_.Name(_ecm)
        << "] 初始化，偵測到 " << rotor_joints_.size()
        << " 顆旋翼，槳盤面積=" << rotor_disk_area_m2_
        << " m^2，實度 s=" << rotor_solidity_ << "\n";
}

// 模擬重置時的狀態清理
void DynamicPowerLoadPlugin::Reset(const gz::sim::UpdateInfo & /*_info*/,
                                   gz::sim::EntityComponentManager &_ecm) {
  // 清空歷史轉速與濾波後角加速度，並重設
  // has_prev_state_，防止重置後第一幀差分出極大角加速度尖峰。
  std::fill(prev_omega_eff_.begin(), prev_omega_eff_.end(), 0.0);
  std::fill(filtered_omega_dot_.begin(), filtered_omega_dot_.end(), 0.0);
  has_prev_state_ = false;

  // 若電池實體已建立，從 ECM 取出其 BatteryPowerLoad
  // 元件指標；若指標有效，把負載重設回基礎航電功耗 avionics_power_w，並呼叫
  // _ecm.SetChanged 通知 Gazebo 該元件資料已更新。
  if (battery_initialized_) {
    auto *load_comp =
        _ecm.Component<gz::sim::components::BatteryPowerLoad>(consumer_entity_);
    if (load_comp) {
      load_comp->Data().batteryPowerLoad = params_.avionics_power_w;
      _ecm.SetChanged(consumer_entity_,
                      gz::sim::components::BatteryPowerLoad::typeId,
                      gz::sim::ComponentState::PeriodicChange);
    }
  }
}

// 每物理步核心功耗計算迴圈
void DynamicPowerLoadPlugin::PreUpdate(const gz::sim::UpdateInfo &_info,
                                       gz::sim::EntityComponentManager &_ecm) {
  if (_info.paused) {
    return;
  }

  // 延遲至首次 PreUpdate 綁定電池，避免與 LinearBatteryPlugin::Configure
  // 產生載入順序競態
  if (!battery_initialized_) {
    if (!initBatteryConsumer(_ecm)) {
      return;
    }
    battery_initialized_ = true;
  }

  const double dt_s = std::chrono::duration<double>(_info.dt).count();
  if (dt_s <= 0.0) {
    return;
  }

  // 1. 讀取 Gazebo 各旋翼即時角速度（乘回 rotorVelocitySlowdownSim 還原真實
  // rad/s）
  const std::size_t n_rotors = rotor_joints_.size();
  std::vector<double> omega_sim(n_rotors, 0.0);
  double sum_omega_sq = 0.0;
  double max_omega = 0.0;

  for (std::size_t i = 0; i < n_rotors; ++i) {
    const auto *vel_comp =
        _ecm.Component<gz::sim::components::JointVelocity>(rotor_joints_[i]);
    if (vel_comp && !vel_comp->Data().empty()) {
      const double real_omega =
          std::abs(vel_comp->Data()[0]) * params_.rotor_velocity_slowdown_sim;
      omega_sim[i] = real_omega;
      sum_omega_sq += real_omega * real_omega;
      max_omega = std::max(max_omega, real_omega);
    }
  }

  // 預設僅消耗機載航電與電調待機功耗
  double total_power_w =
      params_.avionics_power_w +
      static_cast<double>(n_rotors) * params_.esc_idle_power_w;

  // 若馬達正在運轉，執行完整氣動＋機電損耗計算
  if (max_omega > params_.idle_omega_threshold_rad_s &&
      sum_omega_sq > kEpsilon && base_link_.Valid(_ecm)) {
    const auto pose_opt = base_link_.WorldPose(_ecm);
    const auto vel_opt = base_link_.WorldLinearVelocity(_ecm);

    const gz::math::Quaterniond q_wb =
        pose_opt ? pose_opt->Rot() : gz::math::Quaterniond::Identity;
    const gz::math::Vector3d vel_world =
        vel_opt ? *vel_opt : gz::math::Vector3d::Zero;

    // 2. 相對空速與機身三軸寄生阻力（彌補 Gazebo 缺少機身空阻的 Sim-to-Real
    // 落差）
    const gz::math::Vector3d airspeed_world =
        vel_world - params_.wind_world_m_s;
    const gz::math::Vector3d drag_force_world =
        computeBodyDragForceWorld(q_wb, airspeed_world);

    // 3. 合成實機等效推力向量：T_real = T_sim * b_z - F_drag
    //    (地面怠速時 T_sim 很小且 F_drag=0，不會錯誤產生 mg 假負載；
    //     高速前飛時自動補上克服機身空阻所需的額外推力與前傾角)
    const double thrust_sim_total = params_.motor_constant_kf * sum_omega_sq;
    const gz::math::Vector3d body_z_world =
        q_wb.RotateVector(gz::math::Vector3d::UnitZ);
    const gz::math::Vector3d thrust_real_vec =
        body_z_world * thrust_sim_total - drag_force_world;
    const double thrust_real_total = thrust_real_vec.Length();

    if (thrust_real_total > kEpsilon) {
      const gz::math::Vector3d thrust_axis =
          thrust_real_vec / thrust_real_total;

      // 沿實機推力軸分解空速：
      //   v_perp > 0 代表軸向爬升或前傾進氣（空氣自上方穿入槳盤）
      //   v_perp < 0 代表下降（空氣自下方反吹槳盤）
      const double v_perp = airspeed_world.Dot(thrust_axis);
      const gz::math::Vector3d v_parallel_vec =
          airspeed_world - thrust_axis * v_perp;
      const double v_parallel = v_parallel_vec.Length();

      const double lpf_alpha =
          dt_s / (std::max(params_.omega_dot_lpf_tau_s, 1e-4) + dt_s);

      double propulsion_power_w = 0.0;
      for (std::size_t i = 0; i < n_rotors; ++i) {
        // 依 Gazebo 實際轉速平方比例分配推力，保留姿態控制差速造成的額外銅損
        const double share = (omega_sim[i] * omega_sim[i]) / sum_omega_sq;
        const double thrust_i = thrust_real_total * share;

        // 實機對應轉速：無風阻時等於 omega_sim[i]；高速前飛時依總推力等比提高
        const double omega_eff_i =
            std::sqrt(std::max(0.0, thrust_i / params_.motor_constant_kf));

        // 計算低通濾波後的轉子角加速度（用於轉動慣量暫態功耗）
        double omega_dot_i = 0.0;
        if (has_prev_state_) {
          const double raw_dot = (omega_eff_i - prev_omega_eff_[i]) / dt_s;
          filtered_omega_dot_[i] +=
              lpf_alpha * (raw_dot - filtered_omega_dot_[i]);
          omega_dot_i = filtered_omega_dot_[i];
        }
        prev_omega_eff_[i] = omega_eff_i;

        // 4. 單槳機械軸功率（誘導＋軸向爬升/寄生阻力＋葉素型面阻力＋慣量）
        const double mech_power_i = computeRotorMechanicalPowerW(
            thrust_i, omega_eff_i, omega_dot_i, v_perp, v_parallel);

        // 5. 無刷馬達＋電調機電損耗
        propulsion_power_w +=
            computeMotorEscElectricalPowerW(mech_power_i, omega_eff_i);
      }

      has_prev_state_ = true;
      total_power_w = params_.avionics_power_w + propulsion_power_w;
    }
  } else {
    // 停機狀態重置角速度歷史，避免重新起飛瞬間產生虛假角加速度尖峰
    std::fill(prev_omega_eff_.begin(), prev_omega_eff_.end(), 0.0);
    std::fill(filtered_omega_dot_.begin(), filtered_omega_dot_.end(), 0.0);
    has_prev_state_ = false;
  }

  // 6. 將動態總瓦數即時回寫至 ECM 的 BatteryPowerLoad 元件
  auto *load_comp =
      _ecm.Component<gz::sim::components::BatteryPowerLoad>(consumer_entity_);
  if (load_comp) {
    load_comp->Data().batteryPowerLoad = total_power_w;
    _ecm.SetChanged(consumer_entity_,
                    gz::sim::components::BatteryPowerLoad::typeId,
                    gz::sim::ComponentState::PeriodicChange);
  }
}

bool DynamicPowerLoadPlugin::belongsToThisModel(
    gz::sim::Entity _entity,
    const gz::sim::EntityComponentManager &_ecm) const {
  gz::sim::Entity cur = _entity;
  while (cur != gz::sim::kNullEntity) {
    if (cur == model_.Entity()) {
      return true;
    }
    cur = _ecm.ParentEntity(cur);
  }
  return false;
}

bool DynamicPowerLoadPlugin::initBatteryConsumer(
    gz::sim::EntityComponentManager &_ecm) {
  gz::sim::Entity found_battery = gz::sim::kNullEntity;

  _ecm.Each<gz::sim::components::BatterySoC, gz::sim::components::Name>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::BatterySoC * /*_soc*/,
          const gz::sim::components::Name *_name) -> bool {
        if (_name->Data() == params_.battery_name &&
            belongsToThisModel(_entity, _ecm)) {
          found_battery = _entity;
          return false;  // 找到本機專屬電池即中止搜尋
        }
        return true;
      });

  if (found_battery == gz::sim::kNullEntity) {
    return false;
  }

  battery_entity_ = found_battery;
  consumer_entity_ = _ecm.CreateEntity();
  const gz::sim::components::BatteryPowerLoadInfo info{
      battery_entity_, params_.avionics_power_w};
  _ecm.CreateComponent(consumer_entity_,
                       gz::sim::components::BatteryPowerLoad(info));
  _ecm.SetParentEntity(consumer_entity_, battery_entity_);

  gzmsg << "[DynamicPowerLoadPlugin] 模型 [" << model_.Name(_ecm)
        << "] 已成功綁定電池實體 [" << params_.battery_name
        << "] (Entity=" << battery_entity_ << ")。\n";
  return true;
}

gz::math::Vector3d DynamicPowerLoadPlugin::computeBodyDragForceWorld(
    const gz::math::Quaterniond &_q_world_from_body,
    const gz::math::Vector3d &_airspeed_world) const {
  const gz::math::Vector3d v_body =
      _q_world_from_body.RotateVectorReverse(_airspeed_world);
  const double half_rho = 0.5 * params_.air_density_kg_m3;

  const gz::math::Vector3d f_drag_body(
      -half_rho * params_.body_drag_area_m2.X() * std::abs(v_body.X()) *
          v_body.X(),
      -half_rho * params_.body_drag_area_m2.Y() * std::abs(v_body.Y()) *
          v_body.Y(),
      -half_rho * params_.body_drag_area_m2.Z() * std::abs(v_body.Z()) *
          v_body.Z());

  return _q_world_from_body.RotateVector(f_drag_body);
}

double DynamicPowerLoadPlugin::solveGlauertNewton(double v_perp,
                                                  double v_parallel, double v_h,
                                                  double initial_guess) const {
  const double vh_sq = v_h * v_h;
  const double v_par_sq = v_parallel * v_parallel;
  double v_i = std::max(initial_guess, 1e-4);

  for (int iter = 0; iter < 15; ++iter) {
    const double u = v_perp + v_i;
    const double s = std::sqrt(v_par_sq + u * u);
    if (s < kEpsilon) {
      break;
    }
    const double f = v_i * s - vh_sq;
    const double df = s + (v_i * u) / s;
    if (std::abs(df) < kEpsilon) {
      break;
    }
    const double step = f / df;
    v_i = std::max(0.0, v_i - step);
    if (std::abs(step) < 1e-7) {
      break;
    }
  }
  return v_i;
}

double DynamicPowerLoadPlugin::solveInducedVelocity(double v_perp,
                                                    double v_parallel,
                                                    double v_h) const {
  if (v_h <= 1e-6) {
    return 0.0;
  }

  // 情況 1：懸停、爬升或前傾進氣（v_perp >= 0）— 嚴格單調，Newton-Raphson
  // 全域收斂
  if (v_perp >= 0.0) {
    const double guess =
        v_h * v_h /
        std::sqrt(v_parallel * v_parallel + (v_perp + v_h) * (v_perp + v_h));
    return solveGlauertNewton(v_perp, v_parallel, v_h, guess);
  }

  // 情況 2：下降且具有足夠前飛速度（v_parallel >= 0.8 v_h）
  // 前飛氣流吹散渦環，Glauert 方程在整個下降區皆單調有唯一正解
  constexpr double kForwardBlendLimit = 0.8;
  const double v_par_ratio = v_parallel / v_h;
  if (v_par_ratio >= kForwardBlendLimit) {
    const double guess =
        v_h * v_h / std::sqrt(v_parallel * v_parallel + v_h * v_h);
    return solveGlauertNewton(v_perp, v_parallel, v_h, guess);
  }

  // 情況 3：高速垂直下降（風車制動區 Windmill Brake State, v_perp <= -2 v_h）
  const double x = v_perp / v_h;  // x < 0
  if (x <= -2.0) {
    const double disc = std::max(0.0, 0.25 * x * x - 1.0);
    const double vi_axial = v_h * (-0.5 * x - std::sqrt(disc));
    if (v_par_ratio <= 1e-3) {
      return std::max(0.0, vi_axial);
    }
    const double vi_boundary =
        solveGlauertNewton(v_perp, kForwardBlendLimit * v_h, v_h, 0.5 * v_h);
    const double w = v_par_ratio / kForwardBlendLimit;
    return std::max(0.0, (1.0 - w) * vi_axial + w * vi_boundary);
  }

  // 情況 4：渦環狀態與紊流尾流區（VRS / TWS, -2 < v_perp / v_h < 0）
  // 採用 Leishman (2006) Eq. 2.114 實驗四次多項式擬合，並隨前飛速度平滑過渡至
  // Glauert
  const double x2 = x * x;
  const double x3 = x2 * x;
  const double x4 = x2 * x2;
  const double vi_vrs =
      v_h * (1.0 - 1.125 * x - 1.372 * x2 - 1.718 * x3 - 0.655 * x4);

  if (v_par_ratio <= 1e-3) {
    return std::max(0.0, vi_vrs);
  }

  const double vi_boundary =
      solveGlauertNewton(v_perp, kForwardBlendLimit * v_h, v_h, 0.8 * v_h);
  const double w = v_par_ratio / kForwardBlendLimit;
  return std::max(0.0, (1.0 - w) * vi_vrs + w * vi_boundary);
}

double DynamicPowerLoadPlugin::computeRotorMechanicalPowerW(
    double thrust_n, double omega_eff_rad_s, double omega_dot_rad_s2,
    double v_perp, double v_parallel) const {
  if (thrust_n <= kEpsilon || omega_eff_rad_s <= kEpsilon) {
    return 0.0;
  }

  // 1. 誘導功率 ＋ 軸向爬升與寄生阻力總功
  //    因 T_real 已涵蓋 -F_drag，故 T_i * v_perp
  //    嚴格包含爬升位能與機身阻力功，不重複加計
  const double v_h = std::sqrt(
      thrust_n / (2.0 * params_.air_density_kg_m3 * rotor_disk_area_m2_));
  const double v_i = solveInducedVelocity(v_perp, v_parallel, v_h);
  // 固定螺距無再生煞車電調無法在下降時將氣動功回充電池，故下限截斷於 0
  const double p_induced_and_axial = std::max(
      0.0, thrust_n * (params_.induced_power_factor_kappa * v_i + v_perp));

  // 2. 葉素型面阻力功率（Leishman Ch.4 / Zeng et al. 2019）
  const double u_tip = omega_eff_rad_s * params_.rotor_radius_m;
  const double mu = v_parallel / std::max(u_tip, 1e-3);
  const double p_profile = (params_.profile_drag_coeff_cd0 / 8.0) *
                           params_.air_density_kg_m3 * rotor_solidity_ *
                           rotor_disk_area_m2_ * (u_tip * u_tip * u_tip) *
                           (1.0 + params_.advance_ratio_coeff_kmu * mu * mu);

  // 3. 旋翼轉動慣量暫態加減速功率（急加速拉轉速時耗能，減速不回饋電池）
  const double p_inertia =
      params_.rotor_inertia_kg_m2 * omega_eff_rad_s * omega_dot_rad_s2;

  return std::max(0.0, p_induced_and_axial + p_profile + p_inertia);
}

double DynamicPowerLoadPlugin::computeMotorEscElectricalPowerW(
    double mech_power_w, double omega_eff_rad_s) const {
  if (omega_eff_rad_s <= params_.idle_omega_threshold_rad_s) {
    return params_.esc_idle_power_w;
  }

  // Drela (2007) / Bangura & Mahony (2017) 一階直流無刷馬達模型
  const double shaft_torque_nm = mech_power_w / omega_eff_rad_s;
  const double motor_current_a =
      (shaft_torque_nm / motor_kq_nm_per_a_) + params_.motor_no_load_current_a;

  // V_m = K_E * omega + I_m * R_m；P_m = V_m *
  // I_m（自動包含機械功、鐵損與銅損）
  const double motor_voltage_v = motor_kq_nm_per_a_ * omega_eff_rad_s +
                                 motor_current_a * params_.motor_resistance_ohm;
  const double motor_elec_power_w = motor_voltage_v * motor_current_a;

  // 電調 MOSFET 導通損耗 (I^2 * R_esc) ＋ PWM 開關效率損耗 ＋ 電調待機功耗
  const double esc_conduction_loss_w =
      motor_current_a * motor_current_a * params_.esc_resistance_ohm;
  const double esc_eff = std::clamp(params_.esc_switching_efficiency, 0.5, 1.0);

  return ((motor_elec_power_w + esc_conduction_loss_w) / esc_eff) +
         params_.esc_idle_power_w;
}

}  // namespace h380_plugins

GZ_ADD_PLUGIN(h380_plugins::DynamicPowerLoadPlugin, gz::sim::System,
              h380_plugins::DynamicPowerLoadPlugin::ISystemConfigure,
              h380_plugins::DynamicPowerLoadPlugin::ISystemPreUpdate,
              h380_plugins::DynamicPowerLoadPlugin::ISystemReset)