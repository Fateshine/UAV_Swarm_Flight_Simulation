#pragma once

#include <cstddef>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <memory>
#include <sdf/Element.hh>
#include <string>
#include <vector>

namespace h380_plugins {

struct PowerModelParams {
  // Gazebo 模型與電池綁定設定
  std::string battery_name{"linear_battery"};
  std::string base_link_name{"base_link"};
  std::vector<std::string> rotor_joint_names{"rotor_0_joint", "rotor_1_joint",
                                             "rotor_2_joint", "rotor_3_joint"};
  double rotor_velocity_slowdown_sim{10.0};  // 須與 MulticopterMotorModel 一致
  double motor_constant_kf{
      8.54858e-6};  // 須與 MulticopterMotorModel 的 motorConstant 一致
  double idle_omega_threshold_rad_s{5.0};  // 低於此轉速視為上鎖停機

  // 環境參數
  double air_density_kg_m3{1.225};
  gz::math::Vector3d wind_world_m_s{0.0, 0.0, 0.0};

  // 旋翼幾何與氣動參數（預設對應 H380 搭配 9 吋雙葉槳）
  double rotor_radius_m{0.1143};  // 9 吋槳半徑 (4.5 in = 0.1143 m)
  int num_blades{2};
  double mean_chord_m{0.022};  // 葉片平均弦長 (m)
  double induced_power_factor_kappa{
      1.15};                             // 非理想誘導係數 (Leishman: 1.10~1.20)
  double profile_drag_coeff_cd0{0.015};  // 葉片型面阻力係數 delta
  double advance_ratio_coeff_kmu{4.65};  // 前飛型面阻力係數 (Leishman Ch.4)
  double rotor_inertia_kg_m2{3.5e-5};    // 單顆馬達轉子＋螺旋槳轉動慣量 J_r

  // 機體三軸等效寄生阻力面積 Cd * A（機體座標系，單位 m^2）
  // 若未來 Gazebo 另有掛載機身阻力插件，請將此向量改為 (0, 0, 0) 避免重複計算
  gz::math::Vector3d body_drag_area_m2{0.035, 0.035, 0.060};

  // 無刷馬達與電調參數（預設對應 380 軸距 3S 常見 2212/2216 920KV）
  double motor_kv_rpm_per_v{920.0};       // 馬達 KV 值
  double motor_resistance_ohm{0.12};      // 相間等效繞組電阻 R_m (Ohm)
  double motor_no_load_current_a{0.50};   // 空載電流 I_0 (A)
  double esc_resistance_ohm{0.02};        // 電調導通電阻 R_esc (Ohm)
  double esc_switching_efficiency{0.96};  // 電調 PWM 開關效率
  double esc_idle_power_w{0.4};           // 單顆電調待機功耗 (W)
  double avionics_power_w{12.0};  // 飛控、GPS、數傳等機載航電常態功耗 (W)

  // 旋翼角加速度低通濾波時間常數（抑制物理步數值雜訊）
  double omega_dot_lpf_tau_s{0.05};
};

class DynamicPowerLoadPlugin : public gz::sim::System,
                               public gz::sim::ISystemConfigure,
                               public gz::sim::ISystemPreUpdate,
                               public gz::sim::ISystemReset {
 public:
  DynamicPowerLoadPlugin() = default;
  ~DynamicPowerLoadPlugin() override = default;

  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &_eventMgr) override;

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override;

  void Reset(const gz::sim::UpdateInfo &_info,
             gz::sim::EntityComponentManager &_ecm) override;

 private:
  // 多機安全：向上追溯父實體確認電池屬於本無人機
  bool belongsToThisModel(gz::sim::Entity _entity,
                          const gz::sim::EntityComponentManager &_ecm) const;
  bool initBatteryConsumer(gz::sim::EntityComponentManager &_ecm);

  // 完整 3D 誘導速度求解（Glauert Newton-Raphson + Leishman VRS 四次式 + WBS）
  double solveInducedVelocity(double v_perp, double v_parallel,
                              double v_h) const;
  double solveGlauertNewton(double v_perp, double v_parallel, double v_h,
                            double initial_guess) const;

  // 單顆旋翼機械功率 -> 馬達/電調電功率轉換
  double computeRotorMechanicalPowerW(double thrust_n, double omega_eff_rad_s,
                                      double omega_dot_rad_s2, double v_perp,
                                      double v_parallel) const;
  double computeMotorEscElectricalPowerW(double mech_power_w,
                                         double omega_eff_rad_s) const;

  // 機體三軸寄生阻力計算（世界座標系）
  gz::math::Vector3d computeBodyDragForceWorld(
      const gz::math::Quaterniond &_q_world_from_body,
      const gz::math::Vector3d &_airspeed_world) const;

  PowerModelParams params_;
  double rotor_disk_area_m2_{0.0};
  double rotor_solidity_{0.0};
  double motor_kq_nm_per_a_{0.0};

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Link base_link_{gz::sim::kNullEntity};
  std::vector<gz::sim::Entity> rotor_joints_;

  bool battery_initialized_{false};
  gz::sim::Entity battery_entity_{gz::sim::kNullEntity};
  gz::sim::Entity consumer_entity_{gz::sim::kNullEntity};

  // 追蹤前一步有效轉速以計算慣性角加速度
  bool has_prev_state_{false};
  std::vector<double> prev_omega_eff_;
  std::vector<double> filtered_omega_dot_;
};

}  // namespace h380_plugins