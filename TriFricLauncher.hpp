#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 三轮 G4 摩擦轮 + M2006 拨弹盘发射控制模块（含卡弹检测回拨与发弹估算）/ Tri-wheel G4 friction + M2006 trigger launcher module with jam backoff and shot estimation
depends:
- SCNU-Vanguard/G4FricMotor@same-or-dev
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/CMD@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "CMD.hpp"
#include "G4FricMotor.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief TriFricLauncher 配置参数。
 *        Configuration parameters for TriFricLauncher.
 */
struct TriFricLauncherParam
{
  LibXR::PID<float>::Param pid_trig_speed = {
      .k = 1.0f,
      .p = 0.008f,
      .i = 0.0128f,
      .d = 0.0f,
      .i_limit = 4.6875f,
      .out_limit = 0.9f,
      .cycle = false};  ///< 拨弹电机速度环 PID Trigger speed PID
  LibXR::PID<float>::Param pid_trig_angle = {
      .k = 1.0f,
      .p = 10.0f,
      .i = 0.0f,
      .d = 0.0f,
      .i_limit = 0.0f,
      .out_limit = 12.0f,
      .cycle = false};  ///< 卡弹回拨角度环 PID Jam backoff angle PID

  float fric_target_rpm = 6000.0f;  ///< 摩擦轮目标转速 (RPM) Friction wheel target RPM
  uint32_t fric_ready_ms =
      2500U;  ///< 摩擦轮起转就绪等待时间 (ms) Friction spin-up ready time (ms)
  float trig_reduction_ratio = 36.0f;  ///< 拨弹盘减速比 Trigger gear reduction ratio
  uint8_t bullets_per_rev = 8U;  ///< 拨盘每转供弹数 Bullets per trigger wheel revolution
  float manual_shots_per_sec = 8.0f;  ///< 手操连发射频 (发/秒) Manual fire rate (shots/s)
  float auto_shots_per_sec = 6.0f;  ///< 自瞄连发射频 (发/秒) Auto-aim fire rate (shots/s)
  float fire_rate_ramp =
      10.0f;  ///< 射频斜坡加速度 (发/秒²) Fire-rate slew ramp (shots/s^2)

  float stop_brake_curr_norm =
      0.3f;  ///< 停火主动制动电流上限 [-1,1] Stop brake current limit [-1,1]
  float stop_release_rotor_rpm =
      36.0f;  ///< 释放制动转子转速阈值 (RPM) Stop brake release rotor RPM

  float jam_curr_norm_threshold =
      0.88f;  ///< 卡弹归一化电流阈值 Jam normalized current threshold
  float jam_torque_threshold = 0.027f;  ///< 卡弹力矩阈值 (N·m) Jam torque threshold (N·m)
  uint32_t jam_confirm_ms = 300U;   ///< 卡弹确认延时 (ms) Jam confirmation window (ms)
  uint32_t jam_process_ms = 1000U;  ///< 回拨超时保护 (ms) Jam backoff timeout (ms)
  float jam_motion_reset_rad = 0.314159f;  ///< 卡弹监控位置重置门限 (rad) Motion
                                           ///< threshold resetting jam timer (rad)
  float jam_back_angle_rad =
      0.261799f;  ///< 输出端回拨角度 (rad) Output-shaft backoff angle (rad)
  float jam_arrive_rad =
      0.5f;  ///< 转子回拨到位判定窗口 (rad) Rotor arrival tolerance for backoff (rad)

  const char* launcher_cmd_topic =
      "launcher_cmd";  ///< 订阅发射控制指令 Topic Subscribed launcher command topic
  const char* neck_ext_topic =
      "neck_extended";  ///< 订阅脖子伸出就绪 Topic Subscribed neck-extended topic
  const char* bullet_count_topic =
      "launcher_bullet_count";  ///< 发布估算发弹数 Topic Published estimated shot count
                                ///< topic

  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::MEDIUM;  ///< 控制线程优先级 Control thread priority
};

/**
 * @brief 三轮 G4 摩擦轮与 M2006 拨弹盘发射控制模块（5 ms 控制周期）。
 *        Tri-wheel G4 friction + M2006 trigger launcher module (5 ms control loop).
 *
 * @note 离线、RELAX 模式或缩头时强制停转并锁存拨弹开关释放；摩擦轮须三路均反馈 0xA5
 *       且达到就绪时间后方允许供弹。射频选择遵循 CMD::FireMode：当 fire_mode 为
 *       CMD::FireMode::AI，或 fire_mode 为 CMD::FireMode::DEFAULT 且控制模式为
 *       CMD::Mode::CMD_AUTO_CTRL 时采用 auto_shots_per_sec，否则采用
 *       manual_shots_per_sec。
 *       Disables firing while offline, in RELAX mode, or with the neck retracted,
 *       latching a trigger-release interlock; requires all 3 G4 ESCs reporting 0xA5 and
 *       spun up before feeding. Fire rate follows CMD::FireMode: auto_shots_per_sec
 *       when fire_mode is CMD::FireMode::AI, or CMD::FireMode::DEFAULT in
 *       CMD::Mode::CMD_AUTO_CTRL; manual_shots_per_sec otherwise.
 */
class TriFricLauncher
{
 public:
  /// 模块参数结构体别名 Module parameter struct alias
  using Param = TriFricLauncherParam;

  /**
   * @brief 发射机构工作模式。
   *        Launcher operating modes.
   */
  enum class Mode : uint8_t
  {
    RELAX = 0,  ///< 失能放松：摩擦轮停转，拨弹盘放松 Relax: stop friction wheels and
                ///< relax trigger
    STOP = 1,   ///< 停火准备：摩擦轮起转，拨弹盘停住 Stop: spin friction wheels up, hold
                ///< trigger stopped
    CONTINUOUS = 2,  ///< 允许连发：响应手操或自瞄供弹请求 Continuous: respond to manual
                     ///< or AI fire requests
  };

  /**
   * @brief 构造 TriFricLauncher，绑定事件并创建 5 ms 控制线程。
   *        Construct TriFricLauncher, bind mode/CMD events, and spawn the 5 ms control
   *        thread.
   *
   * @param fric G4 三轮摩擦轮驱动引用。
   *             G4 friction motor driver reference.
   * @param motor_trig M2006 拨弹电机引用。
   *                   M2006 trigger motor reference.
   * @param cmd 指令仲裁模块引用。
   *            CMD arbitration module reference.
   * @param task_stack_depth 控制线程栈深度 (bytes)。
   *                         Control thread stack depth (bytes).
   * @param param 发射模块参数配置。
   *              Launcher parameter configuration.
   */
  TriFricLauncher(G4FricMotor& fric, Motor& motor_trig, CMD& cmd,
                  uint32_t task_stack_depth = 2048U, const Param& param = Param{})
      : fric_(fric),
        motor_trig_(motor_trig),
        cmd_(cmd),
        param_(param),
        pid_trig_speed_(param.pid_trig_speed),
        pid_trig_angle_(param.pid_trig_angle),
        topic_bullet_count_(LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic))
  {
    auto lost_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, TriFricLauncher* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          self->SetMode(Mode::RELAX);
        },
        this);

    auto mode_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, TriFricLauncher* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          self->SetMode(static_cast<Mode>(event_id));
        },
        this);

    // 遥控断联或重连边沿均切入 RELAX，防止残留模式直接起转摩擦轮或拨弹
    // Force Mode::RELAX on both RC loss and reconnect edges to prevent unintended spin-up
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_cb);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, lost_cb);

    // 绑定 EventBinder 模式事件：RELAX / STOP / CONTINUOUS
    // Register EventBinder mode transitions: RELAX / STOP / CONTINUOUS
    launcher_event_.Register(static_cast<uint32_t>(Mode::RELAX), mode_cb);
    launcher_event_.Register(static_cast<uint32_t>(Mode::STOP), mode_cb);
    launcher_event_.Register(static_cast<uint32_t>(Mode::CONTINUOUS), mode_cb);

    thread_.Create(this, ThreadFunc, "TriFricLauncher", task_stack_depth,
                   param_.thread_priority);
  }

  /**
   * @brief 获取模式事件端口（供 EventBinder 绑定）。
   *        Get the launcher mode event port for EventBinder.
   *
   * @return 发射模式事件对象引用。
   *         Reference to the launcher mode Event object.
   */
  LibXR::Event& GetEvent() { return launcher_event_; }

  /**
   * @brief 设置发射机构目标模式。
   *        Set the target launcher operating mode.
   *
   * @param mode 目标模式。
   *             Target operating mode.
   */
  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    requested_mode_ = mode;
  }

  /**
   * @brief 获取当前估算的累计发弹数。
   *        Get the current estimated cumulative shot count.
   *
   * @return 累计估算发弹数。
   *         Current estimated cumulative shot count.
   */
  uint16_t GetEstimatedBulletCount() const { return estimated_bullet_count_; }

  /**
   * @brief 监控周期空钩子。
   *        Periodic monitor hook.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 卡弹检测与回拨状态机状态。
   *        Jam detection and backoff state-machine states.
   */
  enum class JamState : uint8_t
  {
    NORMAL = 0,  ///< 正常供弹监控状态 Normal feeding monitor state
    SUSPECT,     ///< 疑似堵转确认状态 Suspected jam confirmation state
    CONFIRM,     ///< 确认卡弹并初始化回拨状态 Confirmed jam state initializing backoff
    PROCESS,     ///< 执行回拨脱困状态 Active backoff recovery state
  };

  static constexpr uint32_t PERIOD_MS =
      5U;  ///< 控制线程运行周期 (ms) Control loop period in milliseconds
  static constexpr float PERIOD_S = 0.005f;  ///< 控制周期秒数 Control period in seconds

  /**
   * @brief 控制线程静态入口函数。
   *        Static entry function of the launcher control thread.
   *
   * @param self TriFricLauncher 实例指针。
   *             TriFricLauncher instance pointer.
   */
  static void ThreadFunc(TriFricLauncher* self) { self->RunLoop(); }

  /**
   * @brief 重置运行态锁存、摩擦轮就绪计时、射频斜坡、卡弹状态机与 PID 控制器。
   *        Reset runtime interlock latches, friction spin-up timer, fire-rate ramp, jam
   *        state machine, and PID controllers.
   */
  void ResetRunState()
  {
    force_disable_ = true;
    need_release_ = true;
    fric_ready_ = false;
    fric_spin_ms_ = 0U;
    fire_rate_ramp_ = 0.0f;
    jam_state_ = JamState::NORMAL;
    jam_timer_ms_ = 0U;
    last_trig_curr_norm_ = 0.0f;
    pid_trig_speed_.Reset();
    pid_trig_angle_.Reset();
  }

  /**
   * @brief 发射控制主循环（5 ms 周期）：订阅指令与机构就绪状态、更新电机、处理卡弹回拨
   *        与发弹估算。
   *        Main 5 ms launcher control loop: polls commands and neck status, updates
   *        motors, handles jam backoff, and estimates cumulative shots.
   */
  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD> cmd_suber(param_.launcher_cmd_topic);
    LibXR::Topic::ASyncSubscriber<bool> neck_suber(param_.neck_ext_topic);
    cmd_suber.StartWaiting();
    neck_suber.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      if (cmd_suber.Available())
      {
        cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (neck_suber.Available())
      {
        neck_extended_ = neck_suber.GetData();
        has_neck_msg_ = true;
        last_neck_us_ = now_us;
        neck_suber.StartWaiting();
      }

      // 更新三路 G4 摩擦轮与 M2006 拨弹反馈，同时校验脖子伸出标志在 200 ms 内保鲜
      // Update 3x G4 friction ESCs and M2006 trigger feedback; require neck_extended
      // freshness <= 200 ms
      fric_.Update();
      const bool trig_ok = (motor_trig_.Update() == LibXR::ErrorCode::OK);
      const bool online = trig_ok && fric_.IsOnline();
      const bool neck_ok = has_neck_msg_ && neck_extended_ &&
                           ((now_us - last_neck_us_).ToMillisecond() <= 200U);
      const auto& fb_trig = motor_trig_.GetFeedback();

      // 转子多圈位置解缠：离线时清除展开态与发弹基准，避免重连角度跳变误计发弹
      // Multi-turn rotor unwrap; clear unwrap and shot baseline when trigger goes offline
      if (trig_ok)
      {
        const float cur_wrap = fb_trig.abs_angle;
        if (!has_trig_unwrap_)
        {
          last_trig_wrap_ = cur_wrap;
          trig_total_rad_ = cur_wrap;
          has_trig_unwrap_ = true;
        }
        else
        {
          const float delta = std::remainderf(cur_wrap - last_trig_wrap_,
                                              static_cast<float>(LibXR::TWO_PI));
          trig_total_rad_ += delta;
          last_trig_wrap_ = cur_wrap;
        }
      }
      else
      {
        has_trig_unwrap_ = false;
        has_bullet_baseline_ = false;
        partial_bullet_rad_ = 0.0f;
      }

      Mode mode_now = Mode::RELAX;
      {
        LibXR::Mutex::LockGuard lock(mutex_);
        mode_now = requested_mode_;
      }

      // 安全互锁（任一电机离线、Mode::RELAX
      // 或缩头/超时）：复位锁存并停转摩擦轮、释放拨弹电机 Safety interlock (offline,
      // Mode::RELAX, or neck retracted/stale): reset latches, stop friction wheels, and
      // relax trigger motor
      if (!online || (mode_now == Mode::RELAX) || !neck_ok)
      {
        ResetRunState();
        fric_.Stop();
        static_cast<void>(fric_.Send());
        motor_trig_.Relax();
        topic_bullet_count_.Publish(estimated_bullet_count_);
        LibXR::Thread::SleepUntil(last_wake, PERIOD_MS);
        continue;
      }

      // 在线解锁要求开火输入先释放一次 / Require trigger release after interlock recovery
      if (force_disable_)
      {
        if (!cmd_data_.isfire)
        {
          force_disable_ = false;
          need_release_ = false;
        }
      }

      // force_disable_ 尚未清除前继续抑制摩擦轮起转与拨弹输出
      // Keep friction stopped and trigger relaxed until force_disable_ clears
      if (force_disable_)
      {
        fric_.Stop();
        static_cast<void>(fric_.Send());
        motor_trig_.Relax();
        topic_bullet_count_.Publish(estimated_bullet_count_);
        LibXR::Thread::SleepUntil(last_wake, PERIOD_MS);
        continue;
      }

      // 摩擦轮起转与就绪计数（须三路均在线且反馈 0xA5 正常转动，维持满 fric_ready_ms
      // 后就绪） Spin-up check: requires all 3 G4 ESCs online and reporting 0xA5 for
      // fric_ready_ms
      fric_.SetTargetRpm(param_.fric_target_rpm);
      static_cast<void>(fric_.Send());
      if (fric_.IsRunning())
      {
        if (fric_spin_ms_ < param_.fric_ready_ms)
        {
          fric_spin_ms_ += PERIOD_MS;
        }
        fric_ready_ = (fric_spin_ms_ >= param_.fric_ready_ms);
      }
      else
      {
        fric_spin_ms_ = 0U;
        fric_ready_ = false;
      }

      // 若摩擦轮尚未就绪时扳机已按下，置位 need_release_，须松手一次后才允许击发
      // Latch need_release_ if trigger is held before friction wheels are ready
      if (!fric_ready_ && cmd_data_.isfire)
      {
        need_release_ = true;
      }
      else if (!cmd_data_.isfire)
      {
        need_release_ = false;
      }

      // 最终击发许可：处于 CONTINUOUS 模式、摩擦轮就绪、扳机按下且已满足松手解锁
      // Final fire permission: CONTINUOUS mode, friction ready, isfire true, and unlocked
      const bool want_fire = (mode_now == Mode::CONTINUOUS) && fric_ready_ &&
                             cmd_data_.isfire && !need_release_;

      // 正向发弹估算：仅在正常供弹期间（排除 CONFIRM/PROCESS
      // 回拨态）累计超过历史最远角的正向行程 Monotonic furthest-angle shot estimation:
      // advance counter only on new forward travel outside CONFIRM/PROCESS jam-backoff
      // states
      const float step_rad = (static_cast<float>(LibXR::TWO_PI) /
                              static_cast<float>(param_.bullets_per_rev)) *
                             param_.trig_reduction_ratio;
      if (!has_bullet_baseline_)
      {
        furthest_rad_ = trig_total_rad_;
        has_bullet_baseline_ = true;
      }
      else if (trig_total_rad_ > furthest_rad_)
      {
        if (want_fire && (jam_state_ != JamState::CONFIRM) &&
            (jam_state_ != JamState::PROCESS))
        {
          partial_bullet_rad_ += (trig_total_rad_ - furthest_rad_);
          if (step_rad > 0.0f)
          {
            const uint32_t done = static_cast<uint32_t>(partial_bullet_rad_ / step_rad);
            partial_bullet_rad_ -= static_cast<float>(done) * step_rad;
            estimated_bullet_count_ =
                static_cast<uint16_t>(estimated_bullet_count_ + done);
          }
        }
        furthest_rad_ = trig_total_rad_;
      }

      // 卡弹检测与回拨状态机 (NORMAL -> SUSPECT -> CONFIRM -> PROCESS)
      // Jam detection and backoff state machine (NORMAL -> SUSPECT -> CONFIRM -> PROCESS)
      const bool high_load =
          (std::fabs(fb_trig.torque) >= param_.jam_torque_threshold) ||
          (std::fabs(last_trig_curr_norm_) >= param_.jam_curr_norm_threshold);
      if (want_fire)
      {
        switch (jam_state_)
        {
          case JamState::NORMAL:
            // 高力矩或高电流触发疑似堵转计时并记录当前转子基准角
            // Enter SUSPECT on high torque/current and snapshot motion reference
            if (high_load)
            {
              jam_timer_ms_ = 0U;
              jam_motion_ref_rad_ = trig_total_rad_;
              jam_state_ = JamState::SUSPECT;
            }
            break;

          case JamState::SUSPECT:
            // 负载回落则回到 NORMAL；若转子仍前进超过 jam_motion_reset_rad
            // 则刷新基准并重置计时； 持续堵转满 jam_confirm_ms 后锁存回拨目标角并转入
            // CONFIRM Return to NORMAL if load clears; reset timer on forward motion >=
            // jam_motion_reset_rad; latch backoff target after jam_confirm_ms -> CONFIRM
            if (!high_load)
            {
              jam_state_ = JamState::NORMAL;
              jam_timer_ms_ = 0U;
            }
            else if (std::fabs(trig_total_rad_ - jam_motion_ref_rad_) >=
                     param_.jam_motion_reset_rad)
            {
              jam_motion_ref_rad_ = trig_total_rad_;
              jam_timer_ms_ = 0U;
            }
            else
            {
              jam_timer_ms_ += PERIOD_MS;
              if (jam_timer_ms_ >= param_.jam_confirm_ms)
              {
                jam_backoff_target_rad_ =
                    trig_total_rad_ -
                    param_.jam_back_angle_rad * param_.trig_reduction_ratio;
                jam_state_ = JamState::CONFIRM;
              }
            }
            break;

          case JamState::CONFIRM:
            // 复位位置环与速度环 PID，准备进入闭环回拨
            // Reset angle/speed PIDs and enter closed-loop backoff PROCESS
            jam_timer_ms_ = 0U;
            pid_trig_angle_.Reset();
            pid_trig_speed_.Reset();
            jam_state_ = JamState::PROCESS;
            break;

          case JamState::PROCESS:
            // 回拨到达误差窗口或超时 jam_process_ms 后返回 NORMAL 恢复供弹
            // Exit PROCESS back to NORMAL upon arrival or jam_process_ms timeout
            jam_timer_ms_ += PERIOD_MS;
            if ((std::fabs(jam_backoff_target_rad_ - trig_total_rad_) <
                 param_.jam_arrive_rad) ||
                (jam_timer_ms_ >= param_.jam_process_ms))
            {
              jam_state_ = JamState::NORMAL;
              pid_trig_speed_.Reset();
            }
            break;
        }
      }
      else
      {
        // 非发射状态时立即复位卡弹状态机
        // Reset jam FSM whenever firing is inactive
        jam_state_ = JamState::NORMAL;
        jam_timer_ms_ = 0U;
      }

      // 拨弹电机输出控制：回拨位置环 / 射频斜坡速度环 / 停火主动制动与自由滑行过渡
      // Trigger current control: jam backoff angle loop, ramped fire-rate loop, or
      // stop brake-to-coast transition
      float out_curr_norm = 0.0f;
      if (want_fire)
      {
        if (jam_state_ == JamState::CONFIRM || jam_state_ == JamState::PROCESS)
        {
          // 卡弹回拨路径：外环位置 PID -> 内环速度 PID，同时归零射频斜坡
          // Backoff path: cascade angle->speed PID and zero fire_rate_ramp_
          const float omega_sp = pid_trig_angle_.Calculate(jam_backoff_target_rad_,
                                                           trig_total_rad_, PERIOD_S);
          out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, PERIOD_S);
          fire_rate_ramp_ = 0.0f;
        }
        else
        {
          // 射频选择路径：FireMode::AI 或 (FireMode::DEFAULT 且 CMD_AUTO_CTRL) 采用
          // auto_shots_per_sec；FireMode::MANUAL 或操作手控制默认采用
          // manual_shots_per_sec Fire-rate selection: AI or (DEFAULT in CMD_AUTO_CTRL)
          // uses auto_shots_per_sec; MANUAL or OP_CTRL DEFAULT uses manual_shots_per_sec
          const bool use_auto_rate = (cmd_data_.fire_mode == CMD::FireMode::AI) ||
                                     ((cmd_data_.fire_mode == CMD::FireMode::DEFAULT) &&
                                      (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL));
          const float target_hz =
              use_auto_rate ? param_.auto_shots_per_sec : param_.manual_shots_per_sec;
          const float max_delta = param_.fire_rate_ramp * PERIOD_S;
          fire_rate_ramp_ +=
              std::clamp(target_hz - fire_rate_ramp_, -max_delta, max_delta);

          const float target_rotor_omega =
              (fire_rate_ramp_ / static_cast<float>(param_.bullets_per_rev)) *
              static_cast<float>(LibXR::TWO_PI) * param_.trig_reduction_ratio;
          out_curr_norm =
              pid_trig_speed_.Calculate(target_rotor_omega, fb_trig.omega, PERIOD_S);
        }
      }
      else
      {
        // 停火制动与滑行过渡：转速高于 stop_release_rotor_rpm 时以限幅电流主动制动，
        // 降至阈值以下后复位速度 PID 并输出 0 电流自由停转
        // Stop transition: active braking (clamped by stop_brake_curr_norm) above
        // stop_release_rotor_rpm, then reset PID and coast at 0 current below threshold
        fire_rate_ramp_ = 0.0f;
        if (std::fabs(fb_trig.velocity) > param_.stop_release_rotor_rpm)
        {
          out_curr_norm =
              std::clamp(pid_trig_speed_.Calculate(0.0f, fb_trig.omega, PERIOD_S),
                         -param_.stop_brake_curr_norm, param_.stop_brake_curr_norm);
        }
        else
        {
          pid_trig_speed_.Reset();
          out_curr_norm = 0.0f;
        }
      }

      last_trig_curr_norm_ = out_curr_norm;
      Motor::MotorCmd trig_cmd{};
      trig_cmd.mode = Motor::ControlMode::MODE_CURRENT;
      trig_cmd.velocity = std::clamp(out_curr_norm, -1.0f, 1.0f);
      motor_trig_.Control(trig_cmd);

      topic_bullet_count_.Publish(estimated_bullet_count_);
      LibXR::Thread::SleepUntil(last_wake, PERIOD_MS);
    }
  }

  G4FricMotor&
      fric_;  ///< G4 三轮摩擦轮驱动引用 G4 tri-wheel friction motor driver reference
  Motor& motor_trig_;  ///< M2006 拨弹电机引用 M2006 trigger motor reference
  CMD& cmd_;           ///< 指令仲裁模块引用 CMD arbitration module reference
  Param param_;        ///< 发射模块配置参数 Launcher configuration parameters

  LibXR::PID<float>
      pid_trig_speed_;  ///< 拨弹电机速度环 PID 控制器 Trigger speed PID controller
  LibXR::PID<float>
      pid_trig_angle_;  ///< 卡弹回拨角度环 PID 控制器 Jam backoff angle PID controller

  LibXR::Topic topic_bullet_count_;  ///< 估算发弹数发布 Topic Topic publishing estimated
                                     ///< shot count
  LibXR::Event launcher_event_;  ///< 模式切换事件端口 Launcher mode switching event port
  LibXR::Mutex
      mutex_;  ///< 保护 requested_mode_ 的互斥锁 Mutex protecting requested_mode_
  Mode requested_mode_ =
      Mode::RELAX;  ///< 外部请求的工作模式 Requested launcher operating mode

  CMD::LauncherCMD
      cmd_data_{};  ///< 最新接收的发射控制指令 Latest received launcher command
  bool neck_extended_ =
      false;  ///< 脖子机构是否伸出就绪 Whether neck mechanism is extended
  bool has_neck_msg_ = false;  ///< 是否收到过脖子状态消息 Whether any neck status arrived
  LibXR::MicrosecondTimestamp last_neck_us_ =
      0;  ///< 最近一次脖子状态接收时间戳（微秒） Timestamp of latest neck status (us)
  bool force_disable_ =
      true;  ///< 互锁触发后的强制停机锁存 Forced interlock disable latch
  bool need_release_ =
      true;  ///< 等待开火开关先释放的锁存 Trigger-release interlock latch
  bool fric_ready_ =
      false;  ///< 摩擦轮是否已完成起转就绪 Whether friction wheels are spun up
  uint32_t fric_spin_ms_ =
      0U;  ///< 摩擦轮连续正常运转计时 (ms) Friction continuous run timer (ms)
  float fire_rate_ramp_ =
      0.0f;  ///< 当前斜坡平滑后的射频 (发/秒) Ramped fire rate (shots/s)

  bool has_trig_unwrap_ =
      false;  ///< 拨弹电机多圈展开是否已初始化 Whether trigger unwrap is initialized
  float last_trig_wrap_ =
      0.0f;  ///< 上周期单圈原始角度 (rad) Previous single-turn angle (rad)
  float trig_total_rad_ =
      0.0f;  ///< 拨弹转子累计展开角 (rad) Cumulative unwrapped rotor angle (rad)

  bool has_bullet_baseline_ =
      false;  ///< 发弹估算基准角度是否已建立 Whether shot-estimation baseline is set
  float furthest_rad_ =
      0.0f;  ///< 拨弹转子正向最远角度记录 (rad) Furthest forward rotor angle (rad)
  float partial_bullet_rad_ =
      0.0f;  ///< 未满一发的累计正向角行程 (rad) Partial forward travel (rad)
  uint16_t estimated_bullet_count_ =
      0U;  ///< 累计估算发弹数 Estimated cumulative shot count

  JamState jam_state_ =
      JamState::NORMAL;  ///< 当前卡弹状态机状态 Current jam state-machine state
  uint32_t jam_timer_ms_ =
      0U;  ///< 卡弹确认或回拨超时计时器 (ms) Jam confirm or backoff timer (ms)
  float jam_motion_ref_rad_ = 0.0f;  ///< 疑似堵转时的运动基准角 (rad) Motion reference
                                     ///< angle during suspect jam (rad)
  float jam_backoff_target_rad_ =
      0.0f;  ///< 卡弹回拨目标转子角度 (rad) Target rotor angle for jam backoff (rad)
  float last_trig_curr_norm_ = 0.0f;  ///< 上周期拨弹归一化输出电流 [-1,1] Previous
                                      ///< normalized trigger current [-1,1]

  LibXR::Thread thread_;  ///< 发射控制周期线程对象 Launcher control thread object
};
