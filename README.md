# TriFricLauncher

## 1. 模块作用 / Purpose

`TriFricLauncher` 是面向三轮 G4 摩擦轮（`G4FricMotor`）与 M2006 拨弹盘的发射控制模块，运行在 5 ms（200 Hz）固定周期线程内。模块负责脖子机构伸出保鲜检查、摩擦轮 `0xA5` 在线起转与就绪门控、互锁恢复后的松手重锁、射频选择与斜坡平滑、M2006 停火制动与滑行控制、转子多圈解缠、高负载卡弹检测与角度环回拨，以及基于正向最远角度的发弹量估算。

`TriFricLauncher` controls a tri-wheel G4 friction launcher (`G4FricMotor`) paired with an M2006 trigger motor in a 5 ms (200 Hz) fixed-period thread. It enforces neck-extended freshness interlocks, `0xA5` friction spin-up readiness checks, trigger-release latching on recovery, fire-rate selection and ramping, trigger brake-to-coast stop transitions, multi-turn rotor unwrapping, stall-based jam detection with closed-loop backoff, and monotonic bullet counting.

## 2. 控制路径与约定 / Control Paths and Conventions

当 `motor_trig` 离线、`fric` 任一路离线、`Mode::RELAX` 生效或 `neck_extended` 未收到、为 `false` 或接收间隔超过 `200 ms` 时，安全互锁置位 `force_disable_` 与 `need_release_`，清零就绪计时与斜坡状态，复位卡弹状态机与 PID 控制器，向 `G4FricMotor` 下发 `Stop()` 并释放 `motor_trig`。上述条件恢复后，仍需 `launcher_cmd.isfire` 为 `false` 方可解除 `force_disable_`。此外，`CMD::CMD_EVENT_LOST_CTRL` 与 `CMD::CMD_EVENT_START_CTRL` 事件均会切入 `Mode::RELAX`。

在允许起转状态下，模块向 `G4FricMotor` 下发 `fric_target_rpm`。当 `fric.IsRunning()` 反馈三路电调均处于 `0xA5` 运行状态累计满 `fric_ready_ms` 后，置位 `fric_ready_`。若摩擦轮尚未就绪时扳机已按下，则锁存 `need_release_`，须待 `isfire` 松手归零后才允许在 `Mode::CONTINUOUS` 下进入拨弹输出（`want_fire`）。停火或未满足 `want_fire` 时，射频斜坡清零；若拨弹转子转速高于 `stop_release_rotor_rpm`，模块以 `stop_brake_curr_norm` 限幅执行零速闭环制动，转速降至阈值以下后复位速度环 PID 并输出 `0` 电流自由停转。

拨弹射频依据 `CMD::FireMode` 仲裁：当 `cmd_data_.fire_mode` 为 `CMD::FireMode::AI`，或为 `CMD::FireMode::DEFAULT` 且 `cmd.GetCtrlMode()` 处于 `CMD::Mode::CMD_AUTO_CTRL` 时采用 `auto_shots_per_sec`；其余情形（`CMD::FireMode::MANUAL` 或操作手模式下的 `DEFAULT`）采用 `manual_shots_per_sec`，并以 `fire_rate_ramp` 斜坡换算为转子目标角速度。

卡弹状态机在 `want_fire` 期间按 `NORMAL -> SUSPECT -> CONFIRM -> PROCESS` 运行。当反馈力矩达到 `jam_torque_threshold` 或上一拍归一化电流达到 `jam_curr_norm_threshold` 时转入 `SUSPECT`；若转子前向移动达到 `jam_motion_reset_rad` 则重置计时，否则持续堵转满 `jam_confirm_ms` 后锁存回拨目标角（当前角减去 `jam_back_angle_rad * trig_reduction_ratio`）并经 `CONFIRM` 复位双环 PID 转入 `PROCESS` 执行闭环回拨，直到进入 `jam_arrive_rad` 容差窗口或超出 `jam_process_ms` 后回到 `NORMAL`。发弹估算仅在非 `CONFIRM`/`PROCESS` 状态下累计超出历史最远转子角 `furthest_rad_` 的正向行程，使卡弹回拨与重复前进行程不被重复计数。

Safety interlocks activate whenever `motor_trig` or any `G4FricMotor` channel goes offline, `Mode::RELAX` is selected, or `neck_extended` is missing, `false`, or older than `200 ms`. On interlock, the module latches `force_disable_` and `need_release_`, clears spin-up and ramp timers, resets the jam FSM and PIDs, commands `fric.Stop()`, and relaxes `motor_trig`. Recovery requires `launcher_cmd.isfire` to become `false` before `force_disable_` clears; both `CMD::CMD_EVENT_LOST_CTRL` and `CMD::CMD_EVENT_START_CTRL` also force `Mode::RELAX`.

When spin-up is permitted, `fric_target_rpm` is sent to `G4FricMotor`. Once `fric.IsRunning()` confirms `0xA5` running status for `fric_ready_ms`, `fric_ready_` is asserted. Pulling `isfire` before readiness latches `need_release_` until `isfire` returns `false`, gating `want_fire` in `Mode::CONTINUOUS`. Whenever `want_fire` is false, `fire_rate_ramp_` resets to zero; if rotor speed exceeds `stop_release_rotor_rpm`, `pid_trig_speed_` applies braking current clamped to `±stop_brake_curr_norm`, and below that threshold the PID resets to output `0` current for free coasting.

Fire rate follows `CMD::FireMode`: `auto_shots_per_sec` is selected when `fire_mode` is `CMD::FireMode::AI`, or `CMD::FireMode::DEFAULT` while `cmd.GetCtrlMode()` is `CMD::Mode::CMD_AUTO_CTRL`; otherwise `manual_shots_per_sec` is used (`CMD::FireMode::MANUAL` or operator `DEFAULT`) and slewed by `fire_rate_ramp`.

During `want_fire`, the jam FSM transitions across `NORMAL -> SUSPECT -> CONFIRM -> PROCESS`. High torque (`>= jam_torque_threshold`) or high prior current (`>= jam_curr_norm_threshold`) enters `SUSPECT`; rotor progress of at least `jam_motion_reset_rad` resets the timer, whereas sustained stall for `jam_confirm_ms` sets `jam_backoff_target_rad_` (`jam_back_angle_rad * trig_reduction_ratio` back) and steps through `CONFIRM` into `PROCESS` closed-loop backoff until `jam_arrive_rad` or `jam_process_ms` timeout. Bullet counting advances `estimated_bullet_count_` only on forward travel past `furthest_rad_` outside `CONFIRM` and `PROCESS`, preventing backoff travel from double-counting.

### 事件模式 ID / EventBinder Mode IDs

| 模式枚举 | 数值 | 作用 | Effect |
| --- | --- | --- | --- |
| `Mode::RELAX` | `0` | 停转摩擦轮并释放拨弹电机 | Stop friction wheels and relax trigger |
| `Mode::STOP` | `1` | 维持摩擦轮起转，拨弹电机保持停止 | Keep friction wheels spinning, hold trigger stopped |
| `Mode::CONTINUOUS` | `2` | 摩擦轮就绪后响应扳机连发请求 | Enable continuous firing once friction wheels are ready |

## 3. 构造接口 / Constructor

```cpp
TriFricLauncher(G4FricMotor& fric,
                Motor& motor_trig,
                CMD& cmd,
                uint32_t task_stack_depth = 2048U,
                const Param& param = Param{})
```

构造函数的依赖参数如下：

- `fric`（`G4FricMotor&`）：G4 三轮摩擦轮驱动实例引用。
- `motor_trig`（`Motor&`）：M2006 拨弹盘电机引用。
- `cmd`（`CMD&`）：指令仲裁模块引用。

Constructor dependency arguments:

- `fric` (`G4FricMotor&`): G4 tri-wheel friction motor driver reference.
- `motor_trig` (`Motor&`): M2006 trigger motor reference.
- `cmd` (`CMD&`): Command arbitration hub reference.

配置参数包含线程栈深度 `task_stack_depth`（默认 `2048U`）以及 `param`（`TriFricLauncherParam`）：

- PID 与线程参数：`pid_trig_speed`、`pid_trig_angle` 与 `thread_priority`（默认 `LibXR::Thread::Priority::MEDIUM`）。
- 摩擦轮与供弹参数：`fric_target_rpm`（`6000.0f`）、`fric_ready_ms`（`2500U`）、`trig_reduction_ratio`（`36.0f`）、`bullets_per_rev`（`8U`）、`manual_shots_per_sec`（`8.0f`）、`auto_shots_per_sec`（`6.0f`）与 `fire_rate_ramp`（`10.0f`）。
- 停火与卡弹参数：`stop_brake_curr_norm`（`0.3f`）、`stop_release_rotor_rpm`（`36.0f`）、`jam_curr_norm_threshold`（`0.88f`）、`jam_torque_threshold`（`0.027f`）、`jam_confirm_ms`（`300U`）、`jam_process_ms`（`1000U`）、`jam_motion_reset_rad`（`0.314159f`）、`jam_back_angle_rad`（`0.261799f`）与 `jam_arrive_rad`（`0.5f`）。
- Topic 名称参数：`launcher_cmd_topic`（`"launcher_cmd"`）、`neck_ext_topic`（`"neck_extended"`）与 `bullet_count_topic`（`"launcher_bullet_count"`）。

Configuration parameters include `task_stack_depth` (default `2048U`) and `param` (`TriFricLauncherParam`):

- PID and thread: `pid_trig_speed`, `pid_trig_angle`, and `thread_priority` (`LibXR::Thread::Priority::MEDIUM`).
- Friction and feeding: `fric_target_rpm` (`6000.0f`), `fric_ready_ms` (`2500U`), `trig_reduction_ratio` (`36.0f`), `bullets_per_rev` (`8U`), `manual_shots_per_sec` (`8.0f`), `auto_shots_per_sec` (`6.0f`), and `fire_rate_ramp` (`10.0f`).
- Stop braking and jam backoff: `stop_brake_curr_norm` (`0.3f`), `stop_release_rotor_rpm` (`36.0f`), `jam_curr_norm_threshold` (`0.88f`), `jam_torque_threshold` (`0.027f`), `jam_confirm_ms` (`300U`), `jam_process_ms` (`1000U`), `jam_motion_reset_rad` (`0.314159f`), `jam_back_angle_rad` (`0.261799f`), and `jam_arrive_rad` (`0.5f`).
- Topic names: `launcher_cmd_topic` (`"launcher_cmd"`), `neck_ext_topic` (`"neck_extended"`), and `bullet_count_topic` (`"launcher_bullet_count"`).

## 4. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 用途 | Purpose |
| --- | --- | --- | --- | --- |
| Subscribe | `launcher_cmd` | `CMD::LauncherCMD` | 订阅扳机击发标志 `isfire` 与射频模式 `fire_mode` | Trigger `isfire` flag and `fire_mode` selector |
| Subscribe | `neck_extended` | `bool` | 订阅脖子伸出允许标志（200 ms 超时保护） | Neck-extended interlock flag (200 ms freshness timeout) |
| Publish | `launcher_bullet_count` | `uint16_t` | 发布单调累加的估算发弹数 | Monotonically accumulated estimated shot count |

## 5. 配置示例 / Configuration Example

以下节选自配置中的 `TriFricLauncher` 实例，由 `xrobot instance add` 生成并保持 `param` 为默认值：

The following excerpt shows a `TriFricLauncher` instance generated by `xrobot instance add` using default `param` values:

```yaml
  - module: SCNU-Vanguard/TriFricLauncher
    id: launcher
    args:
      - fric: g4_fric
      - motor_trig: motor_trig
      - cmd: cmd
      - task_stack_depth: 2048
      - param: '{}'
```

## 6. 依赖与硬件 / Dependencies and Hardware

`TriFricLauncher` 依赖 `SCNU-Vanguard/G4FricMotor`、`QDU-Robomaster/Motor`、`QDU-Robomaster/CMD` 与 `LibXR`。实例构造顺序需晚于创建 `neck_extended` 话题的模块（如 `NeckGimbal`）。硬件上需连接三路 G4 摩擦轮电调与 1 颗 M2006 拨弹盘电机。

`TriFricLauncher` depends on `SCNU-Vanguard/G4FricMotor`, `QDU-Robomaster/Motor`, `QDU-Robomaster/CMD`, and `LibXR`. It must be constructed after the module creating the `neck_extended` topic (such as `NeckGimbal`). Hardware requirements are three G4 friction-wheel ESCs and one M2006 trigger motor.
