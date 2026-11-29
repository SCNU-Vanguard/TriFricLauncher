# TriFricLauncher

## 1. 模块作用 / Purpose

`TriFricLauncher` 面向三轮 G4 摩擦轮（`G4FricMotor`）+ M2006 拨弹盘发射机构，运行在 5 ms 固定周期线程内。模块提供脖子未伸出/消息超时安全禁止、电调 `0xA5` 在线运转及起转延时就绪检查、松手解锁锁存、转子多圈解缠、高负载卡弹检测与角度环回拨、以及基于最远角度（排除回拨行程）的发弹量估算。

`TriFricLauncher` controls a tri-wheel G4 friction launcher (`G4FricMotor`) paired with an M2006 trigger motor on a 5 ms loop. It enforces neck-extended interlock freshness (`200 ms` timeout), ESC `0xA5` running verification, trigger-release latch on recovery, multi-turn rotor unwrapping, stall-based jam detection with closed-loop backoff, and monotonic bullet counting.

## 2. 构造接口 / Constructor

```cpp
TriFricLauncher(G4FricMotor& fric, Motor& motor_trig, CMD& cmd,
                uint32_t task_stack_depth = 2048U, const Param& param = Param{})
```

### 依赖参数 / Dependencies

- `fric` (`G4FricMotor&`)：G4 三轮摩擦轮驱动实例引用。 / `G4FricMotor` driver instance reference.
- `motor_trig` (`Motor&`)：拨弹盘电机 `Motor` 引用（通常为反向配置的 M2006）。 / Trigger `Motor` instance reference.
- `cmd` (`CMD&`)：`QDU-Robomaster/CMD` 指令仲裁模块引用。 / `QDU-Robomaster/CMD` command arbitrator reference.

### 配置参数 / Configuration Parameters (`Param` / `TriFricLauncherParam`)

- `task_stack_depth` (`uint32_t`, 默认 `2048U`)：控制线程栈大小 (bytes)。 / Control task stack depth in bytes.
- `pid_trig_speed` / `pid_trig_angle`：拨弹速度环与卡弹回拨位置环 PID 参数。 / Trigger velocity and jam-backoff angle PID parameters.
- `fric_target_rpm` / `fric_ready_ms` (`float` / `uint32_t`, 默认 `6000.0f` / `2500U`)：摩擦轮目标转速及满足 `0xA5` 后的起转就绪计时 (ms)。 / Target friction RPM and ready delay (ms).
- `trig_reduction_ratio` / `bullets_per_rev` (`float` / `uint8_t`, 默认 `36.0f` / `8U`)：减速比与拨盘每圈弹丸数。 / Gear ratio and bullets per output revolution.
- `manual_shots_per_sec` / `auto_shots_per_sec` / `fire_rate_ramp` (`float`, 默认 `8.0f` / `6.0f` / `10.0f`)：手操/自瞄连发射频 (发/s) 与射频斜坡。 / Manual/AI fire rates (shots/s) and slew ramp.
- `jam_curr_norm_threshold` / `jam_torque_threshold` / `jam_confirm_ms` / `jam_back_angle_rad`：堵转判据与回拨角。 / Jam detection thresholds and backoff angle.
- `launcher_cmd_topic` / `neck_ext_topic` / `bullet_count_topic`：订阅与发布 Topic 名称。 / Subscribed and published Topic names.

## 3. Topic

| Topic（默认名） | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `launcher_cmd` | Subscribe | `CMD::LauncherCMD` | 拨弹发射请求标志 (`isfire`) / Trigger fire request flag |
| `neck_extended` | Subscribe | `bool` | 脖子伸出允许标志（200 ms 超时抑制）/ Neck-extended interlock flag (200 ms timeout) |
| `launcher_bullet_count` | Publish | `uint16_t` | 正向单调累加的估算发弹数 / Monotonically estimated cumulative shot count |

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/TriFricLauncher
    id: launcher
    args:
      - fric: g4_fric
      - motor_trig: motor_trig
      - cmd: cmd
      - task_stack_depth: 2048
      - param: '{}'
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`SCNU-Vanguard/G4FricMotor@same-or-dev`、`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/CMD@same-or-dev`、`LibXR`；需在 `NeckGimbal`（或创建 `neck_extended` Topic 的模块）之后构造。
- **硬件要求 / Hardware requirements**：三路 G4 摩擦轮电调与 1 颗 M2006 拨弹电机。
