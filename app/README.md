# app 层（从控板）

状态机、力判据、调度。只有这一层知道"业务"，`bsp/` 只认器件。

```
app/
  include/  app_config.h  app_main.h  app_system.h  app_force.h  app_median3.h
            app_can.h                ← CAN 协议层对外接口
            app_tasks.h              ← 保留，但当前不参与编译（RTOS 备选）
  src/      app_main.c    app_system.c app_force.c  app_median3.c
            app_can.c                ← 报文编解码 / seq 去重 / EMCY 重发
            app_tasks.c              ← 保留，但当前不参与编译（RTOS 备选）
```

## 1. 与 ESP32 旧固件的对应

| 旧文件 | 新位置 | 改了什么 |
|---|---|---|
| `main/system/system.c`（354 行） | `app_system.c` | 拆掉按钮/旋钮/OLED 分支（这些搬到主控板）；只保留"事件 → 状态 → 伺服/电机动作"；`EMERGENCY` 改为 `FAULT` + 故障码 |
| `main/force/force.c` | `app_force.c` | 判据数值一字未改；旧代码自己去 `servo_stop()`，现在只上报回调，刹车由状态机统一做 |
| `main/force/median3.c` | `app_median3.c` | 逐行搬运，只加 `app_` 前缀 |
| `main/main.c` 的 `app_main()` | `app_main.c` | 只留初始化顺序；JY901S/OLED/按键/旋钮的测试代码与 `CmdProcess` 全部不移植 |

## 2. 状态机

```
        ┌─────────┐  自检+去皮完成   ┌─────────┐  CMD_ARM  ┌───────┐  CMD_TARGET   ┌────────┐
        │  INIT   ├────────────────►│ STANDBY ├──────────►│ ARMED ├──────────────►│ ACTIVE │
        └────┬────┘                 └────┬────┘◄──────────┤       │◄──────────────┤        │
             │ 自检失败                   │  DISARM      └───────┘  200 ms 无新目标 └───┬────┘
             ▼                            │ 复位成功                                    │ 超力/通讯丢失/伺服无应答
        ┌─────────┐◄────────────────────┘                                            │
        │  FAULT  │◄──────────────────────────────────────────────────────────────────┘
        └─────────┘
```

| 状态 | 电机 | 伺服 | 力判据 |
|---|---|---|---|
| `INIT` | 滑行 + `nSLEEP=0` | 未初始化 | 自检 + 去皮（约 5.5 s） |
| `STANDBY` | 滑行 + `nSLEEP=0` | 停止 | 关闭（避免非工作态误报） |
| `ARMED` | 滑行 | 保持位置，不发新目标 | 开启 |
| `ACTIVE` | 按命令，超时自动滑行 | 有新目标才下发 | 开启 |
| `FAULT` | **刹车（IN1=IN2=1）+ `nSLEEP=1`** | 停止 | 关闭 |

故障码：`1` 超力（人工复位）、`2` 通讯丢失（心跳恢复即自动复位）、`3` 伺服无应答、`4` 自检失败、`5` 主控急停（人工复位）。
复位条件按 `移植需求确认.md` D10：主控复位 + 力值回落 + 通讯可接受，三者同时满足。

`ESTOP`（主控急停）进入 `FAULT` 并锁存：电机保持刹车、驱动保持唤醒，取消伺服请求并安排停止帧。
故障期间 ARM、TARGET、MOTOR、DISARM 不解除锁存。急停前收到的 RESET 不会用于解除之后的故障；再次急停会清除尚未完成的复位请求。
只有急停后收到 RESET、力传已完成去皮且力值低于阈值、主控心跳在 100 ms 内，才允许复位。
条件暂不满足时保留请求并继续等待。正常复位回 `STANDBY`，须重新 ARM；若上电伺服自检尚未完成，则回 `INIT` 完成自检。
急停发生时若已有超力、伺服或自检故障，保留原故障码，同时增加急停复位条件；已有通讯故障则改为急停故障，禁止心跳恢复后自动解锁。

CAN 沿用现有报文（节点号 1）：`0x201`（或广播 `0x200`）的 `data[0]=3` 触发急停，`data[0]=4` 请求复位。
COMMAND 长度至少 7 字节，`data[6]` 为序号，每条新命令应更新序号以通过去重。
`STATUS 0x181`、`HEARTBEAT 0x701` 的 `data[1]` 和 `EMCY 0x081` 的 `data[0]` 上报故障码 `5`；已有故障保留时上报原码。
复用现有 `FAULT=4` 状态值和报文 ID，不新增复位状态编号或标准 CANopen NMT 命令；复位成功由 STATUS/HEARTBEAT 中的状态及故障码确认。

## 3. 关键数值（`app_config.h`）

| 参数 | 值 | 来源 |
|---|---|---|
| 力判据 | `1546.08 counts/g`、`50 g` → `77304 counts`、连续 3 次 | 旧 `force.c`，D4 |
| 去皮 | 丢弃前 50 个样本，再取 500 个中值的均值 | 旧 `force.c` |
| 控制周期 | 10 ms | 旧 10 ms 周期 |
| 力采样周期 | 10 ms | 旧 1 个 tick |
| ACTIVE 保持 | 200 ms 无新目标 → `ARMED` | D9 |
| 心跳超时 | 100 ms | `分布式控制与CAN通信.md` |
| 伺服应答超时 | 200 ms，连 3 次失败判故障 | 旧 `servo_extend(...,100)` 放宽 |

伺服运动和开机自检均采用异步请求：提交后立即返回，每拍先调用 `bsp_servo_step()`，
再由状态机通过 `bsp_servo_result()` 消费应答或错误，不在主循环等待串口回复。
等待期间收到的新目标只保留最新值；当前请求完成后下发。总线忙不计失败，应答/发送失败沿用连续失败计数。
退出工作状态或急停时取消未完成请求并安排停止帧，避免旧请求结果影响下一状态。

## 4. 接进工程

Keil 工程的 Group、包含路径、源文件都已写进
`MDK-ARM/electrode_implantation_device_g431.uvprojx`，打开直接编译即可：

| Group | 内容 |
|---|---|
| `Bsp/src` / `Bsp/include` / `Bsp/port` | `bsp/src/*.c`、`bsp/port/bsp_port_stm32.c` 与全部头文件 |
| `App/src` / `App/include` | `app/src/*.c`（不含 `app_tasks.c`）、`app/include/*.h` |

Include Paths：`../Core/Inc`、`../Drivers/...`、`../bsp/include`、`../bsp/port`、`../app/include`。

`Core/Src/main.c` 的两处 USER CODE（CubeMX 重新生成不会丢）：

```c
/* USER CODE BEGIN 2 */
app_main_init();    /* 板级 + 电机/伺服/力传初始化 */
/* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    app_main_loop();   /* 裸机主循环：内部控 10 ms 节拍 */
  }
```

## 5. 调度：裸机主循环（没有 RTOS）

`main.c` 的 `while (1)` 里只有一句 `app_main_loop();`。它负责控节拍：
到 10 ms 就依次跑四个 `step()`，还没到点就 `bsp_delay_ms(1)` 让出 1 ms（不空转烧 CPU，
代价是节拍抖动 ≤1 ms）。

| 顺序 | 阶段 | 职责 | 单拍耗时 |
|---:|---|---|---|
| 1 | `app_force_step()` | 轮询 `ADS_DRDY` → 采样 → 中值 → 去皮/阈值 → 投事件 | ≈ 20 µs |
| 2 | `app_system_step()` | 状态推进、电机时序、伺服下发、故障锁存 | ≈ 0.2 ms |
| 3 | `app_can_step()` | CAN 收发：收 COMMAND 翻事件、发 STATUS/HEARTBEAT/EMCY | ≈ 0.1 ms（无帧时更少） |
| 4 | `app_imu_step()` | IMU 采样（**空实现**，`APP_IMU_ENABLE 0`） | 0（启用后 ≈1.8 ms @100 kHz） |

当前采用固定顺序的裸机调度，力采样放在最前。伺服发送和等待应答已改为中断与异步状态推进，
不会因 200 ms 应答超时占住主循环；ADS1220、CAN 发送等接口仍有阻塞超时，
因此表中正常耗时不能当作整拍的最坏耗时，实际时序仍需上板测量。

**并发约定**（裸机单线程，天然成立；写在这里是给以后加中断的人看）：

- `app_system_step()` 只能在主循环里调用，它是状态机的唯一执行者。
- `app_system_post()` 在中断里也可以调（单生产者单消费者环，写入是单字操作）。
- USART3 接收在中断里逐字节组帧，中断里只做状态机，不调用阻塞函数。

**RTOS 备选（当前不参与编译）**：`Middlewares/Third_Party/FreeRTOS/`、
`Core/Inc/FreeRTOSConfig.h`、`app/src/app_tasks.c`、`Core/Src/stm32g4xx_it.c` 里
三个向量的 `#if 0`、`Core/Src/stm32g4xx_hal_timebase_tim.c.disabled` 都还在工程目录里。
将来要回到 RTOS：把内核与 `app_tasks.c` 加回 Keil 工程、加两条 FreeRTOS 头路径、
恢复 `it.c` 的屏蔽、把 `.disabled` 改回 `.c`，并在 `main.c` 用 `app_main_start()` 替换
`app_main_loop()`（`app_main_start()` 需要按 D6 原文重新加回来，代码在 git 之外没有备份，
可参照 `app_tasks.c` 的注释重建）。

**CubeMX 重新生成后要检查的**：`Core/Src/stm32g4xx_it.c` 的 `SysTick_Handler` 必须调用
`HAL_IncTick()`（裸机时 HAL 的 1 ms 时基就靠它）；`stm32g4xx_hal_timebase_tim.c.disabled`
不要被误改成 `.c` 加回工程，否则 `HAL_InitTick()` 重复定义、时基双倍递增。

## 6. CAN 协议层（`app_can.c`）

报文定义在 `知识库/CAN报文协议.md` 与 `知识库/can/electrode_can.dbc`，代码只做编解码，
不含状态机语义：

| 方向 | COB-ID | 内容 | 频率 |
|---|---|---|---|
| 收 | `0x200+1`（或广播 `0x200`） | `COMMAND`：cmd / motor_key 电平 / 目标位置 / 速度 / seq | 主控 100 Hz |
| 发 | `0x180+1` | `STATUS`：状态 / 故障码 / 力(mN) / 位置 / last_seq / 标志 | 100 Hz |
| 发 | `0x700+1` | `HEARTBEAT`：状态 / 故障码 / hb_seq | 100 Hz |
| 发 | `0x080+1` | `EMCY`：进 `FAULT` 立即发，之后每 100 ms 重发 | 事件 |

三条实现要点：

1. **`motor_key` 是电平不是事件**，从控做边沿检测（上升沿正转 40 ms、下降沿反转 40 ms）。用事件位丢一帧就静默失效。
2. `seq` 相同的帧直接丢弃（去重），并回传 `last_seq` 做应用层确认——CAN 的物理 ACK 只说明总线收下，不等于执行。
3. 判活只看报文到达：收到合法 `COMMAND` 就 `app_system_notify_heartbeat()`，任何业务字段异常都不算通讯中断。

接收路径是 FDCAN FIFO0 → 接收中断 → BSP 的 16 帧软件环形队列 → 主循环 `app_can_step()`。
一拍最多从软件队列取 8 帧（`APP_CAN_RX_BURST`），不做阻塞等待；中断里不解析命令、不执行动作。
队列满丢新帧，软件丢帧数与硬件 FIFO 溢出通知次数可分别由 `bsp_can_rx_dropped()` 和 `bsp_can_rx_overruns()` 查看。
发送用 2 ms 超时，失败由下一拍重发。

## 7. 现在没有的

- 硬件还没焊：所有验证都是编译级（AC5 `armcc` 全量编译 + `armlink --partial`
  查重复符号），没有上板跑过。
- `app_imu.c`：**空实现**（`APP_IMU_ENABLE 0`）。接口已按最终形态留好
  （`app_imu_gravity()` 输出机体坐标系重力单位矢量），当前永远返回 false、不采样。
  IMU 在这个项目里的唯一用途是**补偿力传的重力投影**，模型/标定/失效策略见
  `知识库/力传重力补偿.md`。注意：现在力判据仍是**单点去皮**，只在标定姿态附近成立，
  倾斜 30° 会吃掉约一半阈值余量。
- `STATUS.pos` 目前是**最近一次下发的目标位置**，不是伺服实际回读位置——
  等 `app_system` 暴露伺服快照后替换。
- 参数（力阈值、去皮、速度上限、节点号）写死在 `app_config.h`，改值要重编译。
- ADS1220 SPI、CAN 发送和启用后的 IMU I²C 仍使用带超时的阻塞式 HAL 调用，需上板核对异常路径的耗时。
