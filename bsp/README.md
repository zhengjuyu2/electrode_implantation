# BSP 层（G431 从控板）

器件级抽象的落盘位置。接口契约见知识库 `知识库/BSP接口设计.md`。

## 目录

```
bsp/include/   唯一的对外头文件目录，app/ 只 include 这里（不得出现 HAL 类型）
bsp/src/       各器件模块实现（可直接 include main.h 操作 HAL）
bsp/port/      私有：CubeMX 不做的事集中于此——共享总线初始化、HAL 回调注册
```

## 接入方式

1. **头文件路径**：把 `bsp/include` 与 `bsp/port` 加入工程的 include path。
2. **源文件**：把 `bsp/src/*.c`、`bsp/port/bsp_port_stm32.c` 加入编译。
3. **调用顺序**：`bsp_board_init()` 必须最先调用，其余 `bsp_*_init()` 在其之后。
4. **CubeMX 生成代码**：`Core/`、`Drivers/` 保持原样不动；BSP 不修改生成文件。
5. **重新生成工程后**：只需把上面的 include path 与源文件重新加入工程，BSP 代码本身不受影响。

## 当前状态（空壳）

| 模块 | 状态 |
|---|---|
| `bsp_board` | 已实现（转发到 port：`HAL_GetTick` / `HAL_Delay`） |
| `bsp_motor` | **已实现**：`COAST/BRAKE/FORWARD/REVERSE` 四态 + `nSLEEP`；引脚取 `main.h` 的 `MOTOR_IN1/IN2/SLP`（CubeMX 已配为推挽输出） |
| `bsp_servo` | **已实现**：USART3 921600，`55 AA \| LEN \| ID \| CMD \| REG \| PAYLOAD \| CKSUM`；中断发送、异步请求/应答，帧解析在中断里逐字节进行，字节间隔超过 2 ms 自动复位 |
| `bsp_ads1220` | **已实现**：SPI1 Mode1/2.25 MHz，RESET→WREG(0x0C/0xA4/0xC0)→回读校验，600 SPS 连续，DRDY 轮询取 24 位 |
| `bsp_can` | **已实现**：500 kbit/s 核对、1 条标准帧过滤器（默认接收全部）、FIFO0 接收中断入 16 帧软件队列、主循环出队、发送等 TX 空位、Bus-Off 重启；扩展帧未分配过滤器故不支持 |
| `bsp_imu` | **已实现**：ST 官方 LSM6DSO 驱动（0x6A/0x6B 自适配）+ LIS2MDL（0x1E，可选），104 Hz、±2 g、250 dps |
| `bsp_oled` / `bsp_button` / `bsp_rotary` | 占位，主控板专用 |

## 伺服异步请求模型

CubeMX 负责启用 `USART3_IRQn`，IRQ 入口调用 `HAL_UART_IRQHandler(&huart3)`。
`bsp_servo_init()` 挂接逐字节接收，发送使用 `HAL_UART_Transmit_IT()` 和模块内静态缓冲区。
以下接口仅供主循环调用；同一时刻只有一笔请求，结果取走前不能提交下一笔。

| 接口 | 行为 |
|---|---|
| `bsp_servo_extend(speed, pos, timeout_ms)` | 提交运动请求，参数量程沿用位置 0–2000、速度 0–500 |
| `bsp_servo_read_status(timeout_ms)` | 提交一次状态读取 |
| `bsp_servo_ping()` | 提交应答超时 100 ms 的状态读取，供开机自检使用 |
| `bsp_servo_step()` | 每拍调用，推进发送超时、应答超时及待发送的停止命令 |
| `bsp_servo_result(st)` | 查询并取走结果；等待中返回 `BSP_EBUSY`，成功时非空 `st` 接收状态快照 |
| `bsp_servo_stop()` | 取消当前请求及结果，优先安排停止帧，立即返回 |

提交接口返回 `BSP_OK` 仅表示发送已启动；占用时返回 `BSP_EBUSY`，调用方稍后重试。
应答按设备 ID、命令、寄存器、校验和及 12 字节状态长度匹配。应答超时返回 `BSP_ETIMEOUT`，
发送超过 50 ms 未完成则中止中断发送并返回 `BSP_EBUS`。`timeout_ms=0` 使用默认 200 ms，计时从提交开始。
`bsp_servo_result()` 的终态结果只取一次，没有请求或结果已被取消/取走时返回 `BSP_EINVAL`。

停止不等待应答，也不截断正在发送的完整帧；若发送占用，则在后续 `step()` 中优先发送。
停止帧发送失败会保留待发送标志并重试，`stop()` 返回成功表示已安排停止，不能作为设备停稳的确认。
接收中断只解析和发布应答，主循环负责消费结果；原有超过 2 ms 字节间隔时重置半帧的处理保留。

## CAN 接收模型

CubeMX 负责启用 `FDCAN1_IT0_IRQn`，并生成调用 `HAL_FDCAN_IRQHandler(&hfdcan1)` 的 IRQ 入口。
`bsp_can_init()` 将 FIFO0 中断映射到 IT0，并开启新帧、FIFO 满和消息丢失通知。

`HAL_FDCAN_RxFifo0Callback()` 每次最多搬运入口时 FIFO0 内的 3 帧，放入可容纳 16 帧的静态环形队列。
中断只搬运报文，协议解析与执行留在主循环；`bsp_can_recv(&frame, 0u)` 从软件队列取一帧，队列为空立即返回 `BSP_ETIMEOUT`。
队列采用单生产者（CAN 中断）、单消费者（主循环）模型，不能在其他中断或多个任务中同时调用接收接口。

软件队列满时保留已有帧、丢弃新帧，并继续释放硬件 FIFO。`bsp_can_rx_dropped()` 返回软件队列满导致的丢帧数；
`bsp_can_rx_overruns()` 返回硬件 FIFO0 消息丢失通知次数（同次通知可能对应多帧丢失）。两者在首次成功初始化前清零，Bus-Off 重启保留累计值。
缓存只能吸收短时突发，持续接收速率仍须低于主循环消费能力。

## 调试串口输出

`bsp/port/bsp_port_stm32.c` 重写 `fputc()`，应用层包含 `<stdio.h>` 后直接使用 `printf()`，不需要额外的日志初始化。
输出使用 USART1（PA9/TX，PA10/RX），沿用 CubeMX 的 115200、8N1 配置，必须在 `MX_USART1_UART_Init()` 完成后调用。
例如 `printf("CAN dropped=%lu\r\n", (unsigned long)bsp_can_rx_dropped());`，换行显式使用 `\r\n`。

当前 Keil AC5 工程未启用 MicroLIB，port 文件同时提供关闭半主机模式所需的 stdout 与退出适配。
输出是阻塞式逐字节发送，单字节超时 10 ms；只在主循环中少量打印，ISR 中调用会返回 `EOF`，不发送数据。
当前没有独立的 `bsp_log` 或日志等级模块。

## LSM6DSO 六轴打印测试

官方驱动以 Git 子模块放在 `Drivers/lsm6dso-pid`，来源为
<https://github.com/STMicroelectronics/lsm6dso-pid>，当前固定版本
`b45daae59111e8856544e7d2b832ad684e3d799e`，许可证见其 `LICENSE`。
重新克隆本工程时使用 `git clone --recurse-submodules`；已有工程执行
`git submodule update --init --recursive`。Keil 工程已加入驱动源文件和头文件路径。

`app/include/app_config.h` 的 `APP_IMU_PRINT_TEST_ENABLE` 当前为 `1`：
`main.c` 运行独立的 IMU 测试，不调用应用状态机、力采样和 CAN 任务。
GPIO 初始化保持电机休眠；测试不发送伺服命令。恢复完整应用时将此开关改为 `0`。
`APP_IMU_ENABLE` 仍为 `0`，本测试不启用尚未实现的重力补偿。

初始化探测 I2C1 上的 7 位地址 `0x6A`、`0x6B`，确认 `WHO_AM_I=0x6C`，
执行软件复位（最多等待 100 ms）、关闭 I3C、打开 BDU 和地址自增，设置
104 Hz、±2 g、±250 °/s。`bsp_imu_data_ready()` 在加速度和角速度均就绪时
返回 `BSP_OK`，尚未就绪返回 `BSP_EBUSY`，总线失败返回对应错误码。
BSP 对外单位仍为加速度 m/s²、角速度 °/s。

业务层只需包含 `bsp_imu.h`，无需包含 ST 驱动头文件或操作 HAL。调用方式：

```c
bsp_imu_motion_t sample;
int rc = bsp_imu_read_motion(&sample);
if (rc == BSP_OK) {
    consume_motion(sample.accel_mps2, sample.gyro_dps, sample.timestamp_ms);
}
```

先在总线和 `bsp_board_init()` 初始化完成后调用一次 `bsp_imu_init()`，随后主循环
轮询 `bsp_imu_read_motion()`。此接口内部检查两路数据就绪位，从 `0x22` 起连续读
12 字节六轴数据并换算单位，不依赖可选磁力计或温度读取；`timestamp_ms` 是读取完成
时的毫秒时间，并非传感器内部采样时间。BDU 防止单轴高低字节撕裂，不保证两种传感器
采样时刻完全相同。

返回 `BSP_EBUSY` 表示新的一组六轴数据尚未就绪，无需阻塞等待；未初始化返回
`BSP_ENODEV`，空指针返回 `BSP_EINVAL`，I²C 错误或超时返回 `BSP_EBUS` /
`BSP_ETIMEOUT`。只有成功时更新调用方输出。单独的加速度、角速度及原有全量读取
接口继续保留；当前打印测试也通过这一组六轴接口读取。

USART1：PA9/TX、PA10/RX，115200、8N1。每 200 ms 检查就绪位并打印一组数据：

```text
LSM6DSO init OK: WHO_AM_I=0x6C, ODR=104Hz, FS=2g/250dps
220 ms accel[mg]=5,-12,998 gyro[mdps]=105,-70,35
```

打印使用整数，避免依赖 `printf` 浮点格式支持；1000 mg = 1 g，1000 mdps = 1 °/s。
静止时加速度向量模长应约 1000 mg、角速度接近 0；翻转板子时重力分量应随轴变化，
转动时对应轴角速度应变化。初始化或读取失败会打印 BSP 返回码。
初始化失败后保持测试空闲，排查连接后复位重试。

I2C1 为 PA15/SCL、PB7/SDA，需要硬件上拉；LSM6DSO 的 CS 在 I²C 模式下必须为高，
SA0 决定地址。磁力计为可选件，不影响本次六轴打印。

## 编译校验

不含 HAL 的空壳部分可在主机上做语法检查：

```sh
gcc -std=c99 -Wall -Wextra -I bsp/include -I bsp/port -c bsp/src/*.c
```

`bsp/port/bsp_port_stm32.c` 依赖 `main.h`，只能在 Keil / arm-none-eabi 环境下编译。
