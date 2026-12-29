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
| `bsp_ads1220` | **已实现**：SPI1 Mode1/2.25 MHz，RESET→写四个寄存器→回读校验，默认 0C/A4/C0/00（增益 64、AVDD/AVSS 基准），600 SPS 连续，DRDY 轮询取有符号 24 位；支持 `bsp_ads1220_init_config()` 独立配置及 `bsp_ads1220_read_registers()` 回读 |
| `bsp_can` | **已实现**：500 kbit/s 核对、1 条标准帧过滤器（默认接收全部）、FIFO0 接收中断入 16 帧软件队列、主循环出队、发送等 TX 空位、Bus-Off 重启；扩展帧未分配过滤器故不支持 |
| `bsp_imu` | **已实现**：ST 官方 LSM6DSO 驱动（0x6A/0x6B 自适配，104 Hz、±2 g、250 dps）+ 官方 LIS2MDL 驱动（0x1E，可选，100 Hz） |
| `bsp_oled` / `bsp_button` / `bsp_rotary` | 占位，主控板专用 |

ADS1220IRVAR 接 handheld：CS=PA4、SCK=PA5、MISO=PA6、MOSI=PA7；现有驱动另需 DRDY 接 PC13（低有效）。SPI1 已配置 Mode 1、软件片选、MSB 先发。正常应用复用现有采样、去皮及标定，经 CAN STATUS 将力值传给 main 的 run 页面。

`bsp_can_send(frame, 0)` 成功仅表示帧已加入硬件发送队列，不等待总线完成；队列满返回错误。
六姿态诊断使用此方式分拍提交，非零超时的原有发送等待行为保持不变。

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
读状态请求 `0x30` 不包含寄存器地址，ID=1 时发送 `55 AA 01 01 30 32`。
按因时《微型伺服电缸用户手册（电气）》V2.0.4 的 3.3 命令表及 3.5.1 示例实现；
该手册 3.3.1 的请求格式表与示例不一致，不能直接套用读写寄存器的通用请求格式。
状态应答仍包含两个保留字节 `00 00`，随后为 12 字节状态数据；读写寄存器请求仍带两字节地址。
接收仅识别应答帧头 `AA 55`，请求方向的 `55 AA` 回显不作为应答。
解析长度限定为 `3..15`（最多 12 字节数据），异常长度立即丢弃并重新寻找帧头。
应答按设备 ID、命令、寄存器、校验和及 12 字节状态长度匹配。应答超时返回 `BSP_ETIMEOUT`，
发送超过 50 ms 未完成则中止中断发送并返回 `BSP_EBUS`。`timeout_ms=0` 使用默认 200 ms，计时从提交开始。
`bsp_servo_result()` 的终态结果只取一次，没有请求或结果已被取消/取走时返回 `BSP_EINVAL`。

停止不等待应答，也不截断正在发送的完整帧；若发送占用，则在后续 `step()` 中优先发送。
停止帧发送失败会保留待发送标志并重试，`stop()` 返回成功表示已安排停止，不能作为设备停稳的确认。
接收中断只解析和发布应答，主循环负责消费结果；原有超过 2 ms 字节间隔时重置半帧的处理保留。

成功结果的 `bsp_servo_status_t.timestamp_ms` 为完整匹配应答接收完成时的毫秒时刻，和同一应答的 `actual_pos` 一起发布。主循环用真实样本时间差估算速度；协议 12 字节状态中没有实际速度字段。

## CAN 接收模型

两块板子的 SIT3051TK 使用相同接线：RX（RXD，收发器输出）接 STM32 PA11 / FDCAN1_RX，TX（TXD，收发器输入）接 STM32 PA12 / FDCAN1_TX，GPIO 复用均为 AF9。当前 `Core/Src/fdcan.c` 与 CubeMX `.ioc` 已按此配置。

板间通过两颗收发器的 CANH 对接 CANH、CANL 对接 CANL；两端均使用 500 kbit/s 经典 CAN。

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

`app/include/app_config.h` 的 `APP_IMU_PRINT_TEST_ENABLE` 当前为 `0`；改为 `1`，
同时将 `APP_MAG_PRINT_TEST_ENABLE` 改为 `0`，即可运行独立的六轴测试。
测试不调用应用状态机、力采样和 CAN 任务。GPIO 初始化保持电机休眠；测试不发送伺服命令。
恢复完整应用时将两个打印测试开关都改为 `0`。两个开关不能同时为 `1`。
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

先在总线和 `bsp_board_init()` 初始化完成后调用一次 `bsp_imu_motion_init()`，随后主循环
轮询 `bsp_imu_read_motion()`。六轴应用无需探测磁力计；现有 `bsp_imu_init()` 保留
六轴加可选磁力计的完整初始化行为。采样接口内部检查两路数据就绪位，从 `0x22` 起连续读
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

若两个地址均探测失败，USART1 输出每个地址的 `IMU probe addr=... rc=... id=... expected=0x6C HAL=...`，并打印 PA15/SCL、PB7/SDA 的当前电平；首次立即打印，后续最多每 5 s 一组。只有 `rc=0` 时 id 才是有效读回值，通信失败时 id 的 0x00 为占位值。`rc=-3/-4` 分别为总线错误/超时；HAL 错误位 `0x04` 表示无应答，`0x20` 表示超时。成功读回但 id 不为 0x6C 时核对实际芯片型号。初始化函数仍以 `BSP_ENODEV=-2` 汇总两个地址的探测失败，不能单凭 -2 排除通信超时。

## LIS2MDL 三轴磁场打印测试

LIS2MDLTR 使用 LIS2MDL 驱动，TR 为卷带包装。ST 官方库已作为 Git 子模块放在
`Drivers/lis2mdl-pid`，来源 <https://github.com/STMicroelectronics/lis2mdl-pid>，
固定版本 `fd338ca6b45d033a6fd8d7d60624fdfa8bd2176f`，许可证为其目录下的 BSD 3-Clause
`LICENSE`。Keil 工程已加入 `lis2mdl_reg.c`、头文件目录；子模块拉取方式同上。
官方轮询示例为
<https://github.com/STMicroelectronics/STMems_Standard_C_drivers/blob/master/lis2mdl_STdC/examples/lis2mdl_read_data_polling.c>。

仍复用 I2C1：PA15/SCL、PB7/SDA，7 位器件地址 `0x1E`，HAL 传入地址为 `0x3C`。
读写回调按官方示例将寄存器子地址最高位置 1（`reg | 0x80`），支持多字节地址自增。
不要把官方头文件中包含读方向位的 `0x3D` 当作 7 位地址。

BSP 对外接口均在 `bsp_imu.h`，不暴露 ST 或 HAL 类型：

- `bsp_imu_mag_init()`：只初始化 LIS2MDL，不依赖 LSM6DSO。等待上电稳定，确认
  `WHO_AM_I` 寄存器 `0x4F` 返回 `0x40`，调用官方有重试上限的软件复位，配置
  BDU、低地址低字节、高分辨率、100 Hz、每周期偏置抵消、温度补偿及连续测量。
- `bsp_imu_mag_data_ready()`：检查新数据就绪位，就绪返回 `BSP_OK`，未就绪返回
  `BSP_EBUSY`。
- `bsp_imu_mag_set_offset_cancellation(enabled)`：主循环中切换偏置抵消，参数只接受
  `0` 或 `1`。先关闭自检激励、进入掉电模式，再配置并恢复连续测量；回读确认连续模式、
  偏置抵消位和自检关闭。调用方负责切换后的稳定等待和丢弃旧样本；配置失败会将磁力计
  标为未初始化，需要重新初始化后使用。
- `bsp_imu_read_magnetic(&sample)`：检查就绪后读取三轴，返回 `bsp_imu_magnetic_t`，
  包含 `mag_ut[3]`（µT）、同次读取的 `raw[3]`（有符号 LSB）及 `timestamp_ms`
  （读取完成时刻）；只在成功时更新输出。
- `bsp_imu_read_mag(xyz)`：保留原有接口，直接读取三轴，单位仍为 µT，不检查就绪。

总线错误返回 `BSP_EBUS`，总线超时或软件复位未完成返回 `BSP_ETIMEOUT`；
ID 不匹配或未初始化返回 `BSP_ENODEV`，采样接口传入空指针返回 `BSP_EINVAL`。
原有 `bsp_imu_init()` 也会尝试初始化可选磁力计，失败不影响六轴初始化。

当前 `APP_MAG_PRINT_TEST_ENABLE=0`，`APP_IMU_PRINT_TEST_ENABLE=0`，磁力计独立测试关闭。
需要独立测试时将 `APP_MAG_PRINT_TEST_ENABLE` 设为 1；USART1 使用 115200、8N1，每 200 ms 打印一组，整数单位为 nT：

```text
LIS2MDL init OK: WHO_AM_I=0x40, ODR=100Hz, continuous mode
Output: mag[nT] XYZ and raw[LSB] XYZ; 1000nT=1uT, 1LSB=150nT
1200 ms mag[nT]=15000,-9000,42000 raw[LSB]=100,-60,280 mode=B00 phase=still norm[nT]=45497
```

示例数值仅表示格式，不是验收目标。官方灵敏度 1.5 mGauss/LSB = 0.15 µT/LSB，
打印换算为 1000 nT = 1 µT，不依赖 `printf` 浮点支持。自然地磁场合量通常约
25–65 µT（25000–65000 nT），但板上电机、磁铁、钢铁物体和电流会造成偏移。
先固定板子观察数据稳定，再缓慢旋转，检查各轴分量和符号是否随方向变化；
本次尚未进行硬磁、软磁标定，也不输出航向角。
初始化失败时打印 BSP 返回码并保持空闲，检查供电、I²C 上拉及接线后复位重试。

### 磁场接近零的诊断与自检

为排查旋转板子后仍只有零附近噪声的现象，磁力计测试启动时打印以下内容：

- `diag init`：实际 `WHO_AM_I`、连续读出的 `CFG[A,B,C]` 和状态寄存器。
  普通测量配置应为 `8C,02,10`（100 Hz、温补、高分辨率、连续模式、偏置抵消、BDU）。
- `CFG single`：不设置子地址 bit 7 的逐寄存器读取结果，应与连续读配置一致。
  `offset[LSB]` 为三轴用户偏移寄存器 `0x45..0x4A`，未标定时应检查是否为零；诊断不清除偏移。
- `raw burst` 与 `single`：连续读取六字节和逐地址单字节读取的三轴原始数。
  两次读取时间不同，可能属于相邻样本；不要求逐位一致，用于发现量级或字节顺序异常。
  诊断读取会消费输出数据，只用于独立测试、主循环单线程调用。
- 周期日志同时输出原始计数与 nT，转换关系为 `mag[nT] = raw × 150`，可核对单位换算。

`bsp_imu_mag_diagnostics()` 可在初始化失败后尝试回读，前提是已调用过磁力计初始化
以登记总线；返回成功才更新诊断结构，不把部分读取结果当作完整快照。

`APP_MAG_SELF_TEST_ENABLE` 当前为 `0`，避免对照测试混入内部自检激励。
改为 `1` 时，打印测试启动阶段执行一次 `bsp_imu_mag_self_test()`。
参考 ST 官方
<https://github.com/STMicroelectronics/STMems_Standard_C_drivers/blob/master/lis2mdl_STdC/examples/lis2mdl_self_test.c>：

1. 保存配置，切换为 `8C,00,10`（自检时关闭偏置抵消），逐寄存器验证写入结果。
2. 等待 20 ms，丢弃首组，采集 50 组未激励数据并求均值。
3. 启用内部自检激励，等待 60 ms，丢弃首组，再采集 50 组并求均值。
4. 每轴均值差的绝对值应在 15–500 mGauss，即 1.5–50 µT（1500–50000 nT）。
5. 无论采样成功、失败或超时，都尝试关闭自检、恢复三项配置并逐寄存器验证，
   等待 20 ms 后丢弃遗留输出，再继续普通磁场打印。恢复失败时将磁力计标为不可用。

自检为阻塞式诊断，仅在独立打印测试启动时调用，通常约 1.2 s；两阶段共用 3 s
等待期限，I²C 单笔超时仍为 10 ms，清理与恢复另有有限时长。启动期间保持板子静止，
正常打印恢复后再旋转。设 `APP_MAG_SELF_TEST_ENABLE=0` 可跳过自检，保留寄存器诊断。

自检返回 `BSP_OK` 表示流程和恢复成功，`result.passed` 才表示三个轴是否满足响应范围；
`result.restore_rc` 单独记录恢复结果。串口打印 `OFF[nT]`、`ON[nT]`、`delta[nT]` 和
`PASS/FAIL`。总线、等待超时或配置回读不符打印 `ERROR`，保留 BSP 错误码。
`diag after-self-test` 用于确认普通配置已恢复。内部自检通过不代表地磁绝对值或标定已验证，
仍需结合转动时的数据及周围磁场判断。

### 偏置抵消开关对照测试

当前 `APP_MAG_COMPARE_ENABLE=0`，对照测试关闭。启用磁力计独立测试并将此开关设为 1 后，在关闭自检激励的条件下自动重复以下过程：

1. 从 `B00` 开始，配置 `8C,00,10`，关闭偏置抵消。
2. 每次切换后等待 500 ms 并丢弃旧样本，打印寄存器诊断和 `MODE ... START`。
3. 按提示静止 5 s，看到 `ROTATE board slowly now` 后缓慢转动板子 10 s。
4. 输出本模式的样本数和磁场合量最小值、最大值、均值，再切到 `B02`，配置
   `8C,02,10`，启用每周期偏置抵消，重复静止和转动过程。

每组周期日志的 `mode=B00/B02` 标明模式，`phase=still/rotate` 标明提示阶段，
`norm[nT]` 是三轴磁场合量。每种模式持续 15 s，切换等待和串口输出另占少量时间；
建议从复位起记录 60–70 s 完整日志，以获得重复对照。切换失败会打印返回码并停止采样。
期间尽量保持周围磁铁、电机及钢铁物体位置不变，每种模式都按提示转动板子。

设 `APP_MAG_COMPARE_ENABLE=0` 则保持初始化的 `B02` 普通打印，不再自动切换。
静止、转动、稳定等待和打印间隔分别由 `APP_MAG_COMPARE_STILL_MS`、
`APP_MAG_COMPARE_PHASE_MS`、`APP_MAG_COMPARE_SETTLE_MS`、`APP_MAG_PRINT_PERIOD_MS`
控制，其中 `PHASE_MS` 为单种模式的总测量时长。

此测试用于定位偏置抵消与零附近输出的关系。关闭抵消时的读数可能包含传感器自身偏置，
不能据此认定地磁绝对值正确，也尚未将关闭偏置抵消作为正式应用配置。

## 编译校验

不含 HAL 的空壳部分可在主机上做语法检查：

```sh
gcc -std=c99 -Wall -Wextra -I bsp/include -I bsp/port -c bsp/src/*.c
```

`bsp/port/bsp_port_stm32.c` 依赖 `main.h`，只能在 Keil / arm-none-eabi 环境下编译。
