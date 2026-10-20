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
| `bsp_servo` | **已实现**：USART3 921600，`55 AA \| LEN \| ID \| CMD \| REG \| PAYLOAD \| CKSUM`；`extend/read_status/stop/ping`，帧解析在中断里逐字节进行 |
| `bsp_ads1220` | **已实现**：SPI1 Mode1/2.25 MHz，RESET→WREG(0x0C/0xA4/0xC0)→回读校验，600 SPS 连续，DRDY 轮询取 24 位 |
| `bsp_can` | **已实现**：500 kbit/s 核对、1 条标准帧过滤器（默认接收全部）、FIFO0 接收中断入 16 帧软件队列、主循环出队、发送等 TX 空位、Bus-Off 重启；扩展帧未分配过滤器故不支持 |
| `bsp_imu` | **已实现**：LSM6DSO（0x6A/0x6B 自适配）+ LIS2MDL（0x1E，可选），104 Hz、±2 g、250 dps |
| `bsp_oled` / `bsp_button` / `bsp_rotary` | 占位，主控板专用 |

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

## 编译校验

不含 HAL 的空壳部分可在主机上做语法检查：

```sh
gcc -std=c99 -Wall -Wextra -I bsp/include -I bsp/port -c bsp/src/*.c
```

`bsp/port/bsp_port_stm32.c` 依赖 `main.h`，只能在 Keil / arm-none-eabi 环境下编译。
