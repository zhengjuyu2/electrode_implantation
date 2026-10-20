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
| `bsp_can` | **已实现**：500 kbit/s 核对、1 条标准帧过滤器（默认接收全部）、发送等 TX 空位、Bus-Off 重启；扩展帧未分配过滤器故不支持 |
| `bsp_imu` | **已实现**：LSM6DSO（0x6A/0x6B 自适配）+ LIS2MDL（0x1E，可选），104 Hz、±2 g、250 dps |
| `bsp_oled` / `bsp_button` / `bsp_rotary` | 占位，主控板专用 |

## 编译校验

不含 HAL 的空壳部分可在主机上做语法检查：

```sh
gcc -std=c99 -Wall -Wextra -I bsp/include -I bsp/port -c bsp/src/*.c
```

`bsp/port/bsp_port_stm32.c` 依赖 `main.h`，只能在 Keil / arm-none-eabi 环境下编译。
