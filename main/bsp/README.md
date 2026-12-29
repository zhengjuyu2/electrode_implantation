# 主控板 BSP

与手持端沿用 `bsp/include`、`bsp/src`、`bsp/port` 的组织方式和 `BSP_*` 返回码。公共头文件不依赖 HAL，STM32 外设操作位于实现文件中。

## 外设与接口

| 模块 | 硬件 | 行为 |
| --- | --- | --- |
| board / port | HAL SysTick、USART1 PA9/PA10 | 毫秒时基、延时、115200 8N1 的 `printf` |
| can | FDCAN1 PA11/PA12 | 500 kbit/s，标准经典帧，接收中断写入 16 帧队列 |
| pedal | 第一 PA2/ADC1 IN3、第二 PA0、第三 PA1/ADC1 IN2 | PA1/PA2 模拟输入、ADC/DMA 电压判定；PA0 上拉开关输入、低有效；20 ms 消抖 |
| button | MODE1/PC14、MODE2/PC15 | 分别切换到下一个、上一个模式；PC15 在故障时长按复位 |
| i2c | I2C1 SCL=PA15、SDA=PB7 | 7 位地址的探测、读、写；开漏输出，需外部上拉 |
| oled | I2C1，地址 0x3C，128×64 | 像素、6×12 ASCII 文本、格式化文本、分块刷新 |
| settings | 内部 Flash 末尾两页，共 4 KB | 速度记录追加写入、双页轮换、上电恢复 |

USART1 输出是阻塞发送，不在中断中打印。所有 BSP API 除 HAL 回调外均由主循环调用；当前实现不支持多任务并发调用。阻塞 CAN、I²C 和日志操作会占用主循环时间，应限制日志长度，并优先使用 CAN 的零超时参数。

六姿态日志使用 `bsp_debug_write_chunk()`，每次接受 1～8 字节，USART1 HAL 超时 2 ms，
由应用分轮推进整行输出；普通 `printf` 的行为不变。

## 当前启动与调度

`main.c` 先执行 CubeMX 的 GPIO、DMA、ADC1 和其它外设初始化，再初始化 board、MODE1/MODE2 按键、混合输入踏板、OLED 和 CAN 应用。踏板初始化执行 ADC 单端校准。循环依次运行 pedal、button、CAN 接收、应用控制、OLED 分块传输，最后延时 1 ms。

接线参数集中在 `app/include/app_config.h`。踏板按 PA2/PA0/PA1 启用，位置增大为前进，方向配置已启用。run 中第一踏板向 2000 前进，第三踏板向 0 后退，松开或同时踩两个方向踏板时停止。按键默认低有效并配置上拉，OLED 沿用现有模块驱动，显示接线与复位仍需上板核对。

## 踏板

踏板接口为 `bsp_pedal_init(config)`：PA2 为第一踏板电位器，PA1 为第三踏板电位器，二者使用模拟输入、不启用内部上下拉；PA0 为第二踏板开关，使用上拉 GPIO 输入，低电平为按下。`config` 分别指定两个电位器的 12 位 ADC 按下/释放阈值，必须满足按下阈值小于释放阈值，且不超过 4095。

2026-11-06 上板实测原始 ADC 值：P1 松开/踩到底约为 2370/1880，P3 为 3950/3490。阈值在 `app/include/app_config.h` 中按两路分别配置：P1 不高于 2100 为按下、不低于 2250 为释放；P3 不高于 3650 为按下、不低于 3800 为释放，各自滞回区保持原判定。此前统一电压换算阈值与实测不符，现直接使用 12 位 ADC 原始码值。三路均进行 20 ms 消抖；启动后或输入失效恢复后，三个踏板必须先稳定释放一次，`state_valid` 才有效。上电处于按下或滞回区的模拟踏板不能被当作已经释放。

每 5 ms 尝试启动一次 ADC1 双通道单次 DMA，rank 1=PA2 / IN3，rank 2=PA1 / IN2，DMA1 Channel1 将两个半字写入一个 32 位缓冲。DMA/ADC IRQ 通过 HAL 回调发布完成或错误标志，主循环在完成后调用 `HAL_ADC_Stop_DMA()`，清除 ADC DMAEN 并停止 ADC，再消费结果，随后重新启动下一次采样。单次请求达到数量上限后必须复位，否则后续转换可能无 DMA 请求，导致超时并反复清除有效状态。主循环不等待转换。`read()` 返回 `pedal1_pressed`、`pedal2_pressed`、`pedal3_pressed` 及 `pedal1_adc`、`pedal3_adc` 原始值；逻辑字段为 1 表示按下，模拟引脚本身不会被驱动为低电平。

先调用 `step()`，再读取快照。ADC/DMA 错误、等待完成超过 10 ms 或样本超过 30 ms 未更新时，清除有效状态和已释放标记；恢复后重新等待三路释放。上层在输入无效时发送 STOP，并等待重新释放后才允许运动。PA0 不启用 EXTI。

## CAN

两块板子的 SIT3051TK 使用相同接线：RX（RXD，收发器输出）接 STM32 PA11 / FDCAN1_RX，TX（TXD，收发器输入）接 STM32 PA12 / FDCAN1_TX，GPIO 复用均为 AF9。当前 `Core/Src/fdcan.c` 与 CubeMX `.ioc` 已按此配置。

板间通过两颗收发器的 CANH 对接 CANH、CANL 对接 CANL；两端均使用 500 kbit/s 经典 CAN。

接收路径：`FDCAN1_IT0_IRQHandler` → `HAL_FDCAN_IRQHandler` → `HAL_FDCAN_RxFifo0Callback` → 软件队列 → 主循环 `bsp_can_recv()`。

G431 的硬件 RX FIFO0 为 3 帧，软件队列为 16 帧。队列满时丢弃新帧，`bsp_can_rx_dropped()` 记录软件丢帧数；`bsp_can_rx_overruns()` 记录硬件 FIFO 消息丢失通知次数，不保证等于精确丢帧数。

当前 CubeMX 标准过滤器数量为 0，硬件全局过滤接收标准数据帧，拒绝扩展帧和远程帧。初始化后调用 `bsp_can_set_filter(id, mask)` 设置中断中的软件过滤，匹配条件是 `((received_id ^ id) & mask) == 0`。不匹配帧仍会占用硬件接收带宽；默认全部标准数据帧进入软件队列。

`bsp_can_recv(frame, 0)` 不等待，无帧返回 `BSP_ETIMEOUT`。`bsp_can_send(frame, 0)` 不等待空闲发送槽，满时返回 `BSP_EBUSY`；非零超时只限制等待发送槽的时间。发送成功表示已加入硬件发送队列，不表示已上总线或收到 ACK。CubeMX 当前关闭自动重发。

`bsp_can_busoff_clear()` 显式停止并重启外设，成功时保留软件队列和计数；故障恢复策略由应用决定。

## 速度掉电保存

`bsp_settings_load_speed()` 读取最近有效速度，未找到记录返回 `BSP_ENODEV`，由应用回退默认值。`bsp_settings_save_speed()` 仅接受 1～500；值未改变时不重复写入。只适用于当前 STM32G431CB 的 128 KB Flash、2 KB 页结构，初始化访问前核对容量。

预留 `0x0801F000～0x0801FFFF` 两页（第 62、63 页）；每条 16 字节，包含递增序号、速度及反码、校验和与格式标记。先编程数据双字，再编程提交双字，最后回读核对。扫描忽略未通过校验的记录；已占用的无效记录不重复编程。页满后擦除另一页并写新值，保留上一页，下一次换页才回收旧页；每页 128 条，减少擦除频率。Flash 由主循环通过 HAL 同步擦写，接口不在中断调用。

Keil 工程的 IROM 长度已缩为 `0x1F000`，并启用 `MDK-ARM/main_control.sct`，防止链接代码覆盖设置区。重新生成工程时须保留源文件和链接分区。下载工具全片擦除会清空速度记录，普通关机、复位不清除。

## 按键

逐个调用 `bsp_button_init(id, active_low)`，驱动配置上拉/下拉输入。每轮调用 `bsp_button_step()`，稳定 20 ms 后确认状态并产生一次 `BSP_BTN_PRESS`；800 ms 产生一次长按，短按在释放后产生。启动时已按住的键须先释放，避免开机误触发。

每个按键最多暂存 4 个事件，`bsp_button_poll()` 消费事件，`bsp_button_dropped()` 查询溢出计数，`bsp_button_is_pressed()` 读取消抖状态。GPIO 虽然配置成 EXTI 输入，目前按键模型使用主循环轮询，不依赖 EXTI 回调。

## OLED

初始化命令与 6×12 字库取自项目根目录的 `02-2.42OLED显示屏STM32F103RCT6_IIC例程.zip`。仅移植显示协议与字库，底层使用本板硬件 I2C1。该例程不能确认控制器具体型号，当前实现针对例程对应模块，尚未实机验证。

例程使用 PD2 复位，但本工程没有 OLED 复位输出配置。接线需确认屏幕具备上电复位，或先由板级代码操作实际 RESET 引脚，再调用 `bsp_oled_init()`；驱动不操作例程中的 PD2。`init()` 有 200 ms 上电等待，仅用于启动阶段，随后排队清屏并在清屏传输完成后开显示。

`clear()`、`pixel()`、`text()`、`printf()` 修改绘图缓冲。文本使用像素坐标，支持 ASCII 32～126 和换行，不支持中文与自动折行；超出屏幕返回 `BSP_EINVAL`，此前已绘制部分保留。

应用层开机默认显示中文“空闲模式”，使用 `pixel()` 与四个固定 16×16 字模绘制；另两个模式显示 ASCII 文本“Speed”“run”。PC14 按空闲模式 → Speed → run → 空闲模式循环切换，PC15 反向切换；`text()` 本身仍只支持 ASCII。

`bsp_oled_flush()` 复制一份缓冲快照并提交刷新，成功表示排队完成；刷新期间再次提交返回 `BSP_EBUSY`，可以继续修改绘图缓冲。主循环持续调用 `bsp_oled_step()`，每次最多传输 16 字节像素，`BSP_EBUSY` 表示尚未完成，`BSP_OK` 表示已完成或无待刷新数据。传输错误保留进度，后续 step 可重试。

100 kHz I²C 下，每块含寻址命令约占 2.2 ms，总共 64 块，整屏至少约 140 ms，还需加主循环调度时间。它是分块阻塞传输，不是 I²C DMA。显示总线卡住时，HAL 自身的忙等待及传输超时也会影响循环周期，踏板有效性依靠时间戳检测。

## 工程维护

Keil 工程已加入全部 BSP 源文件和 `../bsp/include;../bsp/port` 包含路径。`.ioc` 与 Core 中同步加入 FDCAN1 IT0、优先级 5，使后续 CubeMX 生成保留中断配置。其他接入代码放在 main.c 的 USER CODE 区域。

HAL FDCAN FIFO0 回调由 `bsp_can.c` 实现，ADC 完成/错误回调由 `bsp_pedal.c` 实现，请避免重复定义。CubeMX 已启用 ADC1、DMA1 Channel1 及对应 NVIC 配置，重新生成工程后检查 ADC 顺序 PA2→PA1、DMA 半字递增传输、PA0 上拉输入及 Keil 的 BSP 分组和包含路径。

本次验证：Keil 工程全部 41 个 C 文件经 ARM Compiler 5.06u7 编译通过，无编译警告，启动汇编及完整固件链接通过，ROM 约 31.6 KB。未进行上板验证，需确认 Flash 掉电恢复、换页及异常写入行为，以及两路踏板阈值、PA0 上拉输入、CAN 通信与 OLED 显示。
