# Electrode Implantation Device

STM32G431 双板电极推进与回撤设备固件。

## 工程目录

| 目录 | 内容 | Keil 工程 |
| --- | --- | --- |
| `main/` | 主控板：踏板与模式控制、速度保存、OLED、姿态与力补偿、FT200XD 电脑遥测 | `main/MDK-ARM/electrode_implantation_device_main_control_g431.uvprojx` |
| `handheld/` | 手持板：传感器采集、伺服推进与回撤、直流电机动作和故障保护 | `handheld/MDK-ARM/electrode_implantation_device_g431.uvprojx` |

## 主要功能

- SIT3051TK、500 kbit/s CAN 双板命令与状态通信。
- 空闲、Speed、run 模式；三踏板控制与速度断电保存。
- 伺服实际位置回读、位置差估算速度、力监测和姿态重力补偿。
- 前进限制、超力回退、故障恢复及通信超时保护。
- OLED 显示，以及通过 FT200XD 向电脑 Qt 上传遥测。

详细接线、协议、标定和限制见各工程的 `app/README.md`、`bsp/README.md`，电脑协议见 `main/app/pc_communication.md`。

## 编译

使用 Keil MDK 和 ARM Compiler 5.06 update 7 打开相应 `.uvprojx` 工程。两个板的固件应配套编译和更新。

主控链接文件 `main/MDK-ARM/main_control.sct` 为速度保存预留末尾 4 KB Flash，重新生成工程时应保留该分区。

源码、启动文件、CubeMX `.ioc` 和本地驱动源码均已包含，可普通克隆，不需要初始化 Git 子模块。原工程的 LSM6DSO、LIS2MDL 驱动在此汇总仓库中按源码快照包含，许可证保留在各自驱动目录；原始开发工程不作修改。

本仓库排除编译产物、个人 Keil 调试配置、编辑器缓存及 OLED 示例压缩包。本次整理上传没有重新编译或进行硬件验证。

## 克隆

```sh
git clone https://github.com/zhengjuyu2/electrode_implantation.git
```
