# stm32h7-wheel-leg-robot

第九届（2026）全国大学生嵌入式芯片与系统设计竞赛（芯片应用赛道）作品源码：基于 `STM32H723VGT6` 与 `ESP32-C3` 的轮腿复合可跳跃机器人控制系统。

实机平衡、转向与腿长调节测试视频：<https://zhaobig38-lgtm.github.io/embodied-demos/#wheel-leg>

![STM32H723VGT6 主控板](docs/stm32h723_board.jpg)

## 硬件配置

- **运动主控**：达妙 `STM32H723VGT6` 开发板（ARM Cortex-M7，480MHz，双精度 FPU，板载 `BMI088` 六轴 IMU）
- **驱动电机**：双路 CAN-FD（`FDCAN1` / `FDCAN2`），MIT 力矩模式驱动 4 台达妙直驱无刷电机
  - `FDCAN1`：左腿关节电机（`ID 0x03`，DM3507）+ 左驱动轮电机（`ID 0x04`，DM3510）
  - `FDCAN2`：右腿关节电机（`ID 0x01`，DM3507）+ 右驱动轮电机（`ID 0x02`，DM3510）
- **无线遥控**：`ESP32-C3` 作为 BLE 主机连接蓝牙手柄，解析 HID 报文后封装为 8 字节定长帧（`0xA5` 帧头 + 按键 + 转向/前进/横滚/腿长 + 校验和 + `0x7D` 帧尾），以 `115200-8N1` 下发至 `STM32H7` 的 `UART10`（`PE2/PE3`，DMA 空闲接收 + 三重校验循环移位对齐）
- **波形调试**：`USART1` / USB CDC 连接 `VOFA+` 上位机实时观测状态量与整定增益

## 目录结构

```text
├── Core/                        # STM32CubeMX 外设初始化（FDCAN / SPI2 / UART10-DMA / FreeRTOS）
├── User/
│   ├── APP/
│   │   ├── INS_task.c           # 1kHz BMI088 采样与 Mahony / EKF 四元数姿态解算任务
│   │   └── chassisR_task.c      # 1kHz 底盘控制：一阶倒立摆 LQR 平衡、变腿长、横滚补偿与四阶段跳跃状态机
│   ├── Algorithm/
│   │   ├── VMC/VMC_calc.c       # 五连杆正运动学、雅可比矩阵虚拟力矩映射与地面支持力估算离地检测
│   │   ├── mahony/              # Mahony 互补滤波姿态解算
│   │   ├── EKF/                 # QuaternionEKF 扩展卡尔曼姿态解算
│   │   └── PID/                 # 腿长、横滚、航向与防劈叉 PD/PID 控制器
│   ├── Bsp/                     # FDCAN 收发、UART10-DMA 帧对齐解析、DWT 计时、VOFA+ 调试接口
│   └── Devices/                 # BMI088 SPI 驱动、达妙电机 MIT 模式 CAN 协议封装
├── ESP32C3_Gamepad_Receiver/    # ESP32-C3 NimBLE 蓝牙手柄接收与串口帧发送固件（Arduino）
├── Drivers/                     # STM32H7xx HAL 与 CMSIS 核心头文件
├── Middlewares/                 # FreeRTOS（CMSIS-RTOS v2）与 USB Device 协议栈
├── MDK-ARM/                     # Keil MDK-ARM 5 工程文件（CtrlBoard-H7_IMU.uvprojx）
└── CtrlBoard-H7_IMU.ioc         # STM32CubeMX 配置文件
```

## 核心控制说明

1. **LQR 自平衡与差速转向（`User/APP/chassisR_task.c`）**：建立轮腿一阶倒立摆状态反馈模型，输出轮端平衡驱动力矩并叠加航向角/角速度 PD 转向力矩；轮电机工作于纯力矩模式（`Kp = 0, Kd = 0`）。
2. **五连杆 VMC 虚拟模型控制（`User/Algorithm/VMC/VMC_calc.c`）**：由左右关节电机角度解算虚拟腿长 $L_0$ 与摆角 $\theta$，将腿长推力 $F_0$ 与防劈叉/平衡虚拟力矩 $T_p$ 经五连杆雅可比矩阵映射为关节前馈力矩，同时结合机体竖直运动加速度反推地面支持力 $F_N$ 用于离地判定。
3. **四阶段跳跃越障状态机**：在手柄先后触发“预备跳跃”与“跳跃”互锁按键后，依次执行 `压腿蓄力 → 大推力蹬伸起跳 → 腾空收腿 → 触地恢复 LQR 平衡`（含助跑后的行进间跳跃 `movejump`），并具备俯仰大倾角倒地检测与自复位逻辑。

*注：底层运动控制部分基于达妙开源桌面轮足基础框架二次开发，完成了 ESP32-C3 BLE 遥控通信与 DMA 三重帧校验对齐、四阶段跳跃/行进跳跃状态机及整机参数整定。源码注释已统一转为 UTF-8 编码以便在网页直接阅读。*

## 编译与烧录

- **STM32H7 主控**：使用 Keil MDK-ARM 5（ARM Compiler 6）打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx` 编译，经 ST-Link / J-Link 烧录。
- **ESP32-C3 接收端**：使用 Arduino IDE（安装 `NimBLE-Arduino` 库）打开 `ESP32C3_Gamepad_Receiver/ESP32C3_Gamepad_Receiver.ino`，开发板选 `ESP32C3 Dev Module` 上传，并将 `GPIO20 (TX)` 接至主控板 `UART10_RX (PE2)`。
