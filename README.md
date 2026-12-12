# WDU-Y-Crane-Infantry

基于 **STM32F407（RoboMaster C 板）** 与 **FreeRTOS** 的步兵机器人单板电控固件，采用 **BSP → Modules → Application** 三层解耦架构及轻量级发布/订阅消息中心（`message_center`），支持 X 型全向轮底盘、双达妙 `DM4310` 陀螺仪闭环云台、富斯 `FS-i6X`（SBUS）/ 大疆 `DT7`（DBUS）双遥控切换以及 **USB CDC（VCP）自瞄通信**。

---

## 硬件配置与总线分配

| 子系统 | 执行器 / 传感器 | 接口与 ID | 说明 |
| :--- | :--- | :--- | :--- |
| **主控** | STM32F407IGTx（Cortex-M4F） | 单板控整车（`ONE_BOARD`） | 1 MB Flash / 128 KB RAM |
| **IMU** | 板载 BMI088 + IST8310 | SPI1 / I2C3 | 1 kHz 四元数 EKF 解算 + 500 Hz 恒温控制 |
| **底盘** | 4 × M3508（X 型全向轮） | `CAN1` · ID `1 / 2 / 3 / 4` | 含功率控制与变速小陀螺策略（`CHASSIS_OMNI_X`） |
| **云台 Yaw** | 达妙 DM4310 | `CAN1` · `tx_id = 1`, `rx_id = 0x11` | `NORMAL_MODE` 纯力矩下发（500 Hz），IMU `YawTotalAngle` / `Gyro[2]` 闭环 |
| **云台 Pitch** | 达妙 DM4310 | `CAN2` · `tx_id = 2`, `rx_id = 0x12` | `NORMAL_MODE` 纯力矩下发（500 Hz），IMU `Roll` / `Gyro[1]` 闭环，限位 `2°~30°` |
| **发射机构** | 2 × M3508 摩擦轮 + 1 × M2006 拨盘 | `CAN2` · ID `1 / 2`（摩擦轮）、ID `3`（拨盘） | 拨盘减速比 36:1 |
| **遥控器** | 富斯 FS-i6X + iA6B（SBUS） | `USART3` | 默认启用 `USE_FS_I6X_RC`，注释可切回大疆 DT7 |
| **视觉上位机** | USB CDC 虚拟串口（VCP） | USB FS（`VISION_USE_VCP`） | Seasky 协议，1 kHz 下发姿态，100 ms 离线看门狗 |

---

## 软件架构与目录结构

```text
Y_Crane_Robot/
├── application/              # 应用层 (业务逻辑与任务调度)
│   ├── robot.c / robot_def.h # 整车初始化与全局参数配置宏
│   ├── robot_task.h          # FreeRTOS 任务定义与周期配置
│   ├── cmd/                  # 遥控/自瞄指令仲裁 (robot_cmd.c)
│   ├── chassis/              # 底盘运动学解算 (omni / mecanum / steering / balance)
│   ├── gimbal/               # 双 DM4310 云台闭环控制 (gimbal.c)
│   └── shoot/                # 摩擦轮与拨盘控制 (shoot.c)
├── modules/                  # 功能模块层
│   ├── motor/                # DJI / DM / LK / HT / Servo / Stepper 电机驱动与功率控制
│   ├── imu/                  # BMI088 驱动与 INS 姿态解算任务
│   ├── algorithm/            # PID、卡尔曼滤波、四元数 EKF、CRC8/CRC16
│   ├── master_machine/       # 上位机通信 (master_process.c, seasky_protocol.c)
│   ├── remote/               # FS-i6X (SBUS) 与 DT7 (DBUS) 遥控解析
│   ├── referee/              # 裁判系统与 UI 绘制
│   ├── message_center/       # 应用间 Pub/Sub 通信中心
│   └── daemon/               # 模块离线看门狗
├── bsp/                      # 板级外设封装 (CAN / USART / SPI / USB / DWT / LOG 等)
├── Src/ Inc/ Drivers/        # STM32CubeMX 生成代码与 HAL / FreeRTOS 库
├── cmake/                    # ARM GCC 工具链配置
├── docs/                     # 技术文档 (含 PRBS-ISID 云台系统辨识原理解析 PDF)
├── CMakeLists.txt
└── CMakePresets.json         # Debug / Release 构建预设 (Ninja)
```

### FreeRTOS 任务调度

| 任务名 | 运行频率 | 优先级 | 职责 |
| :--- | :---: | :---: | :--- |
| `instask` | `1000 Hz` | `AboveNormal` | BMI088 读取、四元数姿态解算、`VisionSend()` 发送视觉帧 |
| `motortask` | `1000 Hz` | `Normal` | DJI 电机控制、底盘功率控制、DM4310 控制（2 分频 = `500 Hz`） |
| `robottask` | `200 Hz` | `Normal` | `RobotCMDTask`、`GimbalTask`、`ChassisTask`、`ShootTask` |
| `daemontask` | `100 Hz` | `Normal` | 各模块在线看门狗检查与蜂鸣器报警 |

---

## 遥控器按键说明（富斯 FS-i6X）

| 通道 / 控件 | 功能说明 |
| :--- | :--- |
| **SWA（CH6 两档）** | 上拨 = 急停卸力（开机安全默认）；下拨 = 整车使能 |
| **SWC（CH5 三档）** | 上 = 底盘不跟随 + 云台自由；中 = 底盘跟随 + 云台陀螺仪；下 = 变速小陀螺 + 云台陀螺仪 |
| **SWB（CH7 两档）** | 下拨 = 开启摩擦轮；上拨 = 关闭摩擦轮 |
| **SWD（CH8 两档）** | 下拨 = 手动拨弹连发；上拨 = 停止拨弹 |
| **VRA（CH9 左旋钮）** | 正式模式（`VISION_ALWAYS_ON_TEST = 0`）下，顺时针拧过 `> 200` 开启自瞄，归零关闭 |
| **左摇杆（CH3 / CH4）** | 控制云台 Pitch / Yaw 角度增量 |
| **右摇杆（CH1 / CH2）** | 控制底盘前后 / 左右平移速度 |

> **自瞄测试模式提示**：当前 [application/robot_def.h](application/robot_def.h) 中 `#define VISION_ALWAYS_ON_TEST 1` 为开启状态，方便台架免遥控直接联调自瞄（未开遥控或 `SWA` 上拨时，底盘与发射机构强制卸力保护，仅云台自动使能并响应上位机目标角）。**上场或正式整车调试前请务必将其改为 `0`。**

---

## 上位机 USB CDC 自瞄通信协议（Seasky）

- **物理层**：USB Full-Speed CDC 虚拟串口（`#define VISION_USE_VCP`），无需配置波特率。
- **字节序**：全部字段采用**小端序（Little-Endian）**。
- **通用帧结构**：
  ```text
  [0] 0xA5 (SOF) | [1..2] data_len | [3] CRC8(0..2) | [4..5] cmd_id | [6..7] flags_reg | [8..8+4N-1] N×float | [尾2B] CRC16
  ```
- **校验算法**（注意与大疆裁判系统 CRC 表不同）：
  - **CRC8**（[modules/algorithm/crc8.c](modules/algorithm/crc8.c)）：多项式 `0x31`（MSB-first 不反转），初值 `0x00`，无异或输出（SHT75 / CRC-8-NRSC5）。
  - **CRC16**（[modules/algorithm/crc16.c](modules/algorithm/crc16.c)）：多项式 `0xA001`（反转 `0x8005`），初值 `0xFFFF`，无异或输出（标准 CRC-16/MODBUS）。

### 1. 下位机 → 上位机（22 字节，1 kHz）
- `data_len = 14`，`cmd_id = 0x0002`
- `flags_reg`：`bits[1:0] = enemy_color`（`1=蓝, 2=红`），`bits[3:2] = work_mode`（`0=自瞄, 1=小符, 2=大符`），`bits[15:8] = bullet_speed`（`m/s`）
- `float[3]`：`[yaw_deg, pitch_deg, roll_deg]`（单位 **度**；本车 C 板安装方向已映射：`INS.Yaw → yaw`，`INS.Roll → pitch`，`INS.Pitch → roll`）

### 2. 上位机 → 下位机（18 字节，建议 100~500 Hz）
- `data_len = 10`，`cmd_id` 须为**非零值**（如 `0x0001`）
- `flags_reg`：`bits[1:0] = fire_mode`（`0=不开火, 1=自动开火, 2=仅自瞄`），`bits[3:2] = target_state`（`0=无目标, 1=跟踪收敛中, 2=可开火`），`bits[15:8] = target_type`
- `float[2]`：**`[target_pitch_deg, target_yaw_deg]`**（注意顺序先 Pitch 后 Yaw；采用 **IMU 世界系绝对目标角**，单位 **度**，下位机自动处理 Yaw ±180° 最短路径过零与 Pitch 软件限位）

---

## 编译与烧录

### 环境要求
- `CMake >= 3.22`
- `Ninja`
- `arm-none-eabi-gcc`（Cortex-M4F 硬浮点）
- ST-Link / J-Link（推荐使用 VS Code + STM32Cube / EmberProbe 烧录调试）

### 命令行构建

```bash
# 配置并编译 Debug 固件
cmake --preset Debug
cmake --build --preset Debug

# 配置并编译 Release 固件
cmake --preset Release
cmake --build --preset Release
```

编译产物位于 `build/Debug/basic_framework.elf` 或 `build/Release/basic_framework.elf`。

---

## 常用配置入口

主要参数集中定义在 [application/robot_def.h](application/robot_def.h)：
- **板型与底盘构型**：`ONE_BOARD` / `CHASSIS_OMNI_X`
- **云台归中与限位**：`YAW_CHASSIS_ALIGN_ANGLE`、`PITCH_MIN_ANGLE`、`PITCH_MAX_ANGLE`
- **视觉默认配置（无裁判系统兜底）**：`VISION_DEFAULT_ENEMY_COLOR`、`VISION_DEFAULT_BULLET_SPEED`、`VISION_ALWAYS_ON_TEST`
- **达妙电机映射与周期**：[modules/motor/DMmotor/dmmotor.h](modules/motor/DMmotor/dmmotor.h) 中的 `DM_TASK_CYCLE`、`DM_P_MAX`、`DM_V_MAX`、`DM_T_MAX`（须与达妙调试助手中电机内部参数保持一致）

---

## 参考文档
- [docs/RM2027_Reborn_云台系统辨识方案原理详解.pdf](docs/RM2027_Reborn_云台系统辨识方案原理详解.pdf)：云台在线系统辨识（PRBS-ISID）原理与适配解析。
- 底层框架参考自湖南大学跃鹿战队开源基础框架 `basic_framework`。
