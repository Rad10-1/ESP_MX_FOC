# ESP32 MX FOC - 无刷电机矢量控制

基于 ESP32 + ESP-IDF 框架实现的无刷电机 FOC (Field Oriented Control) 矢量控制固件。

## 功能特性

- **矢量控制 (FOC)**: 基于 SVPWM 的磁场定向控制
- **三环控制**: 电流环、速度环、位置环（角度环）
- **参数可调**: 通过串口命令实时调节 PID 参数
- **模式切换**: 力矩模式 / 速度模式 / 三环模式 / 力位模式
- **状态监控**: 实时电流、角度、速度、目标值打印
- **上位机**: 配套 Python 图形化调试工具

## 硬件配置

| 项目 | 参数 |
|------|------|
| 主控 | ESP32 |
| 驱动 | 三相半桥驱动（使能引脚兼容可配置） |
| 采样 | 双电阻/单电阻电流采样 |
| PWM频率 | 20 kHz（默认） |

## 软件架构

```
┌──────────────────────────────────────────┐
│               main.cpp                  │  应用入口
├──────────────────────────────────────────┤
│           DengFOC.cpp/.h                │  FOC 核心控制
├──────────────────────────────────────────┤
│     hardware_config.cpp/.h              │  硬件配置（GPIO/PWM/ADC/UART）
├──────────────────────────────────────────┤
│       motor_config.cpp/.h               │  电机参数管理
├──────────────────────────────────────────┤
│           pid.cpp/.h                    │  PID 控制器
├──────────────────────────────────────────┤
│     lowpass_filter.cpp/.h               │  低通滤波器
├──────────────────────────────────────────┤
│     MXLEMMINGObserver.cpp/.h            │  观测器（角度/速度估算）
├──────────────────────────────────────────┤
│     InlineCurrent.cpp/.h                │  电流采样
├──────────────────────────────────────────┤
│         OneButton.cpp/.h                │  按键驱动（备用）
└──────────────────────────────────────────┘
```

## 编译与烧录

### 前置条件

- [ESP-IDF v5.x](https://docs.espressif.com/projects/esp-idf/)
- Python 3.7+
- CMake / Ninja

### 编译

```bash
idf.py build
```

### 烧录

```bash
idf.py flash monitor
```

## 串口命令

连接到串口监视器（默认波特率 115200）后可使用以下命令：

| 命令 | 说明 | 示例 |
|------|------|------|
| `help` | 显示帮助 | `help` |
| `mode <0-3>` | 切换运行模式 | `mode 2` |
| `pos <值>` | 设置目标位置（度） | `pos 180` |
| `vel <值>` | 设置目标速度 | `vel 50` |
| `cur <值>` | 设置目标电流 | `cur 1.5` |
| `<数值>` | 根据当前模式设置目标 | `100` |
| `pid_angle P I D ramp limit` | 设置角度环 PID | `pid_angle 1 0 0 100000 200` |
| `pid_vel P I D ramp limit` | 设置速度环 PID | `pid_vel 0.2 0 0 100000 12` |
| `pid_cur P I D ramp limit` | 设置电流环 PID | `pid_cur 1 100 0 100000 24` |
| `pid` 或 `pid_get` | 查询当前 PID 参数 | `pid` |
| `print on/off` | 开关状态信息打印 | `print off` |
| `stop` | 停止电机 | `stop` |

### 运行模式说明

| 模式编号 | 名称 | 说明 |
|---------|------|------|
| 0 | 力矩模式 | 直接输出给定电流/力矩 |
| 1 | 速度闭环 | 速度环 + 电流环 |
| 2 | 三环模式 | 位置环 + 速度环 + 电流环（推荐） |
| 3 | 力位模式 | 位置环 + 电流环 |

## 上位机调试工具

位于 `tools/` 目录，提供图形化界面进行参数调试：

```bash
cd tools
pip install pyserial matplotlib numpy
python motor_debugger.py
```

或直接双击 `启动调试工具.bat`（Windows）。

## 目录结构

```
ESP_MX_FOC/
├── main/                     # 核心源代码
│   ├── DengFOC.cpp/.h        # FOC 控制核心
│   ├── hardware_config.cpp/.h # 硬件配置
│   ├── motor_config.cpp/.h   # 电机参数
│   ├── pid.cpp/.h            # PID 控制器
│   ├── lowpass_filter.cpp/.h # 低通滤波
│   ├── MXLEMMINGObserver.cpp/.h # 观测器
│   ├── InlineCurrent.cpp/.h  # 电流采样
│   ├── main.cpp              # 入口
│   └── CMakeLists.txt
├── tools/                    # 上位机工具
│   ├── motor_debugger.py     # 调试程序
│   └── 启动调试工具.bat      # 启动脚本（Windows）
├── CMakeLists.txt            # 工程配置
├── sdkconfig                 # ESP-IDF 配置
├── sdkconfig.defaults        # 默认配置
└── README.md                 # 本文件
```

## 许可证

本项目代码仅供学习和研究使用。
