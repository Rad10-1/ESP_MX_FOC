# ESP32 FOC 电机控制器

基于 ESP32-WROOM-32D 的高性能无刷电机 FOC 控制器项目。

## 功能特性

### 🎯 核心功能
- **FOC 电机控制**：高性能无刷电机磁场定向控制
- **双核隔离**：FOC控制与通信完全隔离，零干扰
- **异步串口打印**：FreeRTOS队列传递，不阻塞FOC

### 📡 三种通信方式

| 方式 | 特点 |
|-----|------|
| **串口控制** | 异步非阻塞打印，命令响应 |
| **BLE蓝牙** | 支持命令写入 + 状态Notify推送 |
| **WiFi Web** | 热点模式，网页控制界面 |

### 🔧 控制模式
- **力矩模式 (MODE_TORQUE)**：直接控制电流
- **速度闭环 (MODE_VELOCITY)**：速度PID控制
- **三环模式 (MODE_POSITION_VELOCITY)**：位置+速度+电流三环控制
- **力位模式 (MODE_POSITION_TORQUE)**：位置+电流控制

## 硬件配置

### 电机参数
- 极对数：5
- 定子电阻：0.275 Ω
- 定子电感：0.0001 H
- KV值：400
- 电压限制：24.0 V
- 电流限制：10.0 A

### GPIO配置
- PWM_A/B/C：GPIO 22, 25, 26
- 电流采样：GPIO 34, 35
- 使能引脚：GPIO 32, 33

### 串口配置
- UART_NUM_0
- 波特率：115200
- TX：GPIO 1
- RX：GPIO 3

## 软件架构

### 核心分配（双核隔离）

| 核心 | 任务 | 优先级 |
|-----|------|-------|
| **Core 1** | FOC电机控制循环 | 高优先级 |
| **Core 0** | BLE蓝牙 + WiFi Web + 异步串口打印 | 低优先级 |

### 目录结构

```
main/
├── DengFOC.cpp          # FOC核心控制逻辑
├── DengFOC.h            # FOC头文件
├── ble_control.cpp      # BLE蓝牙控制模块
├── ble_control.h        # BLE头文件
├── wifi_control.cpp     # WiFi Web控制模块
├── wifi_control.h       # WiFi头文件
├── hardware_config.cpp  # 硬件配置
├── hardware_config.h    # 硬件配置头文件
├── motor_config.cpp     # 电机参数配置
├── motor_config.h       # 电机参数头文件
├── MXLEMMINGObserver.cpp # 状态观测器
├── MXLEMMINGObserver.h   # 状态观测器头文件
├── main.cpp             # 主入口
└── CMakeLists.txt       # CMake配置
```

## 通信协议

### 1. 串口控制

#### 命令列表

| 命令 | 说明 | 示例 |
|-----|------|-----|
| `help` / `?` | 显示帮助信息 | `help` |
| `mode <模式>` | 设置运行模式 | `mode position` |
| `mode` | 查询当前模式 | `mode` |
| `pos <数值>` | 设置目标位置 | `pos 180` |
| `vel <数值>` | 设置目标速度 | `vel 100` |
| `cur <数值>` | 设置目标电流 | `cur 0.5` |
| `<数值>` | 直接设置目标值 | `100` |
| `pid` / `pid_get` | 查看PID参数 | `pid` |
| `pid_angle P I D ramp limit` | 设置角度环PID | `pid_angle 1 0 0 100000 200` |
| `pid_vel P I D ramp limit` | 设置速度环PID | `pid_vel 0.01 0.01 0 1000 1.0` |
| `pid_cur P I D ramp limit` | 设置电流环PID | `pid_cur 1 100 0 100000 24` |
| `print on` / `print off` | 开启/关闭状态打印 | `print on` |
| `print` | 查询打印状态 | `print` |
| `stop` | 停止电机 | `stop` |
| `wifi` | 查询WiFi状态 | `wifi` |
| `wifi on` / `wifi off` | 开启/关闭WiFi | `wifi on` |
| `ble` | 查询BLE状态 | `ble` |
| `ble on` / `ble off` | 开启/关闭BLE | `ble on` |

#### 状态输出格式
```
电流,角度,速度,目标值
例如: 0.50,90.00,100.00,180.00
```

### 2. BLE蓝牙控制

#### 设备信息
- **设备名称**：`ESP_FOC_Motor`
- **Service UUID**：`0x00FF`
- **CMD特征值 (Write)**：`0xFF01` - 接收控制命令
- **STATUS特征值 (Read/Notify)**：`0xFF02` - 状态反馈

#### 使用方法
1. 使用 nRF Connect 或 BLE Scanner 扫描并连接设备
2. 向特征值 `0xFF01` 写入命令文本
3. 订阅特征值 `0xFF02` 接收状态推送

#### 命令格式
与串口命令格式相同，例如：
- `pos 180`
- `vel 100`
- `mode position`

### 3. WiFi Web控制

#### WiFi配置
- **热点名称**：`ESP_FOC_Motor`
- **密码**：`12345678`
- **访问地址**：`http://192.168.4.1`

#### 功能
- 实时状态显示（电流/角度/速度/目标）
- 模式切换按钮（力矩/速度/位置/力位）
- 目标值输入框 + 滑块控制
- 停止电机按钮
- PID参数查看
- 打印开关控制

## 编译与烧录

### 环境要求
- ESP-IDF v5.3
- Python 3.11+
- CMake 3.24+

### 编译命令
```bash
cd ESP_MX_FOC
idf.py build
```

### 烧录命令
```bash
idf.py flash
```

### 查看串口日志
```bash
idf.py monitor
```

## PID参数说明

### 三环结构
1. **角度环**：位置控制，输出速度指令
2. **速度环**：速度控制，输出电流指令  
3. **电流环**：电流控制，输出PWM占空比

### 默认参数
| 环 | P | I | D | ramp | limit |
|---|---|---|---|-----|------|
| 角度环 | 1.0 | 0.0 | 0.0 | 100000 | 200 |
| 速度环 | 0.01 | 0.01 | 0.0 | 1000 | 1.0 |
| 电流环 | 1.0 | 100.0 | 0.0 | 100000 | 24 |

## 注意事项

1. **电源要求**：建议使用 12-24V 直流电源，电流能力≥10A
2. **散热**：高电流运行时注意散热
3. **校准**：首次使用前确保电流偏置校准完成
4. **安全**：运行时避免接触电机旋转部分
5. **蓝牙/WiFi共存**：两者共享射频，同时使用可能影响性能

## 故障排除

### 常见问题

| 问题 | 可能原因 | 解决方案 |
|-----|---------|---------|
| 电机不转 | 未使能/无目标值 | 发送目标值命令 |
| 电机抖动 | PID参数不当 | 调整PID参数 |
| 蓝牙搜索不到 | BLE未开启 | 发送 `ble on` |
| WiFi连接失败 | 热点未启动 | 发送 `wifi on` |
| 串口无响应 | 波特率不匹配 | 确认115200波特率 |

### 启动日志检查
正常启动应看到：
```
I (xxx) DengFOC: FOC硬件初始化完成
I (xxx) CurrSense: 校准完成
I (xxx) DengFOC: M0 零角度：0.000000
I (xxx) BLE_CONTROL: BLE广播已启动成功!
I (xxx) WIFI_CONTROL: WiFi Web控制已就绪
I (xxx) main: FOC任务已在核心1启动
```

## 版本历史

### v1.0
- 基础FOC控制实现
- 串口命令控制
- 三环PID控制

### v1.1
- 添加BLE蓝牙控制
- 添加WiFi Web控制
- 双核隔离架构
- 异步串口打印

### v1.2
- WiFi/BLE开启/关闭控制
- Web命令URL解码修复
- 状态主动推送（BLE Notify）

## 许可证

MIT License

---

**开发团队**: Deng FOC Team
**联系邮箱**: dengfoc@example.com