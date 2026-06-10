# 因时 LAF50-024D 微型伺服电缸 ROS2 控制教程

> 适用电机：LAF50-024D（力闭环型）及 LA/LAS/LAF/LASF/LAXC 全系列 D 型接口电缸  
> 系统要求：Ubuntu 24.04 + ROS2 Jazzy + Python 3.12  
> 手册参考：`docs/LAF因时机器人微型伺服电缸（力闭环专用）--LA用户手册（电气）V2.0.4cn.pdf`

---

## 目录

1. [硬件连接](#1-硬件连接)
2. [软件环境准备](#2-软件环境准备)
3. [编译与安装](#3-编译与安装)
4. [运行交互式控制节点](#4-运行交互式控制节点)
5. [6 种控制模式详解](#5-6-种控制模式详解)
6. [作为 Python 库调用](#6-作为-python-库调用)
7. [API 参考速查](#7-api-参考速查)
8. [常见问题排查](#8-常见问题排查)

---

## 1. 硬件连接

### 1.1 所需器材

| 器材 | 规格 | 用途 |
|------|------|------|
| 因时微型伺服电缸 | LAF50-024D（D 型接口） | 执行器 |
| USB 转 TTL 模块 | LVTTL 3.3V 电平（如 CP2102、CH340、FT232） | 通信转换 |
| 外部直流电源 | DC 8V / ≥2A | 电缸供电 |
| NUC 主机 | Ubuntu 24.04 | 上位机控制 |
| 杜邦线 | 母对母，4 根 | 连接 |

### 1.2 电缸 D 型接口引脚定义

```
         ┌──────────────────────┐
         │   电缸 4pin 杜邦母头   │
         │                      │
         │  ① 黑 ■ ─── GND      │
         │  ② 红 ■ ─── VCC      │
         │  ③ 黄 ■ ─── RXD      │
         │  ④ 蓝 ■ ─── TXD      │
         └──────────────────────┘
```

| 引脚 | 颜色 | 定义 | 电压范围 | 连接目标 |
|------|------|------|----------|----------|
| 1 | 黑 ■ | GND | 0V | **电源负极 + USB-TTL 的 GND** |
| 2 | 红 ■ | VCC | 7~9V（推荐 8V） | **电源正极 +8V** |
| 3 | 黄 ■ | RXD | 0~3.3V | **USB-TTL 的 TXD** |
| 4 | 蓝 ■ | TXD | 0~3.3V | **USB-TTL 的 RXD** |

### 1.3 接线图

```
  ┌─────────────┐                              ┌──────────────┐
  │  外部电源    │                              │  电缸 LAF    │
  │  DC 8V/2A  │                              │  (D型接口)   │
  │             │      ┌──────────────┐        │              │
  │  VCC(+) ────┼──────┤ 红 ■ ② VCC   │────────┤ 红 ■ ② VCC   │
  │             │      │              │        │              │
  │  GND(-) ────┼──┬───┤ 黑 ■ ① GND   │────────┤ 黑 ■ ① GND   │
  │             │  │   │              │        │              │
  └─────────────┘  │   │   USB-TTL    │        │              │
                   │   │   模块       │        │              │
  ┌─────────────┐  │   │              │        │              │
  │  NUC / PC   │  │   │  RXD ────────┼────────┤ 蓝 ■ ④ TXD   │
  │  USB 口 ─────┼──┤  │  TXD ────────┼────────┤ 黄 ■ ③ RXD   │
  └─────────────┘  │   │  GND ────────┼──┐     │              │
                   │   └──────────────┘  │     └──────────────┘
                   └─────────────────────┘
                       (共地连接)
```

> ⚠️ **重要提示**
> - 所有 GND 必须共地（电源 GND ↔ 电缸 GND ↔ USB-TTL GND）
> - **严禁带电插拔**，否则可能损坏硬件电路
> - 上电前请反复确认接线无误
> - USB 转 TTL 模块须为 **LVTTL 3.3V** 电平，不可直接使用 5V 电平模块

### 1.4 上电检查

```bash
# 插上 USB-TTL 模块后，检查设备是否识别
ls /dev/ttyUSB*        # 通常显示 /dev/ttyUSB0
ls /dev/ttyACM*        # 部分模块可能出现此名

# 查看设备权限
ls -la /dev/ttyUSB0
```

---

## 2. 软件环境准备

### 2.1 确认 ROS2 Jazzy 已安装

```bash
source /opt/ros/jazzy/setup.bash
ros2 --version          # 应能正常输出（实际输出 usage 信息）
echo $ROS_DISTRO        # 应输出 jazzy
```

### 2.2 确认 pyserial 已安装

```bash
python3 -c "import serial; print('pyserial', serial.__version__)"
# 应输出: pyserial 3.5
```

如未安装：

```bash
pip3 install pyserial
```

### 2.3 授予串口权限

```bash
# 临时授权（每次插拔后需重新执行）
sudo chmod 666 /dev/ttyUSB0

# 永久授权（将用户加入 dialout 组，需重新登录生效）
sudo usermod -a -G dialout $USER
```

---

## 3. 编译与安装

### 3.1 进入工作空间

```bash
cd ~/inspire_motor_control/ros2_jazzy
```

### 3.2 编译 insmotor_driver 包

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select insmotor_driver
```

编译成功后应该看到：

```
Starting >>> insmotor_driver
Finished <<< insmotor_driver [1.xx s]

Summary: 1 package finished
```

### 3.3 激活工作空间环境

```bash
source install/setup.bash
```

> 💡 **建议**：将以下内容添加到 `~/.bashrc` 中，每次打开终端自动加载：
> ```bash
> source /opt/ros/jazzy/setup.bash
> source ~/inspire_motor_control/ros2_jazzy/install/setup.bash
> ```

### 3.4 验证安装

```bash
ros2 pkg list | grep insmotor
# 应输出: insmotor_driver

ros2 run insmotor_driver motor_node --help
# 应能看到节点启动（会因无实物连接而报错，属正常现象）
```

---

## 4. 运行交互式控制节点

### 4.1 启动

```bash
# 确保串口有权限
sudo chmod 666 /dev/ttyUSB0

# 启动交互式节点
source ~/inspire_motor_control/ros2_jazzy/install/setup.bash
ros2 run insmotor_driver motor_node

# 或者指定参数
ros2 run insmotor_driver motor_node --ros-args -p port:=/dev/ttyUSB0 -p motor_id:=1

# 或者使用 launch 文件
ros2 launch insmotor_driver motor_control.launch.py port:=/dev/ttyUSB1
```

### 4.2 主界面

启动后显示：

```
╔══════════════════════════════════════════════════════════╗
║       因时 LAF 系列微型伺服电缸控制系统 v1.0              ║
║       INSIM Micro Servo Electric Cylinder Controller     ║
╚══════════════════════════════════════════════════════════╝

✅ 电缸已连接 (ID=1)

══════════════ 控制模式选择 ══════════════
  0 - 定位模式    (Position)  -- 输入位置值，自动到位
  1 - 伺服模式    (Servo)     -- 高频位置跟随 (≥50Hz)
  2 - 速度模式    (Speed)     -- 匀速运动到目标位置
  3 - 力控模式    (Force)     -- 动态维持设定受力值
  4 - 电压模式    (Voltage)   -- 直接控制电机电压
  5 - 速度力控    (Speed-Force) -- 带力保护的速度运动
  s - 读取状态    (Status)    -- 查询电缸当前运行状态
  q - 退出程序    (Quit)
══════════════════════════════════════════

请选择模式 >
```

### 4.3 快速示例：定位模式

```
请选择模式 > 0

══════════ 定位模式 (Position Mode) ══════════
  输入目标位置 (0~2000 步):
    0    → 缩回到最小值
    1000 → 半行程
    2000 → 伸出到最大值
  输入 b 返回主菜单
  输入 q 退出程序
═══════════════════════════════════════════════

位置值 (0~2000) > 0        # 电缸缩回到 0
位置值 (0~2000) > 1000     # 电缸运行到半行程
位置值 (0~2000) > 2000     # 电缸伸出到最大值
位置值 (0~2000) > b        # 返回主菜单
```

---

## 5. 6 种控制模式详解

### 模式 0：定位模式 (Position Mode)

**特点**：电缸自动规划最短时间路径，快速到达目标位置。

```
请选择模式 > 0
位置值 (0~2000) > 1000     # 电缸运动到 1000 步（半行程）
```

- 每次输入位置值，电缸立即运动到位
- 位置范围：0（缩回）~ 2000（最大伸出）
- 1 步 = 全行程的 1/2000（例如 10mm 行程，1 步 = 0.05mm）

### 模式 1：伺服模式 (Servo Mode)

**特点**：以 ≥50Hz 频率持续输入位置，电缸实时插补跟随轨迹。

```
请选择模式 > 1
伺服位置 (0~2000) > 500    # 跟随到 500 步
伺服位置 (0~2000) > 1200   # 更新到 1200 步，电缸平滑跟随
```

- 节点内置 50Hz 伺服线程，自动高频发送
- 适合需要实时轨迹控制的场景

### 模式 2：速度模式 (Speed Mode)

**特点**：以设定速度匀速运动到目标位置并停止。

```
请选择模式 > 2
速度 位置 > 500 2000       # 以 500 步/秒 伸出到 2000
速度 位置 > 300 0          # 以 300 步/秒 缩回
速度 位置 > b              # 返回主菜单
```

- 格式：`<速度> <目标位置>`
- 速度单位：步/秒

### 模式 3：力控模式 (Force Mode)

**特点**：电缸动态调节位置，维持实际受力值接近设定值。

```
请选择模式 > 3
力控目标值 (g) > 1000      # 维持 1000g 受力
```

- 力控目标值单位：g（克）
- 电缸自动伸出/缩回以保持受力恒定
- 适用于恒力打磨、精密装配等场景

### 模式 4：电压模式 (Voltage Mode)

**特点**：直接控制电机两端电压，控制运动速度和方向。

```
请选择模式 > 4
电压值 (-1000~1000) > 500   # 正向 500 → 伸出
电压值 (-1000~1000) > -300  # 负向 300 → 缩回
电压值 (-1000~1000) > 0     # 0 → 停止
```

- 正值 = 伸出方向，值越大速度越快
- 负值 = 缩回方向，值越大速度越快
- 电压范围：-1000 ~ 1000

### 模式 5：速度力控模式 (Speed-Force Mode)

**特点**：以设定速度运动，受力超过设定上限时立即停止（力保护）。

```
请选择模式 > 5
力限 速度 位置 > 1000 500 2000
# 力限 1000g, 速度 500步/s, 伸到 2000步
# 一旦夹持力 > 1000g，电缸立即停止
```

- 格式：`<力控上限> <速度> <目标位置>`
- 适用于需要力保护的位置运动场景（如精密夹持）

### 状态查询 (s)

在主菜单输入 `s` 可随时查看电缸状态：

```
══════════ 控制模式选择 ══════════
请选择模式 > s

┌─────────────── 电缸状态 ───────────────┐
  目标位置:     1000 步
  实际位置:      998 步
  实际电流:       85 mA
  受力数值:      120 g
  力传感器原始值:   245
  温度:           32 ℃
  故障码:         0x00  ['无故障']
└──────────────────────────────────────────┘
```

---

## 6. 作为 Python 库调用

`MotorController` 类可独立于 ROS2 框架，直接在普通 Python 脚本中调用。

### 6.1 基本用法

```python
#!/usr/bin/env python3
"""示例：定位模式控制电缸完成一次伸缩运动."""

from insmotor_driver import MotorController

# 连接电缸（自动打开串口）
motor = MotorController('/dev/ttyUSB0')

# --- 定位模式 ---
motor.set_position_mode()
motor.move_to_position(2000)   # 伸出到最大
motor.move_to_position(0)      # 缩回到最小

# --- 读取状态 ---
status = motor.read_status()
print(f"位置: {status.current_position} 步")
print(f"受力: {status.force_g} g")
print(f"温度: {status.temperature} ℃")
print(f"故障: {status.error_labels}")

motor.close()
```

### 6.2 所有模式的编程示例

```python
#!/usr/bin/env python3
"""示例：切换多种控制模式."""

import time
from insmotor_driver import MotorController

motor = MotorController('/dev/ttyUSB0')

# ---- 定位模式：快速到位 ----
motor.set_position_mode()
motor.move_to_position(1000)    # 半行程
time.sleep(2)
motor.move_to_position(0)       # 缩回

# ---- 速度模式：匀速运动 ----
motor.set_speed_mode(speed=500, target_position=2000)
time.sleep(5)                   # 等待运动完成

# ---- 力控模式：恒力控制 ----
motor.set_force_mode(force_target=2000)  # 维持 2000g
time.sleep(3)

# ---- 电压模式：直接控制 ----
motor.set_voltage_mode(voltage=300)   # 正向低速伸出
time.sleep(1)
motor.update_voltage(0)               # 停止

# ---- 速度力控模式：带力保护 ----
motor.set_speed_force_mode(
    force_limit=1000,       # 力保护 1000g
    speed=500,              # 速度 500步/s
    target_position=2000    # 目标位置
)

motor.close()
```

### 6.3 使用上下文管理器

```python
from insmotor_driver import MotorController

# with 语句自动关闭串口
with MotorController('/dev/ttyUSB0') as motor:
    motor.set_position_mode()
    motor.move_to_position(1500)
    status = motor.read_status()
    print(status)
```

### 6.4 与 ROS2 节点集成

```python
#!/usr/bin/env python3
"""示例：在 ROS2 节点中使用 MotorController."""

import rclpy
from rclpy.node import Node
from insmotor_driver import MotorController

class MyMotorNode(Node):
    def __init__(self):
        super().__init__('my_motor_node')
        self.motor = MotorController('/dev/ttyUSB0')
        self.motor.set_position_mode()
        self.motor.move_to_position(0)
        self.create_timer(0.1, self.control_loop)

    def control_loop(self):
        # 每 100ms 读取一次实际位置
        pos = self.motor.actual_position
        self.get_logger().info(f'当前位置: {pos} 步')

    def destroy_node(self):
        self.motor.close()
        super().destroy_node()

def main():
    rclpy.init()
    node = MyMotorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

---

## 7. API 参考速查

### MotorController 核心方法

| 方法 | 说明 |
|------|------|
| `MotorController(port, baudrate, motor_id, timeout)` | 创建控制器实例并打开串口 |
| `close()` | 关闭串口连接 |
| `read_status() -> StatusFeedback` | 读取电缸完整状态 |
| `read_register(addr, count) -> ReadRegisterResponse` | 读取指定寄存器 |
| `write_register(addr, data_list)` | 写入指定寄存器 |

### 模式控制方法

| 方法 | 对应模式 |
|------|----------|
| `set_position_mode()` | 定位模式 |
| `move_to_position(position)` | 定位：移动到指定位置 |
| `set_servo_mode()` | 伺服模式 |
| `send_servo_position(position)` | 伺服：发送目标位置（供高频调用） |
| `set_speed_mode(speed, pos)` | 速度模式 |
| `set_force_mode(force_target)` | 力控模式 |
| `update_force_target(force)` | 力控：更新力目标值 |
| `set_voltage_mode(voltage)` | 电压模式 |
| `update_voltage(voltage)` | 电压：更新输出电压 |
| `set_speed_force_mode(force, speed, pos)` | 速度力控模式 |

### 辅助方法

| 方法 | 说明 |
|------|------|
| `pause()` | 暂停当前运动 |
| `emergency_stop()` | 急停 |
| `clear_fault()` | 清除故障码 |
| `save_parameters()` | 保存参数到 Flash |
| `restore_parameters()` | 还原出厂参数 |
| `set_motor_id(new_id)` | 修改电缸 ID |
| `set_baudrate(baud)` | 修改波特率（需重启） |
| `set_travel_limits(lower, upper)` | 设置行程限位 |
| `control_command(mode, pos, force, speed, voltage)` | 通用复合控制指令 |

### 状态属性（只读）

| 属性 | 类型 | 说明 |
|------|------|------|
| `actual_position` | int | 实际位置（步） |
| `actual_force` | int | 实际受力值（g） |
| `current_mA` | int | 实际电流（mA） |
| `temperature` | int | 温度（℃） |
| `error_code` | int | 故障码 |

### StatusFeedback 结构体

```python
@dataclass
class StatusFeedback:
    target_position: int    # 目标位置（步）
    current_position: int   # 实际位置（步）
    current_mA: int         # 电流（mA）
    force_g: int            # 力传感器数值（g）
    force_adc: int          # 力传感器原始值 [0, 4095]
    temperature: int        # 温度（℃）
    error_code: int         # 故障码
    error_labels: List[str] # 故障文字描述
    has_error: bool         # 是否有故障
```

### 终端快捷键

| 按键 | 功能 |
|------|------|
| `0` ~ `5` | 选择对应控制模式 |
| `s` | 读取电缸状态 |
| `b` | 从子模式返回主菜单 |
| `q` | 退出程序 |
| `Ctrl+C` | 强制退出 |

---

## 8. 常见问题排查

### 8.1 串口打不开

```bash
# 错误: "无法连接电缸: [Errno 2] could not open port /dev/ttyUSB0"

# 检查设备是否存在
ls /dev/ttyUSB* /dev/ttyACM*

# 检查权限
ls -la /dev/ttyUSB0

# 临时授权
sudo chmod 666 /dev/ttyUSB0

# 永久解决
sudo usermod -a -G dialout $USER
# 然后登出重新登录
```

### 8.2 通信超时 / 无应答

- **检查接线**：TXD→RXD, RXD←TXD，GND 共地
- **检查电源**：确保外部电源输出 8V 且正负极正确
- **检查电平**：USB-TTL 模块必须是 3.3V 电平（非 5V）
- **检查波特率**：出厂默认 921600
- **检查 ID**：出厂默认 0x01

### 8.3 电机不运动

1. 读取状态检查故障码：输入 `s` 查看 ErrorCode
2. 常见故障码：

| 故障码位 | 含义 | 处理方式 |
|----------|------|----------|
| bit0 (0x01) | 堵转 | 等待 5 秒自动清除，或发送清除故障指令 |
| bit1 (0x02) | 过温 | 等待温度回落到回温值后自动恢复 |
| bit2 (0x04) | 过流 | 等待 5 秒自动清除，或发送清除故障指令 |
| bit3 (0x08) | 电机异常 | 检查接线，可能电机接近寿命 |
| bit4 (0x10) | Flash 参数错误 | 保存参数或还原出厂设置 |

### 8.4 运动范围异常

检查行程限位设置（默认 0~2000 步对应全行程）。可用 `set_travel_limits()` 调整。

### 8.5 修改电缸 ID 或波特率后连接不上

```python
# 如果修改过 ID，需要指定新 ID
motor = MotorController('/dev/ttyUSB0', motor_id=2)

# 如果修改过波特率，需要指定新波特率
motor = MotorController('/dev/ttyUSB0', baudrate=115200)
```

### 8.6 使用过程中程序卡住

`Ctrl+C` 退出，检查：
- USB-TTL 模块是否松动
- 电源是否稳定
- 串口是否被其他程序占用：`lsof /dev/ttyUSB0`

### 8.7 colcon build 报错

```bash
# 确保已 source ROS2
source /opt/ros/jazzy/setup.bash

# 清理旧的构建产物后重新编译
rm -rf ~/inspire_motor_control/ros2_jazzy/build/insmotor_driver
rm -rf ~/inspire_motor_control/ros2_jazzy/install/insmotor_driver
cd ~/inspire_motor_control/ros2_jazzy
colcon build --packages-select insmotor_driver
```
