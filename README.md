# 因时 LAF50-024D 电缸 · ROS 2 UART 直连驱动

用一根 LAF50-024D 调试通信时，可以从一次状态查询开始。这个 ROS 2 驱动通过 USB 转 TTL 模块直连电缸，使用因时二进制协议收发指令。拿到位置、受力和故障码后，再根据任务选择控制模式。

[快速开始](READMEfast.md) · [博客 · UART 直连控制](https://lyhhub.pages.dev/2026/06/16/因时微型伺服电缸-ROS2控制-从UART到Modbus总线/#二、第一阶段：UART-直连控制) · [两种方案对比](https://lyhhub.pages.dev/2026/06/16/因时微型伺服电缸-ROS2控制-从UART到Modbus总线/#方案对比) · [Modbus RTU 驱动](https://github.com/LiorenYuhang/inspire-motor-modbus) · [个人网站](https://lyhhub.pages.dev/)

## 硬件与节点参数

电脑通过 USB 转 TTL 模块与电缸的 D 型接口通信。接线前按[电气手册](docs/LAF因时机器人微型伺服电缸（力闭环专用）--LA用户手册（电气）V2.0.4cn.pdf)核对电平、供电与引脚方向。网站示例使用 3.3 V LVTTL 通信和独立电源。断电接线时，按信号方向核对两端，选型资料见 [docs/](docs/)。

```text
USB-TTL              电缸 D 型接口
TXD  ──────────────► RXD
RXD  ◄────────────── TXD
GND  ─────────────── GND ── 电源负端
```

图中只画出通信线与公共地，电缸的 VCC 接独立电源。

| 节点参数 | 默认值 | 对应设备 |
| --- | --- | --- |
| `port` | `/dev/ttyUSB0` | 主机上的 USB 转 TTL 串口 |
| `baudrate` | `921600` | 电缸当前串口速率 |
| `motor_id` | `1` | 因时协议中的电缸地址 |

## 不接硬件，先构建驱动

示例使用 Ubuntu 24.04、ROS 2 Jazzy、colcon 和 `pyserial`。若缺少 `serial` 模块，先在 ROS 2 使用的 Python 环境中安装 `pyserial`（Ubuntu 软件包名为 `python3-serial`）。

```bash
git clone https://github.com/LiorenYuhang/inspire-motor-uart.git
cd inspire-motor-uart/ros2_jazzy
source /opt/ros/jazzy/setup.bash
python3 -c "import serial"
colcon build --packages-select insmotor_driver
source install/setup.bash
ros2 pkg prefix insmotor_driver
ros2 pkg executables insmotor_driver
```

`ros2 pkg executables` 应列出 `insmotor_driver motor_node`。两个仓库的包名和可执行文件名完全相同。**每个终端只加载一种驱动的工作空间**，用 `ros2 pkg prefix` 确认解析到 `inspire-motor-uart` 下的目录。

## 连接设备后先读一次状态

以下 Python 示例会打开真实串口，只查询状态。请先核对设备名、波特率和电缸 ID。使用已加载本工作空间的终端，退出其他占用同一串口的程序。

```python
from insmotor_driver import MotorController

with MotorController("/dev/ttyUSB0", baudrate=921600, motor_id=1) as motor:
    status = motor.read_status()
    print("位置 (步)", status.current_position)
    print("力反馈 (g)", status.force_g)
    print("电流 (mA)", status.current_mA)
    print("温度 (°C)", status.temperature)
    print("故障", status.error_code, status.error_labels)
```

`read_status()` 发送一条状态查询，解析返回帧。除示例中的字段外，`status.target_position` 是目标步数，`status.force_adc` 是力传感器原始值。`force_g` 使用设备协议的标度。对比目标和实际位置时，把它们保留在同一个状态帧里。

## 交互控制与 Python 接口

确认设备状态与机构运动范围后，再在终端启动交互节点。主菜单中 `s` 查询状态，`q` 退出。进入控制模式可能向执行器写入指令。

```bash
ros2 run insmotor_driver motor_node --ros-args \
  -p port:=/dev/ttyUSB0 -p baudrate:=921600 -p motor_id:=1
```

| 菜单 | Python 方法 | 行为 |
| --- | --- | --- |
| 0 · 定位 | `set_position_mode()`、`move_to_position(position)` | 先选模式，再下发目标位置 |
| 1 · 伺服 | `set_servo_mode()`、`send_servo_position(position)` | 连续写位置，单次写入不等应答 |
| 2 · 速度 | `set_speed_mode(speed, target_position)` | 设置速度和终点 |
| 3 · 力控 | `set_force_mode(force_target)`、`update_force_target(force_target)` | 进入力控后可更新目标 |
| 4 · 电压 | `set_voltage_mode(voltage)`、`update_voltage(voltage)` | 按协议的电压控制量输出 |
| 5 · 速度力控 | `set_speed_force_mode(force_limit, speed, target_position)` | 组合受力限制、速度和位置 |

位置参数用步，速度用步每秒，力参数按设备协议用 g。方法返回或串口关闭都不能单独证明执行器已到位或已停止。

[protocol.py](ros2_jazzy/src/insmotor_driver/insmotor_driver/protocol.py) 定义帧格式、寄存器和故障码。`read_register()` 和 `write_register()` 用于寄存器访问。`pause()` 和 `emergency_stop()` 使用不同寄存器。修改 ID 或波特率后，下次连接需使用新的参数。

[motor_controller.py](ros2_jazzy/src/insmotor_driver/insmotor_driver/motor_controller.py) 封装 Python 接口，[motor_node.py](ros2_jazzy/src/insmotor_driver/insmotor_driver/motor_node.py) 提供终端菜单，[启动文件](ros2_jazzy/src/insmotor_driver/launch/motor_control.launch.py) 定义 ROS 2 启动参数。

## 常见问题

| 现象 | 先检查 |
| --- | --- |
| 找不到包或参数名不对 | 在新终端只加载本工作空间，运行 `ros2 pkg prefix insmotor_driver` 查看路径 |
| 串口打不开 | 对照 `ls -l /dev/ttyUSB*` 和 `id -nG`，核对设备名、所属组与当前用户权限，确认串口未被其他进程占用 |
| 有串口但没有有效应答 | 先查实际电缸 ID、波特率和收发端方向，再看协议解析错误 |
| 伺服更新比预期慢 | 交互节点的 20 ms 休眠之外还有通信与调度开销，记录实际周期和反馈间隔。可参考[一次 ROS 2 超时排查](https://lyhhub.pages.dev/2026/10/10/ros2-runtime-reliability-diagnostics/) |

[机器人软件与系统工程专题](https://lyhhub.pages.dev/start-here/robotics-systems/)还收录了六轴控制、双 IMU 接入和 ROS 2 通信实测。
