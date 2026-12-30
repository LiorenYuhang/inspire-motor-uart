# UART 直连 · 从串口读取单根电缸

[完整驱动说明](README.md) · [配套博客](https://lyhhub.pages.dev/2026/06/16/因时微型伺服电缸-ROS2控制-从UART到Modbus总线/#二、第一阶段：UART-直连控制) · [Modbus 总线方案](https://github.com/LiorenYuhang/inspire-motor-modbus)

## 先确认工作空间

从克隆目录的上一级开始，使用 Ubuntu 24.04、ROS 2 Jazzy 和 colcon。需要 `pyserial`，缺少依赖时见[安装说明](README.md)。两个方案都叫 `insmotor_driver`，请在新终端里只加载本项目。

```bash
cd inspire-motor-uart/ros2_jazzy
source /opt/ros/jazzy/setup.bash
python3 -c "import serial"
colcon build --packages-select insmotor_driver
source install/setup.bash
ros2 pkg prefix insmotor_driver
ros2 pkg executables insmotor_driver
```

确认 `ros2 pkg prefix` 指向 `inspire-motor-uart` 下的安装目录，到这里无需连接电缸。

## 连接后查询状态

USB 转 TTL → LAF50-024D。按电缸当前设置核对通信速率与 ID。关闭其他占用同一串口的程序，再执行以下命令。节点会连接真实设备。

```bash
ros2 run insmotor_driver motor_node --ros-args \
  -p port:=/dev/ttyUSB0 -p baudrate:=921600 -p motor_id:=1
```

主菜单输入 `s` 读取状态，`q` 退出。只需 Python 读取一次状态时，参见[完整文档](README.md)中的 `read_status()` 示例。
