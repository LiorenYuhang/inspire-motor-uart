# Single_motor — 因时微型伺服电缸控制系统

基于 ROS2 Jazzy 的因时 LAF50-024D 力控微型伺服电缸驱动与控制。

## 项目结构

```
Single_motor/
├── docs/                          # 电缸使用手册（PDF）
├── NUC_ros2/                      # NUC 端 ROS2 工作空间
│   └── src/insmotor_driver/       #   因时电缸 ROS2 驱动包（Python）
├── esp32_bridge/                  # ESP32 通信桥接（WIP）
├── stm32_control/                 # STM32 底层控制（WIP）
├── TUTORIAL.md                    # ★ 详细使用教程
└── README.md                      # 本文件
```

## 快速开始

```bash
# 1. 授权利串口
sudo chmod 666 /dev/ttyUSB0

# 2. 编译
cd NUC_ros2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select insmotor_driver

# 3. 启动交互式控制
source install/setup.bash
ros2 run insmotor_driver motor_node
```

## 详细文档

请阅读 **[TUTORIAL.md](TUTORIAL.md)** 获取完整教程：

- 硬件接线图
- 6 种控制模式详解（定位/伺服/速度/力控/电压/速度力控）
- Python API 编程示例
- 故障排查指南
