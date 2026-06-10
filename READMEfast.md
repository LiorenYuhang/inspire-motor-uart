# inspire_motor_control — 因时微型伺服电缸控制系统

基于 ROS2 Jazzy 的因时 LAF50-024D 力控微型伺服电缸驱动与控制。

## 项目结构

```
inspire_motor_control/
├── docs/                          # 电缸使用手册（PDF）
├── ros2_jazzy/                    # NUC 端 ROS2 工作空间
│   └── src/insmotor_driver/       #   因时电缸 ROS2 驱动包（Python）
└── README.md                      # 本文件
```

## 快速开始

```bash
# 1. 授予串口权限
sudo chmod 666 /dev/ttyUSB0

# 2. 编译
cd ros2_jazzy
source /opt/ros/jazzy/setup.bash
colcon build --packages-select insmotor_driver

# 3. 启动交互式控制
source install/setup.bash
ros2 run insmotor_driver motor_node
```

## 详细文档

请阅读 **[README.md](README.md)** 获取完整教程：

- 硬件接线图
- 6 种控制模式详解（定位/伺服/速度/力控/电压/速度力控）
- Python API 编程示例
- 故障排查指南
