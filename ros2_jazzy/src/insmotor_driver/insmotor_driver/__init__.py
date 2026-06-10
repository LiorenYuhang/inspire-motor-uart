"""
因时（INSIM）微型伺服电缸 ROS2 驱动包.

支持 LA、LAS、LAF、LASF、LAXC 全系列 D 型接口电机。
实现完整的 UART 串行总线协议，包含全部 6 种控制模式。

Usage:
    from insmotor_driver import MotorController
    from insmotor_driver.protocol import (
        CMD_RD_STATUS, CMD_RD_REGISTER, CMD_WR_REGISTER,
        ControlMode, Register, StatusFeedback,
    )

    motor = MotorController('/dev/ttyUSB0')
    motor.set_position_mode()
    motor.move_to_position(1000)
    status = motor.read_status()
    motor.close()
"""

from .motor_controller import MotorController

__all__ = ['MotorController']
