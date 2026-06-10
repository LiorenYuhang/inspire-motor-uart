"""
因时微型伺服电缸高层控制接口.

MotorController 类封装了完整的电缸控制功能，支持所有 6 种控制模式，
以及参数配置、故障处理、状态读取等辅助功能。

该模块设计为独立于 ROS2 框架，可直接在普通 Python 脚本中 import 使用。

Usage:
    from insmotor_driver import MotorController

    motor = MotorController('/dev/ttyUSB0')
    motor.set_position_mode()
    motor.move_to_position(1000)
    status = motor.read_status()
    print(status)
    motor.close()
"""

import logging
import os
import time
from typing import List, Optional

import serial

from .protocol import (
    CMD_RD_STATUS,
    CMD_RD_REGISTER,
    CMD_WR_REGISTER,
    BROADCAST_ID,
    ControlMode,
    BaudRate,
    Register,
    StatusFeedback,
    ReadRegisterResponse,
    FaultCode,
    pack_read_status_cmd,
    pack_read_register_cmd,
    pack_write_register_cmd,
    pack_control_mode_frame,
    unpack_status_response,
    unpack_read_register_response,
    unpack_write_response,
    is_save_success_response,
    bytes_to_hex,
    clamp_position,
)

logger = logging.getLogger(__name__)


class MotorControllerError(Exception):
    """电机控制器异常基类."""
    pass


class CommunicationError(MotorControllerError):
    """通信异常（超时、校验错误等）."""
    pass


class MotorFaultError(MotorControllerError):
    """电机故障异常."""
    pass


class MotorController:
    """因时微型伺服电缸控制器.

    封装完整的 UART 通信协议和全部控制功能。
    线程安全：串口读写由调用方负责同步。

    Attributes:
        port: 串口设备路径
        baudrate: 通信波特率
        motor_id: 电缸 ID 地址
        timeout: 串口读写超时（秒）
        ser: pyserial Serial 实例
    """

    # 默认通信参数
    DEFAULT_BAUDRATE: int = 921600
    DEFAULT_ID: int = 0x01
    DEFAULT_TIMEOUT: float = 0.05              # 50ms 读超时
    RESPONSE_BUFFER_SIZE: int = 128             # 接收缓冲区大小
    POSITION_RANGE: tuple = (0, 2000)           # 位置范围
    FORCE_RANGE: tuple = (0, 30000)             # 力控范围 (g)
    VOLTAGE_RANGE: tuple = (-1000, 1000)        # 电压模式范围
    MAX_RETRIES: int = 3                        # 最大重试次数

    def __init__(
        self,
        port: str = '/dev/ttyUSB0',
        baudrate: int = DEFAULT_BAUDRATE,
        motor_id: int = DEFAULT_ID,
        timeout: float = DEFAULT_TIMEOUT,
    ):
        """初始化电机控制器.

        Args:
            port: 串口设备路径，例如 '/dev/ttyUSB0'
            baudrate: 通信波特率，默认 921600
            motor_id: 电缸 ID 地址，默认 0x01
            timeout: 串口读超时（秒）

        Raises:
            serial.SerialException: 串口打开失败
            ValueError: 参数无效
        """
        if motor_id < 1 or motor_id > 254:
            raise ValueError(f"电机 ID 必须在 1~254 之间，当前值: {motor_id}")

        self.port = port
        self.baudrate = baudrate
        self.motor_id = motor_id
        self.timeout = timeout

        logger.info("正在打开串口 %s (波特率: %d)...", port, baudrate)
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            write_timeout=1.0,
        )
        # 清空缓冲区
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        # 配置 USB 转串口芯片的延迟定时器
        # 默认值通常为 16ms，导致每次读取至少延迟 16ms
        # 设为 1ms 可大幅降低通信延迟，对高速控制至关重要
        self._configure_latency_timer(port)

        logger.info("串口 %s 已打开，电机 ID=%d", port, motor_id)

    def _configure_latency_timer(self, port: str) -> None:
        """尝试将 USB 转串口芯片的延迟定时器设为 1ms.

        支持 CP210x、FT232 系列芯片.
        """
        try:
            devname = os.path.basename(port)
            latency_path = f"/sys/bus/usb-serial/devices/{devname}/latency_timer"
            if os.path.exists(latency_path):
                with open(latency_path, 'w') as f:
                    f.write('1')
                logger.info("USB 延迟定时器已设为 1ms (%s)", latency_path)
        except Exception:
            pass  # 非关键操作，静默忽略

    def close(self):
        """关闭串口连接."""
        if self.ser and self.ser.is_open:
            self.ser.close()
            logger.info("串口 %s 已关闭", self.port)

    @property
    def is_connected(self) -> bool:
        """检查串口是否已连接."""
        return self.ser is not None and self.ser.is_open

    def __enter__(self):
        """上下文管理器入口."""
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """上下文管理器退出，自动关闭串口."""
        self.close()
        return False

    # ========================================================================
    # 底层通信函数
    # ========================================================================
    def _send_command(self, frame: bytes) -> None:
        """发送指令帧并确保发送完成.

        Args:
            frame: 完整的指令帧字节数据
        """
        logger.debug("TX [%d bytes]: %s", len(frame), bytes_to_hex(frame))
        self.ser.reset_input_buffer()                # 清空输入缓冲区
        self.ser.write(frame)
        self.ser.flush()

    def _read_response(self, expected_length: int = 20) -> bytes:
        """读取应答帧 — 使用串口超时阻塞读取.

        不依赖 in_waiting 轮询（部分 USB-TTL 芯片不可靠），
        直接利用 pyserial 的 timeout 机制阻塞等待数据到达。
        能可靠应对不同芯片 1~16ms 的延迟定时器差异。

        Args:
            expected_length: 期望的响应长度（仅用于日志）

        Returns:
            应答帧字节数据

        Raises:
            CommunicationError: 读取超时或长度不足
        """
        data = self.ser.read(self.RESPONSE_BUFFER_SIZE)
        if len(data) == 0:
            raise CommunicationError(
                f"无响应数据（{self.timeout * 1000:.0f}ms 超时），"
                f"请检查: 电源/接线/USB-TTL模块电平(需3.3V)/串口权限"
            )
        logger.debug("RX [%d bytes]: %s", len(data), bytes_to_hex(data))
        return data

    def _send_and_receive(
        self,
        frame: bytes,
        expected_response_length: int = 20,
        retries: int = 0,
    ) -> bytes:
        """发送指令并读取应答（支持重试）.

        Args:
            frame: 指令帧
            expected_response_length: 期望应答长度
            retries: 重试次数（0 表示使用默认值）

        Returns:
            应答帧数据

        Raises:
            CommunicationError: 通信失败
        """
        max_retries = retries if retries > 0 else self.MAX_RETRIES
        last_error = None

        for attempt in range(max_retries):
            try:
                self._send_command(frame)
                return self._read_response(expected_response_length)
            except CommunicationError as e:
                last_error = e
                logger.warning("通信重试 %d/%d", attempt + 1, max_retries)
                time.sleep(0.005)

        raise CommunicationError(
            f"通信失败（已重试 {max_retries} 次）: {last_error}"
        )

    # ========================================================================
    # 状态读取
    # ========================================================================
    def read_status(self) -> StatusFeedback:
        """读取电缸当前状态信息.

        Returns:
            StatusFeedback 对象，包含目标位置、实际位置、电流、
            力传感器数值、温度、故障码等信息

        Raises:
            CommunicationError: 通信失败或数据校验错误
        """
        frame = pack_read_status_cmd(self.motor_id)
        response = self._send_and_receive(frame)
        result = unpack_status_response(response)
        if result is None:
            raise CommunicationError(
                f"状态应答帧解析失败: {bytes_to_hex(response)}"
            )
        return result

    # ========================================================================
    # 寄存器读写
    # ========================================================================
    def read_register(self, addr: int, count: int = 1) -> ReadRegisterResponse:
        """读取寄存器值.

        Args:
            addr: 起始寄存器地址
            count: 要读取的寄存器数量

        Returns:
            ReadRegisterResponse 对象

        Raises:
            CommunicationError: 通信失败
        """
        frame = pack_read_register_cmd(self.motor_id, addr, count)
        response = self._send_and_receive(frame, 5 + 3 + 2 * count)
        result = unpack_read_register_response(response, addr, count)
        if result is None:
            raise CommunicationError(
                f"读寄存器应答帧解析失败: {bytes_to_hex(response)}"
            )
        return result

    def write_register(
        self,
        addr: int,
        data: List[int],
        read_response: bool = True,
    ) -> Optional[StatusFeedback]:
        """写入寄存器值.

        Args:
            addr: 起始寄存器地址
            data: 要写入的值列表（每个元素对应一个寄存器）
            read_response: 是否读取并返回应答状态

        Returns:
            如果 read_response=True，返回 StatusFeedback；否则 None

        Raises:
            CommunicationError: 通信失败
        """
        frame = pack_write_register_cmd(self.motor_id, addr, data)
        if not read_response:
            self._send_command(frame)
            return None
        response = self._send_and_receive(frame)
        result = unpack_write_response(response)
        if result is None:
            raise CommunicationError(
                f"写寄存器应答帧解析失败: {bytes_to_hex(response)}"
            )
        return result

    # ========================================================================
    # 控制模式设置
    # ========================================================================
    def set_control_mode(self, mode: ControlMode) -> StatusFeedback:
        """切换到指定控制模式.

        仅修改控制模式寄存器 (0x25)，不影响其他参数。

        Args:
            mode: 控制模式枚举值

        Returns:
            电缸当前状态

        Raises:
            CommunicationError: 通信失败
        """
        return self.write_register(Register.CONTROL_MODE, [int(mode)])

    # -----------------------------------------------------------------------
    # 模式 0: 定位模式 (Position Mode)
    # -----------------------------------------------------------------------
    def set_position_mode(self) -> StatusFeedback:
        """切换到定位模式.

        定位模式下，电缸自动规划路径，以最短时间运动到目标位置。

        Returns:
            电缸当前状态
        """
        return self.set_control_mode(ControlMode.POSITION)

    def move_to_position(self, position: int) -> StatusFeedback:
        """在定位模式下设置目标位置并立即运动.

        注意: 需要先调用 set_position_mode() 切换到定位模式。

        Args:
            position: 目标位置（步），范围 [0, 2000]，
                      0=缩回最小值，2000=伸出最大值

        Returns:
            电缸当前状态（包含新的目标位置和实际位置）
        """
        position = clamp_position(position)
        return self.write_register(Register.POSITION_TARGET, [position])

    # -----------------------------------------------------------------------
    # 模式 1: 伺服模式 (Servo Mode)
    # -----------------------------------------------------------------------
    def set_servo_mode(self) -> StatusFeedback:
        """切换到伺服模式.

        伺服模式下，控制器需要以固定频率（≥50Hz）向电缸发送目标位置，
        电缸将进行位置插补运算，跟随目标位置曲线运动。

        Returns:
            电缸当前状态
        """
        return self.set_control_mode(ControlMode.SERVO)

    def send_servo_position(self, position: int) -> None:
        """在伺服模式下发送目标位置（供高频调用，不等应答）.

        伺服模式要求 ≥50Hz 更新频率，此函数仅发送指令不等待应答，
        确保每个周期在 1ms 内完成。

        Args:
            position: 目标位置（步），范围 [0, 2000]
        """
        position = clamp_position(position)
        self.write_register(Register.POSITION_TARGET, [position], read_response=False)

    # -----------------------------------------------------------------------
    # 模式 2: 速度模式 (Speed Mode)
    # -----------------------------------------------------------------------
    def set_speed_mode(
        self,
        speed: int = 500,
        target_position: int = 2000
    ) -> StatusFeedback:
        """切换到速度模式并以设定速度运动到目标位置.

        速度模式下，电缸以设定的目标速度匀速运动到目标位置并停止。

        Args:
            speed: 目标速度（步/s），建议范围 [1, 2000]
            target_position: 目标位置（步），范围 [0, 2000]

        Returns:
            电缸当前状态
        """
        target_position = clamp_position(target_position)
        return self.write_register(
            Register.CONTROL_MODE,
            [ControlMode.SPEED, 0, 0, speed, target_position]
        )

    # -----------------------------------------------------------------------
    # 模式 3: 力控模式 (Force Mode)
    # -----------------------------------------------------------------------
    def set_force_mode(self, force_target: int) -> StatusFeedback:
        """切换到力控模式并设置力控目标值.

        力控模式下，电缸将动态调节位置以保持实际受力值接近力控目标值。

        Args:
            force_target: 力控目标值（g），电缸将自动调节位置维持此受力值

        Returns:
            电缸当前状态
        """
        return self.write_register(
            Register.CONTROL_MODE,
            [ControlMode.FORCE, 0, force_target, 0, 0]
        )

    def update_force_target(self, force_target: int) -> StatusFeedback:
        """已在力控模式下，更新力控目标值.

        Args:
            force_target: 新的力控目标值（g）

        Returns:
            电缸当前状态
        """
        return self.write_register(Register.FORCE_TARGET, [force_target])

    # -----------------------------------------------------------------------
    # 模式 4: 电压模式 (Voltage Mode)
    # -----------------------------------------------------------------------
    def set_voltage_mode(self, voltage: int = 500) -> StatusFeedback:
        """切换到电压模式并设置电机输出电压.

        电压模式下，用户可以通过改变电机两端电压的大小来控制电缸运动。

        Args:
            voltage: 电机输出电压，范围 [-1000, 1000]，
                     正值=伸出方向，负值=缩回方向，绝对值越大速度越快

        Returns:
            电缸当前状态
        """
        voltage = max(-1000, min(1000, voltage))
        return self.write_register(
            Register.CONTROL_MODE,
            [ControlMode.VOLTAGE, voltage, 0, 0, 0]
        )

    def update_voltage(self, voltage: int) -> StatusFeedback:
        """已在电压模式下，更新输出电压.

        Args:
            voltage: 电机输出电压，范围 [-1000, 1000]

        Returns:
            电缸当前状态
        """
        voltage = max(-1000, min(1000, voltage))
        return self.write_register(Register.MOTOR_VOLTAGE, [voltage])

    # -----------------------------------------------------------------------
    # 模式 5: 速度力控模式 (Speed-Force Mode)
    # -----------------------------------------------------------------------
    def set_speed_force_mode(
        self,
        force_limit: int = 1000,
        speed: int = 500,
        target_position: int = 2000
    ) -> StatusFeedback:
        """切换到速度力控模式.

        此模式下，电缸以设定的速度向目标位置运动，
        运动过程中如果受力值超过力控目标值，电缸立即停止运行。

        Args:
            force_limit: 力控保护上限（g），超过此值电缸立即停止
            speed: 目标速度（步/s）
            target_position: 目标位置（步）

        Returns:
            电缸当前状态
        """
        target_position = clamp_position(target_position)
        return self.write_register(
            Register.CONTROL_MODE,
            [ControlMode.SPEED_FORCE, 0, force_limit, speed, target_position]
        )

    # ========================================================================
    # 运动控制辅助函数
    # ========================================================================
    def pause(self) -> StatusFeedback:
        """暂停电缸当前运动.

        Returns:
            电缸当前状态
        """
        return self.write_register(Register.PAUSE_MOTION, [1])

    def emergency_stop(self) -> StatusFeedback:
        """急停 — 立即停止电机运动.

        Returns:
            电缸当前状态
        """
        return self.write_register(Register.EMERGENCY_STOP, [1])

    def clear_fault(self) -> StatusFeedback:
        """清除故障代码，让电缸恢复到上电初始状态.

        适用故障: 堵转、过流、电机异常、Flash 参数错误等。
        注意: 过温故障不可通过此指令清除，只能等待温度回落。

        Returns:
            电缸当前状态
        """
        return self.write_register(Register.CLEAR_FAULT, [1])

    # ========================================================================
    # 参数配置
    # ========================================================================
    def save_parameters(self) -> bool:
        """将当前寄存器参数固化到 Flash 中，断电后依然有效.

        注意: 保存参数指令会返回两帧应答帧，
        第二帧数据段首字节为 0x40 表示保存成功。

        Returns:
            保存成功返回 True

        Raises:
            CommunicationError: 通信失败
        """
        frame = pack_write_register_cmd(
            self.motor_id, Register.SAVE_PARAMS, [1])
        self._send_command(frame)

        # 读取第一帧应答
        data1 = self._read_response()
        if not unpack_write_response(data1):
            logger.warning("保存参数第一帧应答异常: %s", bytes_to_hex(data1))

        # 读取第二帧应答（保存成功标志）
        time.sleep(0.002)           # 两帧之间有短暂间隔
        if self.ser.in_waiting > 0:
            data2 = self.ser.read(self.RESPONSE_BUFFER_SIZE)
            return is_save_success_response(data2)
        # 如果 in_waiting 不可靠，再读一次
        data2 = self.ser.read(self.RESPONSE_BUFFER_SIZE)
        if len(data2) > 0:
            return is_save_success_response(data2)
        return False

    def restore_parameters(self) -> StatusFeedback:
        """还原参数为出厂默认值.

        Returns:
            电缸当前状态
        """
        return self.write_register(Register.RESTORE_PARAMS, [1])

    def set_motor_id(self, new_id: int, save: bool = False) -> StatusFeedback:
        """修改电缸 ID 地址（新 ID 立即生效）.

        Args:
            new_id: 新的 ID 地址，范围 [1, 254]
            save: 是否保存到 Flash

        Returns:
            电缸当前状态（使用旧 ID 的最后一次应答）

        Raises:
            ValueError: ID 超出范围
        """
        if new_id < 1 or new_id > 254:
            raise ValueError(f"ID 必须在 1~254 之间: {new_id}")
        result = self.write_register(Register.ID_ADDR, [new_id])
        self.motor_id = new_id                       # 更新本地 ID
        if save:
            self.save_parameters()
        return result

    def set_baudrate(
        self,
        baudrate: BaudRate,
        save: bool = False
    ) -> StatusFeedback:
        """修改波特率（需断电重启后生效）.

        Args:
            baudrate: 波特率枚举值
            save: 是否保存到 Flash

        Returns:
            电缸当前状态
        """
        result = self.write_register(Register.BAUD_RATE, [int(baudrate)])
        if save:
            self.save_parameters()
        logger.warning(
            "波特率已修改，请断电重启电缸使新波特率 %s 生效",
            baudrate.name
        )
        return result

    def set_travel_limits(
        self,
        lower: int = 0,
        upper: int = 2000,
        save: bool = False,
    ) -> StatusFeedback:
        """设置行程上下限.

        Args:
            lower: 行程下限值，范围 [0, upper]
            upper: 行程上限值，范围 [lower, 2000]
            save: 是否保存到 Flash

        Returns:
            电缸当前状态
        """
        if lower < 0 or upper > 2000 or lower >= upper:
            raise ValueError(
                f"无效的行程限制: lower={lower}, upper={upper}"
            )
        # 同时写两个相邻寄存器
        data = [upper, lower]
        result = self.write_register(Register.TRAVEL_UPPER, data)
        if save:
            self.save_parameters()
        return result

    def set_protection_params(
        self,
        over_temp_c: Optional[int] = None,
        recovery_temp_c: Optional[int] = None,
        over_current_mA: Optional[int] = None,
        save: bool = False,
    ) -> None:
        """设置保护参数（过温、回温、过流）.

        Args:
            over_temp_c: 过温保护值（℃）
            recovery_temp_c: 回温启动值（℃）
            over_current_mA: 过流保护值（mA）
            save: 是否保存到 Flash
        """
        if over_temp_c is not None:
            self.write_register(Register.OVER_TEMP_PROTECT, [over_temp_c])
        if recovery_temp_c is not None:
            self.write_register(Register.TEMP_RECOVERY, [recovery_temp_c])
        if over_current_mA is not None:
            self.write_register(Register.OVER_CURRENT_PROTECT, [over_current_mA])
        if save:
            self.save_parameters()

    # ========================================================================
    # 复合控制接口（同时设置模式和所有参数）
    # ========================================================================
    def control_command(
        self,
        mode: ControlMode,
        position: int = 0,
        force: int = 0,
        speed: int = 0,
        voltage: int = 0,
    ) -> StatusFeedback:
        """通用控制指令 — 同时设置模式和所有关联参数.

        发送一个复合帧，一次性写入全部 5 个模式寄存器。
        各模式下有效的参数不同:
            - 定位模式: position 有效
            - 伺服模式: position 有效
            - 速度模式: speed, position 有效
            - 力控模式: force 有效
            - 电压模式: voltage 有效
            - 速度力控模式: force, speed, position 有效

        Args:
            mode: 控制模式
            position: 目标位置 [0, 2000]
            force: 力控目标值 (g)
            speed: 目标速度 (步/s)
            voltage: 电机输出电压 [-1000, 1000]

        Returns:
            电缸当前状态
        """
        position = clamp_position(position)
        voltage = max(-1000, min(1000, voltage))
        frame = pack_control_mode_frame(
            self.motor_id, mode, voltage, force, speed, position
        )
        response = self._send_and_receive(frame)
        result = unpack_status_response(response)
        if result is None:
            raise CommunicationError(
                f"控制指令应答解析失败: {bytes_to_hex(response)}"
            )
        return result

    # ========================================================================
    # 便捷属性读取
    # ========================================================================
    @property
    def actual_position(self) -> int:
        """获取当前实际位置（步）."""
        return self.read_register(Register.ACTUAL_POSITION).values[0]

    @property
    def actual_force(self) -> int:
        """获取当前实际受力值（g）."""
        return self.read_register(Register.ACTUAL_FORCE).values[0]

    @property
    def current_mA(self) -> int:
        """获取当前电流值（mA）."""
        return self.read_register(Register.CURRENT_VALUE).values[0]

    @property
    def temperature(self) -> int:
        """获取当前温度值（℃）."""
        return self.read_register(Register.TEMPERATURE).values[0]

    @property
    def error_code(self) -> int:
        """获取当前故障码."""
        return self.read_register(Register.ERROR_CODE).values[0]
