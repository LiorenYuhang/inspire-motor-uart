"""
因时微型伺服电缸 UART 通信协议层.

该模块实现了与因时 LA/LAS/LAF/LASF/LAXC 系列 D 型接口电缸
的完整 UART 串行总线通信协议，包括帧打包、解包、校验和计算
以及所有寄存器和控制模式的定义。

协议规格依据：PRJ-01-TS-U-007 V2.0.4

通信参数:
    - 物理层: LVTTL 3.3V UART
    - 波特率: 921600 bps（出厂默认）
    - 数据位: 8, 停止位: 1, 校验位: None (8N1)
    - 通信机制: 问答式（控制器发送指令帧，电缸返回应答帧）
    - 帧间隔: ≥1ms

帧格式:
    指令帧: 0x55 0xAA | Length | ID | CMD | RegAddr(2B, LE) | Data(NB) | CheckSum
    应答帧: 0xAA 0x55 | Length | ID | CMD | RegAddr(2B, LE) | Data(NB) | CheckSum
    校验和 = (帧头外所有字节累加和) & 0xFF
"""

from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Optional, Tuple

# ============================================================================
# 帧头常量
# ============================================================================
CMD_FRAME_HEADER = bytes([0x55, 0xAA])   # 指令帧头
RSP_FRAME_HEADER = bytes([0xAA, 0x55])   # 应答帧头

# ============================================================================
# 指令类型
# ============================================================================
CMD_RD_STATUS: int = 0x30     # 读电缸状态信息
CMD_RD_REGISTER: int = 0x31   # 读寄存器
CMD_WR_REGISTER: int = 0x32   # 写寄存器

# ============================================================================
# 广播地址
# ============================================================================
BROADCAST_ID: int = 0xFF      # 广播地址（所有电缸接收，不应答）


class ControlMode(IntEnum):
    """控制模式枚举（寄存器 0x25）."""
    POSITION = 0       # 定位模式：自动规划路径，最短时间到目标位置
    SERVO = 1          # 伺服模式：控制器需以 ≥50Hz 频率发送目标位置
    SPEED = 2          # 速度模式：以设定速度匀速运动到目标位置
    FORCE = 3          # 力控模式：动态调节位置以保持受力值接近目标
    VOLTAGE = 4        # 电压模式：通过改变电机两端电压控制运动
    SPEED_FORCE = 5    # 速度力控模式：以设定速度运动，超力即停


class BaudRate(IntEnum):
    """波特率枚举（寄存器 0x17）."""
    B19200 = 0
    B57600 = 1
    B115200 = 2
    B921600 = 3


# ============================================================================
# 寄存器地址定义
# ============================================================================
class Register:
    """电缸寄存器地址映射.

    注意：每个寄存器占 2 字节，采用小端模式（低字节在前）。
    """
    ID_ADDR: int = 0x16              # ID 地址，范围 1~254
    BAUD_RATE: int = 0x17            # 波特率
    CLEAR_FAULT: int = 0x18          # 清除故障命令（写 1）
    EMERGENCY_STOP: int = 0x19       # 急停命令（写 1）
    PAUSE_MOTION: int = 0x1A         # 暂停运动（写 1）
    RESTORE_PARAMS: int = 0x1B       # 还原参数命令（写 1）
    SAVE_PARAMS: int = 0x1C          # 保存参数到 Flash（写 1）
    PERMISSION_CODE: int = 0x1D      # 权限验证码
    OVER_TEMP_PROTECT: int = 0x1E    # 过温保护值，单位 ℃
    TEMP_RECOVERY: int = 0x1F        # 回温启动值，单位 ℃
    OVER_CURRENT_PROTECT: int = 0x20  # 过流保护值，单位 mA
    MOTOR_FWD_MAX: int = 0x21        # 电机正向输出最大值，范围 [0, 1000]
    MOTOR_REV_MAX: int = 0x22        # 电机反向输出最大值，范围 [0, 1000]
    TRAVEL_UPPER: int = 0x23         # 行程上限值，范围 [下限, 2000]
    TRAVEL_LOWER: int = 0x24         # 行程下限值，范围 [0, 上限]
    CONTROL_MODE: int = 0x25         # 控制模式
    MOTOR_VOLTAGE: int = 0x26        # 电机输出电压（电压模式），范围 [-1000, 1000]
    FORCE_TARGET: int = 0x27         # 力控目标值（力控模式），单位 g
    SPEED_TARGET: int = 0x28         # 目标速度（速度模式），单位 步/s
    POSITION_TARGET: int = 0x29      # 目标位置，范围 [0, 2000]
    ACTUAL_POSITION: int = 0x2A      # 实际位置（只读），范围 [0, 2000]
    CURRENT_VALUE: int = 0x2B        # 电流值（只读），单位 mA
    ACTUAL_FORCE: int = 0x2C         # 实际受力值（只读），单位 g
    FORCE_ADC_RAW: int = 0x2D        # 力传感器原始数值（只读），范围 [0, 4095]
    TEMPERATURE: int = 0x2E          # 实际温度值（只读），单位 ℃
    ERROR_CODE: int = 0x2F           # 故障码（只读）

    # 模式相关的连续寄存器布局（用于复合帧同时写入多个寄存器）
    # 从 0x25 开始依次: CONTROL_MODE, MOTOR_VOLTAGE, FORCE_TARGET,
    #                    SPEED_TARGET, POSITION_TARGET
    MODE_REG_START: int = 0x25       # 模式寄存器组起始地址
    MODE_REG_COUNT: int = 5          # 模式寄存器组数量


class FaultCode:
    """故障码位定义（寄存器 0x2F）."""
    STALL: int = 0x01          # bit0: 堵转
    OVER_TEMP: int = 0x02      # bit1: 过温
    OVER_CURRENT: int = 0x04   # bit2: 过流
    MOTOR_ABNORMAL: int = 0x08  # bit3: 电机异常
    FLASH_ERROR: int = 0x10     # bit4: Flash 参数错误或未保存

    _LABELS = {
        0x01: "堵转",
        0x02: "过温",
        0x04: "过流",
        0x08: "电机异常",
        0x10: "Flash 参数错误/未保存",
    }

    @classmethod
    def decode(cls, code: int) -> List[str]:
        """解析故障码为可读的故障描述列表."""
        faults = []
        for mask, label in cls._LABELS.items():
            if code & mask:
                faults.append(label)
        return faults if faults else ["无故障"]


# ============================================================================
# 状态反馈数据结构
# ============================================================================
@dataclass
class StatusFeedback:
    """电缸状态信息反馈数据结构.

    对应读电缸状态信息指令（CMD_RD_STATUS）的应答帧数据段.
    数据段共 15 字节，其中状态信息占 12 字节.
    """
    target_position: int = 0      # 目标位置（16 位有符号），单位: 步
    current_position: int = 0     # 实际位置（16 位有符号），单位: 步
    current_mA: int = 0           # 实际电流（16 位无符号），单位: mA
    force_g: int = 0              # 力传感器数值（16 位有符号），单位: g
    force_adc: int = 0            # 力传感器原始值（16 位无符号），范围: [0, 4095]
    temperature: int = 0          # 温度（8 位有符号），单位: ℃
    error_code: int = 0           # 故障码（8 位无符号）

    @property
    def error_labels(self) -> List[str]:
        """返回故障码的文字描述."""
        return FaultCode.decode(self.error_code)

    @property
    def has_error(self) -> bool:
        """是否有故障."""
        return self.error_code != 0

    def __str__(self) -> str:
        """格式化状态信息."""
        return (
            f"目标位置: {self.target_position} 步 | "
            f"实际位置: {self.current_position} 步 | "
            f"电流: {self.current_mA} mA | "
            f"受力: {self.force_g} g | "
            f"力传感器: {self.force_adc} | "
            f"温度: {self.temperature} ℃ | "
            f"故障: {self.error_labels}"
        )


@dataclass
class ReadRegisterResponse:
    """读寄存器应答数据."""
    register_addr: int = 0
    values: List[int] = field(default_factory=list)  # 各寄存器值列表


# ============================================================================
# 校验和计算
# ============================================================================
def calculate_checksum(data: bytes, start: int = 2) -> int:
    """计算校验和：除帧头外所有数据累加和的低 8 位.

    Args:
        data: 完整帧字节数据
        start: 开始计算的位置（默认 2，跳过 2 字节帧头）

    Returns:
        8 位校验和 (0x00~0xFF)
    """
    return sum(data[start:]) & 0xFF


# ============================================================================
# 帧打包函数
# ============================================================================
def pack_read_status_cmd(motor_id: int = 0x01) -> bytes:
    """打包"读电缸状态信息"指令帧.

    指令帧格式:
        0x55 0xAA | 0x03 | ID | 0x30 | 0x00 0x00 | 空 | CheckSum

    Args:
        motor_id: 电缸 ID 地址 (1~254, 默认 0x01)

    Returns:
        完整的指令帧字节串 (7 字节)
    """
    frame = bytearray()
    frame += CMD_FRAME_HEADER                        # 帧头
    frame.append(0x03)                                 # 数据长度
    frame.append(motor_id)                             # ID 地址
    frame.append(CMD_RD_STATUS)                        # 指令类型
    frame += b'\x00\x00'                              # 寄存器地址（保留）
    # 数据段为空（0 字节）
    frame.append(calculate_checksum(frame[:]))         # 校验和
    return bytes(frame)


def pack_read_register_cmd(
    motor_id: int,
    register_addr: int,
    count: int = 1
) -> bytes:
    """打包"读寄存器"指令帧.

    指令帧格式:
        0x55 0xAA | 0x04 | ID | 0x31 | RegAddr(2B, LE) | Count(1B) | CheckSum

    Args:
        motor_id: 电缸 ID
        register_addr: 起始寄存器地址
        count: 要读取的寄存器数量

    Returns:
        完整的指令帧字节串 (8 字节)
    """
    frame = bytearray()
    frame += CMD_FRAME_HEADER
    frame.append(0x04)                                 # 数据长度 = 4
    frame.append(motor_id)
    frame.append(CMD_RD_REGISTER)
    frame.append(register_addr & 0xFF)                 # 寄存器地址低字节
    frame.append((register_addr >> 8) & 0xFF)          # 寄存器地址高字节
    frame.append(count & 0xFF)                         # 寄存器数量
    frame.append(calculate_checksum(frame[:]))
    return bytes(frame)


def pack_write_register_cmd(
    motor_id: int,
    register_addr: int,
    data: List[int]
) -> bytes:
    """打包"写寄存器"指令帧.

    指令帧格式:
        0x55 0xAA | Length | ID | 0x32 | RegAddr(2B, LE) | Data(N*2B, LE) | CheckSum
        Length = 3 + 2*N

    每个寄存器占 2 字节（小端模式）, data 列表的每个元素为一个寄存器的值.

    Args:
        motor_id: 电缸 ID
        register_addr: 起始寄存器地址
        data: 要写入的寄存器值列表，每个元素对应一个寄存器

    Returns:
        完整的指令帧字节串
    """
    n = len(data)
    data_length = 3 + 2 * n                           # 数据段长度
    frame = bytearray()
    frame += CMD_FRAME_HEADER
    frame.append(data_length & 0xFF)
    frame.append(motor_id)
    frame.append(CMD_WR_REGISTER)
    frame.append(register_addr & 0xFF)
    frame.append((register_addr >> 8) & 0xFF)
    for value in data:
        frame.append(value & 0xFF)                     # 低字节
        frame.append((value >> 8) & 0xFF)              # 高字节
    frame.append(calculate_checksum(frame[:]))
    return bytes(frame)


def pack_control_mode_frame(
    motor_id: int,
    mode: ControlMode,
    voltage: int = 0,
    force: int = 0,
    speed: int = 0,
    position: int = 0
) -> bytes:
    """打包复合控制帧 — 同时写入控制模式寄存器组 (0x25~0x29).

    一次性写入 CONTROL_MODE, MOTOR_VOLTAGE, FORCE_TARGET,
    SPEED_TARGET, POSITION_TARGET 五个连续寄存器。
    在不需要的寄存器位填入 0x0000 即可。

    Args:
        motor_id: 电缸 ID
        mode: 控制模式
        voltage: 电机输出电压（电压模式有效），范围 [-1000, 1000]
        force: 力控目标值（力控模式有效），单位 g
        speed: 目标速度（速度模式有效），单位 步/s
        position: 目标位置，范围 [0, 2000]

    Returns:
        完整的复合控制指令帧字节串 (15 字节)
    """
    return pack_write_register_cmd(
        motor_id,
        Register.CONTROL_MODE,
        [int(mode), voltage, force, speed, position]
    )


# ============================================================================
# 帧解包函数
# ============================================================================
def _validate_response(
    data: bytes,
    expected_cmd: int,
    min_length: int = 7
) -> bool:
    """验证应答帧基本格式和校验和.

    Args:
        data: 接收到的字节数据
        expected_cmd: 期望的指令类型
        min_length: 最小帧长度

    Returns:
        验证通过返回 True
    """
    if len(data) < min_length:
        return False
    if data[0] != RSP_FRAME_HEADER[0] or data[1] != RSP_FRAME_HEADER[1]:
        return False
    if data[4] != expected_cmd:
        return False
    # 关键修复: data[:-1] 排除末尾校验和字节，仅对帧头以外、校验和之前的数据求和
    expected_checksum = calculate_checksum(data[:-1])
    if expected_checksum != data[-1]:
        return False
    return True


def unpack_status_response(data: bytes) -> Optional[StatusFeedback]:
    """解包"读电缸状态信息"应答帧 或 写寄存器应答帧.

    两种应答帧格式相同（数据段均为 15 字节，状态信息 12 字节）.

    数据段布局（字节偏移从数据段首部开始，即 data[5] 开始）:
        0-1:  保留 (0x0000)
        2-3:  目标位置 (16 位有符号，小端)
        4-5:  实际位置 (16 位有符号，小端)
        6-7:  实际电流 (16 位无符号，小端)
        8-9:  力传感器数值 (16 位有符号，小端)
        10-11: 力传感器原始值 (16 位无符号，小端)
        12:   温度 (8 位有符号)
        13:   故障码 (8 位无符号)
        14:   校验和

    Args:
        data: 完整的应答帧字节数据

    Returns:
        StatusFeedback 对象，解析失败返回 None
    """
    if not _validate_response(data, CMD_RD_STATUS, 20):
        if not _validate_response(data, CMD_WR_REGISTER, 20):
            return None

    # data[5], data[6] 是寄存器地址的低/高字节，跳过
    # 状态数据从 data[7] 开始
    fb = StatusFeedback()
    fb.target_position = int.from_bytes(
        data[7:9], byteorder='little', signed=True)
    fb.current_position = int.from_bytes(
        data[9:11], byteorder='little', signed=True)
    fb.current_mA = int.from_bytes(
        data[11:13], byteorder='little', signed=False)
    fb.force_g = int.from_bytes(
        data[13:15], byteorder='little', signed=True)
    fb.force_adc = int.from_bytes(
        data[15:17], byteorder='little', signed=False)
    fb.temperature = int.from_bytes(
        data[17:18], byteorder='little', signed=True)
    fb.error_code = data[18]
    return fb


def unpack_read_register_response(
    data: bytes,
    expected_addr: int,
    expected_count: int = 1
) -> Optional[ReadRegisterResponse]:
    """解包"读寄存器"应答帧.

    应答帧数据段布局:
        RegisterAddr(2B, LE) | Value0(2B, LE) | Value1(2B, LE) | ...
        其中 RegisterAddr 与指令帧中的地址一致

    Args:
        data: 完整的应答帧字节数据
        expected_addr: 请求的寄存器地址（用于验证）
        expected_count: 期望的寄存器数量

    Returns:
        ReadRegisterResponse 对象，解析失败返回 None
    """
    expected_data_len = 3 + 2 * expected_count
    if not _validate_response(data, CMD_RD_REGISTER, 5 + expected_data_len):
        return None

    readback_addr = int.from_bytes(data[5:7], byteorder='little')
    if readback_addr != expected_addr:
        return None

    values = []
    offset = 7                                       # 寄存器值起始位置
    for i in range(expected_count):
        val = int.from_bytes(
            data[offset:offset + 2], byteorder='little', signed=False)
        values.append(val)
        offset += 2

    return ReadRegisterResponse(
        register_addr=readback_addr,
        values=values
    )


def unpack_write_response(data: bytes) -> Optional[StatusFeedback]:
    """解包"写寄存器"应答帧 — 与状态应答帧格式相同.

    Args:
        data: 完整的应答帧字节数据

    Returns:
        StatusFeedback 对象
    """
    if not _validate_response(data, CMD_WR_REGISTER, 20):
        return None
    return unpack_status_response(data)


# ============================================================================
# 错误码解析
# ============================================================================
def is_save_success_response(data: bytes) -> bool:
    """检查是否是保存参数成功的第二帧应答.

    保存参数指令返回两帧应答，第二帧数据段首字节为 0x40 表示成功.

    Args:
        data: 完整的应答帧字节数据

    Returns:
        是否为保存成功应答帧
    """
    if len(data) < 6:
        return False
    if data[0] != RSP_FRAME_HEADER[0] or data[1] != RSP_FRAME_HEADER[1]:
        return False
    return data[5] == 0x40  # 保存成功标志


# ============================================================================
# 辅助函数
# ============================================================================
def bytes_to_hex(data: bytes) -> str:
    """将字节数据转换为可读的十六进制字符串."""
    return ' '.join(f'{b:02X}' for b in data)


def clamp_position(
    value: int,
    lower: int = 0,
    upper: int = 2000
) -> int:
    """将位置值限制在有效范围内.

    Args:
        value: 输入位置值（步）
        lower: 行程下限
        upper: 行程上限

    Returns:
        限幅后的位置值
    """
    return max(lower, min(upper, value))
