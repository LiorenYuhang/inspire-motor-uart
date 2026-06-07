#!/usr/bin/env python3
"""
因时微型伺服电缸 ROS2 交互式控制节点.

提供终端交互界面，支持全部 6 种控制模式的手动切换与实时控制。
启动后显示模式选择菜单，进入对应模式后可直接在终端输入数值控制电机。

控制模式:
    0 - 定位模式:   输入目标位置 (0~2000 步)，电缸自动规划路径运动
    1 - 伺服模式:   以 50Hz 频率输入目标位置，电缸实时跟随
    2 - 速度模式:   设定目标速度与目标位置，电缸匀速运动
    3 - 力控模式:   设定力控目标值 (g)，电缸动态维持受力
    4 - 电压模式:   设定电机输出电压 (-1000~1000)，控制运动速度与方向
    5 - 速度力控:   设定力控上限、速度、目标位置，超力即停
    s - 状态查询:   读取电缸当前状态
    q - 退出程序

Usage:
    ros2 run insmotor_driver motor_node
    ros2 run insmotor_driver motor_node --ros-args -p port:=/dev/ttyUSB1
    ros2 run insmotor_driver motor_node --ros-args -p motor_id:=2
"""

import os
import sys
import signal
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from insmotor_driver.motor_controller import (
    MotorController,
    MotorControllerError,
    CommunicationError,
    MotorFaultError,
)
from insmotor_driver.protocol import (
    ControlMode,
    StatusFeedback,
    FaultCode,
    bytes_to_hex,
)

# ============================================================================
# 终端颜色辅助 (ANSI Escape Codes)
# ============================================================================
class TermColor:
    """终端 ANSI 颜色码."""
    HEADER = '\033[95m'
    BLUE = '\033[94m'
    CYAN = '\033[96m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BOLD = '\033[1m'
    RESET = '\033[0m'


def print_header():
    """打印程序标题头."""
    print(f"""
{TermColor.BOLD}{TermColor.CYAN}
╔══════════════════════════════════════════════════════════╗
║       因时 LAF 系列微型伺服电缸控制系统 v1.0              ║
║       INSIM Micro Servo Electric Cylinder Controller     ║
╚══════════════════════════════════════════════════════════╝
{TermColor.RESET}""")


def print_main_menu():
    """打印主模式选择菜单."""
    print(f"""
{TermColor.BOLD}══════════════ 控制模式选择 ══════════════{TermColor.RESET}
  {TermColor.GREEN}0{TermColor.RESET} - 定位模式    (Position)      -- 输入位置值，自动到位
  {TermColor.GREEN}1{TermColor.RESET} - 伺服模式    (Servo)         -- 高频位置跟随 (≥50Hz)
  {TermColor.GREEN}2{TermColor.RESET} - 速度模式    (Speed)          -- 匀速运动到目标位置
  {TermColor.GREEN}3{TermColor.RESET} - 力控模式    (Force)          -- 动态维持设定受力值
  {TermColor.GREEN}4{TermColor.RESET} - 电压模式    (Voltage)        -- 直接控制电机电压
  {TermColor.GREEN}5{TermColor.RESET} - 速度力控    (Speed-Force)    -- 带力保护的速度运动
{TermColor.YELLOW}  s{TermColor.RESET} - 读取状态    (Status)         -- 查询电缸当前运行状态
{TermColor.RED}  q{TermColor.RESET} - 退出程序    (Quit)
{TermColor.BOLD}══════════════════════════════════════════{TermColor.RESET}
""")


def print_status(fb: StatusFeedback):
    """格式化打印电缸状态."""
    color = TermColor.RED if fb.has_error else TermColor.GREEN
    print(f"""
{TermColor.BOLD}┌─────────────── 电缸状态 ───────────────┐{TermColor.RESET}
  目标位置:     {fb.target_position:>5} 步
  实际位置:     {color}{fb.current_position:>5}{TermColor.RESET} 步
  实际电流:     {fb.current_mA:>5} mA
  受力数值:     {fb.force_g:>5} g
  力传感器原始值: {fb.force_adc:>5}
  温度:         {fb.temperature:>5} ℃
  故障码:       {color}0x{fb.error_code:02X}  {fb.error_labels}{TermColor.RESET}
{TermColor.BOLD}└──────────────────────────────────────────┘{TermColor.RESET}
""")


# ============================================================================
# ROS2 交互式控制节点
# ============================================================================
class InteractiveMotorNode(Node):
    """因时电缸交互式 ROS2 控制节点.

    在终端中提供模式菜单和实时数值输入接口，
    同时运行 ROS2 spin 以保持节点存活。
    """

    def __init__(self):
        super().__init__('insmotor_control_node')

        # 声明参数
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 921600)
        self.declare_parameter('motor_id', 1)

        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        motor_id = self.get_parameter('motor_id').get_parameter_value().integer_value

        self.get_logger().info(
            f'初始化电缸控制器: 串口={port}, 波特率={baudrate}, ID={motor_id}'
        )

        try:
            self.motor = MotorController(
                port=port,
                baudrate=baudrate,
                motor_id=motor_id,
            )
        except Exception as e:
            self.get_logger().fatal(f'无法连接电缸: {e}')
            raise

        self._running = True
        self._current_mode: Optional[ControlMode] = None
        self._input_thread: Optional[threading.Thread] = None

        # 创建定时器用于在位置/伺服模式下周期性更新状态显示
        self._status_timer = self.create_timer(1.0, self._status_timer_callback)
        self._last_status: Optional[StatusFeedback] = None

        self.get_logger().info('✅ 因时电缸交互式控制节点已就绪')

    def _status_timer_callback(self):
        """定时读取电缸状态（用于后台状态更新）."""
        try:
            self._last_status = self.motor.read_status()
        except CommunicationError:
            pass

    # ========================================================================
    # 模式处理函数
    # ========================================================================
    def _mode_position(self):
        """定位模式交互 — 输入目标位置，电缸自动运动到位."""
        self.get_logger().info('切换到定位模式...')
        try:
            self.motor.set_position_mode()
        except CommunicationError as e:
            print(f"{TermColor.RED}通信错误: {e}{TermColor.RESET}")
            return

        print(f"""
{TermColor.BOLD}══════════ 定位模式 (Position Mode) ══════════{TermColor.RESET}
  输入目标位置 (0~2000 步):
    0    → 缩回到最小值
    1000 → 半行程
    2000 → 伸出到最大值
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}═══════════════════════════════════════════════{TermColor.RESET}
""")
        self._run_position_mode()

    def _run_position_mode(self):
        """定位模式主循环."""
        while self._running and rclpy.ok():
            try:
                user_input = input(
                    f"{TermColor.GREEN}位置值 (0~2000) > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input == 'b':
                return
            if user_input == 'q':
                self._running = False
                return
            if not user_input:
                continue

            try:
                position = int(user_input)
                if position < 0 or position > 2000:
                    print(f"{TermColor.YELLOW}位置值应在 0~2000 之间{TermColor.RESET}")
                    continue

                fb = self.motor.move_to_position(position)
                print_status(fb)
                self.get_logger().info(
                    f'🎯 目标: {position} 步 | 实际: {fb.current_position} 步 | '
                    f'受力: {fb.force_g} g | 温度: {fb.temperature} ℃'
                )
            except ValueError:
                print(f"{TermColor.YELLOW}请输入有效整数 (0~2000){TermColor.RESET}")
            except CommunicationError as e:
                print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    def _mode_servo(self):
        """伺服模式交互 — 以 50Hz 频率持续发送目标位置."""
        self.get_logger().info('切换到伺服模式...')
        try:
            self.motor.set_servo_mode()
        except CommunicationError as e:
            print(f"{TermColor.RED}通信错误: {e}{TermColor.RESET}")
            return

        print(f"""
{TermColor.BOLD}══════════ 伺服模式 (Servo Mode) ══════════{TermColor.RESET}
  以 50Hz 频率向电缸发送目标位置，电缸实时跟随。
  输入目标位置 (0~2000 步):
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}═══════════════════════════════════════════════{TermColor.RESET}
""")
        self._run_servo_mode()

    def _run_servo_mode(self):
        """伺服模式主循环 — 在线程中高频发送位置指令."""
        import threading

        servo_position = [0]    # 用列表实现线程间共享变量
        servo_lock = threading.Lock()
        stop_servo = threading.Event()

        def servo_loop():
            """50Hz 伺服控制线程."""
            self.get_logger().info('伺服控制线程已启动 (50Hz)')
            while not stop_servo.is_set() and rclpy.ok():
                try:
                    with servo_lock:
                        pos = servo_position[0]
                    self.motor.send_servo_position(pos)
                except CommunicationError:
                    pass
                time.sleep(0.02)   # 50Hz ~= 20ms

        servo_thread = threading.Thread(target=servo_loop, daemon=True)
        servo_thread.start()

        try:
            while self._running and rclpy.ok():
                try:
                    user_input = input(
                        f"{TermColor.GREEN}伺服位置 (0~2000) > {TermColor.RESET}"
                    ).strip().lower()
                except (EOFError, KeyboardInterrupt):
                    break

                if user_input == 'b':
                    break
                if user_input == 'q':
                    self._running = False
                    break
                if not user_input:
                    continue

                try:
                    position = int(user_input)
                    if position < 0 or position > 2000:
                        print(f"{TermColor.YELLOW}位置值应在 0~2000 之间{TermColor.RESET}")
                        continue
                    with servo_lock:
                        servo_position[0] = position
                    print(f"{TermColor.GREEN}目标已更新: {position} 步{TermColor.RESET}")
                except ValueError:
                    print(f"{TermColor.YELLOW}请输入有效整数{TermColor.RESET}")

        finally:
            stop_servo.set()
            servo_thread.join(timeout=1.0)
            self.get_logger().info('伺服控制线程已停止')

    def _mode_speed(self):
        """速度模式交互 — 设置速度和目标位置."""
        self.get_logger().info('切换到速度模式...')
        print(f"""
{TermColor.BOLD}══════════ 速度模式 (Speed Mode) ══════════{TermColor.RESET}
  电缸以设定速度匀速运动到目标位置并停止。
  参数格式: <速度> <目标位置>
  示例:    500 2000    → 以 500步/s 伸出到最大值
           300 0       → 以 300步/s 缩回到最小值
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}═══════════════════════════════════════════════{TermColor.RESET}
""")

        while self._running and rclpy.ok():
            try:
                user_input = input(
                    f"{TermColor.GREEN}速度 位置 > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input == 'b':
                return
            if user_input == 'q':
                self._running = False
                return
            if not user_input:
                continue

            parts = user_input.split()
            if len(parts) != 2:
                print(f"{TermColor.YELLOW}请输入两个参数: <速度> <目标位置>{TermColor.RESET}")
                continue

            try:
                speed = int(parts[0])
                pos = int(parts[1])
                if pos < 0 or pos > 2000:
                    print(f"{TermColor.YELLOW}位置值应在 0~2000 之间{TermColor.RESET}")
                    continue
                fb = self.motor.set_speed_mode(speed, pos)
                print_status(fb)
                self.get_logger().info(
                    f'🚀 速度模式: 速度={speed}步/s, 目标位置={pos}步'
                )
            except ValueError:
                print(f"{TermColor.YELLOW}请输入有效整数{TermColor.RESET}")
            except CommunicationError as e:
                print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    def _mode_force(self):
        """力控模式交互 — 输入力控目标值."""
        self.get_logger().info('切换到力控模式...')
        print(f"""
{TermColor.BOLD}══════════ 力控模式 (Force Mode) ══════════{TermColor.RESET}
  电缸动态调节位置以保持实际受力接近目标值。
  输入力控目标值 (g):
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}═══════════════════════════════════════════════{TermColor.RESET}
""")

        while self._running and rclpy.ok():
            try:
                user_input = input(
                    f"{TermColor.GREEN}力控目标值 (g) > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input == 'b':
                return
            if user_input == 'q':
                self._running = False
                return
            if not user_input:
                continue

            try:
                force = int(user_input)
                fb = self.motor.set_force_mode(force)
                print_status(fb)
                self.get_logger().info(
                    f'💪 力控模式: 目标受力={force}g | '
                    f'实际受力={fb.force_g}g | 位置={fb.current_position}步'
                )
            except ValueError:
                print(f"{TermColor.YELLOW}请输入有效整数{TermColor.RESET}")
            except CommunicationError as e:
                print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    def _mode_voltage(self):
        """电压模式交互 — 输入电机输出电压."""
        self.get_logger().info('切换到电压模式...')
        print(f"""
{TermColor.BOLD}══════════ 电压模式 (Voltage Mode) ══════════{TermColor.RESET}
  通过改变电机两端电压控制运动速度与方向。
  电压范围: -1000 ~ 1000
    正值 → 伸出方向，值越大速度越快
    负值 → 缩回方向，值越大速度越快
    0    → 停止
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}═══════════════════════════════════════════════{TermColor.RESET}
""")

        while self._running and rclpy.ok():
            try:
                user_input = input(
                    f"{TermColor.GREEN}电压值 (-1000~1000) > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input == 'b':
                return
            if user_input == 'q':
                self._running = False
                return
            if not user_input:
                continue

            try:
                voltage = int(user_input)
                if voltage < -1000 or voltage > 1000:
                    print(f"{TermColor.YELLOW}电压值应在 -1000~1000 之间{TermColor.RESET}")
                    continue
                fb = self.motor.set_voltage_mode(voltage)
                print_status(fb)
                self.get_logger().info(
                    f'⚡ 电压模式: 输出电压={voltage} | 实际位置={fb.current_position}步'
                )
            except ValueError:
                print(f"{TermColor.YELLOW}请输入有效整数{TermColor.RESET}")
            except CommunicationError as e:
                print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    def _mode_speed_force(self):
        """速度力控模式交互."""
        self.get_logger().info('切换到速度力控模式...')
        print(f"""
{TermColor.BOLD}══════════ 速度力控模式 (Speed-Force Mode) ══════════{TermColor.RESET}
  以设定速度向目标位置运动，受力超限时立即停止。
  参数格式: <力控上限> <速度> <目标位置>
  示例:    1000 500 2000  → 力限1000g, 500步/s 伸出到 2000步
  输入 {TermColor.YELLOW}b{TermColor.RESET} 返回主菜单
  输入 {TermColor.YELLOW}q{TermColor.RESET} 退出程序
{TermColor.BOLD}══════════════════════════════════════════════════════{TermColor.RESET}
""")

        while self._running and rclpy.ok():
            try:
                user_input = input(
                    f"{TermColor.GREEN}力限 速度 位置 > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input == 'b':
                return
            if user_input == 'q':
                self._running = False
                return
            if not user_input:
                continue

            parts = user_input.split()
            if len(parts) != 3:
                print(f"{TermColor.YELLOW}请输入三个参数: <力限> <速度> <目标位置>{TermColor.RESET}")
                continue

            try:
                force_limit = int(parts[0])
                speed = int(parts[1])
                pos = int(parts[2])
                if pos < 0 or pos > 2000:
                    print(f"{TermColor.YELLOW}位置值应在 0~2000 之间{TermColor.RESET}")
                    continue
                fb = self.motor.set_speed_force_mode(force_limit, speed, pos)
                print_status(fb)
                self.get_logger().info(
                    f'🛡️ 速度力控: 力限={force_limit}g, '
                    f'速度={speed}步/s, 位置={pos}步'
                )
            except ValueError:
                print(f"{TermColor.YELLOW}请输入有效整数{TermColor.RESET}")
            except CommunicationError as e:
                print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    def _query_status(self):
        """读取并显示电缸状态."""
        try:
            fb = self.motor.read_status()
            print_status(fb)
            self.get_logger().info(
                f'📊 状态: 位置={fb.current_position}步, '
                f'受力={fb.force_g}g, 温度={fb.temperature}℃, '
                f'故障={fb.error_labels}'
            )
        except CommunicationError as e:
            print(f"{TermColor.RED}[通信错误] {e}{TermColor.RESET}")

    # ========================================================================
    # 主交互循环
    # ========================================================================
    def run_interactive(self):
        """运行交互式主循环."""
        print_header()

        # 先读取一次状态确认连接
        try:
            fb = self.motor.read_status()
            print(f"{TermColor.GREEN}✅ 电缸已连接 (ID={self.motor.motor_id}){TermColor.RESET}")
            print_status(fb)
        except CommunicationError as e:
            print(f"{TermColor.YELLOW}⚠️ 电缸初始状态读取失败: {e}{TermColor.RESET}")
            print("   请检查: 电源、接线、USB转TTL模块、设备权限")
            print("   Hint: sudo chmod 666 /dev/ttyUSB0")

        mode_handlers = {
            '0': self._mode_position,
            '1': self._mode_servo,
            '2': self._mode_speed,
            '3': self._mode_force,
            '4': self._mode_voltage,
            '5': self._mode_speed_force,
        }

        self._running = True
        while self._running and rclpy.ok():
            print_main_menu()
            try:
                choice = input(
                    f"{TermColor.BOLD}请选择模式 > {TermColor.RESET}"
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if choice == 'q':
                self._running = False
                break
            if choice == 's':
                self._query_status()
                continue
            if choice in mode_handlers:
                mode_handlers[choice]()
                continue

            print(f"{TermColor.YELLOW}无效选择，请重新输入{TermColor.RESET}")

    def destroy_node(self):
        """节点销毁时清理资源."""
        self._running = False
        if hasattr(self, 'motor') and self.motor:
            self.motor.close()
            self.get_logger().info('串口已关闭')
        super().destroy_node()


# ============================================================================
# 程序入口
# ============================================================================
def main(args=None):
    """因时电缸 ROS2 交互式控制节点入口."""
    rclpy.init(args=args)

    node = None
    try:
        node = InteractiveMotorNode()

        # 在单独线程中运行交互式输入，主线程运行 ROS2 spin
        interactive_thread = threading.Thread(
            target=node.run_interactive, daemon=True
        )
        interactive_thread.start()

        # 主线程运行 ROS2 executor
        while rclpy.ok() and node._running:
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        print(f"\n{TermColor.YELLOW}⚠️ 用户中断{TermColor.RESET}")
    except Exception as e:
        print(f"\n{TermColor.RED}🔥 致命错误: {e}{TermColor.RESET}")
        import traceback
        traceback.print_exc()
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()
        print(f"{TermColor.GREEN}程序已退出{TermColor.RESET}")


if __name__ == '__main__':
    main()
