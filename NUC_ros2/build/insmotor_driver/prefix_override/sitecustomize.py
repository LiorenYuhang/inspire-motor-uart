import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/lyapunov/Single_motor/NUC_ros2/install/insmotor_driver'
