import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/data/xzl/anygrasp_sdk/real_robot/colcon_ws/install/anygrasp_fr3_moveit'
