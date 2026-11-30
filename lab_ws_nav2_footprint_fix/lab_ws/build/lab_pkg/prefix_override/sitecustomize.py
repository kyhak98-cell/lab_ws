import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rokey/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/install/lab_pkg'
