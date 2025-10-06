import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/badr/eurobot_ws/eurobot_vision/install/eurobot_vision'
