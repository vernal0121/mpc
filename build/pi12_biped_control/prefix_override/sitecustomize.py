import sys
if sys.prefix == '/home/ty/Desktop/mpc/.venv':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/ty/Desktop/mpc/install/pi12_biped_control'
