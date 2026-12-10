import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/pau/Descargas/f1l3_gazebo/install/g10_prii3_nav_turtlebot'
