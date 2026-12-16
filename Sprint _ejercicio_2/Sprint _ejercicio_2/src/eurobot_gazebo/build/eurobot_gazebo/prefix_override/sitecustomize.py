import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/proyectos/Descargas/Sprint (1)/src/eurobot_gazebo/install/eurobot_gazebo'
