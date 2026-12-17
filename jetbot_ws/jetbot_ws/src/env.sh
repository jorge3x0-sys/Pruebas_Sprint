# source ~/jetbot_ws/src/env.sh   (edita DISTRO y GROUP)
export ROS_DISTRO_NAME=${ROS_DISTRO_NAME:-humble}     # foxy / galactic / humble ...
export GROUP=${GROUP:-6}                              # TU numero de grupo = robotID
export ROBOT_ARUCO=${ROBOT_ARUCO:-51}                 # ArUco (51-59) que lleva tu robot
export ROS_DOMAIN_ID=28                               # dominio de la camara cenital del I3L7
source /opt/ros/$ROS_DISTRO_NAME/setup.bash
[ -f ~/jetbot_ws/install/setup.bash ] && source ~/jetbot_ws/install/setup.bash
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  GROUP=$GROUP  ROBOT_ARUCO=$ROBOT_ARUCO"
