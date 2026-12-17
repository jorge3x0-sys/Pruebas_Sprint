# JetBot + cámara cenital Eurobot (PBI 4.1 y visual servoing)

Paquete ROS 2 `jetbot_servo`. Todo el control usa **solo la imagen/coordenadas de la cámara cenital**
(sin odometría, sin Nav2), como pide el enunciado.

| Ejecutable | Dónde corre | Para qué |
|---|---|---|
| `aruco_detector` | PC con la cámara USB | **PBI 4.1**: publica `/overhead_camera/aruco_<id>` (ID + coordenadas) |
| `jetbot_driver` | JetBot | `/robot<N>/cmd_vel` → motores |
| `aruco_overlay` | JetBot o PC | **Fase 1**: imagen de depuración con centros y flecha del frente |
| `calibrate` | JetBot | **Fase 2**: sentido de giro (+ frente del robot) |
| `visual_servo` | JetBot | **Fases 3 y 4**: ir a un ArUco / recorrer los cuatro |

Los ArUco del tablero son 20-23 y el del robot 51-59 (diccionario `DICT_4X4_100`).

## 1. Instalación en el JetBot (VS Code Remote-SSH)

1. VS Code → *Remote-SSH: Connect to Host…* → `jetson@<ip-del-jetbot>`.
2. Copia esta carpeta al JetBot (arrástrala al explorador de VS Code) como `~/jetbot_ws`.
3. En el terminal de VS Code (ya es el del JetBot):
```bash
nano ~/jetbot_ws/src/env.sh          # pon tu distro (foxy/galactic/humble), GROUP y ROBOT_ARUCO
source ~/jetbot_ws/src/env.sh        # fija ROS_DOMAIN_ID=28
cd ~/jetbot_ws && colcon build --symlink-install && source install/setup.bash
```
Necesita ROS 2 **Foxy o posterior**, `python3-opencv` (con módulo `aruco`) y la librería `jetbot`
(`from jetbot import Robot`). Si tu JetBot usa otra placa de motores, usa `backend:=adafruit` o dime cuál es.
Prueba rápida sin mover nada: `backend:=dummy`.

> El PC y el JetBot deben estar en la misma red y con `ROS_DOMAIN_ID=28` (también en el PC).
> Instala en el PC `teleop_twist_keyboard` y `rqt_image_view` para las pruebas.

## 2. PBI 4.1 — publicar ID y coordenadas (en el PC con la cámara USB)

```bash
export ROS_DOMAIN_ID=28
ros2 launch jetbot_servo pbi41_detector.launch.py camera_index:=0     # ventana con los marcadores
```
En otra terminal:
```bash
ros2 topic list | grep overhead_camera
ros2 topic echo /overhead_camera/aruco_21
```
Formato (`std_msgs/String`, JSON): `{"id": 21, "x": 812.4, "y": 301.7, "angle": -1.57, "stamp": ...}`
(x, y en píxeles; `angle` = orientación del marcador en la imagen, rad). **Mueve el marcador** y el echo
cambia; **tápalo** y el topic deja de publicar (el echo se queda parado). Solo se publican los IDs 20-23 y 51-59.

## 3. Visual servoing (en el JetBot)

Terminal A — motores:
```bash
ros2 launch jetbot_servo jetbot_bringup.launch.py group:=$GROUP
```
**Fase 1 — percepción.** Terminal B: `ros2 launch jetbot_servo perception.launch.py group:=$GROUP robot_aruco:=$ROBOT_ARUCO`
y en el PC `ros2 run rqt_image_view rqt_image_view` → `/robot<N>/debug_image`. Mueve el robot:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot$GROUP/cmd_vel
```
Evidencia: la flecha roja apunta en la dirección del movimiento. Si no, ejecuta la Fase 2 (calcula el offset).

**Fase 2 — sentido de giro.** Robot visible y con ~40 cm libres:
```bash
ros2 launch jetbot_servo calibrate.launch.py group:=$GROUP robot_aruco:=$ROBOT_ARUCO
```
Hace: avance → giro `angular.z=+0.5` durante 2 s → avance. Imprime cuánto cambió el ángulo en la imagen
(normalmente **signo contrario** al del mundo → `turn_sign=-1`) y guarda `turn_sign`, `angle_sign` y
`heading_offset` en `~/.jetbot_servo_calib.json`. Esa salida es la evidencia.

**Fase 3 — un objetivo.**
```bash
ros2 launch jetbot_servo servo.launch.py group:=$GROUP robot_aruco:=$ROBOT_ARUCO targets:=20
```
Gira en el sitio hasta encarar el ArUco y avanza corrigiendo el rumbo (velocidades ∝ error en píxeles,
llegada a `arrive_dist`=35 px). Evidencia del error: `python3 src/jetbot_servo/tools/plot_error.py`
→ PNG junto al CSV de `~/servo_logs/`.

**Fase 4 — ruta completa.** `targets:=20,21,23,22` (cualquier orden).

Seguridad: si el robot deja de verse, se para; el driver también para solo si pasan 0,5 s sin `cmd_vel`.
Ctrl+C detiene los motores.

## 4. Ajustes que necesitarás con el robot real

No he podido probarlo con hardware ni con ROS en mi entorno: la lógica de control, la calibración, el
parser y el detector ArUco están probados en simulación (`python3 tests/test_core.py`), pero hay que afinar:

* **Zona muerta** de los motores del JetBot (~0,3). `min_power` en `jetbot_bringup` (por defecto 0.30). Si gira
  a tirones, baja `wmax`/`kw`; si no arranca, sube `min_power`.
* **Se desvía al ir recto**: `left_gain:=0.95` o `right_gain:=0.95`.
* **Escala**: `max_wheel_speed` (m/s a motor=1) y `wheel_separation` (0,12 m); no afectan a la precisión
  del control (es en bucle cerrado), solo a la velocidad real.
* **Umbrales** (en píxeles): `arrive_dist`, `align_tol`... se pasan como parámetros de `visual_servo`.
  Si la cámara del I3L7 tiene otra resolución que mi 1280×720, escala `arrive_dist`, `kv`, `no_realign_dist`.

## 5. Si el topic de la cámara del I3L7 no es el mío

No sé qué tipo de mensaje publica su software. Mira `ros2 topic info /overhead_camera/aruco_21` y
`ros2 topic echo --once /overhead_camera/aruco_21`. `marker_parse.py` entiende JSON en `String`, `PoseStamped`,
`Pose`, `PointStamped`, `Point`, `Pose2D` y `Float32/64MultiArray` (orden con `array_layout`, p. ej. `x,y,theta`).
**Si no trae ángulo** (solo x, y), el servoing no puede conocer hacia dónde mira el robot: pásame el
`echo` y lo adapto (p. ej. estimar el rumbo desde el movimiento), o usa mi `aruco_detector`
con la cámara USB, que sí publica `angle`.

## Alcance

Las tareas de Nav2/Gazebo (mundo `eurobot_gazebo`, `navigate_to_pose`, mapa `.pgm`) son de simulación y
el JetBot no tiene odometría ni lidar, por eso no se incluyen aquí. Si también las necesitas, dímelo.
