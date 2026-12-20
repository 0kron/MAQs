# Interfaz de competencia MAQs · Go2

Corre los comandos desde `~/MAQs/webserver` en Ubuntu o WSL. Usa Chrome o Edge en la laptop. Los perfiles se eligen al arrancar. Para cambiar, detén el proceso con Ctrl+C y vuelve a iniciarlo.

## 1. Ver y editar la interfaz sin robot

1. Abre Ubuntu y ejecuta lo siguiente con Node.js 22 o 24 y npm. La primera instalación requiere internet.
   ```bash
   cd ~/MAQs/webserver
   bash start.sh demo
   ```
2. Abre [127.0.0.1:5173](http://127.0.0.1:5173). Comprueba que diga **Offline demo**. Este modo sólo levanta Vite. No abre ROS, el backend ni un canal de mando.
3. En **Drive**, mantén Shift+W y suelta. Prueba **Voxels**, **Points**, **Center** y **Soft stop**. En **Camera** verás una carta de prueba 1920×1080. El recorrido es sintético, sin física ni colisiones. Los hallazgos son temporales.
4. Edita `styles.css`, `pages/DrivePage.tsx` o `components/MapViewport.tsx` dentro de `frontend/src`. El navegador actualiza los cambios. Los datos simulados están en `frontend/src/demo.ts`.

## 2. Preparar el modo conectado una sola vez

En la máquina Linux donde corre ROS 2 Humble, con el repositorio y Python 3.10. Usa el mismo entorno ROS y dominio que el controlador. No mezcles una terminal del contenedor con otra de WSL si no comparten ROS y red.

```bash
cd ~/MAQs/webserver
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r backend/requirements.txt
(cd frontend && npm ci && npm run build)
```

El lanzador usa `.venv` si existe. Repite el último comando tras editar la UI. Si la Jetson no tiene Node o internet, compila en la laptop y copia la carpeta `frontend/dist` completa a la misma ruta del proyecto en la Jetson. Necesitas Python y las dependencias del backend en el equipo que sirve la página.

## 3. Elegir cómo conectar el Go2

### A. El robot ya tiene ROS y quieres entrar por SSH

1. En la **laptop**, desde una terminal que llegue al robot, abre el túnel. Ajusta usuario e IP si cambiaron. Mantén esta terminal abierta.
   ```bash
   ssh -o ExitOnForwardFailure=yes -L 18000:127.0.0.1:8000 unitree@192.168.123.18
   ```
2. En la **terminal SSH**, con el proyecto preparado en el robot, carga también tu overlay de Unitree si lo necesitas. Para comprobar los sensores sin publicar velocidades usa primero `bag`.
   ```bash
   cd ~/MAQs/webserver
   source /opt/ros/humble/setup.bash
   ros2 topic list
   bash start.sh bag
   ```
3. En el **navegador de la laptop**, abre [127.0.0.1:18000](http://127.0.0.1:18000). La página, cámara, API y WebSocket pasan por el mismo túnel. No abras `main.html` ni el puerto 5173 para datos reales.
4. Si tienes un controlador que acepta `geometry_msgs/msg/Twist` en `/cmd_vel`, detén el servidor con Ctrl+C y ejecuta `bash start.sh real`. Verifica el paso 4 antes de conducir. SSH y los sensores DDS por sí solos no crean un controlador. Si sólo ves sensores, usa B para conducir con el SDK.

### B. Manejar desde Ubuntu con el driver WebRTC del repositorio

El equipo debe poder llegar a la dirección **WebRTC del Go2**, que puede diferir de la IP de SSH. Usa un solo robot. Requiere el [entorno del SDK](../maq-volume/src/README.md), `colcon`, `twist_mux`, `cv_bridge`, Fast DDS y las dependencias Python del driver. Configura el token y la clave en el entorno si tu equipo los requiere. No los guardes en Git.

1. Compila el controlador en un directorio separado. Repite si cambia el código del SDK.
   ```bash
   cd ~/MAQs/webserver
   source /opt/ros/humble/setup.bash
   colcon --log-base .ros/log build --event-handlers desktop_notification- \
     --base-paths ../maq-volume/src --build-base .ros/build --install-base .ros/install \
     --packages-select go2_interfaces go2_robot_sdk --cmake-args -DBUILD_TESTING=OFF
   ```
2. **Terminal 1**, en el mismo Ubuntu. Inicia el controlador y el multiplexor una sola vez. No ejecutes simultáneamente otro driver o `robot.launch.py`.
   ```bash
   cd ~/MAQs/webserver
   export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   read -rp 'IP WebRTC del Go2: ' ROBOT_IP
   export ROBOT_IP
   bash driver.sh
   ```
3. **Terminal 2**, en ese mismo Ubuntu.
   ```bash
   cd ~/MAQs/webserver
   export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   bash start.sh webrtc
   ```
4. Abre [127.0.0.1:8000](http://127.0.0.1:8000) si el servidor está en tu laptop. Si está en el robot usa el túnel y el puerto 18000 de A. El servidor escucha sólo en loopback. No lo expongas a la red.

## 4. Verificar y conducir

1. Con el área despejada, un operador junto al robot y el mando físico disponible, coloca el Go2 de pie en modo de marcha con su mando. La página no lo levanta. Usa una sola pestaña de control.
2. En **Drive → Topics** confirma datos recientes y comprueba **Velocity subscribers**. En otra terminal del mismo entorno ejecuta lo siguiente.
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 topic info /cmd_vel -v
   ros2 topic info /cmd_vel_out -v   # sólo para B
   ```
   En B busca la cadena `/cmd_vel → twist_mux → /cmd_vel_out → go2_driver_node`. Confirma que el driver se conectó al Go2. Un suscriptor o el indicador ROS 2 por sí solo no confirma que el robot responda.
3. Empieza con **Speed Limit** en 0.10 m/s. Haz clic en el mapa para quitar el foco del control de velocidad. En **Manual**, mantén **Shift** y pulsa brevemente **W**. Suelta y verifica que **Velocity** vuelva a cero y que el robot se detenga. Si no se detiene, usa el mando físico y suspende la prueba.
4. **W/S** avanza y retrocede, **A/D** desplaza lateralmente, **Q/E** gira. Con gamepad mantén **LB/L1**, usa la palanca izquierda para trasladarte y la derecha horizontal para girar. El control sólo funciona en Drive con la pestaña activa.
5. **Soft stop** enclava velocidad cero. Suelta todas las teclas y palancas antes de **Clear Stop**. El backend pone el comando a cero tras 500 ms sin entradas. El paro por software depende de la conexión y del driver. Mantén disponible el paro físico.
6. Para terminar, suelta los controles, verifica la detención, pulsa **Soft stop** y cierra servidor y driver con Ctrl+C antes de cerrar SSH.

## 5. Ver LiDAR y video

| Perfil | Nube | Odometría | Cámara |
| --- | --- | --- | --- |
| real / bag | /utlidar/cloud_base | /utlidar/robot_odom | /camera/image_raw o /frontvideostream con unitree_go |
| webrtc | /point_cloud2 | /odom | /camera/image_raw |
| sim (Gazebo externo) | /utlidar/cloud_base | /odom | /camera/image_raw |

- **Points** muestra hasta 40 000 puntos por escaneo, a un máximo de 10 Hz. Azul indica menor altura y naranja mayor altura. Arrastra para orbitar, rueda para acercar y botón derecho para desplazar. **Center** vuelve al Go2.
- **Voxels** acumula hasta 80 000 cubos de 7.5 cm en el navegador. Usa puntos en `odom` o la pose reciente del cuerpo para transformar la nube. **Local only** permite ver puntos sin acumularlos. **Clear map** borra el historial. Úsalo si reinicias odometría. El mapa puede derivar y se pierde al recargar. No decodifica el mapa comprimido de Unitree.
- **Map** muestra el mismo mapa desde arriba. Arrastra para mover la vista y gira la rueda para cambiar la escala. El aro y la flecha indican la posición y orientación del Go2. **Center** vuelve al robot. Sólo puedes conducir desde **Drive**.
- **Camera** llena la ventana y conserva la proporción. **Fit** muestra el cuadro completo si se recortan los bordes. **Fill** vuelve a llenar la ventana. Los interruptores laterales seleccionan modelos de forma independiente. En modo conectado, abre **Quality** para ajustar el video. Doble clic en la imagen para pantalla completa, Esc para salir. Empieza en **Native (HQ)**. Los ajustes de resolución son máximos. Una fuente de 720p sigue teniendo 720p aunque elijas 1080p. Con retraso, baja primero a 15 FPS y luego a JPEG 80.

### Comprobar la cámara y YOLO

1. Desde el host del servidor abre [la telemetría](http://127.0.0.1:8000/api/health). Si usas SSH cambia el puerto a 18000. En **Camera → Quality** elige **Native (HQ)** y **Original JPEG** para conservar los bytes del emisor. 1080p es un límite y no agrega detalle. **Fit** evita recortar los bordes.
2. El perfil real da prioridad a `/camera/image_raw/compressed` (JPEG), con `/camera/image_raw` y después `/frontvideostream` como alternativas de video. Para inferencia, el nodo necesita JPEG o Image. Verifica que sólo un emisor publique la cámara. Si ya recibes 1280×720, no inicies otro.
3. Si usas el emisor de este repositorio en la Jetson, actualiza su copia de `maq-volume/src/maq_vision/go2_camera_pub.py` y arráncalo con `python3 ~/go2_camera_pub.py --quality 92 --fps 15`. El ajuste de origen afecta al detalle y al ancho de banda. Bajar los FPS puede ayudar si el enlace se satura.
4. En Ubuntu comprueba `ros2 pkg prefix maq_vision` y el archivo local `../maq-volume/src/maq_vision/models/yolo/yolo11n_v2.onnx`. Los pesos se distribuyen aparte. Para usar el código fuente local compila con `cd ~/MAQs/maq-volume && colcon build --symlink-install --packages-select maq_vision --event-handlers desktop_notification-`. Reinicia el servidor desde webserver. Si ya corre un nodo externo usa `START_VISION=0 bash start.sh real`.
5. Activa **YOLO** y comprueba **Inference**. **Models** oculta los interruptores sin desactivar los modelos. La primera inferencia puede tardar varios segundos mientras carga ONNX. **Waiting for vision** indica que faltan resultados recientes. FPS positivos con 0 detecciones indican que hay inferencia, pero ningún candidato superó el umbral para las clases entrenadas. Comprueba `ros2 topic hz /maq_vision/detections`. El visor descarta cajas antiguas después de 1.5 s.
6. En **Map** compara puntos por escaneo y vóxeles acumulados. Si falta una transformación válida se muestran puntos locales y se pausa la acumulación. Usa **Clear map** tras un reinicio de odometría. La vista acumula escaneos durante la sesión de la pestaña y no recupera zonas que el sensor aún no vio.

## Si no carga

| Síntoma | Comprobación |
| --- | --- |
| No abre la página | En el host de ROS ejecuta `curl -f http://127.0.0.1:8000/api/health`. En la laptop prueba el mismo endpoint por 18000. Si sólo funciona el primero, revisa el túnel y que SSH siga abierto. |
| La API funciona pero la página falla | Comprueba `frontend/dist/index.html`, vuelve a compilar y reinicia. Prueba Ctrl+Shift+R. Si falta el mapa, habilita WebGL 2 y aceleración gráfica. |
| `tsc: not found` | Usa Node 22/24 en Ubuntu y ejecuta `(cd frontend && npm ci && npm run build)`. No reutilices node_modules de Windows. |
| ROS 2 Offline o STALE | Comprueba `ros2 topic list -t`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` y `ros2 topic info -v` del sensor. real/bag usan QoS fiable y webrtc/sim aceptan best effort. En WSL con mensajes grandes prueba Fast DDS en ambos procesos locales de WebRTC. |
| Falta video | Verifica `ros2 topic hz /camera/image_raw/compressed`, `ros2 topic hz /camera/image_raw` o `ros2 topic hz /frontvideostream`. Para el segundo verifica `python3 -c "from unitree_go.msg import Go2FrontVideoData"` en el entorno ROS. La versión local de go2_interfaces tiene un tipo distinto. |
| Hay video pero no movimiento | Comprueba perfil, modo, foco, conexión del driver y los dos extremos de la cadena del paso 4. bag es de sólo lectura. No aumentes la velocidad para compensar. |

## Prueba local de ROS sin robot

En dos terminales Ubuntu, desde `~/MAQs/webserver`, ejecuta en ambas el bloque siguiente. Usa un dominio libre y aislado.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=194 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Primero inicia `bash start.sh bag` y abre [127.0.0.1:8000](http://127.0.0.1:8000). En la segunda ejecuta `python3 backend/tests/local_sensors.py`. Durante unos 24 segundos debes ver 30 000 puntos y una imagen de prueba de 1280×720. Si no aparecen datos, comprueba que el script imprima `Subscribers: [1, 1, 1]`. Si muestra ceros, verifica que el servidor esté listo, que ambas terminales compartan dominio y middleware y vuelve a iniciar el script. En WSL observamos tiempos de descubrimiento y FPS variables. Cierra ambas terminales al terminar para no conservar el dominio de prueba.

---

## Visor anterior de rosbridge

La documentación siguiente corresponde a la demo anterior de `main.html`. Es independiente de la interfaz de competencia.

## Demo datos en vivo Go2

## Archivos y flujo de datos
- `robot.py`: Genera datos sinteticos de topics para verificar que podemos leer topics y mostrarlos en vivo en la pagina web.
Genera datos del movimiento del robot, kinematica inversa de las piernas e impactos del rayo de LiDAR. 
- `main.html`: Define la estrucutra de la pagina y carga el modulo de java script.  
- `main.js`: Da el comportamiento de la pagina. Usa Three.js y el loader de URDF para generar la escena 3D y renderizar el robot. Se conecta a ROS mediante el WebSocker y actualiza la pagina con los datos entrantes. 
- `pointcloud.mjs`: Nos ayuda procesar los datos de la nube de puntos del LiDAR. Sus dos funciones se usan en `main.js`. La función `decodeCloud(message)` interpreta el mensaje ROS con los datos de los puntos en binario y extrae las coordinadas (x, y, z), tambien extrae los valores de intensidad si estan disponibles. A lo maximo samplea 100,000 puntos para un renderizado eficiente. La función `intensityColors(intensities, range)` convierte los valores de intensidad en colores, azul para baja intensidad hasta rojo para alta intensidad. Usa gris si no esta disponible el valor de intensidad. La extensión `.mjs` significa que es un modulo de JavaScript, y puede exportar funciones (En JS para importar una función, hay que declarar que se va a exportar primero). 
- `assets`:  Aqui esta el URDF (Unified robot description format) y archivos .dae para el modelo 3d del robot. 
- `vendor/`: Aqui se encuentra la libreria three.js y el loader de URDF

El flujo se puede ver como: 
`robot.py → rosbridge publish JSON → main.js → robot body/joints + LiDAR points`

rosbridge actua como una conexión entre el sistema ROS y nuestro browser. Los nodos ROS del robot publican datos mediante topicos. rosbridge hace que estos datos esten disponibles en una conexión WebSocket. En este proyecto `main.js` es el encargado de conectarse a ese WebSocket y suscribirse a los topics. 

## Topics que usamos

| Topic | Tipo ROS 2 | Propósito |
| --- | --- | --- |
| `/utlidar/robot_odom` | `nav_msgs/msg/Odometry` | Fuente principal de posición y orientación del cuerpo en `odom`; coloca el robot y permite acumular la nube en el mapa |
| `/utlidar/robot_pose` | `geometry_msgs/msg/PoseStamped` | Alternativa de posición y orientación si deja de llegar odometría reciente; necesita identificar el marco del cuerpo |
| `/sportmodestate` | `unitree_go/msg/SportModeState` | Suscripción auxiliar que activa el aviso de falta de odometría; sus posiciones no se mezclan con el robot ni con el mapa |
| `/lf/sportmodestate` | `unitree_go/msg/SportModeState` | La misma suscripción auxiliar a baja frecuencia; no se usa para colocar el modelo |
| `/lowstate` | `unitree_go/msg/LowState` | Fuente prioritaria de los ángulos de los primeros 12 motores para animar las articulaciones de las patas |
| `/lf/lowstate` | `unitree_go/msg/LowState` | Alternativa a baja frecuencia cuando `/lowstate` deja de llegar durante un segundo; evita alternar ambas fuentes |
| `/utlidar/imu` | `sensor_msgs/msg/Imu` | Actualiza el indicador de giro alrededor del eje Z del LiDAR mediante `angular_velocity.z` |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transformaciones dinámicas entre marcos, si se publican; el modo visual con `cloud_base` y odometría puede funcionar sin este topic |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Transformaciones fijas entre cuerpo y sensores, si se publican; permiten alinear la nube del sensor con el modelo |
| `/utlidar/cloud` | `sensor_msgs/msg/PointCloud2` | Escaneo en coordenadas del sensor, según `header.frame_id`; funciona en Solo LiDAR y necesita la transformación al cuerpo para superponerse al robot |
| `/utlidar/cloud_base` | `sensor_msgs/msg/PointCloud2` | Escaneo expresado respecto al cuerpo (`base_link` en el robot probado); fuente de Robot y entorno y del mapa acumulado local |
| `/utlidar/cloud_deskewed` | `sensor_msgs/msg/PointCloud2` | Opción de nube compensada por movimiento; el visor respeta `header.frame_id` y requiere su transformación al mundo en Robot y entorno |
| `viewer/map` (opción del visor) | No es un topic ROS ni tiene un mensaje ROS propio | Mapa acumulado local creado en el navegador con `/utlidar/cloud_base` y odometría; vóxeles de 10 cm, hasta 80 000 puntos y máximo 5 actualizaciones por segundo |


## Tipos de nubes de puntos y sus diferencias
Las principales diferencias entre estos topics y formas de ver las nubes de puntos, son la etapa que visualizamos y el sistema de coordenadas que usamos. 
- `utlidar/cloud`: Los puntos que detecta actualmente el LiDAR. Medidos desde el sensor de LiDAR como punto de referencia.
- `utlidar/cloud_base`: Mismos puntos pero ahora con la base del robot como referencia. 
- `utlidar/cloud_deskewed`: Puntos corregidos por movimiento. Desde que el LiDAR recolecto los datos, el robot se pudo haber movido, deskewed (desviado) es lo que compensa el movimiento del robot. 
- `uslam/cloud_map`: Puntos registrados en el mapa SLAM (Simultaneous localization and mapping), los puntos que ha registrado el robot los registramos y acumulamos en un mapa mediante el robot se mueve en el. 
- `utlidar/voxel_map`: El mapa de puntos acumulados pero ahora representado mediante voxeles. Los voxeles son cubos 3D, se usan para representar el espacio 3D de forma mas discreta. 

## Telemetría real
Para leer telemetría real con el robot, hay que poner la dirección de rosbridge de nuestro robot en un WebSocker. En nuestro caso: 
`ws://192.168.123.18:9090`.


## Fuentes

- [Official Go2 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/go2_description/urdf/go2_description.urdf)
- [Unitree ROS 2 definitions](https://github.com/unitreerobotics/unitree_ros2/tree/master/cyclonedds_ws/src/unitree/unitree_go/msg)
- [Unitree SDK PCL point profile](https://github.com/unitreerobotics/unilidar_sdk/blob/main/unitree_lidar_sdk/include/unitree_lidar_sdk_pcl.h)
- [Unitree ROS 2 LiDAR publisher](https://github.com/unitreerobotics/unilidar_sdk/blob/main/unitree_lidar_ros2/src/unitree_lidar_ros2/include/unitree_lidar_ros2.h)
- [ROS 2 common definitions](https://github.com/ros2/common_interfaces)
- [ROS bridge protocol](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md)
- [Go2 viewer reference](https://robocloud-dashboard.vercel.app/urdf/go2)
